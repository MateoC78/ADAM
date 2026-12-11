// =============================================================================
// BTAudio.h - thin wrapper around pschatzmann's ESP32-A2DP sink
//
// The phone streams over Bluetooth Classic (A2DP); the ESP32 decodes it and
// either sends it to an I2S DAC (PCM5102A etc.) or just hands the PCM to a
// callback (i2sOut=false), so you can test pairing/metadata before the DAC
// arrives.
//
// Threading: the library calls our callbacks from the Bluetooth task, so every
// piece of shared state is behind a mutex or is a single volatile word. Other
// tasks only ever use the getters below.
//
// Needs a CLASSIC ESP32 (WROOM/WROVER). S2/S3/C3 have no Bluetooth Classic.
// Needs a big partition: "Huge APP" (Arduino IDE) / huge_app.csv (PlatformIO).
// =============================================================================
#pragma once
#include <Arduino.h>
#include "BluetoothA2DPSink.h"

class BTAudio {
public:
  enum State : uint8_t { DISCONNECTED = 0, CONNECTING = 1, CONNECTED = 2, DISCONNECTING = 3 };

  // name:    what the phone sees in its Bluetooth list
  // i2sOut:  true  -> audio goes to the DAC on the pins below
  //          false -> no I2S at all; PCM only feeds the level meter
  void begin(const char *name,
             int bck = 33, int ws = 25, int dout = 32,
             bool i2sOut = true) {
    self = this;
    mtx  = xSemaphoreCreateMutex();

    if (i2sOut) {
      i2s_pin_config_t pins = {
        .mck_io_num   = I2S_PIN_NO_CHANGE,   // PCM5102A needs no MCLK
        .bck_io_num   = bck,
        .ws_io_num    = ws,
        .data_out_num = dout,
        .data_in_num  = I2S_PIN_NO_CHANGE
      };
      sink.set_pin_config(pins);             // must come before start()
    }

    sink.set_auto_reconnect(true);           // re-pair with the last phone
    sink.set_on_connection_state_changed(onConn);
    sink.set_on_audio_state_changed(onAudio);
    sink.set_avrc_metadata_attribute_mask(ESP_AVRC_MD_ATTR_TITLE |
                                          ESP_AVRC_MD_ATTR_ARTIST);
    sink.set_avrc_metadata_callback(onMeta);
    sink.set_stream_reader(onPCM, i2sOut);   // PCM tap for the level meter
    sink.start(name);
  }

  // ---- Status (safe to call from any task) ----------------------------------
  State state()     const { return (State)connState; }
  bool  connected() const { return connState == CONNECTED; }
  bool  playing()   const { return audioPlaying; }

  // Highest sample since the last call, 0..32767. Call at your UI rate.
  int peakAndReset() {
    int p = peak;
    peak = 0;
    return p;
  }

  void copyTitle(char *out, size_t n)  { copyLocked(title,  out, n); }
  void copyArtist(char *out, size_t n) { copyLocked(artist, out, n); }

  // Incremented whenever title/artist change, so the UI can redraw only then.
  uint32_t metaVersion() const { return metaVer; }

  // ---- Controls (sent to the phone over AVRCP) -------------------------------
  void play()     { sink.play(); }
  void pause()    { sink.pause(); }
  void next()     { sink.next(); }
  void previous() { sink.previous(); }
  void toggle()   { if (audioPlaying) sink.pause(); else sink.play(); }

  // 0..127. The phone's own volume slider also drives this.
  void setVolume(uint8_t v) { sink.set_volume(v); }
  uint8_t volume()          { return sink.get_volume(); }

  // Software mute, no audio-line switching, so no relay/switch pops.
  void setMuted(bool m) {
    if (m == muted) return;
    if (m) { savedVol = sink.get_volume(); sink.set_volume(0); }
    else   { sink.set_volume(savedVol); }
    muted = m;
  }
  bool isMuted() const { return muted; }

private:
  BluetoothA2DPSink sink;
  SemaphoreHandle_t mtx = nullptr;

  char title[48]  = "";
  char artist[32] = "";

  volatile uint8_t  connState    = DISCONNECTED;
  volatile bool     audioPlaying = false;
  volatile int      peak         = 0;
  volatile uint32_t metaVer      = 0;

  bool    muted    = false;
  uint8_t savedVol = 64;

  static BTAudio *self;

  static void copyLocked(const char *src, char *out, size_t n) {
    if (!self || n == 0) return;
    if (xSemaphoreTake(self->mtx, pdMS_TO_TICKS(10)) == pdTRUE) {
      strncpy(out, src, n - 1);
      out[n - 1] = '\0';
      xSemaphoreGive(self->mtx);
    } else {
      out[0] = '\0';
    }
  }

  // ---- Callbacks (run in the Bluetooth task, keep them short) ----------------
  static void onConn(esp_a2d_connection_state_t st, void *) {
    if (!self) return;
    self->connState = (uint8_t)st;
    if (st == ESP_A2D_CONNECTION_STATE_DISCONNECTED) {
      self->audioPlaying = false;
      if (xSemaphoreTake(self->mtx, pdMS_TO_TICKS(10)) == pdTRUE) {
        self->title[0] = self->artist[0] = '\0';
        self->metaVer++;
        xSemaphoreGive(self->mtx);
      }
    }
  }

  static void onAudio(esp_a2d_audio_state_t st, void *) {
    if (self) self->audioPlaying = (st == ESP_A2D_AUDIO_STATE_STARTED);
  }

  static void onMeta(uint8_t id, const uint8_t *text) {
    if (!self || !text) return;
    if (xSemaphoreTake(self->mtx, pdMS_TO_TICKS(10)) != pdTRUE) return;

    char  *dst = nullptr;
    size_t cap = 0;
    if (id == ESP_AVRC_MD_ATTR_TITLE)  { dst = self->title;  cap = sizeof(self->title); }
    if (id == ESP_AVRC_MD_ATTR_ARTIST) { dst = self->artist; cap = sizeof(self->artist); }

    if (dst) {
      size_t i = 0;
      for (; i < cap - 1 && text[i]; i++) {
        // The HD44780 LCD only does ASCII; replace UTF-8 bytes.
        dst[i] = (text[i] >= 32 && text[i] < 127) ? (char)text[i] : '?';
      }
      dst[i] = '\0';
      self->metaVer++;
    }
    xSemaphoreGive(self->mtx);
  }

  // Raw PCM: 16-bit signed little-endian, interleaved stereo, normally 44.1 kHz
  static void onPCM(const uint8_t *data, uint32_t len) {
    if (!self) return;
    const int16_t *s = (const int16_t *)data;
    uint32_t count = len / 2;
    int p = self->peak;
    for (uint32_t i = 0; i < count; i++) {
      int v = s[i] < 0 ? -(int)s[i] : s[i];
      if (v > p) p = v;
    }
    self->peak = p;
  }
};

BTAudio *BTAudio::self = nullptr;   // header-only: include from ONE .cpp only