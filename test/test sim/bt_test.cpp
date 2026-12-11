// =============================================================================
// bt_test.cpp - standalone Bluetooth audio test (no OBD, no DFPlayer)
//
// 1. Flash this, open Serial Monitor at 115200.
// 2. On your phone, pair with "Camry Audio" and play something.
// 3. Watch Serial and the LCD for connection state, track title and level.
//
// DAC_CONNECTED = false : decode only, nothing on I2S. Level meter proves the
//                         audio is arriving. No DAC needed.
// DAC_CONNECTED = true  : also drives I2S (BCK=33, LRCK=25, DIN=32) into a
//                         PCM5102A. Tie the PCM5102A SCK pin to GND.
//
// Serial commands:  p play/pause   n next   b previous   m mute
//                   + volume up    - volume down
// =============================================================================

#include <Arduino.h>
#include <LiquidCrystal_I2C.h>
#include "../lib/BTAudio.h"

#define DAC_CONNECTED   false
#define BT_NAME         "Camry Audio"

LiquidCrystal_I2C lcd(0x27, 16, 2);
BTAudio bt;

static const char *stateName(BTAudio::State s) {
  switch (s) {
    case BTAudio::CONNECTED:     return "connected";
    case BTAudio::CONNECTING:    return "connecting";
    case BTAudio::DISCONNECTING: return "disconnecting";
    default:                     return "disconnected";
  }
}

void setup() {
  Serial.begin(115200);
  Serial.printf("[BT] free heap before start: %u\n", ESP.getFreeHeap());

  lcd.init();
  lcd.backlight();
  lcd.clear();
  lcd.print("BT: starting...");

  bt.begin(BT_NAME, 33, 25, 32, DAC_CONNECTED);

  Serial.printf("[BT] started as \"%s\", free heap: %u\n", BT_NAME, ESP.getFreeHeap());
  lcd.clear();
  lcd.print("Pair: " BT_NAME);
}

void handleSerial() {
  while (Serial.available()) {
    switch (Serial.read()) {
      case 'p': bt.toggle();   Serial.println("[CMD] play/pause"); break;
      case 'n': bt.next();     Serial.println("[CMD] next");       break;
      case 'b': bt.previous(); Serial.println("[CMD] previous");   break;
      case 'm': bt.setMuted(!bt.isMuted());
                Serial.printf("[CMD] mute=%d\n", bt.isMuted());    break;
      case '+': bt.setVolume(min(127, (int)bt.volume() + 8));
                Serial.printf("[CMD] volume=%u\n", bt.volume());    break;
      case '-': bt.setVolume(max(0, (int)bt.volume() - 8));
                Serial.printf("[CMD] volume=%u\n", bt.volume());    break;
      default: break;
    }
  }
}

void loop() {
  static BTAudio::State lastState   = (BTAudio::State)255;
  static bool           lastPlaying = false;
  static uint32_t       lastMeta    = 0xFFFFFFFF;
  static uint32_t       lastDraw    = 0;
  static uint32_t       lastScroll  = 0;
  static int            scrollPos   = 0;

  handleSerial();

  // ---- Report changes on Serial ---------------------------------------------
  if (bt.state() != lastState) {
    lastState = bt.state();
    Serial.printf("[BT] %s\n", stateName(lastState));
  }
  if (bt.playing() != lastPlaying) {
    lastPlaying = bt.playing();
    Serial.printf("[BT] audio %s\n", lastPlaying ? "STARTED" : "stopped");
  }

  char title[48], artist[32];
  if (bt.metaVersion() != lastMeta) {
    lastMeta = bt.metaVersion();
    bt.copyTitle(title, sizeof title);
    bt.copyArtist(artist, sizeof artist);
    scrollPos = 0;
    Serial.printf("[BT] now playing: \"%s\" - %s\n", title, artist);
  }

  // ---- LCD at ~4 Hz -----------------------------------------------------------
  if (millis() - lastDraw >= 250) {
    lastDraw = millis();

    int peak = bt.peakAndReset();             // 0..32767
    int bars = (peak * 8) / 32767;            // 0..8
    char meter[9];
    for (int i = 0; i < 8; i++) meter[i] = (i < bars) ? '#' : '-';
    meter[8] = '\0';

    if (!bt.connected()) {
      lcd.setCursor(0, 0); lcd.print("Pair: " BT_NAME "  ");
      lcd.setCursor(0, 1); lcd.print("Waiting...      ");
    } else {
      bt.copyTitle(title, sizeof title);
      int len = strlen(title);

      // Scroll the title if it doesn't fit on 16 columns
      char line[17];
      if (len <= 16) {
        snprintf(line, sizeof line, "%-16s", len ? title : "(no metadata)");
      } else {
        if (millis() - lastScroll >= 400) {
          lastScroll = millis();
          scrollPos = (scrollPos + 1) % (len + 4);
        }
        char padded[48 + 8];
        snprintf(padded, sizeof padded, "%s    %s", title, title);
        snprintf(line, sizeof line, "%.16s", padded + scrollPos);
      }
      lcd.setCursor(0, 0); lcd.print(line);

      char l1[17];
      snprintf(l1, sizeof l1, "%c %s %-6s", bt.playing() ? '>' : '|', meter,
               bt.isMuted() ? "MUTE" : "");
      lcd.setCursor(0, 1); lcd.print(l1);
    }
  }

  delay(10);
}