#include <Arduino.h>
#include <OBDHandler.h>
#include <HardwareSerial.h>
#include <LiquidCrystal_I2C.h>
#include <DFRobotDFPlayerMini.h>
#include "../lib/BTAudio.h"

// UART2 pins from ESP32 -> DFPlayer
#define MP3rx 16
#define MP3tx 17

// UART1 pins from ESP32 -> OBD
#define OBDrx 26
#define OBDtx 27

// I2S -> dac (currently MAX98357A soon to be PCM5102A)
#define I2S_BCK 33
#define I2S_WS 25
#define I2S_DOUT 32
#define AMP_EN -1

// Inputs
#define BTN_SCREEN 13
#define BTN_PLAY 14
#define SW_MUTE 4

#define BT_NAME "ADAM audio"
#define BT_I2S_OUT true

#define OBD_PERIOD_MS       200       // must exceed one sweep (see [PROC] log)
#define SLOW_EVERY_N        10
#define OBD_FAIL_LIMIT      5

#define RPM_JUMP            700
#define RPM_WINDOW_MS       500
#define ALERT_COOLDOWN_MS   1500
#define ALERT_TRACK         2

#define MPG_K               11.4f     // MPG = K * mph / MAF(g/s)
#define MPG_SMOOTHING       0.2f

#define DEBOUNCE_MS         30
#define LONG_PRESS_MS       700

#define OBD_POLL_GAP_MS 50


LiquidCrystal_I2C lcd(0x27,16,2);

HardwareSerial MP3Serial(2);
HardwareSerial obdSerial(1);

DFRobotDFPlayerMini mp3;
OBDHandler obd(obdSerial);
BTAudio bt;

// ----------------------
// Data handling
//-----------------------

// periodic obdII data handling task, passes to queue
struct rawSample {
  bool connected;
  int rpm, speed, temp, load, throttle;
  float maf;
  uint32_t t;            // millis() when sampled
  uint32_t sweepMs;
};

// Shared vehicle data
struct vehicleData {
  int rpm;
  int speed;
  int temp;
  int load;
  int throttle;
  float mpg;
  bool connected;
  uint32_t seq;     // counter for new data, increments on publish
};

enum Screen : uint8_t { SCREEN_OBD = 0, SCREEN_AUDIO, SCREEN_COUNT };

static QueueHandle_t sampleQ;
static QueueHandle_t alertQ;
static SemaphoreHandle_t vMutex;
static vehicleData v = {-1,-1,-1,-1,-1,-1.0f,false,0};
static volatile uint8_t screenSel = SCREEN_OBD;

static TaskHandle_t hObd, hProc, hAlert, hUi, hInput;

static void publish(vehicleData d) {
  if (xSemaphoreTake(vMutex, pdMS_TO_TICKS(20)) == pdTRUE) {
    d.seq = v.seq + 1;
    v = d;
    xSemaphoreGive(vMutex);
  }
}

static bool snapshot(vehicleData &out) {
  if (xSemaphoreTake(vMutex, pdMS_TO_TICKS(20)) != pdTRUE) return false;
  out = v;
  xSemaphoreGive(vMutex);
  return true;
}

// -----------------------------------------------------------------------
// dataTask - periodic OBDII data handling task, passes to queue
// -----------------------------------------------------------------------
// done, needs testing
void dataTask(void*) {
  bool ready = false;
  int failCount = 0;
  uint32_t sweep = 0;
  int lastTemp = -1;

  vTaskDelay(pdMS_TO_TICKS(2000));
  TickType_t wake = xTaskGetTickCount();

  while(1) {
    if (!ready) {
      rawSample off = {};
      off.connected = false;
      off.t = millis();
      xQueueSend(sampleQ, &off, 0);

      Serial.println("[OBD] init...");
      if (obd.init()) {
        Serial.println("[OBD] connected");
        ready = true; failCount = 0; sweep = 0; lastTemp = -1;
        wake = xTaskGetTickCount();
      } else {
        Serial.println("[OBD] failed, retrying");
        vTaskDelay(pdMS_TO_TICKS(2000));
        continue;
      }
    }

    uint32_t t0 = millis();
    rawSample s;
    s.connected = true;
    s.rpm = obd.getRPM();
    s.speed = obd.getSpeedMPH();
    s.temp = obd.getCoolantTempF();
    s.load = obd.getEngLoad();
    s.throttle = obd.getThrottle();
    s.maf = obd.getMAF();
    s.t = millis();
    s.sweepMs = s.t - t0;
    sweep++;

    bool allBad = (s.rpm < 0 && s.speed < 0 && s.throttle < 0 && s.load < 0);
    failCount = allBad ? failCount + 1 : 0;
    if (failCount >= OBD_FAIL_LIMIT) {
      Serial.println("[OBD] link lost, re-initialising");
      ready = false;
      continue;
    }

    xQueueSend(sampleQ, &s, 0);
    vTaskDelayUntil(&wake, pdMS_TO_TICKS(OBD_PERIOD_MS));
  }
}

// -----------------------------------------------------------------------
// processTask - derived values and RPM jump alerting
// -----------------------------------------------------------------------
void processTask(void*) {
  rawSample s;
  float mpgAvg = -1.0f;
  int refRPM = -1;
  uint32_t refTime = 0; 
  uint32_t lastAlert = 0;
  uint32_t count = 0;

  while(1) {
    if (xQueueReceive(sampleQ, &s, portMAX_DELAY) == pdTRUE) continue;

    if (!s.connected) {
      vehicleData off = {-1,-1,-1,-1,-1,-1.0f,false,0};
      publish(off);
      mpgAvg = -1.0f;
      refRPM = -1;
      continue;
    }

    if (s.speed > 0 && s.maf > 0.5f && s.rpm > 0) {
      float inst = constrain((MPG_K * s.speed) / s.maf, 0.0f, 99.9f);
      mpgAvg = (mpgAvg < 0) ? inst : mpgAvg + MPG_SMOOTHING * (inst - mpgAvg);
    } else {
      mpgAvg = -1.0f;
    }

    if (s.rpm >= 0) {
      if (refRPM < 0) {
        refRPM = s.rpm;
        refTime   = s.t;
      } else if (s.t - refTime >= RPM_WINDOW_MS) {
        if (abs(s.rpm - refRPM) > RPM_JUMP && s.t - lastAlert > ALERT_COOLDOWN_MS) {
          uint8_t track = ALERT_TRACK;
          xQueueSend(alertQ, &track, 0);
          lastAlert = s.t;
        }
        refRPM = s.rpm;
        refTime = s.t;
      }
    } else {
      refRPM = -1;
    }

    vehicleData d;
    d.connected = true;
    d.rpm = s.rpm;
    d.speed = s.speed;
    d.temp = s.temp;
    d.load = s.load;
    d.throttle = s.throttle;
    d.mpg = mpgAvg; 
    publish(d);

    if (++count % 25 == 0) {
      Serial.printf("[PROC] sweep=%ums rpm=%d spd=%d mpg=%.1f\n",
                    (unsigned)s.sweepMs, s.rpm, s.speed, mpgAvg);
      if (s.sweepMs > OBD_PERIOD_MS)
        Serial.println("[PROC] WARNING: sweep slower than OBD_PERIOD_MS");
    }
  }
} 

// -----------------------------------------------------------------------
// alertTask - audio alerting for RPM jumps
// -----------------------------------------------------------------------
void alertTask(void*) {
  uint8_t track;

  while(1) {
    if (xQueueReceive(alertQ, &track, portMAX_DELAY) == pdTRUE) {
      mp3.play(track);
    }
  }
}

// -----------------------------------------------------------------------
// inputTask - button and switch handling
// -----------------------------------------------------------------------
struct Debounce {
  uint8_t pin;
  bool state, raw;
  uint32_t t;
  void begin(uint8_t p) {
    pin = p;
    state = raw = digitalRead(pin);
    t = millis();
  }
  bool update() {
    bool r = digitalRead(pin);
    if (r != raw) { raw = r; t = millis(); } 
    if (r != state && millis() - t >= DEBOUNCE_MS) { state = r; return true; }
    return false;
  }
  bool pressed() const { return state == LOW; }
};

static void inputTask(void*) {
  Debounce bScreen, bPlay, sMute;
  bScreen.begin(BTN_SCREEN);
  bPlay.begin(BTN_PLAY);
  sMute.begin(SW_MUTE);

  uint32_t playDownAt = 0;
  bool longDone = false;

  vTaskDelay(pdMS_TO_TICKS(1500));
  if (sMute.pressed()) bt.setMuted(true);

  while(1) {
    if (bScreen.update() && bScreen.pressed()) {
      screenSel = (screenSel + 1) % SCREEN_COUNT;
    }

    if (bPlay.update()) {
      if (bPlay.pressed()) {
        playDownAt = millis();
        longDone = false;
      } else {
        if (!longDone) bt.toggle();   // short press
      }
    }

    if (bPlay.pressed() && !longDone && millis() - playDownAt >= LONG_PRESS_MS) {
      bt.next();   // long press
      longDone = true;
    }

    if (sMute.update()) bt.setMuted(sMute.pressed());

    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

// -----------------------------------------------------------------------
// uiTask - LCD display of OBDII data
// -----------------------------------------------------------------------
static void num(char *out, int v, int width) {
  if (v < 0) snprintf(out, 8, "%*s", width, "--");
  else       snprintf(out, 8, "%*d", width, v);
}

static void drawObd(char *l0, char *l1, size_t n) {
  vehicleData d;
  if (!snapshot(d) || !d.connected) {
    snprintf(l0, n, "%-16s", "OBD connecting..");
    snprintf(l1, n, "%-16s", "Ignition ON?");
    return;
  }
  char a[8], b[8], c[8], e[8];
  num(a, d.load, 3);
  num(b, d.rpm, 4);
  num(c, d.mpg >= 0 ? (int)d.mpg : -1, 2);
  num(e, d.throttle, 3);
  snprintf(l0, n, "Load:%s%% R:%s", a, b);
  snprintf(l1, n, "MPG:%s  Thr:%s%%", c, e);
}

static void drawAudio(char *l0, char *l1, size_t n,
                      int &scrollPos, uint32_t &lastScroll, uint32_t &lastMeta) {
  int peak = bt.peakAndReset();             // 0..32767
  int bars = (peak * 8) / 32767;
  char meter[9];
  for (int i = 0; i < 8; i++) meter[i] = (i < bars) ? '#' : '-';
  meter[8] = '\0';

  if (!bt.connected()) {
    snprintf(l0, n, "%-16s", "BT: pair with");
    snprintf(l1, n, "%-16.16s", BT_NAME);
    return;
  }

  if (bt.metaVersion() != lastMeta) { lastMeta = bt.metaVersion(); scrollPos = 0; }

  char title[48];
  bt.copyTitle(title, sizeof title);
  int len = strlen(title);

  if (len == 0) {
    snprintf(l0, n, "%-16s", "(no metadata)");
  } else if (len <= 16) {
    snprintf(l0, n, "%-16.16s", title);
  } else {
    if (millis() - lastScroll >= 400) {
      lastScroll = millis();
      scrollPos = (scrollPos + 1) % (len + 4);
    }
    char padded[100];
    snprintf(padded, sizeof padded, "%s    %s", title, title);
    snprintf(l0, n, "%-16.16s", padded + scrollPos);
  }

  snprintf(l1, n, "%c %s %-4s", bt.playing() ? '>' : '|', meter,
           bt.isMuted() ? "MUTE" : "");
}

void uiTask(void*) {
  uint8_t shown = 255;
  int scrollPos = 0;
  uint32_t lastScroll = 0;
  uint32_t lastMeta = 0xFFFFFFFF;
  char l0[40], l1[40];

  while(1) {
    uint8_t scr = screenSel;
    if (scr != shown) {
      lcd.clear();
      shown = scr;
      scroll = 0; 
    }

    if (scr == SCREEN_OBD) {
      drawObd(l0, l1, sizeof(l0));
    } else {
      drawAudio(l0, l1, sizeof(l0), scrollPos, lastScroll, lastMeta);
    }

    lcd.setCursor(0, 0);
    lcd.print(l0);
    lcd.setCursor(0, 1);
    lcd.print(l1);

    vTaskDelay(pdMS_TO_TICKS(scr == SCREEN_AUDIO ? 150 : 250));
  }
}

void setup() {

  Serial.begin(115200);

  //lcd SDA-pin D21, SCL-pin D22
  lcd.init();
  lcd.clear();
  lcd.backlight();
  lcd.setCursor(2, 0);
  lcd.print("Welcome!");

  MP3Serial.begin(9600, SERIAL_8N1, MP3rx, MP3tx);
  delay(1000);
  if (mp3.begin(MP3Serial)) {
    mp3.volume(20);
    mp3.play(1);

    lcd.setCursor(0, 1);
    lcd.print("MP3 connected");
  } else {
    lcd.setCursor(0, 1);
    lcd.print("MP3 Failed");
  }
  
  delay(1000);
  lcd.clear();

  obd.begin(9600, OBDrx, OBDtx);
  delay(2000);

  if (!obd.init()) {
    lcd.setCursor(0,1);
    lcd.print("OBD Failed");
  } else {
    lcd.setCursor(0,1);
    lcd.print("OBD connected");
  }

  if (AMP_EN >= 0) {
    pinMode(AMP_EN, OUTPUT);
    digitalWrite(AMP_EN, HIGH);
  }

  vMutex = xSemaphoreCreateMutex();
  sampleQ = xQueueCreate(4, sizeof(rawSample));
  alertQ = xQueueCreate(4, sizeof(uint8_t));

  bt.begin(BT_NAME, I2S_BCK, I2S_WS, I2S_DOUT, BT_I2S_OUT);
  Serial.printf("[BT] started as \"%s\", free heap: %u\n", BT_NAME, ESP.getFreeHeap());

  xTaskCreatePinnedToCore(dataTask,   "data",   6144, nullptr, 2, &hObd, 1);
  xTaskCreatePinnedToCore(processTask, "proc", 4096, nullptr, 2, &hProc, 1);
  xTaskCreatePinnedToCore(alertTask, "alert", 3072, nullptr, 2, &hAlert, 1);
  //xTaskCreatePinnedToCore(inputTask, "input",    4096, nullptr, 1, &hInput, 1);
  xTaskCreatePinnedToCore(uiTask, "ui", 4096, nullptr, 1, &hUi, 1);
}

void loop() {
  while(1);
}