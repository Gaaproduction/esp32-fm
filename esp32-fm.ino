#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <BLEDevice.h>
#include <BLEUtils.h>
#include <BLEScan.h>
#include <BLEAdvertisedDevice.h>
#include <math.h>

#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);

#define DAC_PIN 25
#define BTN_PREV 18
#define BTN_NEXT 19

static BLEUUID midiServiceUUID("03B80E5A-EDE8-4B33-A751-6CE34EC4C700");
static BLEUUID midiCharUUID("7772E5DB-3868-4112-A1A9-F2669D106BF3");

#define SAMPLE_RATE 22050
#define TABLE_SIZE 256
uint8_t sinTable[TABLE_SIZE];

struct FMPreset {
  const char* name;
  float modRatio;
  float modIndex;
  float feedback;
  float decay;
};

// 32 FM-пресета (Клавишные, Басы, Перкуссия, Лиды и FX)
FMPreset presets[] = {
  {"01 DX7 E-PIANO",  14.0, 2.1, 0.1, 0.99985},
  {"02 TINE RHODES",  7.0,  1.6, 0.0, 0.99988},
  {"03 FM CLAVINET",  3.0,  3.2, 0.4, 0.99975},
  {"04 TOY PIANO",    8.0,  2.8, 0.0, 0.99970},
  {"05 HARPSICHORD",  4.0,  3.6, 0.5, 0.99980},
  {"06 GLASS KEYS",   11.0, 1.9, 0.0, 0.99986},
  {"07 DIGI GRAND",   2.0,  2.4, 0.2, 0.99984},
  {"08 WURLI BARK",   5.0,  2.7, 0.3, 0.99982},

  {"09 SOLID BASS",   0.5,  3.2, 0.4, 0.99975},
  {"10 SLAP FM BASS", 2.0,  4.5, 0.5, 0.99968},
  {"11 ACID SQUELCH", 1.0,  5.2, 0.8, 0.99978},
  {"12 SUB PUNCH",    0.5,  1.4, 0.1, 0.99985},
  {"13 RUBBER BASS",  1.5,  3.8, 0.3, 0.99974},
  {"14 SEGA MEGA",    3.0,  4.8, 0.7, 0.99980},
  {"15 DONK BASS",    4.0,  5.5, 0.4, 0.99960},
  {"16 DEEP REESE",   1.01, 2.9, 0.6, 0.99995},

  {"17 TUBULAR BELL", 3.5,  4.2, 0.1, 0.99990},
  {"18 CRYSTAL BELL", 9.0,  2.5, 0.0, 0.99988},
  {"19 MARIMBA FM",   4.0,  2.2, 0.0, 0.99955},
  {"20 VIBRAPHONE",   6.0,  1.5, 0.0, 0.99989},
  {"21 STEEL DRUM",   2.4,  3.9, 0.3, 0.99965},
  {"22 KALIMBA",      5.5,  2.6, 0.1, 0.99962},
  {"23 MUSIC BOX",    12.0, 1.8, 0.0, 0.99978},
  {"24 GONG HIT",     1.41, 5.8, 0.8, 0.99992},

  {"25 RETRO LEAD",   2.0,  2.2, 0.5, 0.99997},
  {"26 SYNC SCREAM",  3.5,  5.0, 0.8, 0.99996},
  {"27 JAZZ ORGAN",   3.0,  1.2, 0.2, 0.99999},
  {"28 CHURCH PIPE",  2.0,  1.5, 0.3, 0.99999},
  {"29 BRASS STAB",   1.0,  3.7, 0.6, 0.99986},
  {"30 CHIP SQUARE",  2.0,  3.5, 0.9, 0.99998},
  {"31 LASER ZAP",    7.5,  6.0, 0.7, 0.99940},
  {"32 ALIEN FX",     13.7, 5.4, 0.9, 0.99985}
};

const int NUM_PRESETS = sizeof(presets) / sizeof(presets[0]);
int currentPreset = 0;

volatile bool noteActive = false;
volatile float baseFreq = 440.0;
volatile float phaseCarrier = 0.0;
volatile float phaseMod = 0.0;
volatile float lastModOut = 0.0;
volatile float envelope = 0.0;

volatile float modIndexLive = 2.1;
volatile float modRatioLive = 14.0;
volatile float feedbackLive = 0.1;
volatile float decayLive = 0.99985;

static boolean doConnect = false;
static boolean bleConnected = false;
static boolean doScan = true;
static BLERemoteCharacteristic* pRemoteCharacteristic;
static BLEAdvertisedDevice* myDevice;

String lastNoteName = "---";
bool needRedraw = true;
hw_timer_t *timer = NULL;

void IRAM_ATTR onTimer() {
  if (envelope > 0.001) {
    float modInc = (baseFreq * modRatioLive * TABLE_SIZE) / SAMPLE_RATE;
    phaseMod += modInc + (lastModOut * feedbackLive * 12.0);
    while (phaseMod >= TABLE_SIZE) phaseMod -= TABLE_SIZE;
    while (phaseMod < 0) phaseMod += TABLE_SIZE;

    float modSignal = (sinTable[(int)phaseMod] - 128.0) / 128.0;
    lastModOut = modSignal;

    float carInc = (baseFreq * TABLE_SIZE) / SAMPLE_RATE;
    phaseCarrier += carInc + (modSignal * modIndexLive * envelope * 4.5);
    while (phaseCarrier >= TABLE_SIZE) phaseCarrier -= TABLE_SIZE;
    while (phaseCarrier < 0) phaseCarrier += TABLE_SIZE;

    float outSample = (sinTable[(int)phaseCarrier] - 128.0) * envelope + 128.0;
    dacWrite(DAC_PIN, (uint8_t)outSample);

    if (!noteActive) {
      envelope *= 0.9992;
    } else {
      envelope *= decayLive;
    }
  } else {
    dacWrite(DAC_PIN, 128);
  }
}

void applyPreset(int idx) {
  modRatioLive = presets[idx].modRatio;
  modIndexLive = presets[idx].modIndex;
  feedbackLive = presets[idx].feedback;
  decayLive = presets[idx].decay;
  needRedraw = true;
}

String getNoteName(byte note) {
  const char* names[] = {"C", "C#", "D", "D#", "E", "F", "F#", "G", "G#", "A", "A#", "B"};
  int octave = (note / 12) - 1;
  return String(names[note % 12]) + String(octave);
}

static void notifyCallback(BLERemoteCharacteristic* pBLERemoteCharacteristic, uint8_t* pData, size_t length, bool isNotify) {
  for (size_t i = 2; i < length; i++) {
    uint8_t b = pData[i];
    if (b & 0x80) {
      uint8_t cmd = b & 0xF0;
      if (cmd == 0x90 && i + 2 < length) {
        uint8_t note = pData[i + 1];
        uint8_t vel = pData[i + 2];
        if (vel > 0) {
          baseFreq = 440.0 * pow(2.0, (note - 69) / 12.0);
          envelope = vel / 127.0;
          noteActive = true;
          lastNoteName = getNoteName(note);
          needRedraw = true;
        } else {
          noteActive = false;
        }
        i += 2;
      } else if (cmd == 0x80 && i + 2 < length) {
        noteActive = false;
        i += 2;
      } else if (cmd == 0xB0 && i + 2 < length) {
        uint8_t cc = pData[i + 1];
        uint8_t val = pData[i + 2];
        if (cc % 2 == 1) {
          modIndexLive = (val / 127.0) * 6.0;
        } else {
          modRatioLive = 0.5 + (val / 127.0) * 15.5;
        }
        needRedraw = true;
        i += 2;
      }
    }
  }
}

class MyClientCallback : public BLEClientCallbacks {
  void onConnect(BLEClient* pclient) {}
  void onDisconnect(BLEClient* pclient) {
    bleConnected = false;
    doScan = true;
    needRedraw = true;
  }
};

bool connectToServer() {
  BLEClient* pClient = BLEDevice::createClient();
  pClient->setClientCallbacks(new MyClientCallback());
  if (!pClient->connect(myDevice)) return false;

  BLERemoteService* pRemoteService = pClient->getService(midiServiceUUID);
  if (pRemoteService == nullptr) {
    pClient->disconnect();
    return false;
  }

  pRemoteCharacteristic = pRemoteService->getCharacteristic(midiCharUUID);
  if (pRemoteCharacteristic == nullptr) {
    pClient->disconnect();
    return false;
  }

  if (pRemoteCharacteristic->canNotify()) {
    pRemoteCharacteristic->registerForNotify(notifyCallback);
  }
  bleConnected = true;
  needRedraw = true;
  return true;
}

class MyAdvertisedDeviceCallbacks: public BLEAdvertisedDeviceCallbacks {
  void onResult(BLEAdvertisedDevice advertisedDevice) {
    if ((advertisedDevice.haveServiceUUID() && advertisedDevice.isAdvertisingService(midiServiceUUID)) ||
        advertisedDevice.getName().find("SMK") != std::string::npos) {
      BLEDevice::getScan()->stop();
      myDevice = new BLEAdvertisedDevice(advertisedDevice);
      doConnect = true;
      doScan = false;
    }
  }
};

void updateDisplay() {
  display.clearDisplay();
  
  // Желтая верхняя зона
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 4);
  display.print(bleConnected ? "SMK-25 OK" : "SCANNING...");
  display.setCursor(82, 4);
  display.print("P:");
  display.print(currentPreset + 1);
  display.print("/");
  display.print(NUM_PRESETS);

  // Синяя основная зона
  display.drawLine(0, 16, 128, 16, SSD1306_WHITE);
  display.setCursor(0, 22);
  display.setTextSize(1);
  display.print(presets[currentPreset].name);

  display.setCursor(0, 38);
  display.setTextSize(2);
  display.print(lastNoteName);

  int barHeight = map((int)(modIndexLive * 10), 0, 60, 2, 36);
  display.drawRect(112, 22, 12, 38, SSD1306_WHITE);
  display.fillRect(114, 58 - barHeight, 8, barHeight, SSD1306_WHITE);

  display.display();
}

void setup() {
  pinMode(BTN_PREV, INPUT_PULLUP);
  pinMode(BTN_NEXT, INPUT_PULLUP);

  for (int i = 0; i < TABLE_SIZE; i++) {
    sinTable[i] = (uint8_t)(128.0 + 127.0 * sin(2.0 * PI * i / TABLE_SIZE));
  }

  Wire.begin(21, 22);
  if (!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
    for (;;);
  }
  applyPreset(0);
  updateDisplay();

  timer = timerBegin(1000000);
  timerAttachInterrupt(timer, &onTimer);
  timerAlarm(timer, 1000000 / SAMPLE_RATE, true, 0);

  BLEDevice::init("");
  BLEScan* pBLEScan = BLEDevice::getScan();
  pBLEScan->setAdvertisedDeviceCallbacks(new MyAdvertisedDeviceCallbacks());
  pBLEScan->setInterval(1349);
  pBLEScan->setWindow(449);
  pBLEScan->setActiveScan(true);
}

unsigned long prevPressTime = 0;
unsigned long nextPressTime = 0;
unsigned long lastRepeatTime = 0;
bool prevWasPressed = false;
bool nextWasPressed = false;

void handleButtons() {
  unsigned long now = millis();
  bool prevState = (digitalRead(BTN_PREV) == LOW);
  bool nextState = (digitalRead(BTN_NEXT) == LOW);

  if (prevState) {
    if (!prevWasPressed) {
      prevWasPressed = true;
      prevPressTime = now;
      currentPreset = (currentPreset - 1 + NUM_PRESETS) % NUM_PRESETS;
      applyPreset(currentPreset);
    } else if (now - prevPressTime >= 1500 && now - lastRepeatTime >= 90) {
      currentPreset = (currentPreset - 1 + NUM_PRESETS) % NUM_PRESETS;
      applyPreset(currentPreset);
      lastRepeatTime = now;
    }
  } else {
    prevWasPressed = false;
  }

  if (nextState) {
    if (!nextWasPressed) {
      nextWasPressed = true;
      nextPressTime = now;
      currentPreset = (currentPreset + 1) % NUM_PRESETS;
      applyPreset(currentPreset);
    } else if (now - nextPressTime >= 1500 && now - lastRepeatTime >= 90) {
      currentPreset = (currentPreset + 1) % NUM_PRESETS;
      applyPreset(currentPreset);
      lastRepeatTime = now;
    }
  } else {
    nextWasPressed = false;
  }
}

void loop() {
  if (doConnect) {
    connectToServer();
    doConnect = false;
  }

  if (!bleConnected && doScan) {
    BLEDevice::getScan()->start(2, false);
  }

  handleButtons();

  if (needRedraw) {
    updateDisplay();
    needRedraw = false;
  }
}
