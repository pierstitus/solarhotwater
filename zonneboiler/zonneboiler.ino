/*
 * Zonneboiler controller
 *
 * Hardware: M5Tab (ESP32-P4) with M5GFX display (1280×720)
 * Sensors:  DS18B20 (OneWire), PT100/MAX31865, YF-S201 flow meters
 * Storage:  LittleFS – place tab5_screen.png in the LittleFS image root
 *
 * Build flags (Arduino IDE: Tools → compiler.cpp.extra_flags if needed):
 *   -DUSE_SD          enable SD-card CSV logging
 *   -DUSE_WEBSERVER   enable AsyncWebServer / WebSocket
 *   -DUSE_NTP         enable NTP time sync
 *   -DFLOW_CALIBRATE  enable flow-meter calibration stats
 */

// ─── Core ────────────────────────────────────────────────────────────────────
#include <Arduino.h>
#include <LittleFS.h>
#include <M5GFX.h>
#include <WiFi.h>

// #define USE_WEBSERVER
// #define USE_SD
// #define USE_NTP

// ─── Optional features ───────────────────────────────────────────────────────
#ifdef USE_WEBSERVER
#  include <AsyncTCP.h>
#  include <ESPAsyncWebServer.h>
   // ElegantOTA needs to know to build against ESPAsyncWebServer rather than
   // the synchronous WebServer - this #define must come before its #include.
   // If the build still pulls in the sync WebServer/Update path (errors
   // about WebServer.h / WiFiServer types), edit ELEGANTOTA_USE_ASYNC_WEBSERVER
   // to 1 directly in <ElegantOTA.h> - some Arduino IDE versions don't honour
   // sketch-side defines for this library.
   // from: https://docs.elegantota.pro/getting-started/async-mode#enabling-async-mode
#  define ELEGANTOTA_USE_ASYNC_WEBSERVER 1
#  include <ElegantOTA.h>
#endif

#ifdef USE_SD
#  include <SD.h>
#endif

#ifdef USE_NTP
#  include <time.h>
#endif

// ─── Sensor libraries ────────────────────────────────────────────────────────
#include <OneWire.h>
#include <DallasTemperature.h>
#include <Adafruit_MAX31865.h>

#include "localconfig.h"   // STA_SSID, STA_PASSWORD

#define VERSION "1.0"

// Sentinel for an invalid/unavailable sensor reading.
// NaN propagates safely through float comparisons (always false),
// so control logic that guards with e.g. tSolar < 300.0f will
// correctly skip a faulted sensor without any extra checks.
constexpr float SENSOR_INVALID = NAN;

inline bool isValid(float v) { return !isnan(v); }

// ─────────────────────────────────────────────────────────────────────────────
//  Pin definitions
// ─────────────────────────────────────────────────────────────────────────────

// SD card (default SPI bus)
#define PIN_SD_CS       42
#define PIN_SPI_SCK     43
#define PIN_SPI_MISO    39
#define PIN_SPI_MOSI    44

// PT100 amplifier (bit-banged SPI)
#define PIN_PT100_CS    16
#define PIN_PT100_SCK    5
#define PIN_PT100_MISO  19
#define PIN_PT100_MOSI  18

// Relay outputs (active-low, open-drain)
#define PIN_HEATER_300   4
#define PIN_HEATER_800  48
#define PIN_HEATER_1500 35
#define PIN_PUMP        51

// Pump speed (PWM, 4.7 kΩ pull-up to 5 V)
#define PIN_PUMP_PWM    47

// DS18B20 OneWire bus (4.7 kΩ pull-up to 3.3 V)
#define PIN_ONEWIRE     45

// YF-S201 / FY-B10 flow meter pulse inputs
#define PIN_FLOW_SOLAR   3
#define PIN_FLOW_WATER   2

// Convenience macros
#define relayOn(pin)   digitalWrite(pin, LOW)
#define relayOff(pin)  digitalWrite(pin, HIGH)

// ─────────────────────────────────────────────────────────────────────────────
//  Timing constants
// ─────────────────────────────────────────────────────────────────────────────

#define ONE_MINUTE  60000UL
#define ONE_HOUR  3600000UL

// ─────────────────────────────────────────────────────────────────────────────
//  Display
// ─────────────────────────────────────────────────────────────────────────────

M5GFX display;

constexpr int32_t DISP_W = 1280;
constexpr int32_t DISP_H =  720;

// ─────────────────────────────────────────────────────────────────────────────
//  Button layout  (left half of screen is empty in the SVG)
//
//  Three buttons, stacked vertically, centred in the left 860 px.
//  A status message area sits below them.
// ─────────────────────────────────────────────────────────────────────────────

constexpr int32_t BTN_AREA_W   = 860;          // usable left-side width
constexpr int32_t BTN_W        = 320;
constexpr int32_t BTN_H        = 110;
constexpr int32_t BTN_GAP      =  30;          // vertical gap between buttons
constexpr int32_t BTN_X        = (BTN_AREA_W - BTN_W) / 2;  // 270
constexpr int32_t BTN_BATH_Y   = 130;
constexpr int32_t BTN_SHOWER_Y = BTN_BATH_Y   + BTN_H + BTN_GAP;  // 270
constexpr int32_t BTN_STOP_Y   = BTN_SHOWER_Y + BTN_H + BTN_GAP;  // 410
constexpr int32_t BTN_PUMP_H   =  70;          // smaller than the main buttons
constexpr int32_t BTN_PUMP_Y   = BTN_STOP_Y   + BTN_H + BTN_GAP;  // 550  – force-pump button
constexpr int32_t STATUS_X     =  40;
constexpr int32_t STATUS_Y     = BTN_PUMP_Y   + BTN_PUMP_H + BTN_GAP;  // 650
constexpr int32_t STATUS_W     = BTN_AREA_W - 2 * STATUS_X;
constexpr int32_t STATUS_H     =  40;

// ─────────────────────────────────────────────────────────────────────────────
//  Temperature sensors – DS18B20
// ─────────────────────────────────────────────────────────────────────────────

OneWire        oneWire(PIN_ONEWIRE);
DallasTemperature tempSensors(&oneWire);

// Addresses obtained at first run via printAddress()
struct {
  DeviceAddress tBoilerTop, tBoilerMiddle, tBoilerBottom;
  DeviceAddress tSolarFrom, tSolarTo, tTapWater;
} thermo = {
  .tBoilerTop    = {0x28, 0xB7, 0xED, 0x79, 0x97, 0x08, 0x03, 0x57},
  .tBoilerMiddle = {0x28, 0xA3, 0x78, 0x79, 0x97, 0x08, 0x03, 0xB5},
  .tBoilerBottom = {0x28, 0x1E, 0x34, 0x79, 0x97, 0x08, 0x03, 0x30},
  .tSolarFrom    = {0x28, 0x40, 0xE2, 0xAA, 0x0D, 0x00, 0x00, 0x90},
  .tSolarTo      = {0x28, 0x3E, 0x82, 0xE6, 0x0E, 0x00, 0x00, 0x1C},
  .tTapWater     = {0x28, 0xB4, 0x23, 0x79, 0x97, 0x08, 0x03, 0x8E},
};

// ─────────────────────────────────────────────────────────────────────────────
//  PT100 / MAX31865
// ─────────────────────────────────────────────────────────────────────────────

Adafruit_MAX31865 pt100(PIN_PT100_CS, PIN_PT100_MOSI, PIN_PT100_MISO, PIN_PT100_SCK);
#define RREF      430.0f   // reference resistor (Ω)
#define RNOMINAL  100.0f   // 0 °C nominal resistance for PT100
int RTDoffset = 100;       // wire resistance compensation (raw RTD counts)

// ─────────────────────────────────────────────────────────────────────────────
//  Sensor readings
// ─────────────────────────────────────────────────────────────────────────────

struct Sensors {
  float tSolar        = SENSOR_INVALID;
  float tBoilerTop    = SENSOR_INVALID;
  float tBoilerMiddle = SENSOR_INVALID;
  float tBoilerBottom = SENSOR_INVALID;
  float tSolarFrom    = SENSOR_INVALID;
  float tSolarTo      = SENSOR_INVALID;
  float tTapWater     = SENSOR_INVALID;
} sensors;

// ─────────────────────────────────────────────────────────────────────────────
//  Heater state  (moved here so FlowMeter, setHeater, heaterText etc. can use it)
// ─────────────────────────────────────────────────────────────────────────────

// Heater relay state: bit 0 = PIN_HEATER_300, bit 1 = PIN_HEATER_800,
// bit 2 = PIN_HEATER_1500. Any combination of relays can be on at once,
// hence the named combos below. Fixed to uint8_t since only 3 bits are used.
enum HeaterState : uint8_t {
  HEATER_OFF          = 0,
  HEATER_300          = 1 << 0,                                 // 300 W
  HEATER_800          = 1 << 1,                                 // 800 W
  HEATER_300_800      = HEATER_300 | HEATER_800,                // 1100 W
  HEATER_1500         = 1 << 2,                                 // 1500 W
  HEATER_300_1500     = HEATER_300 | HEATER_1500,               // 1800 W
  HEATER_800_1500     = HEATER_800 | HEATER_1500,               // 2300 W
  HEATER_300_800_1500 = HEATER_300 | HEATER_800 | HEATER_1500,  // 2600 W
};

HeaterState heaterState = HEATER_OFF;

const char* HEATER_TEXT[] = {
  "off", "300W", "800W", "1100W", "1500W", "1800W", "2300W", "2600W"
};
const int HEATER_WATT[] = {
  0, 300, 800, 800+300, 1500, 1500+300, 1500+800, 1500+800+300
};

// HEATER_TEXT/HEATER_WATT are indexed 0-7, matching the bit pattern above.
// Macros used instead of inline functions to avoid Arduino IDE
// auto-forward-declaration bug with custom enum types in signatures.
#define heaterText(s)  (HEATER_TEXT[(uint8_t)(s)])
#define heaterWatts(s) (HEATER_WATT[(uint8_t)(s)])

// Forward declaration needed so Arduino IDE does not auto-generate one before the enum.
void setHeater(HeaterState state);

// ─────────────────────────────────────────────────────────────────────────────
//  Flow meters
// ─────────────────────────────────────────────────────────────────────────────

class FlowMeter {
public:
  volatile uint64_t uliter   = 0;   // accumulated micro-litres
  volatile uint32_t lastTime = 0;
  uint64_t prevUliter        = 0;
  uint32_t prevTime          = 0;
  float    lpm               = 0;   // litres per minute

#ifdef FLOW_CALIBRATE
  volatile uint32_t count   = 0, sum   = 0, varSum  = 0;
  volatile uint32_t meanEst = 0, minD  = 0, maxD    = 0;
  uint32_t mean = 0;
  float    std  = 0;
#endif

  bool updateFlowRate() {
    uint32_t now = millis();
    uint32_t dt  = now - prevTime;
    if (dt > 10) { // check for at least 10 ms to avoid divide-by-zero or inaccurate readings
      lpm        = 60000.0f * (float)(uliter - prevUliter) / dt / 1e6f;
      prevUliter = uliter;
      prevTime   = now;
    }

#ifdef FLOW_CALIBRATE
    if (count < 10) {
      return false;
    }
    mean = sum/count;
    float a = (float)varSum/count - pow2((int)mean - (int)meanEst);
    if (a >= 0) {
      std = sqrt(a);
    } else std = 999;
    count = 0;
    sum = 0;
    varSum = 0;
#endif
    return true;
  }
};

// ISR helper – called from pin-specific wrappers below
// for some reason the interrupt function has issues when it is a class method
void IRAM_ATTR flowISR(FlowMeter* f) {
  uint32_t now = millis();
  uint32_t delta = now - f->lastTime;

#ifdef FLOW_CALIBRATE
  if (f->count == 0) {
    f->meanEst = delta;
    f->sum = 0;
    f->varSum = 0;
    f->maxd = delta;
    f->mind = delta;
  }
  f->count++;
  f->sum += delta;
  if (delta < f->mind) f->mind = delta;
  if (delta > f->maxd) f->maxd = delta;
  f->varSum += pow2(delta - f->meanEst);
#endif

  uint32_t ulPerPulse = 2262;  uint32_t ulPerMsLeak = 1; // formula values in microliter from measurements for YF-S201 flow meter
  // uint32_t ulPerPulse = 2051;  uint32_t ulPerMsLeak = 34; // formula values in microliter from measurements for FY-B10 flow meter

  f->lastTime = now;
  if (delta > 1000) delta = 1000; // if there is no flow, limit the leak time to 1s
  f->uliter += ulPerPulse + (ulPerMsLeak * delta);
}

FlowMeter flowWater, flowSolar;

void IRAM_ATTR isrFlowWater() { flowISR(&flowWater); }
void IRAM_ATTR isrFlowSolar()  { flowISR(&flowSolar);  }

// ─────────────────────────────────────────────────────────────────────────────
//  Control state
// ─────────────────────────────────────────────────────────────────────────────

int pumpSpeed  = 0;
int pumpError  = 0;

float tSolarStartDelta = 15.0f;   // ΔT collector vs boiler to start pump

// ─────────────────────────────────────────────────────────────────────────────
//  Timing
// ─────────────────────────────────────────────────────────────────────────────

unsigned long timeSensePrev  = 0;
unsigned long timePumpStart  = -(60UL * ONE_MINUTE);
unsigned long timeLastLog    = 0;
const unsigned long SENSE_INTERVAL  = 1000;   // ms between sensor reads
int DS_delay = 750;                           // set after tempSensors.begin()

bool logNow          = false;
int  logInterval     = 5 * ONE_MINUTE;
int  fastLogInterval = 1000;

#ifdef USE_SD
const int MAX_LOG_SIZE   = 600 * 1024;
const int MIN_FREE_SPACE = 100 * 1024;
#endif

// ─────────────────────────────────────────────────────────────────────────────
//  Network (optional)
// ─────────────────────────────────────────────────────────────────────────────

#ifdef USE_WEBSERVER
AsyncWebServer server(80);
AsyncWebSocket ws("/ws");
AsyncEventSource events("/events");
#endif

const char* ssid     = STA_SSID;
const char* password = STA_PASSWORD;

// ─────────────────────────────────────────────────────────────────────────────
//  NTP (optional)
// ─────────────────────────────────────────────────────────────────────────────

#ifdef USE_NTP
const char* ntpServer        = "pool.ntp.org";
const long  gmtOffset_sec    = 3600;
const int   daylightOffset_s = 3600;
#endif

// ─────────────────────────────────────────────────────────────────────────────
//  Display layout
//
//  Positions are taken from the SVG "values" layer (inkscape:label → rect x/y).
//  Text is right-aligned to the right edge of each 50×24 px placeholder rect.
//  SVG coordinate system matches the display (1280×720, no scaling needed).
//
//  Label           rect x   rect y   sensor field
//  ─────────────────────────────────────────────────
//  tSolar           904       40      collector PT100
//  tTapWater        998      157      tap-water temp
//  flowWater(lpm)  1109      157      tap flow l/m
//  flowWater(tot)  1109      114      total water l
//  tSolarFrom       908      353      solar circuit out
//  tSolarTo         877      405      solar circuit in
//  flowSolar        892      453      solar flow l/m
//  tBoilerTop      1039      259      boiler top
//  tBoilerMiddle   1039      417      boiler middle
//  tBoilerBottom   1039      568      boiler bottom
// ─────────────────────────────────────────────────────────────────────────────

struct LabelPos { int16_t x, y; };   // right edge of 50-px-wide rect = x+50

// Helpers to compute right-align anchor from rect's (x, y)
inline int16_t rX(int16_t rectX) { return rectX + 50; }
inline int16_t rY(int16_t rectY) { return rectY + 25; } // ~baseline inside 24px rect

// ─────────────────────────────────────────────────────────────────────────────
//  Utility: print a DS18B20 address to Serial
// ─────────────────────────────────────────────────────────────────────────────

void printAddress(int index) {
  DeviceAddress addr;
  if (!tempSensors.getAddress(addr, index)) return;
  Serial.print('{');
  for (uint8_t i = 0; i < 8; i++) {
    Serial.print("0x");
    if (addr[i] < 16) Serial.print('0');
    Serial.print(addr[i], HEX);
    if (i < 7) Serial.print(", ");
  }
  Serial.println('}');
}

// ─────────────────────────────────────────────────────────────────────────────
//  Actuator control
// ─────────────────────────────────────────────────────────────────────────────

void setPumpSpeed(int speed) {
  pumpSpeed = speed;
  if (speed <= 0) {
    relayOff(PIN_PUMP);
    analogWrite(PIN_PUMP_PWM, 254); // keep PWM running to keep pump in PWM mode
  } else {
    timePumpStart = millis();
    if (speed > 100) speed = 100;
    relayOn(PIN_PUMP);
    // PWM range: 220 (max speed) … 20 (min speed), then pump stops above 243
    analogWrite(PIN_PUMP_PWM, 220 - 2 * speed);
  }
}

// Forward declaration – defined after the display section below
void drawHeaterIndicators();

void setHeater(HeaterState state) {
  heaterState = state;

  if (heaterState & HEATER_300)  relayOn(PIN_HEATER_300);  else relayOff(PIN_HEATER_300);
  if (heaterState & HEATER_800)  relayOn(PIN_HEATER_800);  else relayOff(PIN_HEATER_800);
  if (heaterState & HEATER_1500) relayOn(PIN_HEATER_1500); else relayOff(PIN_HEATER_1500);

  drawHeaterIndicators();
}

// ─────────────────────────────────────────────────────────────────────────────
//  Button actions
// ─────────────────────────────────────────────────────────────────────────────

void showStatus(const char* msg) {
  display.fillRect(STATUS_X, STATUS_Y, STATUS_W, STATUS_H, TFT_WHITE);
  display.setFont(&fonts::Font4);
  display.setTextDatum(textdatum_t::middle_left);
  display.setTextColor(TFT_DARKGREY, TFT_WHITE);
  display.drawString(msg, STATUS_X, STATUS_Y + STATUS_H / 2);
}

void onBath() {
  setHeater(HEATER_1500);   // 1500 W – heat up for a bath
  Serial.println("Action: bath");
  showStatus("Bad gestart – water wordt klaargemaakt...");
}

void onShower() {
  setHeater(HEATER_800);   // 800 W – lighter heat for a shower
  Serial.println("Action: shower");
  showStatus("Douche gestart – warm water onderweg...");
}

void onStop() {
  setHeater(HEATER_OFF);
  Serial.println("Action: stop");
  showStatus("Verwarming gestopt.");
}

void onForcePump() {
  setPumpSpeed(80);
  Serial.println("Action: force pump speed 80");
  showStatus("Pomp handmatig aan.");
}

// ─────────────────────────────────────────────────────────────────────────────
//  Button rendering
// ─────────────────────────────────────────────────────────────────────────────

void drawButton(int32_t x, int32_t y, int32_t w, int32_t h,
                const char* label, uint32_t bgColor) {
  display.fillRoundRect(x, y, w, h, 16, bgColor);
  display.drawRoundRect(x, y, w, h, 16, TFT_WHITE);
  display.setFont(&fonts::FreeSansBold24pt7b);  // full Latin alphabet, bold, ~40px
  display.setTextDatum(textdatum_t::middle_center);
  display.setTextColor(TFT_WHITE, bgColor);
  display.drawString(label, x + w / 2, y + h / 2);
  display.setFont(&fonts::Font4);               // restore default for sensor values
}

void drawButtons() {
  drawButton(BTN_X, BTN_BATH_Y,   BTN_W, BTN_H,      "Bad",       0x1967B0);  // deep blue
  drawButton(BTN_X, BTN_SHOWER_Y, BTN_W, BTN_H,      "Douche",    0x0F7B6C);  // teal
  drawButton(BTN_X, BTN_STOP_Y,   BTN_W, BTN_H,      "Stop",      0x8B0000);  // dark red
  drawButton(BTN_X, BTN_PUMP_Y,   BTN_W, BTN_PUMP_H, "Pomp",   0x5A3E8A);  // purple
  showStatus("Tik een knop om te starten.");
}

// ─────────────────────────────────────────────────────────────────────────────
//  Touch handling  (polled in loop, debounced with a 300 ms cooldown)
// ─────────────────────────────────────────────────────────────────────────────

unsigned long lastTouchTime = 0;
constexpr unsigned long TOUCH_DEBOUNCE_MS = 300;

void handleTouch() {
  lgfx::touch_point_t tp;
  if (!display.getTouch(&tp)) return;             // no finger down

  unsigned long now = millis();
  if (now - lastTouchTime < TOUCH_DEBOUNCE_MS) return;
  lastTouchTime = now;

  int32_t x = tp.x, y = tp.y;
  Serial.printf("Touch: x=%d y=%d\n", x, y);

  if (x >= BTN_X && x <= BTN_X + BTN_W) {
    if (y >= BTN_BATH_Y && y <= BTN_BATH_Y + BTN_H) {
      onBath();
    } else if (y >= BTN_SHOWER_Y && y <= BTN_SHOWER_Y + BTN_H) {
      onShower();
    } else if (y >= BTN_STOP_Y && y <= BTN_STOP_Y + BTN_H) {
      onStop();
    } else if (y >= BTN_PUMP_Y && y <= BTN_PUMP_Y + BTN_PUMP_H) {
      onForcePump();
    }
  }
}

// ─────────────────────────────────────────────────────────────────────────────
//  Display: draw background + all sensor values
// ─────────────────────────────────────────────────────────────────────────────

void drawBackground() {
  if (LittleFS.exists("/tab5_screen.png")) {
    display.drawPngFile(LittleFS, "/tab5_screen.png", 0, 0);
  } else {
    // Fallback: plain white background with a warning
    display.fillScreen(TFT_WHITE);
    display.setTextColor(TFT_RED, TFT_WHITE);
    display.setTextDatum(textdatum_t::top_left);
    display.drawString("LittleFS: tab5_screen.png not found", 10, 10);
  }
}

// Draw one sensor value right-aligned inside its SVG placeholder rect.
// rectX / rectY = top-left corner of the 50×24 placeholder from the SVG.
void drawValue(int16_t rectX, int16_t rectY, float value, int decimals = 1) {
  display.fillRect(rectX, rectY, 50, 24, TFT_WHITE);
  display.setTextDatum(textdatum_t::bottom_right);
  if (isValid(value)) {
    display.setTextColor(TFT_BLACK, TFT_WHITE);
    display.drawFloat(value, decimals, rX(rectX), rY(rectY));
  } else {
    display.setTextColor(TFT_RED, TFT_WHITE);
    display.drawString("--", rX(rectX), rY(rectY));
  }
}

// Returns instantaneous solar thermal power in Watts.
// P = flowRate_L_per_s * deltaT_C * specific_heat_J_per_kg_C
// Water density ≈ 1 kg/L, specific heat ≈ 4186 J/(kg·°C).
// Returns SENSOR_INVALID when any required input is unavailable.
float solarPowerWatts() {
  if (!isValid(sensors.tSolarFrom) || !isValid(sensors.tSolarTo))
    return SENSOR_INVALID;
  float flowLps = flowSolar.lpm / 60.0f;   // L/min → L/s
  float deltaT  = sensors.tSolarFrom - sensors.tSolarTo;
  return flowLps * deltaT * 4186.0f;
}

void drawSensorValues() {
  display.setFont(&fonts::Font4);   // ~21 px, matches SVG font-size

  // Collector (PT100)
  drawValue( 904,  40, sensors.tSolar, 1);

  // Tap-water circuit
  drawValue( 998, 157, sensors.tTapWater,  1);
  drawValue(1109, 157, flowWater.lpm,      2);
  drawValue(1109, 114, (float)flowWater.uliter / 1000000.0f, 2);  // total litres

  // Solar circuit
  drawValue( 908, 353, sensors.tSolarFrom, 1);
  drawValue( 877, 405, sensors.tSolarTo,   1);
  drawValue( 892, 453, flowSolar.lpm,      2);
  drawValue( 892, 541, solarPowerWatts(),  0);   // solar thermal power [W]

  // Boiler
  drawValue(1039, 259, sensors.tBoilerTop,    1);
  drawValue(1039, 417, sensors.tBoilerMiddle, 1);
  drawValue(1039, 568, sensors.tBoilerBottom, 1);

  // Heater relay indicators
  drawHeaterIndicators();
}

// ─────────────────────────────────────────────────────────────────────────────
//  Heater indicators
//
//  Three circles from the SVG "values" layer, each corresponding to one
//  bit of HeaterState (one relay). Drawn red when the bit is set, grey
//  when clear.
//
//  inkscape:label  cx        cy       HeaterState bit
//  ─────────────────────────────────────────────────────
//  300W            999.32    433.93   bit 0  (HEATER_300)
//  800W            999.32    310.20   bit 1  (HEATER_800)
//  1500W           999.91    464.42   bit 2  (HEATER_1500)
// ─────────────────────────────────────────────────────────────────────────────

struct HeaterIndicator { int16_t cx, cy; uint8_t bit; };

constexpr HeaterIndicator HEATER_INDICATORS[] = {
  { 999, 434, 0 },   // 300W   – bit 0
  { 999, 310, 1 },   // 800W   – bit 1
  {1000, 464, 2 },   // 1500W  – bit 2
};
constexpr int16_t INDICATOR_R = 8;

void drawHeaterIndicators() {
  for (const auto& ind : HEATER_INDICATORS) {
    bool on = heaterState & (1 << ind.bit);
    display.fillCircle(ind.cx, ind.cy, INDICATOR_R, on ? TFT_RED : TFT_DARKGREY);
  }
}

// ─────────────────────────────────────────────────────────────────────────────
//  Pump & heaterState control logic
// ─────────────────────────────────────────────────────────────────────────────

void updateControl() {
  uint32_t now = millis();

  // ── Pump ─────────────────────────────────────────────────────────────────
  if (pumpSpeed == 0
      && sensors.tSolar < 300.0f                              // plausible reading (NaN is always false)
      && sensors.tSolar > sensors.tBoilerMiddle + tSolarStartDelta
      && (now - timePumpStart) > 10 * ONE_MINUTE             // cooldown
      && sensors.tBoilerMiddle < 85.0f) {
    setPumpSpeed(80);

    diagNote("pump START: solar hot enough, cooldown elapsed");
  }
  now = millis();
  if (pumpSpeed > 50 && (now - timePumpStart) > 30000) {
    setPumpSpeed(8);   // ramp down to slow speed
    diagNote("pump RAMP-DOWN to 8 after 30s");
  }
  if (pumpSpeed > 0
      && (((now - timePumpStart) > 5 * ONE_MINUTE
           && sensors.tSolarFrom < sensors.tSolarTo)
          || sensors.tBoilerTop    > 85.0f
          || sensors.tBoilerMiddle > 85.0f
          || sensors.tSolar        < 10.0f)) {
    setPumpSpeed(0);
    diagNote("pump STOP: temp limit or solar-from<solar-to or solar<10");
  }
  // Pump error: no flow detected
  if (pumpSpeed > 0 && flowSolar.lpm < 0.01f) {
    if (++pumpError > 30) {
      setPumpSpeed(-1);   // fault
      diagNote("pump FAULT: no flow detected for >30 cycles");
    }
  } else {
    pumpError = 0;
  }

  // ── Heater ───────────────────────────────────────────────────────────────
  // Winter mode, alway heat electric with 300W
  // if (heaterState == HEATER_OFF && sensors.tBoilerMiddle < 55.0f) {
  //   setHeater(HEATER_1500);
  //   diagNote("heaterState ON 1500W: tBoilerMiddle < 55");
  // }
  if (heaterState != HEATER_OFF && (sensors.tBoilerMiddle > 80.0f || sensors.tBoilerTop > 80.0f)) {
    setHeater(HEATER_OFF);
    diagNote("heaterState OFF: tBoilerMiddle or tBoilerTop > 80");
  }
  if ((heaterState & HEATER_800)  && sensors.tBoilerTop    > 45.0f) { setHeater(HEATER_OFF); diagNote("heaterState OFF: 800W bit + tBoilerTop > 45"); }
  if ((heaterState & HEATER_1500) && sensors.tBoilerMiddle > 60.0f) { setHeater(HEATER_OFF); diagNote("heaterState OFF: 1500W bit + tBoilerMiddle > 60"); }  // FIX: was &5 (300W+1500W), should be &4 (1500W only)
}

// ─────────────────────────────────────────────────────────────────────────────
//  Serial debug dump
// ─────────────────────────────────────────────────────────────────────────────

void serialPrintSensors() {
  auto fmt = [](float v) -> String {
    return isValid(v) ? String(v, 1) : String("--");
  };
  Serial.printf("tSolar=%s  tBoilerTop=%s  tBoilerMiddle=%s  tBoilerBottom=%s\n",
    fmt(sensors.tSolar).c_str(), fmt(sensors.tBoilerTop).c_str(),
    fmt(sensors.tBoilerMiddle).c_str(), fmt(sensors.tBoilerBottom).c_str());
  Serial.printf("tSolarFrom=%s  tSolarTo=%s  tTapWater=%s\n",
    fmt(sensors.tSolarFrom).c_str(), fmt(sensors.tSolarTo).c_str(),
    fmt(sensors.tTapWater).c_str());
  Serial.printf("flowSolar=%.2f l/m  flowWater=%.2f l/m  pump=%d  heaterState=%dW\n",
    flowSolar.lpm, flowWater.lpm, pumpSpeed, heaterWatts(heaterState));
}

// ─────────────────────────────────────────────────────────────────────────────
//  SD card logging (optional)
// ─────────────────────────────────────────────────────────────────────────────

#ifdef USE_SD
bool initSDCard() {
  if (!SD.begin(PIN_SD_CS)) {
    Serial.println("SD: mount failed");
    return false;
  }
  if (SD.cardType() == CARD_NONE) {
    Serial.println("SD: no card");
    return false;
  }
  Serial.printf("SD: %llu MB\n", SD.cardSize() / (1000 * 1000));
  return true;
}

bool writeLog() {
  struct tm timeinfo;
  if (!getLocalTime(&timeinfo)) {
    Serial.println("Log: no time");
    return false;
  }
  char fname[20];
  strftime(fname, sizeof fname, "/%Y%m%d.csv", &timeinfo);

  File f = SD.open(fname, "a");
  if (!f) return false;

  if (f.size() <= MAX_LOG_SIZE
      && (SD.totalBytes() - SD.usedBytes()) > MIN_FREE_SPACE) {
    if (f.size() == 0) {
      f.println("time,tBoilerTop,tBoilerMiddle,tBoilerBottom,"
                "tSolarFrom,tSolarTo,tSolar,tTapWater,"
                "flowWaterTotal,flowWater,flowSolarTotal,flowSolar,"
                "heaterState,pump");
    }
    f.printf("%02d:%02d:%02d,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.2f,%.2f,%.2f,%.2f,%d,%d\n",
      timeinfo.tm_hour, timeinfo.tm_min, timeinfo.tm_sec,
      sensors.tBoilerTop, sensors.tBoilerMiddle, sensors.tBoilerBottom,
      sensors.tSolarFrom, sensors.tSolarTo, sensors.tSolar, sensors.tTapWater,
      (float)flowWater.uliter / 1e6f, flowWater.lpm,
      (float)flowSolar.uliter / 1e6f, flowSolar.lpm,
      heaterWatts(heaterState), pumpSpeed);
  }
  f.close();
  return true;
}
#endif  // USE_SD

// ─────────────────────────────────────────────────────────────────────────────
//  WebSocket event handler (optional)
// ─────────────────────────────────────────────────────────────────────────────

#ifdef USE_WEBSERVER
void onWsEvent(AsyncWebSocket* srv, AsyncWebSocketClient* client,
               AwsEventType type, void* arg, uint8_t* data, size_t len) {
  if (type == WS_EVT_CONNECT) {
    Serial.printf("WS connect [%u]\n", client->id());
  } else if (type == WS_EVT_DISCONNECT) {
    Serial.printf("WS disconnect [%u]\n", client->id());
  } else if (type == WS_EVT_DATA) {
    auto* info = (AwsFrameInfo*)arg;
    if (info->final && info->index == 0 && info->len == len
        && info->opcode == WS_TEXT) {
      data[len] = 0;
      // "P<0-100>"  → set pump speed
      if (data[0] == 'P' && len >= 2) {
        int s = String((char*)&data[1]).toInt();
        if (s >= 0 && s <= 100) { setPumpSpeed(s); }
      }
      // "H<0-7>"    → set heaterState (0-7 maps directly onto HeaterState's
      //               underlying bit pattern, see enum above)
      if (data[0] == 'H' && len == 2 && data[1] >= '0' && data[1] <= '7') {
        setHeater(static_cast<HeaterState>(data[1] - '0'));
      }
    }
  }
}
#endif  // USE_WEBSERVER

// ─────────────────────────────────────────────────────────────────────────────
//  DIAGNOSTIC OVERLAY  (temporary – remove when relay logic is confirmed OK)
//
//  Drawn in the left 860-px panel, below the status bar.
//  Shows:
//    • Raw GPIO levels of all four relay pins (HIGH = off for active-low)
//    • pumpSpeed variable, pumpError counter
//    • heaterState bitmask + watts
//    • Which updateControl branch last fired (logged to Serial too)
// ─────────────────────────────────────────────────────────────────────────────

// Keep a one-line string of the last control decision taken
char diagControlReason[80] = "none yet";

void diagNote(const char* reason) {
  strncpy(diagControlReason, reason, sizeof(diagControlReason) - 1);
  Serial.printf("[DIAG] %s\n", diagControlReason);
}

constexpr int32_t DIAG_X  =  20;
constexpr int32_t DIAG_Y  = STATUS_Y + STATUS_H + 8;
constexpr int32_t DIAG_W  = BTN_AREA_W - 2 * DIAG_X;
constexpr int32_t DIAG_H  = 130;
constexpr int32_t DIAG_LH =  22;

void drawDiagOverlay() {
  display.fillRect(DIAG_X, DIAG_Y, DIAG_W, DIAG_H, 0x1A1A1A);
  display.setFont(&fonts::Font2);
  display.setTextDatum(textdatum_t::top_left);

  auto pinState = [](uint8_t pin) -> const char* {
    return digitalRead(pin) == LOW ? "ON " : "off";
  };

  int32_t y = DIAG_Y + 6;
  char buf[120];

  // Line 1 – relay GPIO levels
  snprintf(buf, sizeof(buf),
    "GPIO  PUMP:%s  HTR300:%s  HTR800:%s  HTR1500:%s",
    pinState(PIN_PUMP), pinState(PIN_HEATER_300),
    pinState(PIN_HEATER_800), pinState(PIN_HEATER_1500));
  display.setTextColor(0x00FFFF, 0x1A1A1A);
  display.drawString(buf, DIAG_X + 4, y);
  y += DIAG_LH;

  // Line 2 – software state
  snprintf(buf, sizeof(buf),
    "SW    pumpSpeed=%d  pumpError=%d  heaterState=%d (%dW)",
    pumpSpeed, pumpError, heaterState, heaterWatts(heaterState));
  display.setTextColor(0xFFFF00, 0x1A1A1A);
  display.drawString(buf, DIAG_X + 4, y);
  y += DIAG_LH;

  // Line 3 – key temperatures
  auto fmtT = [](float v) -> String {
    return isValid(v) ? String(v, 1) : String("--");
  };
  snprintf(buf, sizeof(buf),
    "TEMP  solar=%s  mid=%s  top=%s  solFrom=%s  solTo=%s",
    fmtT(sensors.tSolar).c_str(),
    fmtT(sensors.tBoilerMiddle).c_str(),
    fmtT(sensors.tBoilerTop).c_str(),
    fmtT(sensors.tSolarFrom).c_str(),
    fmtT(sensors.tSolarTo).c_str());
  display.setTextColor(0xFF8800, 0x1A1A1A);
  display.drawString(buf, DIAG_X + 4, y);
  y += DIAG_LH;

  // Line 4 – last control decision
  snprintf(buf, sizeof(buf), "CTRL  %s", diagControlReason);
  display.setTextColor(0x00FF88, 0x1A1A1A);
  display.drawString(buf, DIAG_X + 4, y);
  y += DIAG_LH;

  // Line 5 – flow + pump timer age
  unsigned long age = millis() - timePumpStart;
  snprintf(buf, sizeof(buf),
    "FLOW  solar=%.2flpm [%lu p]  water=%.2flpm [%lu ul]  pumpAge=%lus",
    flowSolar.lpm, (unsigned long)flowSolar.uliter,
    flowWater.lpm, (unsigned long)flowWater.uliter,
    age / 1000UL);
  display.setTextColor(0xCCCCCC, 0x1A1A1A);
  display.drawString(buf, DIAG_X + 4, y);

  display.setFont(&fonts::Font4);
}

// ─────────────────────────────────────────────────────────────────────────────
//  WiFi
// ─────────────────────────────────────────────────────────────────────────────

// Connects to the network configured via STA_SSID/STA_PASSWORD in
// localconfig.h. Blocks for up to WIFI_TIMEOUT_MS while connecting, then
// continues regardless - sensors, heater control, and the local display
// don't depend on the network, so a missing/slow WiFi shouldn't hold up
// the rest of setup().
const unsigned long WIFI_TIMEOUT_MS = 10000;

void connectWiFi() {
  if (strlen(ssid) == 0) {
    Serial.println("WiFi: no SSID configured, running offline");
    return;
  }

  showStatus("WiFi verbinden...");
  Serial.printf("WiFi: connecting to '%s'", ssid);

  WiFi.mode(WIFI_STA);
  WiFi.begin(ssid, password);

  unsigned long start = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - start < WIFI_TIMEOUT_MS) {
    delay(250);
    Serial.print(".");
  }
  Serial.println();

  if (WiFi.status() == WL_CONNECTED) {
    String ip = WiFi.localIP().toString();
    Serial.printf("WiFi: connected, IP %s\n", ip.c_str());
    showStatus((String("WiFi verbonden: ") + ip).c_str());
  } else {
    Serial.println("WiFi: connection failed, continuing offline");
    showStatus("WiFi niet verbonden - werkt offline.");
  }
}

#ifdef USE_WEBSERVER
// ─────────────────────────────────────────────────────────────────────────────
//  OTA updates (ElegantOTA, served at http://<device-ip>/update)
// ─────────────────────────────────────────────────────────────────────────────

unsigned long otaProgressMillis = 0;

void onOTAStart() {
  Serial.println("OTA: update started");
  showStatus("Firmware-update gestart...");
}

void onOTAProgress(size_t current, size_t final) {
  if (millis() - otaProgressMillis > 1000) {  // log at most once a second
    otaProgressMillis = millis();
    Serial.printf("OTA: %u / %u bytes\n", (unsigned)current, (unsigned)final);
  }
}

void onOTAEnd(bool success) {
  if (success) {
    Serial.println("OTA: update successful, rebooting");
    showStatus("Update geslaagd, herstart...");
  } else {
    Serial.println("OTA: update failed");
    showStatus("Update mislukt.");
  }
}
#endif  // USE_WEBSERVER

// ─────────────────────────────────────────────────────────────────────────────
//  setup()
// ─────────────────────────────────────────────────────────────────────────────

void setup() {
  Serial.begin(115200);
  Serial.println("Zonneboiler " VERSION);

  // ── Display ────────────────────────────────────────────────────────────────
  display.init();
  display.setRotation(3);
  display.setBrightness(25);
  display.setEpdMode(epd_mode_t::epd_fastest);
  display.setFont(&fonts::Font4);

  // ── LittleFS ───────────────────────────────────────────────────────────────
  if (!LittleFS.begin(true)) {        // true = format on first use
    Serial.println("LittleFS mount failed");
  } else {
    Serial.printf("LittleFS: %u/%u bytes used\n",
      (unsigned)LittleFS.usedBytes(), (unsigned)LittleFS.totalBytes());
    // List files
    File dir = LittleFS.open("/");
    for (File entry = dir.openNextFile(); entry; entry = dir.openNextFile()) {
      Serial.printf("  %s (%u B)\n", entry.name(), (unsigned)entry.size());
    }
  }

  // Draw initial background once
  drawBackground();
  drawButtons();

  // ── GPIO ───────────────────────────────────────────────────────────────────
  pinMode(PIN_HEATER_300,  OUTPUT_OPEN_DRAIN);
  pinMode(PIN_HEATER_800,  OUTPUT_OPEN_DRAIN);
  pinMode(PIN_HEATER_1500, OUTPUT_OPEN_DRAIN);
  pinMode(PIN_PUMP,        OUTPUT_OPEN_DRAIN);
  setHeater(HEATER_OFF);
  setPumpSpeed(0);

  pinMode(PIN_FLOW_SOLAR, INPUT_PULLUP);
  pinMode(PIN_FLOW_WATER, INPUT_PULLUP);
  // Uncomment to enable flow interrupts:
  attachInterrupt(digitalPinToInterrupt(PIN_FLOW_SOLAR), isrFlowSolar, RISING);
  attachInterrupt(digitalPinToInterrupt(PIN_FLOW_WATER), isrFlowWater, RISING);

  // ── OneWire temperature sensors ────────────────────────────────────────────
  tempSensors.setWaitForConversion(false);
  tempSensors.begin();
  if (tempSensors.getDeviceCount() < 6) {
    delay(1000);
    tempSensors.begin();
  }
  DS_delay = (int)tempSensors.millisToWaitForConversion();
  Serial.printf("DS18x20 devices found: %d\n", tempSensors.getDeviceCount());
  printAddress(0);

  // ── PT100 ──────────────────────────────────────────────────────────────────
  pt100.begin(MAX31865_2WIRE);
  pt100.enable50Hz(true);   // 50 Hz filter for European mains

  // ── WiFi ───────────────────────────────────────────────────────────────────
  // Done after GPIO/relays are in a known-safe state, since this can block
  // for up to WIFI_TIMEOUT_MS.
  connectWiFi();

  // ── NTP ────────────────────────────────────────────────────────────────────
#ifdef USE_NTP
  configTime(gmtOffset_sec, daylightOffset_s, ntpServer);
#endif

  // ── SD card ────────────────────────────────────────────────────────────────
#ifdef USE_SD
  initSDCard();
#endif

  // ── Web server / WebSocket ─────────────────────────────────────────────────
#ifdef USE_WEBSERVER
  ws.onEvent(onWsEvent);
  server.addHandler(&ws);

  server.on("/version", HTTP_GET, [](AsyncWebServerRequest* req) {
    req->send(200, "text/plain", "\"" VERSION "\"");
  });

  // Firmware/filesystem updates via the browser at http://<device-ip>/update
  ElegantOTA.begin(&server);
  ElegantOTA.onStart(onOTAStart);
  ElegantOTA.onProgress(onOTAProgress);
  ElegantOTA.onEnd(onOTAEnd);

  server.serveStatic("/", LittleFS, "/").setDefaultFile("index.html");
  server.begin();
  Serial.println("HTTP server started");
  if (WiFi.status() == WL_CONNECTED) {
    Serial.printf("OTA update page: http://%s/update\n", WiFi.localIP().toString().c_str());
  }
#endif
}

// ─────────────────────────────────────────────────────────────────────────────
//  loop()
// ─────────────────────────────────────────────────────────────────────────────

void loop() {
  unsigned long now = millis();

  // ── Touch input (polled every iteration for responsiveness) ───────────────
  handleTouch();

  // Kick off DS18B20 conversion slightly before the read window
  if (now > timeSensePrev + SENSE_INTERVAL - DS_delay) {
    tempSensors.requestTemperatures();
  }

  if (now >= timeSensePrev + SENSE_INTERVAL) {
    timeSensePrev = now;

    // ── Read PT100 (solar collector) ─────────────────────────────────────────
    uint16_t rtd   = pt100.readRTD();
    uint8_t  fault = pt100.readFault();
    if (fault) {
      Serial.printf("PT100 fault 0x%02X\n", fault);
      pt100.clearFault();
      sensors.tSolar = SENSOR_INVALID;
    } else {
      sensors.tSolar = pt100.calculateTemperature(rtd - RTDoffset, RNOMINAL, RREF);
    }

    // ── Read DS18B20s ────────────────────────────────────────────────────────
    // getTempC() returns DEVICE_DISCONNECTED_C (-127) when the sensor is
    // absent or has a CRC error, and 85.0 on first power-up before a
    // conversion completes. Both are mapped to SENSOR_INVALID.
    auto sanitiseDS = [](float t) -> float {
      if (t == DEVICE_DISCONNECTED_C) return SENSOR_INVALID;  // -127: not found
      if (t == DEVICE_FAULT_OPEN_C)   return SENSOR_INVALID;  //   85: power-up
      return t;
    };

    sensors.tBoilerTop    = sanitiseDS(tempSensors.getTempC(thermo.tBoilerTop));
    sensors.tBoilerMiddle = sanitiseDS(tempSensors.getTempC(thermo.tBoilerMiddle));
    sensors.tBoilerBottom = sanitiseDS(tempSensors.getTempC(thermo.tBoilerBottom));
    sensors.tSolarFrom    = sanitiseDS(tempSensors.getTempC(thermo.tSolarFrom));
    sensors.tSolarTo      = sanitiseDS(tempSensors.getTempC(thermo.tSolarTo));
    sensors.tTapWater     = sanitiseDS(tempSensors.getTempC(thermo.tTapWater));

    // ── Flow meters ──────────────────────────────────────────────────────────
    flowSolar.updateFlowRate();
    flowWater.updateFlowRate();

    // ── Control ──────────────────────────────────────────────────────────────
    updateControl();

    // ── Display ──────────────────────────────────────────────────────────────
    drawSensorValues();
    // drawDiagOverlay();   // DIAGNOSTIC – remove when relay logic confirmed OK

    // ── Serial debug ─────────────────────────────────────────────────────────
    serialPrintSensors();

    // ── WebSocket telemetry ───────────────────────────────────────────────────
#ifdef USE_WEBSERVER
    char datestr[32] = "n/a";
#ifdef USE_NTP
    struct tm ti;
    if (getLocalTime(&ti)) strftime(datestr, sizeof datestr, "%Y-%m-%d %H:%M:%S", &ti);
#endif
    events.send((String("tSolar:")         + sensors.tSolar         +
                 ",tBoilerTop:"    + sensors.tBoilerTop    +
                 ",tBoilerMiddle:" + sensors.tBoilerMiddle +
                 ",tBoilerBottom:" + sensors.tBoilerBottom +
                 ",tSolarFrom:"    + sensors.tSolarFrom    +
                 ",tSolarTo:"      + sensors.tSolarTo      +
                 ",tTapWater:"     + sensors.tTapWater     +
                 ",flowWaterTotal:"+ (float)flowWater.uliter/1e6f +
                 ",flowWater:"     + flowWater.lpm         +
                 ",flowSolarTotal:"+ (float)flowSolar.uliter/1e6f +
                 ",flowSolar:"     + flowSolar.lpm         +
                 ",heaterState:"        + heaterWatts(heaterState)   +
                 ",pump:"          + pumpSpeed              +
                 ",date:"          + datestr).c_str());
#endif

    // ── SD logging ───────────────────────────────────────────────────────────
#ifdef USE_SD
    bool fastLog = (flowWater.lpm > 0.0f
                    || (now - timePumpStart) < 6 * ONE_MINUTE);
    if (fastLog  && (now - timeLastLog) > (unsigned long)fastLogInterval) logNow = true;
    if ((now - timeLastLog) > (unsigned long)logInterval) logNow = true;

    if (logNow && writeLog()) {
      logNow = false;
      timeLastLog = now;
    }
#endif
  }

#ifdef USE_WEBSERVER
  ws.cleanupClients();
  ElegantOTA.loop();
#endif

  delay(1);
}
