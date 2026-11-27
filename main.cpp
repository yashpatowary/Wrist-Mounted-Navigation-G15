/*
 * Wrist navigation display: SuperMini nRF52840 + 1.3" I2C OLED
 *
 * Shows turn-by-turn directions from Google Maps via the Chronos app
 * (https://github.com/fbiego/chronos-esp32), plus the time.
 *
 * Wiring (SuperMini, USB connector at the top, pins counted from the top):
 *   OLED GND -> GND            (left column, 3rd or 4th)
 *   OLED VCC -> VCC (3.3 V)    (right column, 4th)
 *   OLED SDA -> P0.17          (left column, 5th)
 *   OLED SCL -> P0.20          (left column, 6th)
 *
 *   LM35 pin 1 (+Vs)  -> VCC (3.3 V)   (right column, 4th)
 *   LM35 pin 2 (OUT)  -> P0.31         (right column, 5th, right below VCC)
 *   LM35 pin 3 (GND)  -> GND
 *   100 nF capacitor between LM35 OUT and GND (steadies the ADC reading)
 *   LM35 pins are counted with the flat face toward you, legs pointing down.
 *
 * Most 1.3" 128x64 OLEDs use the SH1106 controller. If yours is an SSD1306,
 * change OLED_SSD1306 below to 1.
 */
#include <Arduino.h>
#include <Wire.h>
#include <U8g2lib.h>

#include "chronos_ble.h"
#include "dbg.h"
#include "lm35.h"
#include "battery.h"

#define OLED_SSD1306 0       // 0 = SH1106 (typical 1.3"), 1 = SSD1306 (typical 0.96")
#define ICON_INVERT 0        // set to 1 if the turn arrow shows as dark-on-light
#define DEVICE_NAME "Wrist Nav"
#ifndef SKIP_BLE
#define SKIP_BLE 0           // 1 = do not start Bluetooth (for isolating crashes)
#endif

// Sending the body temperature to the Chronos app as a timestamped record is switched
// OFF: the temperature is shown on the display only. Set to 1 to send it again.
#ifndef SEND_TEMPERATURE_TO_APP
#define SEND_TEMPERATURE_TO_APP 0
#endif
#define TEMP_REPORT_INTERVAL_S 300   // (if enabled) one record every 5 minutes
#define TEMP_FIRST_RETRY_S     15    // (if enabled) retry this often until the first one is sent

#if OLED_SSD1306
U8G2_SSD1306_128X64_NONAME_F_HW_I2C u8g2(U8G2_R0, U8X8_PIN_NONE);
#else
U8G2_SH1106_128X64_NONAME_F_HW_I2C u8g2(U8G2_R0, U8X8_PIN_NONE);
#endif

// ---------------------------------------------------------------- helpers

static uint8_t scanI2C() {
  uint8_t first = 0;
  dbg("Scanning I2C bus (SDA=P0.17, SCL=P0.20)...\n");
  for (uint8_t addr = 1; addr < 127; addr++) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() == 0) {
      dbg("  device at 0x%02X\n", addr);
      if (!first) first = addr;
    }
  }
  if (!first) dbg("  no devices found - check wiring\n");
  return first;
}

static int textWidth(const char* s) { return u8g2.getStrWidth(s); }

static void drawCentered(const char* text, int y) {
  u8g2.drawStr((128 - textWidth(text)) / 2, y, text);
}

// Scrolls text that is wider than the screen; short text is centered.
static void drawMarquee(const char* text, int baseline) {
  static char     lastText[128] = "";
  static uint32_t startMs = 0;
  if (strcmp(text, lastText) != 0) {
    strncpy(lastText, text, sizeof(lastText) - 1);
    lastText[sizeof(lastText) - 1] = 0;
    startMs = millis();
  }

  int w = textWidth(text);
  if (w <= 126) {
    u8g2.drawStr((128 - w) / 2, baseline, text);
    return;
  }
  const uint32_t PAUSE_MS = 1500;
  const uint32_t SPEED = 35;                  // pixels per second
  uint32_t travel = (uint32_t)(w - 124);      // distance until the end is visible
  uint32_t scrollMs = travel * 1000 / SPEED;
  uint32_t t = (millis() - startMs) % (PAUSE_MS + scrollMs + PAUSE_MS);

  uint32_t offset = 0;
  if (t > PAUSE_MS) offset = min<uint32_t>(travel, (t - PAUSE_MS) * SPEED / 1000);
  u8g2.drawStr(2 - (int)offset, baseline, text);
}

static void formatClock(char* out, size_t cap) {
  if (chronos::timeValid()) {
    uint8_t h, m, s;
    chronos::getTime(h, m, s);
    snprintf(out, cap, "%02u:%02u", h, m);
  } else {
    snprintf(out, cap, "--:--");
  }
}

// Draw the 48x48 1-bit turn icon at (x, y).
static void drawIcon(int x, int y, const uint8_t* icon) {
  for (int row = 0; row < 48; row++) {
    for (int col = 0; col < 48; col++) {
      int idx = row * 48 + col;
      bool on = (icon[idx >> 3] >> (7 - (col & 7))) & 1;
#if ICON_INVERT
      on = !on;
#endif
      if (on) u8g2.drawPixel(x + col, y + row);
    }
  }
}

// Shows a Bluetooth start-up step on the display (crash diagnosis).
static void showStep(const char* step) {
  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_6x10_tr);
  drawCentered("BLE start-up", 14);
  u8g2.drawHLine(0, 18, 128);
  drawCentered(step, 40);
  u8g2.sendBuffer();
}

// ---------------------------------------------------------------- text fitting

// Fonts tried in order, largest first, until the text fits the available width.
static const uint8_t* const FONTS_BIG[]   = {u8g2_font_helvB12_tr, u8g2_font_helvB10_tr,
                                            u8g2_font_helvB08_tr, u8g2_font_6x10_tr};
static const uint8_t* const FONTS_SMALL[] = {u8g2_font_6x10_tr, u8g2_font_5x7_tr};

// Draw text at (x, baseline) so that it fits in maxW pixels: pick the largest
// font that fits, otherwise use the smallest font and trim the end with "..".
static void drawFit(int x, int baseline, int maxW, const char* text,
                    const uint8_t* const* fonts, int nfonts) {
  for (int i = 0; i < nfonts; i++) {
    u8g2.setFont(fonts[i]);
    if (textWidth(text) <= maxW) {
      u8g2.drawStr(x, baseline, text);
      return;
    }
  }
  char buf[48];
  strncpy(buf, text, sizeof(buf) - 1);
  buf[sizeof(buf) - 1] = 0;
  size_t n = strlen(buf);
  while (n > 3 && textWidth(buf) > maxW) buf[--n] = 0;
  if (n > 3) { buf[n - 1] = '.'; buf[n - 2] = '.'; }
  u8g2.drawStr(x, baseline, buf);
}

// Append a token to a space-separated string.
static void appendTok(char* dst, size_t cap, const char* tok) {
  if (!tok[0]) return;
  size_t len = strlen(dst);
  if (len && len + 1 < cap) { dst[len++] = ' '; dst[len] = 0; }
  strncat(dst, tok, cap - len - 1);
}

// The temperature to use: a debug override (debug builds only) or the real sensor.
static bool tempValid() {
  float t;
  return chronos::testTemperature(t) || lm35::valid();
}
static float tempValue() {
  float t;
  return chronos::testTemperature(t) ? t : lm35::celsius();
}

static void formatTemp(char* out, size_t cap, bool degree = true) {
  const char* unit = degree ? "\260C" : "C";
  if (tempValid()) snprintf(out, cap, "%.1f%s", tempValue(), unit);
  else             snprintf(out, cap, "--.-%s", unit);
}

// ---------------------------------------------------------------- battery

struct BatteryInfo {
  bool     known;       // false until the first valid measurement
  bool     usb;         // USB power present
  bool     noBattery;   // on USB with no battery to measure (rail reads above a cell's 4.2 V)
  uint8_t  percent;
  uint16_t millivolts;
};

static BatteryInfo batteryInfo() {
  static BatteryInfo cached = {};
  static uint32_t cachedAt = 0;
  if (cachedAt != 0 && millis() - cachedAt < 500) return cached;   // redraws run ~20x/s
  cachedAt = millis() | 1;   // never 0, so "0" can mean "not computed yet"

  BatteryInfo b = {};
  uint16_t mv = 0;
  bool usb = false;
  if (!chronos::testBattery(mv, usb)) {      // debug override, otherwise the real measurement
    mv = battery::millivolts();
    usb = chronos::usbPresent();
  }
  b.known = mv != 0;
  b.usb = usb;
  b.millivolts = mv;
  // A single cell never exceeds ~4.2 V. Above 4.3 V on USB the rail is USB-fed and
  // there is probably no battery, so a percentage would be meaningless.
  b.noBattery = usb && mv > 4300;
  b.percent = b.noBattery ? 100 : battery::percentFromMillivolts(mv);
  cached = b;
  return b;
}

// "87%" on battery, "87%+" while USB-powered (charging), "USB" with no battery.
static void formatBattery(char* out, size_t cap) {
  BatteryInfo b = batteryInfo();
  if (!b.known)          snprintf(out, cap, "--%%");
  else if (b.noBattery)  snprintf(out, cap, "USB");
  else if (b.usb)        snprintf(out, cap, "%u%%+", b.percent);
  else                   snprintf(out, cap, "%u%%", b.percent);
}

// ---------------------------------------------------------------- screens

// One row with the clock (left), temperature (middle) and battery (right) in the
// small 5x7 font. If it doesn't fit the width, the degree sign is dropped first,
// then the temperature.
static void drawStatusRow(int x0, int w, int baseline) {
  char clk[12], tmp[16], bat[12];
  formatClock(clk, sizeof(clk));
  formatBattery(bat, sizeof(bat));

  u8g2.setFont(u8g2_font_5x7_tf);
  const int wc = textWidth(clk), wb = textWidth(bat);

  formatTemp(tmp, sizeof(tmp), true);
  int wt = textWidth(tmp);
  if (wc + wt + wb + 4 > w) {            // too wide: drop the degree sign
    formatTemp(tmp, sizeof(tmp), false);
    wt = textWidth(tmp);
  }
  u8g2.drawStr(x0, baseline, clk);
  u8g2.drawStr(x0 + w - wb, baseline, bat);
  if (wc + wt + wb + 4 <= w) {           // temperature centred in the gap
    int gapL = x0 + wc, gapR = x0 + w - wb;
    u8g2.drawStr(gapL + (gapR - gapL - wt) / 2, baseline, tmp);
  }
}

// Navigation screen:
//   [ turn icon ]  next-turn distance (large)
//   [  48 x 48  ]  ETA
//   [           ]  trip: duration / distance / speed
//   [           ]  clock    temperature    battery
//   ----------------------------------------------
//   scrolling instruction text
static void screenNavigation(const chronos::NavState& nav) {
  const int X0 = 52;           // left edge of the right panel
  const int W  = 128 - X0;     // width of the right panel (76 px)
  char buf[48];

  if (nav.hasIcon && nav.iconParts == 0x07) {
    drawIcon(0, 0, nav.icon);
  } else {
    u8g2.drawRFrame(0, 0, 48, 48, 4);
    u8g2.setFont(u8g2_font_6x10_tr);
    u8g2.drawStr(18, 28, "...");
  }

  // Line 1: next-turn distance. The app puts it in "title" (e.g. "30 m"); if
  // that is empty fall back to the distance field.
  const char* head = nav.title[0] ? nav.title : nav.distance;
  bool distanceUsed = (head == nav.distance);
  drawFit(X0, 14, W, head[0] ? head : "--", FONTS_BIG, 4);

  // Line 2: arrival time, shown exactly as the app sends it ("Arrive 18:05").
  drawFit(X0, 27, W, nav.eta[0] ? nav.eta : "--", FONTS_SMALL, 2);

  // Line 3: trip details that are present (remaining time, distance, speed).
  buf[0] = 0;
  appendTok(buf, sizeof(buf), nav.duration);
  if (!distanceUsed) appendTok(buf, sizeof(buf), nav.distance);
  appendTok(buf, sizeof(buf), nav.speed);
  if (buf[0]) drawFit(X0, 38, W, buf, FONTS_SMALL, 2);

  // Line 4: clock, temperature and battery share one row
  drawStatusRow(X0, W, 49);

  u8g2.drawHLine(0, 50, 128);
  u8g2.setFont(u8g2_font_helvR08_tr);
  drawMarquee(nav.directions[0] ? nav.directions : "Navigating", 62);
}

// Clock and body temperature, with a status line while navigation is not running.
static void screenIdle(const chronos::NavState& nav) {
  char buf[32], tmp[16];

  formatClock(buf, sizeof(buf));
  u8g2.setFont(u8g2_font_logisoso24_tn);
  drawCentered(buf, 29);

  formatTemp(tmp, sizeof(tmp));
  snprintf(buf, sizeof(buf), "TEMP %s", tmp);
  u8g2.setFont(u8g2_font_helvB10_tf);
  drawCentered(buf, 46);

  // Battery in the top-right corner, clear of the centred clock
  formatBattery(tmp, sizeof(tmp));
  u8g2.setFont(u8g2_font_5x7_tf);
  u8g2.drawStr(128 - textWidth(tmp), 7, tmp);

  u8g2.drawHLine(0, 50, 128);
  u8g2.setFont(u8g2_font_helvR08_tr);
  const char* status;
  if (!chronos::connected())  status = "Open Chronos app and connect";
  else if (nav.active)        status = nav.directions;   // e.g. "Enable Navigation in app settings"
  else                        status = "Start navigation in Google Maps";
  drawMarquee(status, 62);
}

// ---------------------------------------------------------------- Arduino

void setup() {
  Serial.begin(115200);  // USB CDC; does not block if no terminal is open
#if DEBUG_SERIAL
  // Give a terminal up to 3 s to attach so the boot messages are not lost.
  for (uint32_t t0 = millis(); !Serial && millis() - t0 < 3000;) delay(10);
  // RESETREAS bits: 0x1 pin, 0x2 watchdog, 0x4 soft reset, 0x8 CPU lockup
  dbg("\n=== Wrist Nav boot, reset reason 0x%08lX ===\n", (unsigned long)readResetReason());
#endif

  Wire.setPins(PIN_WIRE_SDA, PIN_WIRE_SCL);
  Wire.begin();
  Wire.setClock(400000);

  uint8_t addr = 0;
  for (int i = 0; i < 6 && !addr; i++) {  // retry ~3 s so the OLED can power up
    addr = scanI2C();
    if (!addr) delay(500);
  }
  if (!addr) {
    pinMode(LED_BUILTIN, OUTPUT);
    while (true) {  // fast blink = no OLED found
      digitalToggle(LED_BUILTIN);
      delay(100);
    }
  }

  dbg("step: u8g2.begin\n");
  u8g2.setI2CAddress(addr << 1);  // U8g2 wants the 8-bit form
  u8g2.begin();
  dbg("step: setContrast\n");
  u8g2.setContrast(200);

  dbg("step: splash\n");
  {
    char rr[32];
    snprintf(rr, sizeof(rr), "reset reason: 0x%lX", (unsigned long)readResetReason());
    u8g2.clearBuffer();
    u8g2.setFont(u8g2_font_helvB10_tr);
    drawCentered("Wrist Nav", 22);
    u8g2.setFont(u8g2_font_6x10_tr);
    drawCentered("starting Bluetooth...", 38);
    drawCentered(rr, 54);
    u8g2.sendBuffer();
  }
  dbg("step: splash done\n");
  delay(1500);  // time to read the reset reason

  lm35::begin();
  lm35::update();
  dbg("LM35: %.2f C, adc failures %lu\n", lm35::celsius(), (unsigned long)lm35::failures());

  battery::update();
  dbg("Battery: %u mV (VDDH), usb=%d, adc failures %lu\n", (unsigned)battery::millivolts(),
      (int)chronos::usbPresent(), (unsigned long)battery::failures());

#if SKIP_BLE
  dbg("SKIP_BLE set: not starting Bluetooth\n");
#else
  dbg("Starting BLE...\n");
  chronos::setProgressCallback(showStep);
  if (!chronos::begin(DEVICE_NAME)) {
    dbg("BLE init FAILED\n");
    u8g2.clearBuffer();
    u8g2.setFont(u8g2_font_helvB10_tr);
    drawCentered("BLE init failed", 36);
    u8g2.sendBuffer();
    while (true) delay(1000);
  }
  dbg("BLE started, advertising\n");
  chronos::setBattery(100);
#endif
}

void loop() {
  static uint32_t lastDraw = 0;
  static uint32_t lastTemp = 0;

  chronos::loop();

  if (millis() - lastTemp >= 250) {  // temperature, smoothed over a few seconds
    lastTemp = millis();
    lm35::update();
  }

  // Battery: measure every 5 s, and tell the Chronos app when the value changes
  // (and at least every 30 s).
  {
    static uint32_t lastSample = 0, lastReport = 0;
    static int lastPct = -1, lastChg = -1;
    if (millis() - lastSample >= 5000) {
      lastSample = millis();
      battery::update();
    }
    BatteryInfo b = batteryInfo();
    bool charging = b.usb && !b.noBattery;
    if (b.known && (lastReport == 0 || millis() - lastReport >= 30000 ||
                    b.percent != lastPct || (int)charging != lastChg)) {
      lastReport = millis();
      lastPct = b.percent;
      lastChg = charging;
      chronos::setBattery(b.percent, charging);
    }
  }

#if SEND_TEMPERATURE_TO_APP
  // Send the temperature to the Chronos app: retry every few seconds until the
  // first record goes through after a connection, then every TEMP_REPORT_INTERVAL_S.
  {
    static uint32_t lastReport = 0;
    static bool     sentSinceConnect = false;
    if (!chronos::connected()) {
      sentSinceConnect = false;
    } else if (tempValid()) {
      uint32_t wait = (sentSinceConnect ? TEMP_REPORT_INTERVAL_S : TEMP_FIRST_RETRY_S) * 1000UL;
      if (lastReport == 0 || millis() - lastReport >= wait) {
        lastReport = millis();
        if (chronos::sendTemperature(tempValue())) sentSinceConnect = true;
      }
    }
  }
#endif

  const chronos::NavState& nav = chronos::nav();
  bool navigating = nav.active && nav.isNavigation;

#if DEBUG_SERIAL
  static uint32_t lastLog = 0;
  if (millis() - lastLog >= 2000) {
    lastLog = millis();
    Serial.printf("[alive %lus] ble=%s time=%s nav=%d writes=%lu dropped=%lu\n",
                  (unsigned long)(millis() / 1000),
                  chronos::connected() ? "connected" : "advertising",
                  chronos::timeValid() ? "synced" : "unsynced",
                  navigating,
                  (unsigned long)chronos::rawWrites(),
                  (unsigned long)chronos::droppedWrites());
  }
#endif

  if (millis() - lastDraw >= 50) {  // ~20 fps keeps the text marquee smooth
    lastDraw = millis();
    u8g2.clearBuffer();
    if (navigating) screenNavigation(nav);
    else            screenIdle(nav);
    u8g2.sendBuffer();
  }

  delay(5);
}
