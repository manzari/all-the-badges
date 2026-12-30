/*
 * Auto-flasher ("all the badges") for FOSSASIA / Badge Magic LED name badges (44x11 pixels)
 * with an espFace control panel (https://espface.manzari.dev).
 *
 * Runs on an ESP32 with WiFi and Bluetooth LE (ESP32, C3, S3, C6 - not the S2).
 * It scans all the time. Every badge that shows up in Bluetooth mode gets the
 * message written to it straight away, then the scan carries on.
 *
 * espFace shows the state, a counter and a log, and lets you change the
 * message, speed, animation and range while it runs. The ESP32 opens its own
 * hotspot: join it and open the espFace app or http://192.168.4.1/ in a
 * browser. Settings are kept across restarts.
 *
 * Needs: ESP32 Arduino core 3.x (what espFace asks for), the "espFace"
 * library and ArduinoJson 7. Choose Tools > Partition Scheme > "Huge APP":
 * WiFi plus Bluetooth does not fit the default partition.
 *
 * Badge protocol and font come from github.com/fossasia/badgemagic-firmware
 * (BadgeBLE.md) and github.com/fossasia/badgemagic-app (Apache-2.0).
 *
 * The panel is also served on the serial port at 115200 baud (espFace serial
 * transport), so no log lines are printed there.
 *
 * Onboard RGB LED: breathes dim green while scanning, blinks red at full
 * power while a badge is being written.
 *
 * Built for an ESP32-S3 N16R8 board:
 * esp32:esp32:esp32s3:FlashSize=16M,PartitionScheme=app3M_fat9M_16MB,PSRAM=opi
 */

#include <Arduino.h>
#include <stdarg.h>
#include <time.h>
#include <WiFi.h>

#define ESPFACE_LOG_HISTORY 50   // replay recent log lines to a panel that connects later
#include <espFace.h>

#if ESP_ARDUINO_VERSION_MAJOR >= 4
#include <BLE.h>
#else
#include <BLEDevice.h>
#include <BLEScan.h>
#include <BLEClient.h>
#include <BLEAdvertisedDevice.h>
#endif

// ------------------------------------------------------------------ settings

// First-boot values. After that the ones set in espFace are used.
static const char    DEFAULT_MESSAGE[]   = "allthebadges";
static const uint8_t DEFAULT_SPEED       = 4;      // 1 (slow) .. 8 (fast)
static const uint8_t DEFAULT_MODE        = 0;      // 0 scroll left, see MODE_NAMES below
static const int     DEFAULT_MIN_RSSI    = -75;    // ignore badges with a weaker signal (about a few metres)

// Hotspot name, password and panel PIN come from secrets.h (copy secrets.example.h).
// Without that file: open hotspot "espFace-<id>", no PIN.
#if __has_include("secrets.h")
#include "secrets.h"
#else
static const char     HOTSPOT_SSID[]     = "";
static const char     HOTSPOT_PASS[]     = "";
static const char     UI_PIN[]           = "";
#endif

static const uint8_t  MAX_ATTEMPTS       = 3;      // tries per badge before it is left alone
static const uint32_t REARM_AFTER_MS     = 60000;  // a badge that was gone this long is flashed again
static const uint32_t SCAN_ROUND_MS      = 2000;   // one scan pass, in whole seconds
static const uint32_t CONNECT_TIMEOUT_MS = 10000;
static const uint32_t PACKET_DELAY_MS    = 120;    // pause between packets, same as the Badge Magic app

// Onboard WS2812: GPIO48 on most S3 boards, GPIO38 on DevKitC-1 v1.1. Both are driven.
static const uint8_t  RGB_PINS[]         = {48, 38};
static const uint8_t  BREATHE_MAX        = 24;     // peak green while scanning, of 255
static const uint32_t BREATHE_MS         = 3000;   // one breath
static const uint32_t BLINK_MS           = 60;     // red on/off time while flashing

// ------------------------------------------------------------------ protocol

static const size_t PACKET    = 16;    // the badge takes 16 bytes per write
static const size_t HEADER    = 64;
static const size_t GLYPH     = 11;    // one character = 11 rows of 8 pixels
static const size_t MAX_CHARS = 120;

static const int RSSI_ANY = -100;      // slider position that switches the range limit off

static BLEUUID SERVICE_UUID((uint16_t)0xFEE0);
static BLEUUID CHAR_UUID((uint16_t)0xFEE1);

// Badge Magic font, ASCII 0x20..0x7E
static const uint8_t FONT[95][11] = {
  {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00},  // space
  {0x00, 0x18, 0x3C, 0x3C, 0x3C, 0x18, 0x18, 0x00, 0x18, 0x18, 0x00},  // !
  {0x66, 0x66, 0x22, 0x22, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00},  // "
  {0x00, 0x6C, 0x6C, 0xFE, 0x6C, 0x6C, 0xFE, 0x6C, 0x6C, 0x00, 0x00},  // #
  {0x10, 0x7C, 0xD6, 0xD6, 0x70, 0x1C, 0xD6, 0xD6, 0x7C, 0x10, 0x10},  // $
  {0x00, 0x60, 0x92, 0x96, 0x6C, 0x10, 0x6C, 0xD2, 0x92, 0x0C, 0x00},  // %
  {0x00, 0x38, 0x6C, 0x6C, 0x38, 0x76, 0xDC, 0xCC, 0xCC, 0x76, 0x00},  // &
  {0x18, 0x18, 0x08, 0x10, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00},  // '
  {0x00, 0x0C, 0x18, 0x30, 0x30, 0x30, 0x30, 0x30, 0x18, 0x0C, 0x00},  // (
  {0x00, 0x30, 0x18, 0x0C, 0x0C, 0x0C, 0x0C, 0x0C, 0x18, 0x30, 0x00},  // )
  {0x00, 0x00, 0x00, 0x66, 0x3C, 0xFF, 0x3C, 0x66, 0x00, 0x00, 0x00},  // *
  {0x00, 0x00, 0x00, 0x18, 0x18, 0x7E, 0x18, 0x18, 0x00, 0x00, 0x00},  // +
  {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x30, 0x30, 0x10, 0x20},  // ,
  {0x00, 0x00, 0x00, 0x00, 0x00, 0xFE, 0x00, 0x00, 0x00, 0x00, 0x00},  // -
  {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x30, 0x30, 0x00},  // .
  {0x00, 0x00, 0x02, 0x06, 0x0C, 0x18, 0x30, 0x60, 0xC0, 0x80, 0x00},  // /
  {0x00, 0x7C, 0xC6, 0xCE, 0xDE, 0xF6, 0xE6, 0xC6, 0xC6, 0x7C, 0x00},  // 0
  {0x00, 0x18, 0x38, 0x78, 0x18, 0x18, 0x18, 0x18, 0x18, 0x7E, 0x00},  // 1
  {0x00, 0x7C, 0xC6, 0x06, 0x0C, 0x18, 0x30, 0x60, 0xC6, 0xFE, 0x00},  // 2
  {0x00, 0x7C, 0xC6, 0x06, 0x06, 0x3C, 0x06, 0x06, 0xC6, 0x7C, 0x00},  // 3
  {0x00, 0x0C, 0x1C, 0x3C, 0x6C, 0xCC, 0xFE, 0x0C, 0x0C, 0x1E, 0x00},  // 4
  {0x00, 0xFE, 0xC0, 0xC0, 0xFC, 0x06, 0x06, 0x06, 0xC6, 0x7C, 0x00},  // 5
  {0x00, 0x7C, 0xC6, 0xC0, 0xC0, 0xFC, 0xC6, 0xC6, 0xC6, 0x7C, 0x00},  // 6
  {0x00, 0xFE, 0xC6, 0x06, 0x0C, 0x18, 0x30, 0x30, 0x30, 0x30, 0x00},  // 7
  {0x00, 0x7C, 0xC6, 0xC6, 0xC6, 0x7C, 0xC6, 0xC6, 0xC6, 0x7C, 0x00},  // 8
  {0x00, 0x7C, 0xC6, 0xC6, 0xC6, 0x7E, 0x06, 0x06, 0xC6, 0x7C, 0x00},  // 9
  {0x00, 0x00, 0x00, 0x18, 0x18, 0x00, 0x00, 0x18, 0x18, 0x00, 0x00},  // :
  {0x00, 0x00, 0x00, 0x18, 0x18, 0x00, 0x00, 0x18, 0x18, 0x08, 0x10},  // ;
  {0x00, 0x06, 0x0C, 0x18, 0x30, 0x60, 0x30, 0x18, 0x0C, 0x06, 0x00},  // <
  {0x00, 0x00, 0x00, 0x7E, 0x00, 0x00, 0x7E, 0x00, 0x00, 0x00, 0x00},  // =
  {0x00, 0x60, 0x30, 0x18, 0x0C, 0x06, 0x0C, 0x18, 0x30, 0x60, 0x00},  // >
  {0x00, 0x7C, 0xC6, 0xC6, 0x0C, 0x18, 0x18, 0x00, 0x18, 0x18, 0x00},  // ?
  {0x00, 0x00, 0x3C, 0x42, 0x9D, 0xA5, 0xAD, 0xB6, 0x40, 0x3C, 0x00},  // @
  {0x00, 0x38, 0x6C, 0xC6, 0xC6, 0xFE, 0xC6, 0xC6, 0xC6, 0xC6, 0x00},  // A
  {0x00, 0xFC, 0x66, 0x66, 0x66, 0x7C, 0x66, 0x66, 0x66, 0xFC, 0x00},  // B
  {0x00, 0x7C, 0xC6, 0xC6, 0xC0, 0xC0, 0xC0, 0xC6, 0xC6, 0x7C, 0x00},  // C
  {0x00, 0xFC, 0x66, 0x66, 0x66, 0x66, 0x66, 0x66, 0x66, 0xFC, 0x00},  // D
  {0x00, 0xFE, 0x66, 0x62, 0x68, 0x78, 0x68, 0x62, 0x66, 0xFE, 0x00},  // E
  {0x00, 0xFE, 0x66, 0x62, 0x68, 0x78, 0x68, 0x60, 0x60, 0xF0, 0x00},  // F
  {0x00, 0x7C, 0xC6, 0xC6, 0xC0, 0xC0, 0xCE, 0xC6, 0xC6, 0x7E, 0x00},  // G
  {0x00, 0xC6, 0xC6, 0xC6, 0xC6, 0xFE, 0xC6, 0xC6, 0xC6, 0xC6, 0x00},  // H
  {0x00, 0x3C, 0x18, 0x18, 0x18, 0x18, 0x18, 0x18, 0x18, 0x3C, 0x00},  // I
  {0x00, 0x1E, 0x0C, 0x0C, 0x0C, 0x0C, 0x0C, 0xCC, 0xCC, 0x78, 0x00},  // J
  {0x00, 0xE6, 0x66, 0x6C, 0x6C, 0x78, 0x6C, 0x6C, 0x66, 0xE6, 0x00},  // K
  {0x00, 0xF0, 0x60, 0x60, 0x60, 0x60, 0x60, 0x62, 0x66, 0xFE, 0x00},  // L
  {0x00, 0x82, 0xC6, 0xEE, 0xFE, 0xD6, 0xC6, 0xC6, 0xC6, 0xC6, 0x00},  // M
  {0x00, 0x86, 0xC6, 0xE6, 0xF6, 0xDE, 0xCE, 0xC6, 0xC6, 0xC6, 0x00},  // N
  {0x00, 0x7C, 0xC6, 0xC6, 0xC6, 0xC6, 0xC6, 0xC6, 0xC6, 0x7C, 0x00},  // O
  {0x00, 0xFC, 0x66, 0x66, 0x66, 0x7C, 0x60, 0x60, 0x60, 0xF0, 0x00},  // P
  {0x00, 0x7C, 0xC6, 0xC6, 0xC6, 0xC6, 0xC6, 0xD6, 0xDE, 0x7C, 0x06},  // Q
  {0x00, 0xFC, 0x66, 0x66, 0x66, 0x7C, 0x6C, 0x66, 0x66, 0xE6, 0x00},  // R
  {0x00, 0x7C, 0xC6, 0xC6, 0x60, 0x38, 0x0C, 0xC6, 0xC6, 0x7C, 0x00},  // S
  {0x00, 0x7E, 0x7E, 0x5A, 0x18, 0x18, 0x18, 0x18, 0x18, 0x3C, 0x00},  // T
  {0x00, 0xC6, 0xC6, 0xC6, 0xC6, 0xC6, 0xC6, 0xC6, 0xC6, 0x7C, 0x00},  // U
  {0x00, 0xC6, 0xC6, 0xC6, 0xC6, 0xC6, 0xC6, 0x6C, 0x38, 0x10, 0x00},  // V
  {0x00, 0xC6, 0xC6, 0xC6, 0xC6, 0xD6, 0xFE, 0xEE, 0xC6, 0x82, 0x00},  // W
  {0x00, 0xC6, 0xC6, 0x6C, 0x7C, 0x38, 0x7C, 0x6C, 0xC6, 0xC6, 0x00},  // X
  {0x00, 0x66, 0x66, 0x66, 0x66, 0x3C, 0x18, 0x18, 0x18, 0x3C, 0x00},  // Y
  {0x00, 0xFE, 0xC6, 0x86, 0x0C, 0x18, 0x30, 0x62, 0xC6, 0xFE, 0x00},  // Z
  {0x00, 0x3C, 0x30, 0x30, 0x30, 0x30, 0x30, 0x30, 0x30, 0x3C, 0x00},  // [
  {0x00, 0x80, 0xC0, 0x60, 0x30, 0x18, 0x0C, 0x06, 0x02, 0x00, 0x00},  // backslash
  {0x00, 0x3C, 0x0C, 0x0C, 0x0C, 0x0C, 0x0C, 0x0C, 0x0C, 0x3C, 0x00},  // ]
  {0x38, 0x6C, 0xC6, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00},  // ^
  {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xFF},  // _
  {0x18, 0x18, 0x10, 0x08, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00},  // `
  {0x00, 0x00, 0x00, 0x00, 0x78, 0x0C, 0x7C, 0xCC, 0xCC, 0x76, 0x00},  // a
  {0x00, 0xE0, 0x60, 0x60, 0x7C, 0x66, 0x66, 0x66, 0x66, 0x7C, 0x00},  // b
  {0x00, 0x00, 0x00, 0x00, 0x7C, 0xC6, 0xC0, 0xC0, 0xC6, 0x7C, 0x00},  // c
  {0x00, 0x1C, 0x0C, 0x0C, 0x7C, 0xCC, 0xCC, 0xCC, 0xCC, 0x76, 0x00},  // d
  {0x00, 0x00, 0x00, 0x00, 0x7C, 0xC6, 0xFE, 0xC0, 0xC6, 0x7C, 0x00},  // e
  {0x00, 0x1C, 0x36, 0x30, 0x78, 0x30, 0x30, 0x30, 0x30, 0x78, 0x00},  // f
  {0x00, 0x00, 0x00, 0x76, 0xCC, 0xCC, 0xCC, 0x7C, 0x0C, 0xCC, 0x78},  // g
  {0x00, 0xE0, 0x60, 0x60, 0x6C, 0x76, 0x66, 0x66, 0x66, 0xE6, 0x00},  // h
  {0x00, 0x18, 0x18, 0x00, 0x38, 0x18, 0x18, 0x18, 0x18, 0x3C, 0x00},  // i
  {0x0C, 0x0C, 0x00, 0x1C, 0x0C, 0x0C, 0x0C, 0x0C, 0xCC, 0xCC, 0x78},  // j
  {0x00, 0xE0, 0x60, 0x60, 0x66, 0x6C, 0x78, 0x78, 0x6C, 0xE6, 0x00},  // k
  {0x00, 0x38, 0x18, 0x18, 0x18, 0x18, 0x18, 0x18, 0x18, 0x3C, 0x00},  // l
  {0x00, 0x00, 0x00, 0x00, 0xEC, 0xFE, 0xD6, 0xD6, 0xD6, 0xC6, 0x00},  // m
  {0x00, 0x00, 0x00, 0x00, 0xDC, 0x66, 0x66, 0x66, 0x66, 0x66, 0x00},  // n
  {0x00, 0x00, 0x00, 0x00, 0x7C, 0xC6, 0xC6, 0xC6, 0xC6, 0x7C, 0x00},  // o
  {0x00, 0x00, 0x00, 0xDC, 0x66, 0x66, 0x66, 0x7C, 0x60, 0x60, 0xF0},  // p
  {0x00, 0x00, 0x00, 0x7C, 0xCC, 0xCC, 0xCC, 0x7C, 0x0C, 0x0C, 0x1E},  // q
  {0x00, 0x00, 0x00, 0x00, 0xDE, 0x76, 0x60, 0x60, 0x60, 0xF0, 0x00},  // r
  {0x00, 0x00, 0x00, 0x00, 0x7C, 0xC6, 0x70, 0x1C, 0xC6, 0x7C, 0x00},  // s
  {0x00, 0x10, 0x30, 0x30, 0xFC, 0x30, 0x30, 0x30, 0x34, 0x18, 0x00},  // t
  {0x00, 0x00, 0x00, 0x00, 0xCC, 0xCC, 0xCC, 0xCC, 0xCC, 0x76, 0x00},  // u
  {0x00, 0x00, 0x00, 0x00, 0xC6, 0xC6, 0xC6, 0x6C, 0x38, 0x10, 0x00},  // v
  {0x00, 0x00, 0x00, 0x00, 0xC6, 0xD6, 0xD6, 0xD6, 0xFE, 0x6C, 0x00},  // w
  {0x00, 0x00, 0x00, 0x00, 0xC6, 0x6C, 0x38, 0x38, 0x6C, 0xC6, 0x00},  // x
  {0x00, 0x00, 0x00, 0xC6, 0xC6, 0xC6, 0xC6, 0x7E, 0x06, 0x0C, 0xF8},  // y
  {0x00, 0x00, 0x00, 0x00, 0xFE, 0x8C, 0x18, 0x30, 0x62, 0xFE, 0x00},  // z
  {0x00, 0x0E, 0x18, 0x18, 0x18, 0x70, 0x18, 0x18, 0x18, 0x0E, 0x00},  // {
  {0x00, 0x18, 0x18, 0x18, 0x18, 0x00, 0x18, 0x18, 0x18, 0x18, 0x00},  // |
  {0x00, 0x70, 0x18, 0x18, 0x18, 0x0E, 0x18, 0x18, 0x18, 0x70, 0x00},  // }
  {0x00, 0x76, 0xDC, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00},  // ~
};

// Types are kept up here so they are declared before any function.
struct SeenBadge {
  uint8_t  addr[6];
  uint32_t lastSeen;
  uint8_t  fails;
  bool     done;
  bool     used;
};

struct Config {
  char    message[MAX_CHARS + 1];
  uint8_t speed;       // 1..8
  uint8_t mode;        // 0..8
  bool    flash;
  bool    marquee;
  int     minRssi;     // RSSI_ANY = no limit
  bool    knownOnly;   // only "LSLED" and "LED Badge Magic..." names
  bool    enabled;     // false = paused
};

// ------------------------------------------------------------ live settings

EspFace face;

// espFace callbacks may run on another task, so cfg is only touched under cfgLock.
static Config        cfg;
static portMUX_TYPE  cfgLock    = portMUX_INITIALIZER_UNLOCKED;
static volatile bool cfgChanged = false;
static volatile bool forgetAll  = false;

static Config readConfig() {
  portENTER_CRITICAL(&cfgLock);
  Config c = cfg;
  portEXIT_CRITICAL(&cfgLock);
  return c;
}

// ------------------------------------------------------------------- output
// Call these only from setup() and loop(), never from a Bluetooth callback.

static void uiDelay(uint32_t ms) {
  face.delay(ms);                                  // keeps the espFace panel served while waiting
}

static void say(const char *color, const char *fmt, ...) {
  char line[160];
  va_list args;
  va_start(args, fmt);
  vsnprintf(line, sizeof(line), fmt, args);
  va_end(args);
  face.ui().logLine("log", line, color);           // color may be nullptr = default colour
}

static void setState(const char *text) {
  static const char *shown = nullptr;
  if (text == shown) return;
  shown = text;
  face.set("state", text);
}

static const char *const GREEN = "#00aa00";
static const char *const RED   = "#cc0000";

// ---------------------------------------------------------------- RGB LED
// Runs in its own task so it keeps animating while loop() is blocked in a connect.

enum LedMode : uint8_t { LED_OFF, LED_SEARCH, LED_FLASH };
static volatile LedMode ledMode = LED_OFF;

static void ledShow(uint8_t r, uint8_t g) {
  static int shown = -1;
  int rg = (r << 8) | g;
  if (rg == shown) return;
  shown = rg;
  for (uint8_t pin : RGB_PINS) rgbLedWrite(pin, r, g, 0);
}

static void ledTask(void *) {
  for (;;) {
    uint32_t now = millis();
    switch (ledMode) {
      case LED_SEARCH: {
        float p = 0.5f - 0.5f * cosf(TWO_PI * (float)(now % BREATHE_MS) / (float)BREATHE_MS);
        ledShow(0, (uint8_t)(1.0f + p * p * (BREATHE_MAX - 1)));
        break;
      }
      case LED_FLASH:
        ledShow((now / BLINK_MS) % 2 == 0 ? 255 : 0, 0);
        break;
      default:
        ledShow(0, 0);
    }
    vTaskDelay(pdMS_TO_TICKS(15));
  }
}

// -------------------------------------------------------------------- frame

static uint8_t frame[HEADER + GLYPH * MAX_CHARS + PACKET];
static size_t  payloadLen = 0;   // header + bitmap
static size_t  frameLen   = 0;   // payloadLen padded to whole packets

static void buildFrame(const Config &c) {
  size_t n = strlen(c.message);
  if (n > MAX_CHARS) n = MAX_CHARS;

  memset(frame, 0, sizeof(frame));
  memcpy(frame, "wang", 4);                        // magic, followed by two zero bytes
  frame[6]  = c.flash ? 0x01 : 0x00;               // bit 0 = message slot 1
  frame[7]  = c.marquee ? 0x01 : 0x00;
  frame[8]  = (uint8_t)((((c.speed - 1) & 0x07) << 4) | (c.mode & 0x0F));
  frame[16] = (uint8_t)(n >> 8);                   // length of slot 1 in characters, big endian
  frame[17] = (uint8_t)(n & 0xFF);
  // bytes 38..43 hold a timestamp, see stampTime()

  for (size_t i = 0; i < n; i++) {
    uint8_t ch = (uint8_t)c.message[i];
    if (ch < 0x20 || ch > 0x7E) ch = '?';
    memcpy(frame + HEADER + GLYPH * i, FONT[ch - 0x20], GLYPH);
  }

  payloadLen = HEADER + GLYPH * n;
  frameLen   = (payloadLen / PACKET + 1) * PACKET; // same padding rule as the app
}

// The badge sets its clock from the transfer. This sends "time of compilation
// + uptime", which is close enough.
static void stampTime() {
  static time_t built = 0;
  if (built == 0) {
    struct tm b;
    memset(&b, 0, sizeof(b));
    strptime(__DATE__ " " __TIME__, "%b %d %Y %H:%M:%S", &b);
    built = mktime(&b);
  }
  time_t now = built + (time_t)(millis() / 1000);
  struct tm t;
  gmtime_r(&now, &t);
  frame[38] = (uint8_t)((t.tm_year + 1900) & 0xFF);
  frame[39] = (uint8_t)(t.tm_mon + 1);
  frame[40] = (uint8_t)t.tm_mday;
  frame[41] = (uint8_t)t.tm_hour;
  frame[42] = (uint8_t)t.tm_min;
  frame[43] = (uint8_t)t.tm_sec;
}

// ------------------------------------------------- which badges are done

static const size_t SEEN_SLOTS = 96;
static SeenBadge    seen[SEEN_SLOTS];
static portMUX_TYPE seenLock = portMUX_INITIALIZER_UNLOCKED;

static SeenBadge *findSeen(const uint8_t *addr) {
  for (size_t i = 0; i < SEEN_SLOTS; i++) {
    if (seen[i].used && memcmp(seen[i].addr, addr, 6) == 0) return &seen[i];
  }
  return nullptr;
}

// Called for every sighting of a badge. True if it should be flashed now.
// A finished badge stays "done" for as long as it keeps advertising.
static bool wantsFlashing(const uint8_t *addr) {
  bool want = true;
  uint32_t now = millis();
  portENTER_CRITICAL(&seenLock);
  SeenBadge *s = findSeen(addr);
  if (s) {
    if (now - s->lastSeen > REARM_AFTER_MS) {
      s->done = false;
      s->fails = 0;
    }
    s->lastSeen = now;
    want = !s->done && s->fails < MAX_ATTEMPTS;
  }
  portEXIT_CRITICAL(&seenLock);
  return want;
}

// Returns how many attempts are left for this badge (0 after success).
static uint8_t recordResult(const uint8_t *addr, bool ok) {
  uint32_t now = millis();
  portENTER_CRITICAL(&seenLock);
  SeenBadge *s = findSeen(addr);
  if (!s) {                                        // free slot, else the one unseen for longest
    s = &seen[0];
    for (size_t i = 0; i < SEEN_SLOTS; i++) {
      if (!seen[i].used) { s = &seen[i]; break; }
      if (now - seen[i].lastSeen > now - s->lastSeen) s = &seen[i];
    }
    memset(s, 0, sizeof(*s));
    memcpy(s->addr, addr, 6);
    s->used = true;
  }
  s->lastSeen = now;
  if (ok) s->done = true; else s->fails++;
  uint8_t left = (ok || s->fails >= MAX_ATTEMPTS) ? 0 : (uint8_t)(MAX_ATTEMPTS - s->fails);
  portEXIT_CRITICAL(&seenLock);
  return left;
}

static void forgetBadges() {
  portENTER_CRITICAL(&seenLock);
  memset(seen, 0, sizeof(seen));
  portEXIT_CRITICAL(&seenLock);
}

// ------------------------------------------------------- scan candidate

static volatile bool haveCandidate = false;
static uint8_t candAddr[6];
static char    candAddrText[20];
static char    candName[24];
static int     candRssi = 0;

// A badge that was skipped for being too far away; loop() reports it.
static volatile bool farPending = false;
static char farAddrText[20];
static int  farRssi = 0;

// Called from the scan callback (Bluetooth task) for a device that advertises
// the badge service. No espFace or Serial calls in here.
static bool acceptBadge(const uint8_t *addr, const char *addrText, int rssi, const char *name) {
  if (!wantsFlashing(addr)) return false;

  int limit = cfg.minRssi;
  if (limit > RSSI_ANY && rssi < limit) {
    if (!farPending) {
      strlcpy(farAddrText, addrText, sizeof(farAddrText));
      farRssi = rssi;
      farPending = true;
    }
    return false;
  }
  if (cfg.knownOnly && strcmp(name, "LSLED") != 0 && strncmp(name, "LED Badge", 9) != 0) return false;

  memcpy(candAddr, addr, 6);
  strlcpy(candAddrText, addrText, sizeof(candAddrText));
  strlcpy(candName, name[0] ? name : "no name", sizeof(candName));
  candRssi = rssi;
  return true;
}

#if ESP_ARDUINO_VERSION_MAJOR >= 4
// ------------------------------------------- Bluetooth, ESP32 core 4.x API

static BLEAdvertisedDevice     candDev;
static BLEClient               client;
static BLERemoteCharacteristic badgeChar;

static void onScanResult(const BLEAdvertisedDevice &dev) {
  if (haveCandidate || !dev.isAdvertisingService(SERVICE_UUID)) return;
  BTAddress a = dev.getAddress();
  if (!acceptBadge(a.data(), a.toString().c_str(), dev.getRSSI(), dev.getName().c_str())) return;
  candDev = dev;
  haveCandidate = true;                            // loop() stops the scan and connects
}

static bool bleSetup() {
  BTStatus st = BLE.begin("badge-flasher");
  if (!st) return false;
  BLEScan scan = BLE.getScan();
  scan.setActiveScan(true);                        // also fetch the badge name
  scan.setInterval(120);                           // listen half the time, the rest is for WiFi
  scan.setWindow(60);
  scan.onResult(onScanResult);
  return true;
}

// One scan pass. Returns as soon as a badge to flash is found.
static bool scanForBadge() {
  BLEScan scan = BLE.getScan();
  haveCandidate = false;
  if (!scan.start(SCAN_ROUND_MS)) {
    uiDelay(1000);
    return false;
  }
  while (scan.isScanning() && !haveCandidate) uiDelay(10);
  if (scan.isScanning()) scan.stop();
  scan.clearResults();
  return haveCandidate;
}

static bool bleConnect() {
  client = BLE.createClient();
  if (!client) {
    say(RED, "  could not create a BLE client");
    return false;
  }
  BTStatus st = client.connect(candDev, CONNECT_TIMEOUT_MS);
  if (!st) {
    say(RED, "  connect failed: %s", st.toString());
    return false;
  }
  st = client.discoverServices();
  if (!st) {
    say(RED, "  service discovery failed: %s", st.toString());
    return false;
  }
  BLERemoteService svc = client.getService(SERVICE_UUID);
  if (!svc) {
    say(RED, "  service FEE0 not found");
    return false;
  }
  badgeChar = svc.getCharacteristic(CHAR_UUID);
  if (!badgeChar) {
    say(RED, "  characteristic FEE1 not found");
    return false;
  }
  return true;
}

static bool bleConnected() {
  return client && client.isConnected();
}

static bool bleWrite(const uint8_t *packet) {
  BTStatus st = badgeChar.writeValue(packet, PACKET, true);   // write with response
  return st == BTStatus::OK;
}

static void bleDisconnect() {
  if (client && client.isConnected()) client.disconnect();
  badgeChar = BLERemoteCharacteristic();
  client    = BLEClient();
  candDev   = BLEAdvertisedDevice();
}

#else
// ------------------------------------- Bluetooth, ESP32 core 2.x / 3.x API

static BLEAdvertisedDevice     *candDev   = nullptr;
static BLEClient               *client    = nullptr;
static BLERemoteCharacteristic *badgeChar = nullptr;

namespace compat {
// writeValue() returns bool on newer cores and nothing on older ones.
template <typename C>
auto write(C *c, uint8_t *data, size_t len, int) -> decltype(bool(c->writeValue(data, len, true))) {
  return c->writeValue(data, len, true);
}
template <typename C>
bool write(C *c, uint8_t *data, size_t len, long) {
  c->writeValue(data, len, true);
  return true;
}
}  // namespace compat

class ScanCallbacks : public BLEAdvertisedDeviceCallbacks {
  void onResult(BLEAdvertisedDevice dev) override {
    if (haveCandidate || !dev.haveServiceUUID() || !dev.isAdvertisingService(SERVICE_UUID)) return;
    BLEAddress a = dev.getAddress();
    if (!acceptBadge((const uint8_t *)a.getNative(), a.toString().c_str(), dev.getRSSI(), dev.getName().c_str())) return;
    delete candDev;
    candDev = new BLEAdvertisedDevice(dev);
    haveCandidate = true;                          // loop() stops the scan and connects
  }
};

static volatile bool scanDone = false;
static void onScanDone(BLEScanResults) {
  scanDone = true;
}

static bool bleSetup() {
  BLEDevice::init("badge-flasher");
  BLEScan *scan = BLEDevice::getScan();
  scan->setAdvertisedDeviceCallbacks(new ScanCallbacks());
  scan->setActiveScan(true);                       // also fetch the badge name
  scan->setInterval(120);                          // listen half the time, the rest is for WiFi
  scan->setWindow(60);
  client = BLEDevice::createClient();
  return client != nullptr;
}

// One scan pass. Returns as soon as a badge to flash is found.
static bool scanForBadge() {
  BLEScan *scan = BLEDevice::getScan();
  haveCandidate = false;
  scanDone = false;
  if (!scan->start(SCAN_ROUND_MS / 1000, onScanDone, false)) {
    uiDelay(1000);
    return false;
  }
  uint32_t started = millis();
  while (!scanDone && !haveCandidate && millis() - started < SCAN_ROUND_MS + 2000) uiDelay(10);
  if (!scanDone) scan->stop();
  return haveCandidate;
}

static bool bleConnect() {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  bool ok = client->connect(candDev->getAddress(), candDev->getAddressType(), CONNECT_TIMEOUT_MS);
#else
  bool ok = client->connect(candDev);
#endif
  if (!ok) {
    say(RED, "  connect failed");
    return false;
  }
  client->getServices();                           // rediscover: the client is reused for every badge
  BLERemoteService *svc = client->getService(SERVICE_UUID);
  if (!svc) {
    say(RED, "  service FEE0 not found");
    return false;
  }
  badgeChar = svc->getCharacteristic(CHAR_UUID);
  if (!badgeChar) {
    say(RED, "  characteristic FEE1 not found");
    return false;
  }
  return true;
}

static bool bleConnected() {
  return client->isConnected();
}

// Note: early 3.x cores give no write result, so there only a lost
// connection counts as a failure.
static bool bleWrite(const uint8_t *packet) {
  bool ok = compat::write(badgeChar, (uint8_t *)packet, PACKET, 0);   // write with response
  return ok && client->isConnected();
}

static void bleDisconnect() {
  badgeChar = nullptr;
  if (client->isConnected()) client->disconnect();
  for (int i = 0; i < 100 && client->isConnected(); i++) uiDelay(20);
}

#endif

// ------------------------------------------------------------ transfer

static bool sendFrame() {
  stampTime();
  uiDelay(300);                                    // let the link settle

  const size_t packets        = frameLen / PACKET;
  const size_t lastDataPacket = (payloadLen - 1) / PACKET;

  for (size_t i = 0; i < packets; i++) {
    bool ok = false;
    for (int attempt = 0; attempt < 3 && !ok && bleConnected(); attempt++) {
      if (attempt > 0) uiDelay(200);
      ok = bleWrite(frame + i * PACKET);
    }
    if (!ok) {
      // The badge has the whole message once packet lastDataPacket arrived.
      // Some firmware settings restart it right then, before it confirms.
      if (i > lastDataPacket) return true;
      if (i == lastDataPacket && !bleConnected()) return true;
      say(RED, "  write failed at packet %u of %u%s", (unsigned)(i + 1), (unsigned)packets,
          i == 0 ? " (is BLE security / a PIN switched on in the badge menu?)" : "");
      return false;
    }
    uiDelay(PACKET_DELAY_MS);
  }
  return true;
}

// ------------------------------------------------------- espFace panel

static const char *const MODE_NAMES[] = {"Scroll left", "Scroll right", "Scroll up", "Scroll down", "Fixed",
                                         "Animation",   "Snowflake",    "Picture",   "Laser"};

static void buildPanel() {
  Ui &ui = face.ui();

  ui.page("status", "Status");
  ui.label("state", "State").value("Starting");
  ui.label("count", "Badges flashed").value(0);
  ui.label("last", "Last badge").value("-");
  ui.sw("run", "Flashing").labels("ON", "PAUSED").value(true).onChange([](bool on) {
    cfg.enabled = on;
  });
  ui.log("log", "Log", 200, 10);

  // Saved settings are restored by espFace, which then calls onChange once.
  ui.page("settings", "Settings").icon("settings");
  ui.text("msg", "Message", (int)MAX_CHARS)
    .regex("^[ -~]*$")
    .hint("Plain ASCII letters, digits and punctuation")
    .value(DEFAULT_MESSAGE)
    .onChange([](const char *text) {
      portENTER_CRITICAL(&cfgLock);
      strlcpy(cfg.message, text ? text : "", sizeof(cfg.message));
      portEXIT_CRITICAL(&cfgLock);
      cfgChanged = true;
    })
    .persist();
  ui.slider("speed", "Speed", 1, 8, 1)
    .value((int)DEFAULT_SPEED)
    .onChange([](float v) {
      cfg.speed = (uint8_t)constrain((int)(v + 0.5f), 1, 8);
      cfgChanged = true;
    })
    .persist();
  ui.select("mode", "Animation", {MODE_NAMES[0], MODE_NAMES[1], MODE_NAMES[2], MODE_NAMES[3], MODE_NAMES[4],
                                  MODE_NAMES[5], MODE_NAMES[6], MODE_NAMES[7], MODE_NAMES[8]})
    .value((int)DEFAULT_MODE)
    .onChange([](int index) {
      cfg.mode = (uint8_t)constrain(index, 0, 8);
      cfgChanged = true;
    })
    .persist();
  ui.sw("flash", "Blink")
    .value(false)
    .onChange([](bool on) {
      cfg.flash = on;
      cfgChanged = true;
    })
    .persist();
  ui.sw("marquee", "Moving border")
    .value(false)
    .onChange([](bool on) {
      cfg.marquee = on;
      cfgChanged = true;
    })
    .persist();
  ui.slider("rssi", "Weakest signal to accept", RSSI_ANY, -40, 1, "dBm")
    .hint("-100 = any distance")
    .value(DEFAULT_MIN_RSSI)
    .onChange([](float v) {
      cfg.minRssi = (int)(v - 0.5f);
    })
    .persist();
  ui.sw("known", "Only LSLED / LED Badge Magic names")
    .value(false)
    .onChange([](bool on) {
      cfg.knownOnly = on;
    })
    .persist();
  ui.button("again", "Flash badges again")
    .hint("Forget which badges are already done")
    .onClick([]() {
      forgetAll = true;
    });
}

// ---------------------------------------------------------------- main

static uint32_t flashedCount = 0;

void setup() {
  Serial.begin(115200);
  delay(300);
  xTaskCreate(ledTask, "led", 3072, nullptr, 1, nullptr);

  strlcpy(cfg.message, DEFAULT_MESSAGE, sizeof(cfg.message));
  cfg.speed     = DEFAULT_SPEED;
  cfg.mode      = DEFAULT_MODE;
  cfg.flash     = false;
  cfg.marquee   = false;
  cfg.minRssi   = DEFAULT_MIN_RSSI;
  cfg.knownOnly = false;
  cfg.enabled   = true;

  face.logTo(nullptr);                             // Serial carries the panel, keep log lines off it
  face.serial(Serial);
  face.begin("All the badges");
  if (UI_PIN[0]) face.setPin(UI_PIN);
  face.wifi().startAp(HOTSPOT_SSID[0] ? HOTSPOT_SSID : nullptr, HOTSPOT_PASS);   // hotspot only, never joins a WiFi
  buildPanel();

  WiFi.setSleep(true);                             // WiFi modem sleep must stay on while Bluetooth is in use
  if (!bleSetup()) {
    say(RED, "Bluetooth init failed, restarting");
    uiDelay(5000);
    ESP.restart();
  }

  Config c = readConfig();
  cfgChanged = false;
  say(nullptr, "Ready. Message \"%s\", speed %u, %s", c.message, (unsigned)c.speed, MODE_NAMES[c.mode]);
  say(nullptr, "Put the badges into Bluetooth mode.");
}

void loop() {
  if (forgetAll) {
    forgetAll = false;
    forgetBadges();
    say(nullptr, "Forgot all badges, they will be flashed again");
  }
  if (cfgChanged) {
    cfgChanged = false;
    Config c = readConfig();
    say(nullptr, "Settings: \"%s\", speed %u, %s%s%s", c.message, (unsigned)c.speed, MODE_NAMES[c.mode],
        c.flash ? ", blink" : "", c.marquee ? ", border" : "");
  }

  if (!cfg.enabled) {
    setState("Paused");
    ledMode = LED_OFF;
    uiDelay(200);
    return;
  }
  if (readConfig().message[0] == '\0') {
    setState("Message is empty");
    ledMode = LED_OFF;
    uiDelay(200);
    return;
  }

  setState("Scanning");
  ledMode = LED_SEARCH;
  bool found = scanForBadge();

  if (farPending) {
    static uint32_t lastNote = 0;
    if (lastNote == 0 || millis() - lastNote > 60000) {   // at most one such line a minute
      lastNote = millis();
      say(nullptr, "Badge %s is too far away (RSSI %d)", farAddrText, farRssi);
    }
    farPending = false;
  }
  if (!found || !cfg.enabled) return;

  Config c = readConfig();
  if (c.message[0] == '\0') return;
  buildFrame(c);

  setState("Flashing");
  ledMode = LED_FLASH;
  say(nullptr, "Badge %s (%s, RSSI %d): flashing", candAddrText, candName, candRssi);
  bool ok = bleConnect() && sendFrame();
  if (ok) uiDelay(300);
  bleDisconnect();
  ledMode = LED_SEARCH;

  uint8_t left = recordResult(candAddr, ok);
  char last[48];
  if (ok) {
    flashedCount++;
    face.set("count", (int)flashedCount);
    snprintf(last, sizeof(last), "%s done", candAddrText);
    say(GREEN, "  done, %lu badge(s) flashed so far", (unsigned long)flashedCount);
  } else if (left > 0) {
    snprintf(last, sizeof(last), "%s failed, retrying", candAddrText);
    say(RED, "  failed, %u more attempt(s)", (unsigned)left);
  } else {
    snprintf(last, sizeof(last), "%s failed", candAddrText);
    say(RED, "  failed, leaving this one alone until it has been out of Bluetooth mode for a while");
  }
  face.set("last", last);

  if (ESP.getFreeHeap() < 15000) {                 // safety net for very long sessions
    say(RED, "Low on memory, restarting");
    uiDelay(500);
    ESP.restart();
  }
}