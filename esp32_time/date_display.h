// Second round 240x240 display (GC9A01): the day, date and month, in white on black.
// It shares all its data wires with the second-hand display (display.h), except CS.
// Wiring: VCC 3V3, GND GND, SCL/CLK 18, SDA/DIN 23, DC 16, RST 4 - all shared - and CS 26.
//         BL not connected: the display keeps its own backlight on.
// While a repeating pattern is set (p wave 10 20), its name, how often and how long are shown in
// small grey letters under the month, and the day is a little smaller to make room.
// Goes black together with the second hand: disp 0, words and patterns. Only redrawn when
// the date or the repeating pattern changes or it comes back from black, so it doesn't slow the second hand down.
// Without this display connected nothing changes: the ESP32 just sends to nobody.
#pragma once
#include <time.h>
#include "display.h"
#include "datefont.h"               // the lettering, made by date/date_font.py

const int DATE_CS_PIN = 26;
const bool DATE_TURN_180 = true;     // true = the top of the picture is opposite the connector, false = at the connector

// Middle of each line, in pixels from the top (120 = middle of the display)
const int DATE_WEEKDAY_Y = 55;
const int DATE_DAY_Y = 120;
const int DATE_MONTH_Y = 185;
// The same while the pattern lines are showing
const int DATE2_WEEKDAY_Y = 52;
const int DATE2_DAY_Y = 108;
const int DATE2_MONTH_Y = 163;
const int DATE2_NAME_Y = 188;       // WAVE
const int DATE2_TIMES_Y = 207;      // 10 MIN . 20 S
const int DATE2_GREY = 9;           // brightness of the pattern lines, 1-15 (15 = white like the date)

const char *const WEEKDAYS[7] = { "SUNDAY", "MONDAY", "TUESDAY", "WEDNESDAY", "THURSDAY", "FRIDAY", "SATURDAY" };
const char *const MONTHS[12] = { "JANUARY", "FEBRUARY", "MARCH", "APRIL", "MAY", "JUNE", "JULY",
                                 "AUGUST", "SEPTEMBER", "OCTOBER", "NOVEMBER", "DECEMBER" };

Adafruit_GC9A01A dateTft(&SPI, DISP_DC_PIN, DATE_CS_PIN, -1);   // -1: tft.begin() resets both

const Glyph *findGlyph(const DateFont &font, char c) {
  for (int i = 0; i < font.count; i++) if (font.glyphs[i].c == c) return &font.glyphs[i];
  return nullptr;
}

int textWidth(const DateFont &font, const char *text) {
  int width = 0;
  for (const char *p = text; *p; p++) {
    const Glyph *g = findGlyph(font, *p);
    if (g) width += g->advance;
  }
  return width;
}

// Adds the part of a centred text that is on screen row y to row (brightness 0-15 per pixel)
void textRow(uint8_t *row, int y, const DateFont &font, const char *text, int middle, int bright = 15) {
  int line = y - (middle - font.height / 2);
  if (line < 0 || line >= font.height) return;
  int width = textWidth(font, text);
  int x = (SIZE - width) / 2;
  for (const char *p = text; *p; p++) {
    const Glyph *g = findGlyph(font, *p);
    if (!g) continue;
    const uint8_t *bits = font.bits + g->start + line * ((g->width + 1) / 2);
    for (int i = 0; i < g->width; i++) {
      int v = i % 2 ? bits[i / 2] & 15 : bits[i / 2] >> 4;
      v = v * bright / 15;
      int at = x + g->left + i;
      if (at >= 0 && at < SIZE && v > row[at]) row[at] = v;
    }
    x += g->advance;
  }
}

int dateShown = 0;                  // date on the display as yyyymmdd, 0 = black, -1 = draw it again
char patternName[24] = "";          // the pattern lines, "" = none
char patternTimes[32] = "";

// The repeating pattern to show under the date; minutes 0 = none
void setDatePattern(const char *name, int minutes, int seconds) {
  patternName[0] = patternTimes[0] = 0;
  if (minutes) {
    snprintf(patternName, sizeof(patternName), "%s", name);
    for (char *p = patternName; *p; p++) *p = *p == '_' ? ' ' : toupper(*p);
    while (textWidth(SMALL_FONT, patternName) > 170) patternName[strlen(patternName) - 1] = 0;   // has to fit the round glass
    snprintf(patternTimes, sizeof(patternTimes), "%d MIN * %d S", minutes, seconds);   // * = middle dot
  }
  dateShown = -1;
}

void drawDate(const struct tm &t) {
  static uint16_t pixels[SIZE];
  uint8_t row[SIZE];
  char day[4];
  snprintf(day, sizeof(day), "%d", t.tm_mday % 100);
  dateTft.startWrite();
  dateTft.setAddrWindow(0, 0, SIZE, SIZE);
  for (int y = 0; y < SIZE; y++) {
    memset(row, 0, sizeof(row));
    if (patternTimes[0]) {
      textRow(row, y, NAME_FONT, WEEKDAYS[t.tm_wday], DATE2_WEEKDAY_Y);
      textRow(row, y, DAY2_FONT, day, DATE2_DAY_Y);
      textRow(row, y, NAME_FONT, MONTHS[t.tm_mon], DATE2_MONTH_Y);
      textRow(row, y, SMALL_FONT, patternName, DATE2_NAME_Y, DATE2_GREY);
      textRow(row, y, SMALL_FONT, patternTimes, DATE2_TIMES_Y, DATE2_GREY);
    } else {
      textRow(row, y, NAME_FONT, WEEKDAYS[t.tm_wday], DATE_WEEKDAY_Y);
      textRow(row, y, DAY_FONT, day, DATE_DAY_Y);
      textRow(row, y, NAME_FONT, MONTHS[t.tm_mon], DATE_MONTH_Y);
    }
    for (int x = 0; x < SIZE; x++)
      pixels[x] = dateTft.color565(row[x] * 17, row[x] * 17, row[x] * 17);
    dateTft.writePixels(pixels, SIZE);
  }
  dateTft.endWrite();
}

// Before startDisplay(): keeps this display from listening while the other one is set up
void holdDateDisplay() {
  pinMode(DATE_CS_PIN, OUTPUT);
  digitalWrite(DATE_CS_PIN, HIGH);
}

// After startDisplay(), which resets both displays
void startDateDisplay() {
  dateTft.begin(SPI_HZ);
  dateTft.setRotation(DATE_TURN_180 ? 2 : 0);   // 2 = turned 180 deg
  dateTft.fillScreen(0);
}

// ================= DISPLAY TEST (disp test) =================
// Every pin below in turn: sets up whatever display has its CS there and writes the pin's number
// on it, on a coloured background. So each display shows which pin its CS is really on.
// 17 = red, 25 = green, 26 = blue, 27 = purple. The SPI is slow (4 MHz), so long wires can't
// spoil it. Afterwards both displays are set up again, also one that was plugged in late.
const int TEST_CS_PINS[] = { 17, 25, 26, 27 };
const uint16_t TEST_COLOURS[] = { 0xC000, 0x0500, 0x001F, 0x8010 };
const unsigned long TEST_MS = 20000;
unsigned long displayTestMs = 0;    // when the test was drawn, 0 = not testing

void startDisplayTest() {
  for (int pin : TEST_CS_PINS) {    // nobody listens until it's their turn
    pinMode(pin, OUTPUT);
    digitalWrite(pin, HIGH);
  }
  pinMode(DISP_RST_PIN, OUTPUT);    // reset both
  digitalWrite(DISP_RST_PIN, LOW);
  delay(50);
  digitalWrite(DISP_RST_PIN, HIGH);
  delay(200);
  for (int i = 0; i < 4; i++) {
    Adafruit_GC9A01A t(&SPI, DISP_DC_PIN, TEST_CS_PINS[i], -1);
    t.begin(4000000);
    t.fillScreen(TEST_COLOURS[i]);
    t.setTextColor(0xFFFF);
    t.setTextSize(10);              // 60 x 80 pixels a digit
    t.setCursor(65, 85);
    t.print(TEST_CS_PINS[i]);
  }
  displayTestMs = millis();
}

// true while the test is showing. Sets the displays up again at the end.
bool displayTestRunning() {
  if (!displayTestMs) return false;
  if (millis() - displayTestMs < TEST_MS) return true;
  displayTestMs = 0;
  for (int pin : TEST_CS_PINS) if (pin != DISP_CS_PIN && pin != DATE_CS_PIN) pinMode(pin, INPUT);
  tft.begin(SPI_HZ);                // resets both
  tft.fillScreen(0);
  startDateDisplay();
  wholeScreen = true;
  dateShown = 0;
  Serial.println("Display test finished");
  return false;
}

// Called often, with the same values as updateDisplay()
void updateDateDisplay(bool show, bool synced) {
  int want = 0;
  struct tm t;
  if (show && synced && dispPercent > 0) {
    time_t now = time(nullptr);
    localtime_r(&now, &t);
    want = (t.tm_year + 1900) * 10000 + (t.tm_mon + 1) * 100 + t.tm_mday;
  }
  if (want == dateShown) return;
  if (want) drawDate(t);
  else dateTft.fillScreen(0);
  dateShown = want;
}
