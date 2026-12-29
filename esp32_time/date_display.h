// Second round 240x240 display (GC9A01): the day, date and month, in white on black.
// It shares all its data wires with the second-hand display (display.h), except CS.
// Wiring: VCC 3V3, GND GND, SCL/CLK 18, SDA/DIN 23, DC 16, RST 4 - all shared - and CS 25.
//         BL not connected: the display keeps its own backlight on.
// Goes black together with the second hand: disp 0, words and patterns. Only redrawn when
// the date changes or it comes back from black, so it doesn't slow the second hand down.
// Without this display connected nothing changes: the ESP32 just sends to nobody.
#pragma once
#include <time.h>
#include "display.h"
#include "datefont.h"               // the lettering, made by date/date_font.py

const int DATE_CS_PIN = 25;
const bool DATE_TURN_180 = false;    // true = the top of the picture is opposite the connector, false = at the connector

// Middle of each line, in pixels from the top (120 = middle of the display)
const int DATE_WEEKDAY_Y = 55;
const int DATE_DAY_Y = 120;
const int DATE_MONTH_Y = 185;

const char *const WEEKDAYS[7] = { "SUNDAY", "MONDAY", "TUESDAY", "WEDNESDAY", "THURSDAY", "FRIDAY", "SATURDAY" };
const char *const MONTHS[12] = { "JANUARY", "FEBRUARY", "MARCH", "APRIL", "MAY", "JUNE", "JULY",
                                 "AUGUST", "SEPTEMBER", "OCTOBER", "NOVEMBER", "DECEMBER" };

Adafruit_GC9A01A dateTft(&SPI, DISP_DC_PIN, DATE_CS_PIN, -1);   // -1: tft.begin() resets both

const Glyph *findGlyph(const DateFont &font, char c) {
  for (int i = 0; i < font.count; i++) if (font.glyphs[i].c == c) return &font.glyphs[i];
  return nullptr;
}

// Adds the part of a centred text that is on screen row y to row (brightness 0-15 per pixel)
void textRow(uint8_t *row, int y, const DateFont &font, const char *text, int middle) {
  int line = y - (middle - font.height / 2);
  if (line < 0 || line >= font.height) return;
  int width = 0;
  for (const char *p = text; *p; p++) {
    const Glyph *g = findGlyph(font, *p);
    if (g) width += g->advance;
  }
  int x = (SIZE - width) / 2;
  for (const char *p = text; *p; p++) {
    const Glyph *g = findGlyph(font, *p);
    if (!g) continue;
    const uint8_t *bits = font.bits + g->start + line * ((g->width + 1) / 2);
    for (int i = 0; i < g->width; i++) {
      int v = i % 2 ? bits[i / 2] & 15 : bits[i / 2] >> 4;
      int at = x + g->left + i;
      if (at >= 0 && at < SIZE && v > row[at]) row[at] = v;
    }
    x += g->advance;
  }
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
    textRow(row, y, NAME_FONT, WEEKDAYS[t.tm_wday], DATE_WEEKDAY_Y);
    textRow(row, y, DAY_FONT, day, DATE_DAY_Y);
    textRow(row, y, NAME_FONT, MONTHS[t.tm_mon], DATE_MONTH_Y);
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

// Called often, with the same values as updateDisplay()
void updateDateDisplay(bool show, bool synced) {
  static int shown = 0;             // date on the display as yyyymmdd, 0 = black
  int want = 0;
  struct tm t;
  if (show && synced && dispPercent > 0) {
    time_t now = time(nullptr);
    localtime_r(&now, &t);
    want = (t.tm_year + 1900) * 10000 + (t.tm_mon + 1) * 100 + t.tm_mday;
  }
  if (want == shown) return;
  if (want) drawDate(t);
  else dateTft.fillScreen(0);
  shown = want;
}
