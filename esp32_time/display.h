// Round 240x240 display (GC9A01 driver): a second hand sweeping with the real time.
// Used by esp32_time.ino. The drawing is as in round_display_test (apart from the hand's
// shape), which is the sketch to use if the display ever needs testing on its own (colours, wiring).
//
// Library: Adafruit GC9A01A (needs Adafruit GFX and BusIO).
// Wiring: VCC 3V3, GND GND, SCL/CLK 18, SDA/DIN 23, CS 17, DC 16, RST 4, BL 19.
//         (SCL and SDA on the display are SPI - never connect them to the Megas' I2C.)
// 2026-12-24: dimming does not work yet, only disp 0 (black) and full brightness. SPI takes
// pin 19 (its MISO), so BL is not driven. SPI.begin(18, -1, 23, -1) before ledcAttach was
// tried to free it, and the display stayed black - reason not found.
// Without a display connected nothing changes: the ESP32 just sends to nobody.
#pragma once
#include <SPI.h>
#include <sys/time.h>
#include <Adafruit_GFX.h>
#include <Adafruit_GC9A01A.h>

// ================= SETTINGS =================
const int DISP_CS_PIN = 17;  // ORANGE
const int DISP_DC_PIN = 16;  // WHITE
const int DISP_RST_PIN = 4;  // PURPLE
const int DISP_BL_PIN = 19;  // BROWN
const uint32_t SPI_HZ = 40000000;   // try 20000000 if the picture has errors

const bool TURN_180 = true;         // true = 60 is opposite the connector, false = at the connector

const int SIZE = 240;
const float CENTRE = 119.5;         // the middle is between pixels 119 and 120

const float HAND_LENGTH = 115;      // pixels from the centre
const float HAND_TAIL = 0;         // the short end past the centre
const float HAND_WIDTH = 20;
const float HUB_RADIUS = 10;
const float SHAFT_DIAMETER = 5;     // black dot in the middle of the hub, like the motor's shaft (0 = none)
const uint8_t HAND_RGB[3] = { 255, 255, 255 };   // white

const unsigned long FRAME_MS = 25;  // a new picture every 25 ms = 40 a second

Adafruit_GC9A01A tft(&SPI, DISP_DC_PIN, DISP_CS_PIN, DISP_RST_PIN);
uint8_t *face = nullptr;            // the marks round the edge, one brightness byte per pixel

// ================= DRAWING =================
// How much of a pixel (0-1) is covered by a line from 'from' to 'to' pixels out from
// the centre, in direction (dx, dy). Partly covered edge pixels are drawn grey, so
// the hand has smooth edges and moves smoothly between pixels.
float lineCover(float px, float py, float dx, float dy, float from, float to, float width) {
  float along = constrain(px * dx + py * dy, from, to);
  float ex = px - dx * along;
  float ey = py - dy * along;
  float d2 = ex * ex + ey * ey;
  float edge = width / 2 + 0.5;
  if (d2 >= edge * edge) return 0;
  return min(1.0f, edge - sqrtf(d2));
}

// The hand: round at the hub end, cut off square at HAND_LENGTH
float handCover(float px, float py, float dx, float dy) {
  float along = px * dx + py * dy;
  if (along < HAND_LENGTH - HAND_WIDTH) return lineCover(px, py, dx, dy, -HAND_TAIL, HAND_LENGTH, HAND_WIDTH);
  float side = constrain(HAND_WIDTH / 2 + 0.5f - fabsf(px * dy - py * dx), 0.0f, 1.0f);
  float end = constrain(HAND_LENGTH + 0.5f - along, 0.0f, 1.0f);
  return side * end;
}

bool graticule = true;              // grat on / grat off: the marks round the edge

// 60 marks, every fifth one longer and brighter
void makeFace() {
  memset(face, 0, SIZE * SIZE);
  if (!graticule) return;           // plain black face
  for (int i = 0; i < 60; i++) {
    bool big = i % 5 == 0;
    float a = i * TWO_PI / 60;
    float dx = sinf(a), dy = -cosf(a);
    float from = big ? 104 : 111, to = 116, width = big ? 3 : 1.5;
    int bright = big ? 200 : 90;
    int x0 = CENTRE + min(dx * from, dx * to) - 3, x1 = CENTRE + max(dx * from, dx * to) + 4;
    int y0 = CENTRE + min(dy * from, dy * to) - 3, y1 = CENTRE + max(dy * from, dy * to) + 4;
    for (int y = max(y0, 0); y <= min(y1, SIZE - 1); y++) {
      for (int x = max(x0, 0); x <= min(x1, SIZE - 1); x++) {
        int v = bright * lineCover(x - CENTRE, y - CENTRE, dx, dy, from, to, width);
        if (v > face[y * SIZE + x]) face[y * SIZE + x] = v;
      }
    }
  }
}

// Sends one rectangle of the picture: the face with the hand on top
void drawArea(int x0, int y0, int x1, int y1, float dx, float dy) {
  static uint16_t row[SIZE];
  tft.startWrite();
  tft.setAddrWindow(x0, y0, x1 - x0 + 1, y1 - y0 + 1);
  for (int y = y0; y <= y1; y++) {
    float py = y - CENTRE;
    for (int x = x0; x <= x1; x++) {
      float px = x - CENTRE;
      float cover = handCover(px, py, dx, dy);
      if (cover < 1 && fabsf(px) <= HUB_RADIUS + 1 && fabsf(py) <= HUB_RADIUS + 1)
        cover = max(cover, lineCover(px, py, dx, dy, 0, 0, HUB_RADIUS * 2));
      if (SHAFT_DIAMETER > 0)       // + 0.5 so that a 2-pixel dot is solid black
        cover *= 1 - lineCover(px, py, dx, dy, 0, 0, SHAFT_DIAMETER + 0.5);
      int f = face[y * SIZE + x];
      int r = f, g = f, b = f;
      if (cover > 0) {
        r += (HAND_RGB[0] - f) * cover;
        g += (HAND_RGB[1] - f) * cover;
        b += (HAND_RGB[2] - f) * cover;
      }
      row[x - x0] = tft.color565(r, g, b);
    }
    tft.writePixels(row, x1 - x0 + 1);
  }
  tft.endWrite();
}

// Draws the hand at seconds (0-60, with fractions). Only the part of the screen that
// the hand is leaving or entering is sent, so there's no flicker.
int oldX0, oldY0, oldX1, oldY1;
bool wholeScreen = true;            // draw everything next time
void drawHand(float seconds) {
  float a = (seconds + (TURN_180 ? 30 : 0)) * TWO_PI / 60;   // the marks look the same either way up
  float dx = sinf(a), dy = -cosf(a);
  const float m = max(HUB_RADIUS, HAND_WIDTH / 2) + 2;   // room for the hand's width and the hub
  int x0 = max(0, (int)(CENTRE + min(dx * HAND_LENGTH, -dx * HAND_TAIL) - m));
  int x1 = min(SIZE - 1, (int)(CENTRE + max(dx * HAND_LENGTH, -dx * HAND_TAIL) + m));
  int y0 = max(0, (int)(CENTRE + min(dy * HAND_LENGTH, -dy * HAND_TAIL) - m));
  int y1 = min(SIZE - 1, (int)(CENTRE + max(dy * HAND_LENGTH, -dy * HAND_TAIL) + m));
  if (wholeScreen) drawArea(0, 0, SIZE - 1, SIZE - 1, dx, dy);
  else drawArea(min(x0, oldX0), min(y0, oldY0), max(x1, oldX1), max(y1, oldY1), dx, dy);
  wholeScreen = false;
  oldX0 = x0; oldY0 = y0; oldX1 = x1; oldY1 = y1;
}

// ================= USED BY THE CLOCK =================
int dispPercent = 100;              // backlight, 0 = display off

void setBacklight(int percent) {
  ledcWrite(DISP_BL_PIN, 4095L * percent * percent / 10000);
}

// Shows or hides the marks straight away
void setGraticule(bool on) {
  graticule = on;
  if (!face) return;
  makeFace();
  wholeScreen = true;
}

void startDisplay(int percent, bool marks) {
  dispPercent = percent;
  graticule = marks;
  ledcAttach(DISP_BL_PIN, 5000, 12);
  setBacklight(0);                  // dark until there's something to show
  face = (uint8_t *)malloc(SIZE * SIZE);
  if (!face) {
    Serial.println("Not enough memory for the round display - the clock runs without it");
    return;
  }
  makeFace();
  tft.begin(SPI_HZ);
  tft.fillScreen(0);
}

// Called often. show = false: black (words, patterns). synced = false: the marks only,
// no hand, because the real second isn't known yet.
void updateDisplay(bool show, bool synced) {
  static unsigned long lastFrame = 0;
  static int lastState = 0;         // 0 = black, 1 = marks only, 2 = with the hand
  static int lastPercent = -1;
  if (!face || millis() - lastFrame < FRAME_MS) return;
  lastFrame = millis();

  int state = !show || dispPercent == 0 ? 0 : synced ? 2 : 1;
  if (state != lastState) wholeScreen = true;
  if (state == 0) {
    if (lastState != 0) {
      setBacklight(0);
      tft.fillScreen(0);
      lastPercent = -1;
    }
  } else if (state == 1) {
    if (wholeScreen) {
      wholeScreen = false;
      static uint16_t row[SIZE];
      tft.startWrite();
      tft.setAddrWindow(0, 0, SIZE, SIZE);
      for (int y = 0; y < SIZE; y++) {
        for (int x = 0; x < SIZE; x++) {
          uint8_t f = face[y * SIZE + x];
          row[x] = tft.color565(f, f, f);
        }
        tft.writePixels(row, SIZE);
      }
      tft.endWrite();
    }
  } else {
    struct timeval tv;
    gettimeofday(&tv, nullptr);
    drawHand(tv.tv_sec % 60 + tv.tv_usec / 1000000.0);
  }
  if (state != 0 && dispPercent != lastPercent) {   // after drawing, so nothing old lights up
    setBacklight(dispPercent);
    lastPercent = dispPercent;
  }
  lastState = state;
}
