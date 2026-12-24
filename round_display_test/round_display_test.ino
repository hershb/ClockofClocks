// Test for a 240x240 round display (GC9A01 driver) on the SparkFun ESP32 Thing:
// a white second hand sweeping smoothly round a black face. Stand-alone: no WiFi, no
// Megas - the hand starts at the top at power-up and is NOT the real second yet.
//
// Library: Adafruit GC9A01A (needs Adafruit GFX and BusIO).
//
// Wiring (3.3 V display, no level shifter; keep the wires short, under ~15 cm):
//   VCC -> 3V3      GND -> GND
//   SCL / SCK / CLK  -> 18 blue      (SPI clock - NOT I2C, whatever the label says)
//   SDA / MOSI / DIN -> 23 yellow    (SPI data  - NOT I2C)
//   CS  -> 17       DC  -> 16      RST -> 4
//   BL  -> 19       (backlight; leave out if the display has no BL pin)
//
// At power-up the whole screen goes red, green, blue, white, then the hand starts.
//
// Commands (115200 baud, line ending "Newline"):
//   c        colour test again (red, green, blue, white)
//   b 30     backlight 0-100 % (only with BL connected)
// Every 5 s it prints the number of pictures per second.
//
// Nothing on the screen: CS, DC and RST wires, then 3V3 / GND. Speckles or wrong
// pixels: shorter wires, or a lower SPI_HZ. Red and blue swapped is only a setting.

#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_GC9A01A.h>

// ================= SETTINGS =================
const int CS_PIN = 17;  // ORANGE
const int DC_PIN = 16;  // WHITE
const int RST_PIN = 4;  // PURPLE
const int BL_PIN = 19;  // BROWN
const uint32_t SPI_HZ = 40000000;   // try 20000000 if the picture has errors

const int SIZE = 240;
const float CENTRE = 119.5;         // the middle is between pixels 119 and 120

const float HAND_LENGTH = 100;      // pixels from the centre
const float HAND_TAIL = 22;         // the short end past the centre
const float HAND_WIDTH = 4;
const float HUB_RADIUS = 6;
const uint8_t HAND_RGB[3] = { 255, 255, 255 };   // white

const unsigned long FRAME_MS = 25;  // a new picture every 25 ms = 40 a second

Adafruit_GC9A01A tft(&SPI, DC_PIN, CS_PIN, RST_PIN);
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

// 60 marks, every fifth one longer and brighter
void makeFace() {
  memset(face, 0, SIZE * SIZE);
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
      float cover = lineCover(px, py, dx, dy, -HAND_TAIL, HAND_LENGTH, HAND_WIDTH);
      if (cover < 1 && fabsf(px) <= HUB_RADIUS + 1 && fabsf(py) <= HUB_RADIUS + 1)
        cover = max(cover, lineCover(px, py, dx, dy, 0, 0, HUB_RADIUS * 2));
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
  float a = seconds * TWO_PI / 60;
  float dx = sinf(a), dy = -cosf(a);
  const float m = HUB_RADIUS + 2;   // room for the hand's width and the hub
  int x0 = max(0, (int)(CENTRE + min(dx * HAND_LENGTH, -dx * HAND_TAIL) - m));
  int x1 = min(SIZE - 1, (int)(CENTRE + max(dx * HAND_LENGTH, -dx * HAND_TAIL) + m));
  int y0 = max(0, (int)(CENTRE + min(dy * HAND_LENGTH, -dy * HAND_TAIL) - m));
  int y1 = min(SIZE - 1, (int)(CENTRE + max(dy * HAND_LENGTH, -dy * HAND_TAIL) + m));
  if (wholeScreen) drawArea(0, 0, SIZE - 1, SIZE - 1, dx, dy);
  else drawArea(min(x0, oldX0), min(y0, oldY0), max(x1, oldX1), max(y1, oldY1), dx, dy);
  wholeScreen = false;
  oldX0 = x0; oldY0 = y0; oldX1 = x1; oldY1 = y1;
}

void colourTest() {
  const uint16_t colours[] = { 0xF800, 0x07E0, 0x001F, 0xFFFF };
  const char *const names[] = { "red", "green", "blue", "white" };
  for (int i = 0; i < 4; i++) {
    Serial.printf("Screen should be %s\n", names[i]);
    tft.fillScreen(colours[i]);
    delay(700);
  }
  wholeScreen = true;
}

// ================= SETUP / LOOP =================
void setBacklight(int percent) {
  percent = constrain(percent, 0, 100);
  ledcWrite(BL_PIN, 4095L * percent * percent / 10000);
  Serial.printf("Backlight %d %%\n", percent);
}

void setup() {
  Serial.begin(115200);
  Serial.println("Round display test");
  face = (uint8_t *)malloc(SIZE * SIZE);
  if (!face) {
    Serial.println("Not enough memory for the face - stopped");
    while (true) delay(1000);
  }
  makeFace();
  ledcAttach(BL_PIN, 5000, 12);
  setBacklight(100);
  tft.begin(SPI_HZ);
  colourTest();
}

void loop() {
  static unsigned long lastFrame = 0, lastReport = millis();
  static unsigned int frames = 0;

  if (millis() - lastFrame >= FRAME_MS) {
    lastFrame = millis();
    drawHand((millis() % 60000) / 1000.0);
    frames++;
  }
  if (millis() - lastReport >= 5000) {
    Serial.printf("%.1f pictures per second\n", frames * 1000.0 / (millis() - lastReport));
    lastReport = millis();
    frames = 0;
  }
  if (Serial.available()) {
    String line = Serial.readStringUntil('\n');
    line.trim();
    if (line == "c") colourTest();
    else if (line.startsWith("b ")) setBacklight(line.substring(2).toInt());
    else if (line.length()) Serial.println("Commands: c (colour test), b <0-100> (backlight)");
  }
}
