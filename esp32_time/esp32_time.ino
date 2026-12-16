// ESP32 time master for the Clock of Clocks.
// Gets the time from the internet (NTP), and whenever a digit changes sends it
// to that digit's board (each board's Mega 1, which draws it on both its Megas).
// Also blinks a colon LED once a second, locked to the real second, like the
// flashing colon on a digital clock.
//
// Boards (position = I2C address, set on each board's Mega 1 with l <position>):
//   1 hour tens 0x13   2 hour units 0x12   3 minute tens 0x11   4 minute units 0x10
// Only the boards marked connected in boardConnected[] are sent to.
//
// WiFi name and password go in secrets.h (copy secrets_example.h to secrets.h
// - secrets.h is not committed to GitHub).
//
// Serial Monitor 115200 baud, "Newline". Commands:
//   t          print the time and what each board was last sent
//   d 5        send digit 5 to every connected board now (test); d 3 5 = board 3 only
//   c h        send a command letter to every connected board (h = home, f = free ...);
//              c 3 h = board 3 only
//   s          send the current digits again
//   b          list the boards; b 2 = board 2 connected / not connected (until reset)
//   @3         talk to board 3's Mega 1: every line you type goes to it as if typed
//              in its own Serial Monitor (e all, l 3, w 1 360, i 5 ...), and what it
//              prints comes back here. Any line stops a running test. @ on its own = back.
//              Lines up to 30 characters.
//   @3.2       the same with board 3's Mega 2 (address + 0x10; Mega 1 tells it the
//              board position at power-up)
//   a          scan the I2C bus and list every Mega that answers
//
// Wiring: SDA 21 YELLOW, SCL 22 BLUE -> BSS138 level shifter -> every board's ESP1
//         header (pin 1 YELLOW SDA, 2 BLUE SCL, 3 BLACK GND). One shifter for the whole clock; HV = 5V.
//         Colon LED: LED_PIN -> 330 ohm -> LED -> GND.

#include <WiFi.h>
#include <Wire.h>
#include <time.h>
#include <sys/time.h>
#include "secrets.h"                // const char *WIFI_SSID, *WIFI_PASSWORD

// ================= SETTINGS =================
const int SDA_PIN = 21;
const int SCL_PIN = 22;
const int LED_PIN = 5;              // colon LED (5 = the on-board LED on the SparkFun ESP32 Thing)

// Board positions 1-4 (index 0 unused)
const uint8_t BOARD_ADDR[5] = { 0, 0x13, 0x12, 0x11, 0x10 };
const char *const BOARD_NAME[5] = { "", "hour tens", "hour units", "minute tens", "minute units" };
// Which boards are wired up. An unconnected board would print "didn't answer" every second.
bool boardConnected[5] = { false, false, false, true, true };   // minute tens + minute units

const bool HOUR_24 = true;          // false = 12-hour clock (1-12)

// Time zone (POSIX format, handles daylight saving). Melbourne / Sydney:
const char *TIME_ZONE = "AEST-10AEDT,M10.1.0,M4.1.0/3";
const char *NTP_1 = "pool.ntp.org";
const char *NTP_2 = "time.google.com";

const unsigned int LED_ON_MS = 500; // colon on for the first half of every second

// ================= I2C =================
bool sendToMega(uint8_t addr, char type, uint8_t value) {
  Wire.beginTransmission(addr);
  Wire.write((uint8_t)type);
  Wire.write(value);
  uint8_t err = Wire.endTransmission();
  if (err) {
    Serial.printf("Mega 0x%02X didn't answer (error %u)\n", addr, err);
  }
  return err == 0;
}

// Sends to one board (1-4) or, with board 0, to every connected board
void sendToBoards(int board, char type, uint8_t value) {
  for (int b = 1; b <= 4; b++) {
    if (board ? b != board : !boardConnected[b]) continue;
    if (sendToMega(BOARD_ADDR[b], type, value)) {
      if (type == 'D') Serial.printf("Board %d (%s): sent digit %d\n", b, BOARD_NAME[b], value);
      else Serial.printf("Board %d (%s): sent command %c\n", b, BOARD_NAME[b], value);
    }
  }
}

// ================= TALK TO A BOARD (@) =================
int talkBoard = 0;                  // 0 = normal, 1-4 = lines go to that board
int talkMega = 1;                   // 1 or 2: which of its Megas
uint8_t talkAddr() { return BOARD_ADDR[talkBoard] + (talkMega == 2 ? 0x10 : 0); }

void sendText(uint8_t addr, String text) {
  if (text.length() > 30) {
    Serial.println("(only the first 30 characters were sent)");
    text = text.substring(0, 30);
  }
  Wire.beginTransmission(addr);
  Wire.write('T');
  Wire.write((const uint8_t *)text.c_str(), text.length());
  uint8_t err = Wire.endTransmission();
  if (err) Serial.printf("Mega 0x%02X didn't answer (error %u)\n", addr, err);
}

// Collects what the board printed: 1 count byte, then up to 31 bytes, repeated
// while there is more
void pollTalkBoard() {
  static unsigned long lastPoll = 0;
  if (!talkBoard || millis() - lastPoll < 10) return;
  lastPoll = millis();
  for (int k = 0; k < 16; k++) {
    if (Wire.requestFrom((int)talkAddr(), 32) == 0) return;
    int n = Wire.read();
    if (n < 0 || n > 31) n = 0;
    for (int i = 0; i < n && Wire.available(); i++) Serial.write(Wire.read());
    while (Wire.available()) Wire.read();
    if (n < 31) return;             // nothing more waiting
  }
}

// ================= TIME =================
bool timeValid = false;
int sentDigit[5] = { -1, -1, -1, -1, -1 };    // digit each board last accepted (-1 = send now)
unsigned long lastTry[5] = { 0, 0, 0, 0, 0 };

bool getTime(struct tm &t) {
  if (!getLocalTime(&t, 0)) return false;
  return t.tm_year > (2024 - 1900); // not synced yet = 1970
}

int boardDigit(int b, const struct tm &t) {
  int hour = HOUR_24 ? t.tm_hour : (t.tm_hour % 12 == 0 ? 12 : t.tm_hour % 12);
  switch (b) {
    case 1: return hour / 10;
    case 2: return hour % 10;
    case 3: return t.tm_min / 10;
    default: return t.tm_min % 10;
  }
}

void printBoards() {
  for (int b = 1; b <= 4; b++) {
    Serial.printf("  board %d %-13s 0x%02X  %s", b, BOARD_NAME[b], BOARD_ADDR[b],
                  boardConnected[b] ? "connected" : "not connected");
    if (boardConnected[b]) Serial.printf(", last digit sent: %d", sentDigit[b]);
    Serial.println();
  }
}

void printTime() {
  struct tm t;
  if (!getTime(t)) { Serial.println("Time not synced yet"); return; }
  char buf[40];
  strftime(buf, sizeof(buf), "%a %d %b %Y %H:%M:%S %Z", &t);
  Serial.println(buf);
  printBoards();
}

// Called often: sends each board's digit whenever it changes. If a board didn't
// answer, its sentDigit is not updated, so it tries again a second later.
void updateClock() {
  struct tm t;
  if (!getTime(t)) return;
  if (!timeValid) { timeValid = true; Serial.print("Time synced: "); printTime(); }
  for (int b = 1; b <= 4; b++) {
    if (!boardConnected[b]) continue;
    int digit = boardDigit(b, t);
    if (digit == sentDigit[b]) continue;
    if (lastTry[b] && millis() - lastTry[b] < 1000) continue;   // retry at most once a second
    lastTry[b] = millis();
    if (sendToMega(BOARD_ADDR[b], 'D', digit)) {
      sentDigit[b] = digit;
      Serial.printf("%02d:%02d  board %d (%s) digit %d\n", t.tm_hour, t.tm_min, b, BOARD_NAME[b], digit);
    }
  }
}

// Colon LED locked to the real second (uses the sub-second part of the time)
void updateLed() {
  if (!timeValid) {                  // not synced: short blink every 2 s
    digitalWrite(LED_PIN, (millis() % 2000) < 100);
    return;
  }
  struct timeval tv;
  gettimeofday(&tv, nullptr);
  digitalWrite(LED_PIN, (tv.tv_usec / 1000) < LED_ON_MS);
}

// ================= WIFI =================
void connectWiFi() {
  if (WiFi.status() == WL_CONNECTED) return;
  static unsigned long lastTry = 0;
  if (lastTry && millis() - lastTry < 10000) return;   // keep trying every 10 s
  lastTry = millis();
  Serial.print("Connecting to WiFi ");
  Serial.println(WIFI_SSID);
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
}

// ================= SERIAL =================
// "3 h" -> board 3, rest "h"; "h" -> board 0 (all connected)
int takeBoard(String &arg) {
  if (arg.length() >= 3 && arg.charAt(0) >= '1' && arg.charAt(0) <= '4' && arg.charAt(1) == ' ') {
    int b = arg.charAt(0) - '0';
    arg = arg.substring(2);
    arg.trim();
    return b;
  }
  return 0;
}

void handleLine(String line) {
  line.trim();
  if (talkBoard) {
    if (line == "@") {
      Serial.printf("Back to the ESP32 (stopped talking to board %d)\n", talkBoard);
      talkBoard = 0;
    } else if (line.length()) {
      sendText(talkAddr(), line);
    }
    return;
  }
  if (line.length() == 0) return;
  if (line.charAt(0) == '@') {
    String a = line.substring(1);
    a.trim();
    int b = a.toInt();
    int m = a.endsWith(".2") ? 2 : 1;
    if (b < 1 || b > 4 || (a.indexOf('.') >= 0 && !a.endsWith(".1") && m != 2)) {
      Serial.println("Usage: @<board 1-4> (its Mega 1) or @<board>.2 (its Mega 2); @ on its own = back");
      return;
    }
    talkBoard = b;
    talkMega = m;
    Serial.printf("Talking to board %d (%s) Mega %d, 0x%02X - type its commands; @ on its own = back\n",
                  b, BOARD_NAME[b], m, talkAddr());
    return;
  }
  char cmd = line.charAt(0);
  String arg = line.substring(1);
  arg.trim();

  if (cmd == 't') printTime();
  else if (cmd == 'd' && arg.length()) {
    int b = takeBoard(arg);
    int d = arg.toInt();
    if (d >= 0 && d <= 9) sendToBoards(b, 'D', d);
  }
  else if (cmd == 'c' && arg.length()) {
    int b = takeBoard(arg);
    if (arg.length()) sendToBoards(b, 'C', arg.charAt(0));
  }
  else if (cmd == 's') {
    for (int b = 1; b <= 4; b++) { sentDigit[b] = -1; lastTry[b] = 0; }   // updateClock sends them again
  }
  else if (cmd == 'a') {
    Serial.println("Scanning I2C...");
    int found = 0;
    for (uint8_t addr = 0x08; addr < 0x78; addr++) {
      Wire.beginTransmission(addr);
      if (Wire.endTransmission() != 0) continue;
      found++;
      Serial.printf("  0x%02X", addr);
      for (int b = 1; b <= 4; b++) {
        if (addr == BOARD_ADDR[b]) Serial.printf("  board %d (%s) Mega 1", b, BOARD_NAME[b]);
        if (addr == BOARD_ADDR[b] + 0x10) Serial.printf("  board %d (%s) Mega 2", b, BOARD_NAME[b]);
      }
      Serial.println();
    }
    Serial.printf("%d found\n", found);
  }
  else if (cmd == 'b') {
    int b = arg.toInt();
    if (b >= 1 && b <= 4) {
      boardConnected[b] = !boardConnected[b];
      sentDigit[b] = -1;
      lastTry[b] = 0;
    }
    printBoards();
  }
  else Serial.println("Commands: t, d [board] <0-9>, c [board] <letter>, s, b [board], a, @<board>[.2]");
}

// ================= SETUP / LOOP =================
void setup() {
  Serial.begin(115200);
  pinMode(LED_PIN, OUTPUT);
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(100000);

  Serial.println("ESP32 time master");
  configTzTime(TIME_ZONE, NTP_1, NTP_2);   // SNTP keeps the clock synced in the background
  connectWiFi();
}

void loop() {
  connectWiFi();
  updateClock();
  updateLed();
  pollTalkBoard();
  if (Serial.available()) handleLine(Serial.readStringUntil('\n'));
}
