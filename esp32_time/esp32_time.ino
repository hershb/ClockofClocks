// ESP32 time master for the Clock of Clocks.
// Gets the time from the internet (NTP) and, whenever a digit of the time changes,
// sends it to that digit's board. Each board is 48 hands on two Megas: Mega 1
// (top half, hands 1-24, clocks 1-12) gets the digit and passes the bottom half on
// to Mega 2 (hands 25-48, clocks 13-24) over the link wire. Also blinks a colon LED
// once a second, locked to the real second.
//
// WiFi name and password go in secrets.h (copy secrets_example.h to secrets.h -
// secrets.h is not committed to GitHub). Time zone: TIME_ZONE below. 24-hour or
// 12-hour: HOUR_24 below.
//
// SHAPES AND PATTERNS: the digits, letters and patterns are in shapes.h - change or add them
// there and upload only this sketch. If a Mega has a sketch from before 2026-12-25, its board
// falls back to the digits and letters stored in the Megas, and every board to their pattern.
//
// ========================= WEB PAGE AND UPLOADS OVER WIFI ======================
// - Web page: http://clockofclocks.local or the address t shows, from a phone or PC on
//   the same network. Type any command below into it; it shows what the Serial Monitor
//   shows. No password: anyone on the network can use it.
// - Uploads over WiFi (OTA): needs a line  #define OTA_PASSWORD "..."  in secrets.h and
//   one upload by USB. Then: Tools > Port > clockofclocks at <address>, and Upload. The
//   IDE asks for that password. The Serial Monitor doesn't work on that port - use the page.
//
// ============================ BOARDS AND ADDRESSES ============================
//   Board  Digit          Mega 1  Mega 2   Seen from the front, left to right:
//     1    hour tens       0x13    0x23      1  2  :  3  4
//     2    hour units      0x12    0x22
//     3    minute tens     0x11    0x21
//     4    minute units    0x10    0x20
// - A board's position is stored IN ITS MEGA 1 (EEPROM), set with l (see below).
//   Mega 1 tells its Mega 2 at power-up and after l. Calibration and the fitted
//   list are also stored in each Mega, so they move with the Mega if you swap one.
// - boardConnected[] below says which boards are wired up (now: all four). The
//   ESP32 only sends to those. b switches one on/off until the next reset.
// - The scan (a) labels each address from this table - it can't see which board
//   is physically where. To check: d 3 8 should draw 8 on the minute-tens board.
//
// ====================== ESP32 COMMANDS (Serial Monitor) =======================
// 115200 baud, line ending "Newline". [board] = 1-4, optional: without it the
// command goes to every connected board.
//
//   Command     Example     What it does
//   ----------  ----------  ----------------------------------------------------
//   t           t           Time, pattern / hourly status, every board and the
//                           last digit sent to it.
//   d [b] <n>   d 5         Draw digit 5 on every connected board now (test).
//               d 3 8       Draw 8 on board 3 only. The real time comes back at
//                           that board's next digit change, or straight away with s.
//   s           s           Send every board its current digit again. Use after
//                           tests, f, h or anything that left the hands elsewhere.
//   c [b] <x>   c h         Send ONE command letter (no numbers after it) to Mega 1
//               c 3 f       of every board / board 3. Mega 1 passes h f u b c p o
//                           and digits on to its Mega 2. Replies aren't shown -
//                           use @ to see what a Mega prints. Useful letters:
//                             c h  home          c f  motors off (turn by hand)
//                             c c  calibrate     c b  box shape     c u  all up
//                             c o  pattern start c p  pattern run / pause
//                             c m  show (0-5, pattern, 6-9) - blocks that board
//                           Careful: c 3 on its own sends the letter '3' = digit 3.
//   p [s]       p           Pattern on every board: hands go to its start shape, the
//                           pattern runs and the time updates are held. p again =
//                           stop, every board gets its current digit straight away.
//               p 30        Pattern for 30 s, then back to the time.
//                           It starts 5 s after p, or later, once every hand has
//                           reached its place, so all the boards start together.
//               p 30 10     The same, but keeps showing the time for 10 s first
//                           (to get to a camera). p 0 10 = no end. p or x cancels.
//   p <name> <min> <s>      REPEATING pattern:
//               p wave 10 20    The pattern "wave" every 10 minutes for 20 s, then back to
//                           the time. Counted from midnight, so 10 = at :00, :10, :20 ...
//                           Saved, so it's still on after a power cut. A word that is
//                           showing isn't interrupted. h, midnight and p keep pat's pattern.
//               p off       Off, and stops a pattern that is running (x does this too).
//                           p on its own stops only the running one. t shows the setting,
//                           and so does the date display, under the month.
//               p wave      "wave" now, until p.   p wave 30 = now, for 30 s.
//   pat         pat         List the patterns in shapes.h and which one is used.
//               pat wave    Use the pattern "wave" from now on, for p, h, midnight and
//                           say ... +10. Saved. A running pattern isn't changed.
//   h [s]       h           Hourly pattern on/off - off at power-up, not saved.
//               h 45        On, 45 s at every full hour (default 20 s).
//               h m         TEST: on, every minute instead (h m 10 = 10 s each);
//                           h m again = back to hourly, h = off.
//   (midnight)              Every midnight, without any command: 0000 is drawn and
//                           shown for 10 s, then the pattern runs for 10 s.
//                           MIDNIGHT_SECONDS below changes the pattern's length (0 =
//                           never). x stops it that night, not the next.
//   word <text> word LOVE   Show a word, one letter or digit per board, until x. Up
//                           to 4 characters; spaces leave a board blank.
//               word LOVE 10  The same for 10 s, then back to the time.
//   say <words> say I LOVE YOU     One word after another, 2 s each, then back to
//                           the time. No end mark needed. x stops it.
//               say I LOVE YOU /5  The same, 5 s each.
//               say I_AM GLAD  _ keeps short words together: I AM, then GLAD.
//               say I LOVE YOU +10  Then 10 s of pattern, then the time. With both:
//                           say I LOVE YOU /5 +10. Works with reveal too.
//   reveal <words>  reveal I_AM IN__ LOVE   Like say, but the last word comes up
//                           one letter at a time: L, LO, LOV, LOVE. /5 works too.
//                           The seconds count from when all the hands have arrived.
//                           Needs the 2026-12-23 sketches on the Megas.
//   x           x           TIME ONLY: stop any pattern or word, h and repeating pattern off, and
//                           send every board its digit (always - doesn't flip
//                           anything on/off like p and h do).
//   q [p] [d] [h] q         Show the speeds of both Megas of every board, labelled
//                           [board.mega], e.g. [3.2] = board 3, Mega 2.
//               q 220       Pattern speed 220 on every Mega.
//               q 220 140   Pattern 220, digits/shapes 140.
//               q 400 400 400  Pattern, digits AND homing/calibration 400. A new
//                           homing speed needs a recalibration: c c, then c h.
//               q d         Back to the sketch defaults (pattern 180, digits and
//                           homing 108).
//                           Numbers = microseconds per half-step: bigger = slower.
//                           180 = about 4.1 s per turn, 108 = about 2.5 s, 400 =
//                           about 9 s (silent). Saved on the Megas.
//                           The motors grind around 90 - stay away from it.
//   led [n]     led 10      Colon LED brightness 0-100 % (0 = off). Saved on the ESP32.
//               led         Show the brightness.
//                           Always off while a word or a pattern is showing.
//   disp [n]    disp 0      Both round displays off; disp 100 = on. Saved. (Values between don't dim it yet.)
//               disp        Show the brightness. The display shows the second hand,
//                           and is black while a word or a pattern is showing.
//               disp test   Each display shows the number of the pin its CS is on, for 20 s.
//   grat        grat off    Graticule (the marks round the second hand) off; grat on =
//                           on; grat = show the setting. Saved.
//   a           a           Scan I2C: every Mega that answers, with its board/Mega.
//   b [b]       b           List the boards and which are connected.
//               b 2         Switch board 2 connected / not connected (until reset).
//   @<b>        @3          TALK to board 3's Mega 1 (see below).
//   @<b>.2      @3.2        TALK to board 3's Mega 2.
//   @<b> <cmd>  @3 q 220    Same, and sends q 220 to it straight away (still
//                           talking to it afterwards - @ on its own = back).
//   @           @           Stop talking - back to these ESP32 commands.
//
// ===================== TALKING TO ONE MEGA (@ talk mode) ======================
// @3 (or @3.1) / @3.2 makes the ESP32 a remote Serial Monitor for that Mega: every
// line you type goes to it exactly as if typed in its own Serial Monitor, and what
// it prints comes back here. No USB needed. The clock keeps updating meanwhile.
//   - EVERY line goes to the Mega - even t, a, s, q, d mean the MEGA's command
//     here (e.g. a = alternate test, not the scan). Type @ alone to come back.
//   - Any line stops a running test (like "any key" on the Mega's USB).
//   - Lines up to 30 characters. If a Mega prints a lot very fast (x, v), a few
//     lines can be lost (it buffers 256 characters).
//   - Each Mega only does its own half: on Mega 2 (@3.2), h c f etc. move just
//     the bottom half. Use Mega 1 (@3, or c from the ESP32) to move a whole board.
//
// Mega commands you can type in @ mode (full list at the top of clock24_M1/M2):
//   h            home                     c         calibrate (tops up, bottoms down)
//   f            motors off               d         show the stored calibration
//   0-9          draw a digit             b / u     box / all hands up
//   o / p        pattern start / run      m, m 1    show 3 times / once
//   z, z 500     count 0-9 (2 s / 0.5 s)  n 5 -1.5  nudge hand 5's home by -1.5 deg
//   j 5 10       jog hand 5 by 10 deg     t, t 5    hand test (all / hand 5)
//   w 1 360      each hand one turn in turn (Mega 1 then carries on to Mega 2)
//   r 108        speed of w v x i tests   i 3       clock 3 sensor test (turns)
//   i 3 0        clock 3 live sensor V    v         fast sensor sweep
//   x            crosstalk test           s         sensor monitor (any line stops)
//   y, y 360     all CW then CCW          a, a 360  tops CCW, bottoms CW
//   k 9          DIR finder for hand 9    g         staggered steps on/off (test)
//   e            fitted clocks            e all     every clock fitted
//   e 1 3        only clocks 1 and 3      l         board position
//   l 3          this board = minute tens (Mega 1 only; also sets its Mega 2)
//   q            speeds (as above, this Mega only). From @3, a speed change
//                (q 400, q d) is also sent to the board's Mega 2 - reply [3.2]
// Hand and clock numbers: Mega 1 = hands 1-24 / clocks 1-12, Mega 2 = 25-48 / 13-24.
//
// ================================== RECIPES ==================================
// Calibrate everything:  c f -> set every top hand UP, every bottom hand DOWN by
//                        hand -> c c -> c h, c b, c h to check -> s for the time.
// Calibrate one board:   c 3 f -> set board 3's hands -> c 3 c -> c 3 h -> s.
//                        (or @3 then f, c, h - and you see its report)
// After any test:        w x v t y a k f, or a failed calibration, leave Mega 1
//                        "not homed": digits then only appear on the bottom half.
//                        Fix: c h (or @3 then h), then s.
// Set a new board:       @4 then l 3 then @ (with ONLY that board's SDA connected,
//                        if another board already uses that address).
// Swap two positions:    never let two boards share an address - go via a spare:
//                        @4 l 1 @, @3 l 4 @, @1 l 3 @.
// Change speeds:         q 220 140 (all Megas), q to check, q d to undo.
// Fitted clocks:         if a Mega skips clocks, @3 (or @3.2) then e, e all.
//
// ============================== WHAT IT PRINTS ===============================
//   "Mega 0x11 didn't answer (error 2)"  nothing at that address: board not
//        connected (b), its SDA/SCL/GND wire, or its Mega 1 isn't position 3 -
//        scan with a to see which addresses answer.
//   "Board 2 (hour units) isn't answering"  the same, from the automatic time
//        updates: printed once, retried silently, "answering again" when it's back.
//   "Not homed - type h first"  (from a Mega in @ mode)  send h.
//   "Not calibrated yet"  f, set the hands, c.
//   "Speed warning: ..."  the Mega can't step that fast - use a bigger q value.
//
// Wiring: SDA 21 YELLOW, SCL 22 BLUE -> BSS138 level shifter -> every board's ESP1
//         header (pin 1 YELLOW SDA, 2 BLUE SCL, 3 BLACK GND). One shifter for the whole clock; HV = 5V.
//         Colon LED: LED_PIN -> 330 ohm -> LED -> GND.
//         Round display (second hand): SCL 18, SDA 23, CS 17, DC 16, RST 4, BL 19, 3V3 - see display.h.
//         Date display: the same wires, but CS 26 and BL not connected - see date_display.h.
//         Power the ESP32 from its USB, or from the board's 5V into VUSB (never both
//         at once, and not from a Mega's 3V3 - too weak for WiFi).

#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <ArduinoOTA.h>
#include <Wire.h>
#include <Preferences.h>
#include <time.h>
#include <sys/time.h>
#include "display.h"                // the round display with the second hand
#include "date_display.h"           // the second round display with the date
#include "shapes.h"                 // the digits, letters and patterns
#include "webpage.h"                // the command page
#include "secrets.h"                // const char *WIFI_SSID, *WIFI_PASSWORD, #define OTA_PASSWORD
#include "console.h"                // last: from here Serial also goes to the web page

// ================= SETTINGS =================
const int SDA_PIN = 21;
const int SCL_PIN = 22;
const int LED_PIN = 5;              // colon LED (5 = the on-board LED on the SparkFun ESP32 Thing)

// Board positions 1-4 (index 0 unused)
const uint8_t BOARD_ADDR[5] = { 0, 0x13, 0x12, 0x11, 0x10 };
const char *const BOARD_NAME[5] = { "", "hour tens", "hour units", "minute tens", "minute units" };
// Which boards are wired up. One that doesn't answer is reported once, then retried silently.
bool boardConnected[5] = { false, true, true, true, true };     // all four boards

const bool HOUR_24 = true;          // false = 12-hour clock (1-12)

// Time zone (POSIX format, handles daylight saving). Melbourne / Sydney:
const char *TIME_ZONE = "AEST-10AEDT,M10.1.0,M4.1.0/3";
const char *NTP_1 = "pool.ntp.org";
const char *NTP_2 = "time.google.com";

const unsigned int LED_ON_MS = 500; // colon on for the first half of every second
const int LED_DEFAULT = 20;         // brightness in % until you set one with led

Preferences prefs;                  // settings kept through resets and uploads

const char *HOST_NAME = "clockofclocks";     // http://clockofclocks.local and the IDE's port list

// ================= I2C =================
// quiet = don't print if it doesn't answer (the once-a-second retries of a missing board)
bool sendToMega(uint8_t addr, char type, uint8_t value, bool quiet = false) {
  Wire.beginTransmission(addr);
  Wire.write((uint8_t)type);
  Wire.write(value);
  uint8_t err = Wire.endTransmission();
  if (err && !quiet) {
    Serial.printf("Mega 0x%02X didn't answer (error %u)\n", addr, err);
  }
  return err == 0;
}

// ================= SHAPES (shapes.h) =================
// Messages longer than two bytes, tried three times
bool sendBytes(uint8_t addr, const uint8_t *data, int n) {
  for (int k = 0; k < 3; k++) {
    Wire.beginTransmission(addr);
    Wire.write(data, n);
    if (Wire.endTransmission() == 0) return true;
    delay(2);
  }
  return false;
}

// Can this Mega take shapes and patterns? 1 = yes, 0 = older sketch, -1 = not answering
int megaShapes(uint8_t addr) {
  if (!sendToMega(addr, 'S', 1, true) || Wire.requestFrom((int)addr, 1) == 0) return -1;
  return Wire.read() == 0xA1 ? 1 : 0;
}

// Sends one board's 48 angles, half to each Mega. keepOn = motors stay on (a pattern follows).
bool sendShape(int b, const float *angle, bool keepOn) {
  bool ok = true;
  for (int m = 0; m < 2; m++) {
    uint8_t msg[28] = { 'A', (uint8_t)(keepOn ? 4 : 0), 0, 0 };   // clockwise, at q's digit speed
    for (int i = 0; i < 24; i++) msg[4 + i] = (lroundf(angle[m * 24 + i] / 1.5f) % 240 + 240) % 240;
    if (!sendBytes(BOARD_ADDR[b] + m * 0x10, msg, sizeof(msg))) ok = false;
  }
  return ok;
}

const Char *findChar(char c) {
  for (int i = 0; i < CHAR_COUNT; i++) if (CHARS[i].c == c) return &CHARS[i];
  return nullptr;
}

// Draws a digit, a letter or _ (blank) on one board: from shapes.h, or if one of its Megas
// has an older sketch (or doesn't answer), the one stored in the Megas
bool drawChar(int b, char c, bool quiet = false) {
  const Char *g = findChar(c);
  if (g && megaShapes(BOARD_ADDR[b]) == 1 && megaShapes(BOARD_ADDR[b] + 0x10) == 1) {
    float angle[HANDS];
    for (int i = 0; i < HANDS; i++) angle[i] = g->angle[i];
    if (sendShape(b, angle, false)) return true;
    if (!quiet) Serial.printf("Board %d didn't take the shape\n", b);
    return false;
  }
  if (c >= '0' && c <= '9') return sendToMega(BOARD_ADDR[b], 'D', c - '0', quiet);   // Mega 1 tells Mega 2
  if (c != '_' && (c < 'A' || c > 'Z')) {
    if (!quiet) Serial.printf("Board %d can't show %c - upload the new sketches to its Megas\n", b, c);
    return false;
  }
  bool top = sendToMega(BOARD_ADDR[b], 'L', c, quiet);
  return sendToMega(BOARD_ADDR[b] + 0x10, 'L', c, quiet) && top;
}

// Sends to one board (1-4) or, with board 0, to every connected board
void sendToBoards(int board, char type, uint8_t value) {
  for (int b = 1; b <= 4; b++) {
    if (board ? b != board : !boardConnected[b]) continue;
    if (type == 'D') {
      if (drawChar(b, '0' + value)) Serial.printf("Board %d (%s): sent digit %d\n", b, BOARD_NAME[b], value);
    } else if (sendToMega(BOARD_ADDR[b], type, value)) {
      Serial.printf("Board %d (%s): sent command %c\n", b, BOARD_NAME[b], value);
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

// ================= EVERY MEGA (q) =================
// Prints one Mega's reply, each line labelled, e.g. "[3.2] Pattern speed: ..."
void showReply(uint8_t addr, const char *label, unsigned long waitMs) {
  bool lineStart = true;
  unsigned long start = millis();
  while (millis() - start < waitMs) {
    if (Wire.requestFrom((int)addr, 32) == 0) return;
    int n = Wire.read();
    if (n < 0 || n > 31) n = 0;
    for (int i = 0; i < n && Wire.available(); i++) {
      char c = Wire.read();
      if (lineStart) Serial.print(label);
      Serial.write(c);
      lineStart = (c == '\n');
    }
    while (Wire.available()) Wire.read();
    if (n) {                        // got some - keep reading while more comes
      start = millis();
      waitMs = 200;
    } else {
      delay(10);
    }
  }
}

// Sends a command line to both Megas of every connected board, then shows the replies
void sendToAllMegas(const String &text) {
  for (int b = 1; b <= 4; b++)
    for (int m = 1; m <= 2 && boardConnected[b]; m++) sendText(BOARD_ADDR[b] + (m == 2 ? 0x10 : 0), text);
  for (int b = 1; b <= 4; b++)
    for (int m = 1; m <= 2 && boardConnected[b]; m++) {
      char label[8];
      snprintf(label, sizeof(label), "[%d.%d] ", b, m);
      showReply(BOARD_ADDR[b] + (m == 2 ? 0x10 : 0), label, 1500);  // a Mega mid-move answers late
    }
}

// A line typed in @ mode. A speed change (q ...) sent to a board's Mega 1 also
// goes to its Mega 2, so both halves of the board keep the same speed.
void sendTalkLine(const String &line) {
  sendText(talkAddr(), line);
  if (talkMega == 1 && line.charAt(0) == 'q' && line.length() > 1) {
    sendText(BOARD_ADDR[talkBoard] + 0x10, line);
    char label[8];
    snprintf(label, sizeof(label), "[%d.2] ", talkBoard);
    showReply(BOARD_ADDR[talkBoard] + 0x10, label, 1500);
  }
}

// ================= PATTERN MODE (p, h) =================
bool patternMode = false;           // true = pattern running, time updates held
extern bool wordMode;               // see WORDS
unsigned long patternEndMs = 0;     // 0 = until p
bool hourlyPattern = false;         // h: pattern on the hour (off at power-up)
unsigned int hourlySeconds = 20;
const unsigned int MIDNIGHT_SECONDS = 10;   // pattern every midnight, always on (0 = never)
const int MIDNIGHT_START_S = 20;    // 0000 first: up to 10 s to draw it (at q's 400) + 10 s to look at it
int lastHourlyHour = -1;           // hour*60 + minute of the last one, so it runs once
int everyMinutes = 0;              // p wave 10 20: pattern every so many minutes (0 = off), saved
int everySeconds = 20;              // ...for this long
int everyPattern = 0;               // ...which of PATTERNS
bool hourlyEveryMinute = false;     // h m: test - every minute instead of every hour
int sentDigit[5] = { -1, -1, -1, -1, -1 };    // digit each board last accepted (-1 = send now)
unsigned long lastTry[5] = { 0, 0, 0, 0, 0 };

// 2026-12-23: p used to follow o straight away, so each Mega started the pattern as
// soon as ITS hands reached the boxes and the halves ran out of step. Now every Mega
// gets there first. 2026-12-24: instead of always 10.5 s it's now 5 s, or longer if any
// hand is still moving then (a full turn takes 9.2 s at q's digit speed 400, 4.6 s at 200).
const unsigned long PATTERN_WAIT_MS = 5000;       // shortest wait
const unsigned long PATTERN_WAIT_MAX_MS = 40000;  // start anyway after this
extern unsigned long wordSentMs;    // see WORDS (handsBusy uses it)
unsigned long patternSentMs = 0;    // when o was sent
unsigned long patternBusyMs = 0;    // when a hand was last moving
bool patternWaiting = false;        // o sent, p still to come
unsigned int patternSeconds = 0;
bool patternDelayed = false;        // p 30 10: still showing the time, pattern to come
unsigned long patternDelayMs = 0;   // when the hands may start moving
int patternChosen = 0;              // which of PATTERNS (pat)
int patternSent = 0;                // the one the boards have now
bool patternFromHere = false;       // true = sent from shapes.h, false = the one in the Megas
const int MAX_STAGES = 16;          // as in the Mega sketches

// Checks a pattern from shapes.h, so a typing mistake is reported and not run
bool patternOK(const Pattern &p) {
  const char *wrong = nullptr;
  if (p.stageCount < 1 || p.stageCount > MAX_STAGES) wrong = "it needs 1 to 16 stages";
  for (int i = 0; i < p.stageCount && !wrong; i++) {
    const PatternStage &s = p.stages[i];
    float most = 0;
    for (int b = 0; b < 4; b++) for (int h = 0; h < HANDS; h++) most = max(most, fabsf(s.turn[b][h]));
    if (s.times < 1 || s.times > 255) wrong = "times must be 1 to 255";
    else if (s.speedUs && (s.speedUs < 40 || s.speedUs > 2000)) wrong = "speed must be 0 or 40 to 2000";
    else if (most > 190 || most < 1.5) wrong = "a stage's largest turn must be 1.5 to 190 deg";
  }
  if (wrong) Serial.printf("Pattern %s in shapes.h can't run: %s\n", p.name, wrong);
  return !wrong;
}

// Sends the start shape and all the stages to every connected board. The Megas keep the
// stages until they're told to go, so nothing has to be sent while the hands turn.
void sendPattern(const Pattern &p) {
  for (int b = 1; b <= 4; b++)
    if (boardConnected[b] && !sendShape(b, p.start[b - 1], true)) Serial.printf("Board %d didn't take the start shape\n", b);
  for (int i = 0; i < p.stageCount; i++) {
    const PatternStage &s = p.stages[i];
    int span = 0;                   // the largest turn on any board: every Mega takes that long
    for (int b = 0; b < 4; b++) for (int h = 0; h < HANDS; h++) span = max(span, (int)lroundf(fabsf(s.turn[b][h]) / 1.5f));
    for (int b = 1; b <= 4; b++) {
      for (int m = 0; m < 2 && boardConnected[b]; m++) {
        uint8_t msg[30] = { 'M', (uint8_t)i, (uint8_t)s.times, (uint8_t)span, (uint8_t)(s.speedUs & 0xFF), (uint8_t)(s.speedUs >> 8) };
        for (int h = 0; h < 24; h++) msg[6 + h] = (uint8_t)(int8_t)lroundf(s.turn[b - 1][m * 24 + h] / 1.5f);
        if (!sendBytes(BOARD_ADDR[b] + m * 0x10, msg, sizeof(msg))) Serial.printf("Board %d Mega %d didn't take stage %d\n", b, m + 1, i + 1);
      }
    }
  }
}

// true if no connected Mega has an older sketch (one that doesn't answer doesn't count)
bool allMegasTakeShapes() {
  bool all = true;
  for (int b = 1; b <= 4; b++) {
    for (int m = 0; m < 2 && boardConnected[b]; m++) {
      if (megaShapes(BOARD_ADDR[b] + m * 0x10) != 0) continue;
      Serial.printf("Board %d Mega %d has an older sketch\n", b, m + 1);
      all = false;
    }
  }
  return all;
}

// pat = list the patterns, pat wave = use that one from now on
void patCommand(String arg) {
  arg.trim();
  arg.toLowerCase();
  int found = -1;
  for (int i = 0; i < PATTERN_COUNT; i++) if (arg == PATTERNS[i].name) found = i;
  if (arg.length() && found < 0) Serial.printf("There is no pattern %s\n", arg.c_str());
  if (found >= 0 && patternOK(PATTERNS[found])) {
    patternChosen = found;
    prefs.putString("pat", PATTERNS[found].name);
  }
  for (int i = 0; i < PATTERN_COUNT; i++)
    Serial.printf("  %c %-10s %s\n", i == patternChosen ? '*' : ' ', PATTERNS[i].name, PATTERNS[i].what);
  Serial.println("  (* = used by p, h, midnight and + after words)");
}

// which = one of PATTERNS, -1 = the one chosen with pat
void startPattern(unsigned int seconds, int which = -1) {
  if (which < 0) which = patternChosen;
  patternMode = true;
  wordMode = false;                 // the pattern takes over from a word
  patternDelayed = false;
  patternEndMs = 0;                 // set when the pattern really starts
  patternSeconds = seconds;
  const Pattern &pattern = PATTERNS[which];
  patternFromHere = patternOK(pattern) && allMegasTakeShapes();
  patternSent = which;
  if (patternFromHere) sendPattern(pattern);   // the hands go to the start shape...
  else {
    Serial.println("Using the pattern stored in the Megas");
    sendToBoards(0, 'C', 'o');      // six boxes (this also pauses)...
  }
  patternWaiting = true;            // ...then updatePattern() starts every board
  patternSentMs = patternBusyMs = wordSentMs = millis();
  Serial.printf("Pattern %s: starts in %lu s, or when the hands have all arrived\n",
                patternFromHere ? pattern.name : "boxes", PATTERN_WAIT_MS / 1000);
}

// Starts every board together once all the hands have had time to reach the boxes
void updatePattern() {
  if (patternDelayed && (long)(millis() - patternDelayMs) >= 0) startPattern(patternSeconds);
  if (!patternMode) { patternWaiting = false; return; }   // stopped while waiting (p, x)
  static unsigned long lastPoll = 0;
  if (!patternWaiting || millis() - lastPoll < 50) return;
  lastPoll = millis();
  if (millis() - patternSentMs < PATTERN_WAIT_MAX_MS) {
    if (handsBusy()) patternBusyMs = millis();
    if (millis() - patternBusyMs < 300) return;               // still for 0.3 s = arrived
    if (millis() - patternSentMs < PATTERN_WAIT_MS) return;
  }
  patternWaiting = false;
  if (patternFromHere) {            // all the Megas within a few ms, then report
    bool ok[5][2];
    for (int b = 1; b <= 4; b++)
      for (int m = 0; m < 2; m++) {
        uint8_t go[2] = { 'G', (uint8_t)PATTERNS[patternSent].stageCount };
        ok[b][m] = !boardConnected[b] || sendBytes(BOARD_ADDR[b] + m * 0x10, go, 2);
      }
    for (int b = 1; b <= 4; b++) for (int m = 0; m < 2; m++) if (!ok[b][m]) Serial.printf("Board %d Mega %d didn't start\n", b, m + 1);
  }
  else sendToBoards(0, 'C', 'p');
  patternEndMs = patternSeconds ? millis() + patternSeconds * 1000UL : 0;
  if (patternSeconds) Serial.printf("Pattern for %u s, then back to the time\n", patternSeconds);
  else Serial.println("Pattern running - p to go back to the time");
}

// ================= WORDS (word, say) =================
// One letter per board, left to right, drawn by drawChar(). The time is held until x or the end.
// Each word's seconds count from when every hand has arrived - the Megas are asked.
const unsigned int SAY_SECONDS = 2;         // say: how long each word stays
const unsigned long WORD_UNKNOWN_MS = 10500;  // wait this long for a Mega with an older sketch
bool wordMode = false;
String wordsLeft = "";              // words still to come, separated by spaces
unsigned long wordHoldMs = 0;       // how long each word stays; 0 = until x
unsigned long wordSentMs = 0;       // when this word was sent
unsigned long wordBusyMs = 0;       // when a hand was last moving
bool wordDrawn = false;
unsigned int patternAfterWords = 0; // say ... +10: seconds of pattern after the last word (0 = none)

// true if any connected Mega's hands are still moving (or it can't tell us yet)
bool handsBusy() {
  for (int b = 1; b <= 4; b++) {
    for (int m = 0; m < 2 && boardConnected[b]; m++) {
      uint8_t addr = BOARD_ADDR[b] + m * 0x10;
      if (!sendToMega(addr, 'S', 0, true)) continue;          // not there - don't wait for it
      if (Wire.requestFrom((int)addr, 1) == 0) continue;
      int r = Wire.read();
      if (r == 0xB1) return true;
      if (r != 0xB0 && millis() - wordSentMs < WORD_UNKNOWN_MS) return true;
    }
  }
  return false;
}

bool wordOK(const String &w) {
  bool ok = w.length() >= 1 && w.length() <= 4;
  for (unsigned int i = 0; i < w.length(); i++) {
    char c = w.charAt(i);
    if (!((c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == ' ' || c == '_' || findChar(c))) ok = false;   // _ = a blank board
  }
  if (!ok) Serial.printf("\"%s\" doesn't fit: 1 to 4 letters or digits per word (or other characters in shapes.h)\n", w.c_str());
  return ok;
}

void drawWord(String w) {
  Serial.printf("Showing %s\n", w.c_str());
  if (w.length() < 3) w = " " + w;  // 1 or 2 letters: in the middle
  while (w.length() < 4) w += ' ';
  for (int b = 1; b <= 4; b++) {
    if (!boardConnected[b]) continue;
    char c = w.charAt(b - 1);
    drawChar(b, c == ' ' ? '_' : c);
  }
  patternMode = false;
  patternDelayed = false;
  wordMode = true;
  wordDrawn = false;
  wordSentMs = wordBusyMs = millis();
}

// word LOVE, word LOVE 10
void showWord(String text) {
  text.trim();
  text.toUpperCase();
  unsigned int seconds = 0;
  int sp = text.lastIndexOf(' ');
  if (text.length() > 4 && sp > 0 && text.substring(sp + 1).toInt() > 0) {
    seconds = text.substring(sp + 1).toInt();
    text = text.substring(0, sp);
    text.trim();
  }
  if (!wordOK(text)) return;
  wordsLeft = "";
  patternAfterWords = 0;
  wordHoldMs = seconds * 1000UL;
  drawWord(text);
}

String takeWord() {                 // removes and returns the first of wordsLeft
  int sp = wordsLeft.indexOf(' ');
  String w = sp < 0 ? wordsLeft : wordsLeft.substring(0, sp);
  wordsLeft = sp < 0 ? String("") : wordsLeft.substring(sp + 1);
  wordsLeft.trim();
  return w;
}

// The steps that reveal a word: LOVE -> "L___ LO__ LOV_ LOVE"
String revealSteps(String w) {
  if (w.length() < 3) w = "_" + w;  // 1 or 2 letters: in the middle, as drawWord does
  while (w.length() < 4) w += '_';
  String steps = "";
  for (int n = 1; n <= 4; n++) {
    if (w.charAt(n - 1) == '_') continue;     // a blank adds nothing new
    String step = w.substring(0, n);
    while (step.length() < 4) step += '_';
    if (steps.length()) steps += ' ';
    steps += step;
  }
  return steps;
}

// say I LOVE YOU, say I LOVE YOU /5; reveal = the last word comes up letter by letter
void sayWords(String text, bool reveal) {
  text.trim();
  text.toUpperCase();
  unsigned int seconds = SAY_SECONDS;
  unsigned int after = 0;
  int slash = text.indexOf('/');    // /5 = seconds per word, +10 = pattern afterwards, in either order
  int plus = text.indexOf('+');
  if (slash >= 0 && text.substring(slash + 1).toInt() > 0) seconds = text.substring(slash + 1).toInt();
  if (plus >= 0) {
    after = 10;                     // + on its own = 10 s
    if (text.substring(plus + 1).toInt() > 0) after = text.substring(plus + 1).toInt();
  }
  if (slash >= 0 && (plus < 0 || slash < plus)) text = text.substring(0, slash);
  else if (plus >= 0) text = text.substring(0, plus);
  text.trim();
  if (text.length() == 0) {
    Serial.println("Usage: say (or reveal) <words> [/seconds each] [+seconds of pattern], e.g. say I LOVE YOU or say I LOVE YOU /5 +10");
    return;
  }
  wordsLeft = text;                 // check every word before starting
  while (wordsLeft.length()) if (!wordOK(takeWord())) { wordsLeft = ""; return; }
  if (reveal) {
    int last = text.lastIndexOf(' ') + 1;     // 0 if there's only one word
    text = text.substring(0, last) + revealSteps(text.substring(last));
    if (text.endsWith(" ") || text.length() == 0) return;   // the last word was only blanks
  }
  wordsLeft = text;
  patternAfterWords = after;
  wordHoldMs = seconds * 1000UL;
  drawWord(takeWord());
}

// Called often: next word, or back to the time, once this one has been up long enough
void updateWords() {
  static unsigned long lastPoll = 0;
  if (!wordMode || !wordHoldMs || millis() - lastPoll < 50) return;
  lastPoll = millis();
  if (!wordDrawn) {
    if (handsBusy()) wordBusyMs = millis();
    if (millis() - wordBusyMs < 300) return;    // still for 0.3 s = arrived
    wordDrawn = true;
  }
  if (millis() - wordBusyMs < wordHoldMs) return;
  if (wordsLeft.length()) { drawWord(takeWord()); return; }
  if (patternAfterWords) { startPattern(patternAfterWords); return; }   // goes back to the time by itself
  wordMode = false;
  for (int b = 1; b <= 4; b++) { sentDigit[b] = -1; lastTry[b] = 0; }
  Serial.println("Back to the time");
}

void stopPattern() {
  patternMode = false;
  for (int b = 1; b <= 4; b++) { sentDigit[b] = -1; lastTry[b] = 0; }   // a digit stops the pattern
  Serial.println("Pattern stopped - showing the time");
}

// ================= TIME =================
bool timeValid = false;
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

void printEvery() {
  if (everyMinutes) Serial.printf("  repeating pattern: %s every %d min for %d s (p off = stop)\n", PATTERNS[everyPattern].name, everyMinutes, everySeconds);
  else Serial.println("  repeating pattern off");
}

void setEvery(int which, int minutes, int seconds) {
  everyPattern = which;
  everyMinutes = minutes;
  everySeconds = seconds;
  setDatePattern(PATTERNS[which].name, minutes, seconds);   // shown under the date
  prefs.putString("everyPat", PATTERNS[which].name);
  prefs.putInt("everyMin", minutes);
  prefs.putInt("everySec", seconds);
}

// p wave 10 20 = repeating, p wave = now, p wave 30 = now for 30 s, p off = repeating off
void namedPattern(String arg) {
  arg.toLowerCase();
  if (arg == "off") {
    setEvery(everyPattern, 0, everySeconds);
    patternDelayed = false;
    if (patternMode) stopPattern();
    printEvery();
    return;
  }
  int sp = arg.indexOf(' ');
  String name = sp < 0 ? arg : arg.substring(0, sp);
  String rest = sp < 0 ? String("") : arg.substring(sp + 1);
  int which = -1;
  for (int i = 0; i < PATTERN_COUNT; i++) if (name == PATTERNS[i].name) which = i;
  if (which < 0) {
    Serial.printf("There is no pattern %s. There are:", name.c_str());
    for (int i = 0; i < PATTERN_COUNT; i++) Serial.printf(" %s", PATTERNS[i].name);
    Serial.println();
    return;
  }
  int first = 0, seconds = 0;
  char extra;
  int n = rest.length() ? sscanf(rest.c_str(), "%d %d %c", &first, &seconds, &extra) : 0;
  if (n < 0 || n > 2 || (rest.length() && n == 0) || (n == 1 && rest != String(first)) || (n >= 1 && first < 1) || (n == 2 && (first > 720 || seconds < 1))) {
    Serial.println("Usage: p <name> <every how many minutes, 1-720> <seconds>, e.g. p wave 10 20; p <name> [seconds] = now; p off");
    return;
  }
  if (!patternOK(PATTERNS[which])) return;
  if (n < 2) { startPattern(first, which); return; }
  if (seconds > first * 60 - 30) {  // the hands need time to get there and back
    Serial.printf("Too long: every %d min leaves room for at most %d s\n", first, first * 60 - 30);
    return;
  }
  setEvery(which, first, seconds);
  printEvery();
}

void printTime() {
  struct tm t;
  if (!getTime(t)) { Serial.println("Time not synced yet"); return; }
  char buf[40];
  strftime(buf, sizeof(buf), "%a %d %b %Y %H:%M:%S %Z", &t);
  Serial.println(buf);
  if (WiFi.status() == WL_CONNECTED) Serial.printf("  web page http://%s or http://%s.local\n", WiFi.localIP().toString().c_str(), HOST_NAME);
  if (patternMode) Serial.println("  pattern running (time updates held)");
  Serial.printf("  pattern in use: %s (pat = list)\n", PATTERNS[patternChosen].name);
  Serial.printf("  hourly pattern %s (%u s)%s\n", hourlyPattern ? "ON" : "off", hourlySeconds,
                hourlyEveryMinute ? " - every minute (test)" : "");
  printEvery();
  if (MIDNIGHT_SECONDS > 0) Serial.printf("  midnight pattern ON (%u s)\n", MIDNIGHT_SECONDS);
  printBoards();
}

// Called often: sends each board's digit whenever it changes. If a board didn't
// answer, its sentDigit is not updated, so it tries again a second later.
void updateClock() {
  struct tm t;
  if (!getTime(t)) return;
  if (!timeValid) { timeValid = true; Serial.print("Time synced: "); printTime(); }

  int nowKey = t.tm_hour * 60 + t.tm_min;
  if (nowKey != lastHourlyHour) {
    lastHourlyHour = -1;            // that minute is over, so the same time tomorrow counts again
    bool midnightMinute = MIDNIGHT_SECONDS > 0 && nowKey == 0;
    bool midnight = midnightMinute && t.tm_sec >= MIDNIGHT_START_S;
    bool hourly = !midnightMinute && hourlyPattern && (t.tm_min == 0 || hourlyEveryMinute);
    // Only as the minute starts, so switching it on or a word ending doesn't start one late
    bool every = !midnightMinute && !hourly && everyMinutes && nowKey % everyMinutes == 0 && t.tm_sec < 5 && !wordMode;
    if (midnight || hourly || every) {
      lastHourlyHour = nowKey;      // once only, also if a pattern is already running
      if (!patternMode) {
        Serial.printf("%02d:%02d  %s pattern\n", t.tm_hour, t.tm_min,
                      midnight ? "midnight" : every ? "repeating" : hourlyEveryMinute ? "every-minute (test)" : "hourly");
        startPattern(midnight ? MIDNIGHT_SECONDS : every ? everySeconds : hourlySeconds, every ? everyPattern : -1);
      }
    }
  }
  if (patternMode) {
    if (patternEndMs && (long)(millis() - patternEndMs) >= 0) stopPattern();
    else return;                    // hold the time while the pattern runs
  }
  if (wordMode) return;             // hold the time during a word (see updateWords)

  for (int b = 1; b <= 4; b++) {
    if (!boardConnected[b]) continue;
    int digit = boardDigit(b, t);
    if (digit == sentDigit[b]) continue;
    if (lastTry[b] && millis() - lastTry[b] < 1000) continue;   // retry at most once a second
    lastTry[b] = millis();
    // A missing board is reported once, then retried silently until it answers
    static bool missing[5] = { false };
    bool ok = drawChar(b, '0' + digit, true);
    if (!ok && !missing[b])
      Serial.printf("Board %d (%s) isn't answering - still trying, but won't say so again\n", b, BOARD_NAME[b]);
    if (ok && missing[b]) Serial.printf("Board %d (%s) is answering again\n", b, BOARD_NAME[b]);
    missing[b] = !ok;
    if (ok) {
      sentDigit[b] = digit;
      Serial.printf("%02d:%02d  board %d (%s) digit %d\n", t.tm_hour, t.tm_min, b, BOARD_NAME[b], digit);
    }
  }
}

// Colon LED, dimmed with PWM: 5 kHz, 12 bits (0-4095)
int ledPercent = LED_DEFAULT;

void setLed(bool on) {
  static int last = -1;
  int duty = 0;
  if (on && ledPercent > 0) {       // squared, because the eye sees half the light as nearly full
    duty = 4095L * ledPercent * ledPercent / 10000;
    if (duty < 1) duty = 1;
  }
  if (duty == last) return;
  last = duty;
  ledcWrite(LED_PIN, duty);
}

// led = show the brightness, led 10 = set and save it
void ledCommand(String arg) {
  arg.trim();
  if (arg.length()) {
    if (!isDigit(arg.charAt(0)) || arg.toInt() > 100) {
      Serial.println("Usage: led <0-100>, e.g. led 10 (0 = off)");
      return;
    }
    ledPercent = arg.toInt();
    prefs.putInt("led", ledPercent);
  }
  Serial.printf("Colon LED brightness %d %%\n", ledPercent);
}

// disp = show the round display's brightness, disp 40 = set and save it
void dispCommand(String arg) {
  arg.trim();
  if (arg == "test") {
    Serial.println("Display test, 20 s: each round display shows the number of the pin its CS is on");
    startDisplayTest();
    return;
  }
  if (arg.length()) {
    if (!isDigit(arg.charAt(0)) || arg.toInt() > 100) {
      Serial.println("Usage: disp <0-100>, e.g. disp 40 (0 = off)");
      return;
    }
    dispPercent = arg.toInt();
    prefs.putInt("disp", dispPercent);
  }
  Serial.printf("Round display brightness %d %%\n", dispPercent);
}

// grat = show the setting, grat on / grat off = set and save it
void gratCommand(String arg) {
  arg.trim();
  arg.toLowerCase();
  if (arg == "on" || arg == "off") {
    setGraticule(arg == "on");
    prefs.putBool("grat", graticule);
  } else if (arg.length()) {
    Serial.println("Usage: grat on or grat off");
    return;
  }
  Serial.printf("Graticule %s\n", graticule ? "ON" : "off");
}

// Colon LED locked to the real second (uses the sub-second part of the time)
void updateLed() {
  if (wordMode || patternMode) {     // only the time has a colon
    setLed(false);
    return;
  }
  if (!timeValid) {                  // not synced: short blink every 2 s
    setLed((millis() % 2000) < 100);
    return;
  }
  struct timeval tv;
  gettimeofday(&tv, nullptr);
  setLed((tv.tv_usec / 1000) < LED_ON_MS);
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

// ================= WEB PAGE AND OTA =================
WebServer server(80);
String webLine = "";                // a command from the page, run by loop()

void webCommand() {
  // Only our own page can send this header, so other web sites can't send commands
  if (!server.hasHeader("X-Clock")) { server.send(403, "text/plain", "no"); return; }
  if (webLine.length()) { server.send(503, "text/plain", "busy"); return; }
  String line = server.arg("plain").substring(0, 200);
  for (unsigned int i = 0; i < line.length(); i++) if ((uint8_t)line.charAt(i) < ' ') line.setCharAt(i, ' ');
  line.trim();
  webLine = line;
  server.send(200, "text/plain", "ok");
}

void webLog() {
  uint32_t from = strtoul(server.arg("from").c_str(), nullptr, 10);
  String text = Serial.since(from);
  server.sendHeader("X-Next", String(Serial.total));
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "text/plain; charset=utf-8", text);
}

// Starts both the first time WiFi is up; they keep working through WiFi drop-outs
void updateNetwork() {
  static bool started = false;
  if (!started) {
    if (WiFi.status() != WL_CONNECTED) return;
    started = true;
    MDNS.begin(HOST_NAME);
    MDNS.addService("http", "tcp", 80);
    server.on("/", HTTP_GET, []() { server.send(200, "text/html", WEB_PAGE); });
    server.on("/log", HTTP_GET, webLog);
    server.on("/cmd", HTTP_POST, webCommand);
    const char *wanted[] = { "X-Clock" };
    server.collectHeaders(wanted, 1);
    server.enableDelay(false);      // no pause in loop(), for the second hand
    server.begin();
    Serial.printf("Web page: http://%s or http://%s.local\n", WiFi.localIP().toString().c_str(), HOST_NAME);
#ifdef OTA_PASSWORD
    ArduinoOTA.setHostname(HOST_NAME);
    ArduinoOTA.setPassword(OTA_PASSWORD);
    ArduinoOTA.onStart([]() {       // the loop, and so the second hand, stands still meanwhile
      Serial.println("Upload over WiFi started");
      setLed(false);
    });
    ArduinoOTA.onEnd([]() { Serial.println("Upload done - restarting"); });
    ArduinoOTA.onError([](ota_error_t e) {
      Serial.printf("Upload failed (error %u) - still running the old sketch\n", e);
    });
    ArduinoOTA.begin();
    Serial.println("Uploads over WiFi: on");
#else
    Serial.println("Uploads over WiFi: off (no OTA_PASSWORD in secrets.h)");
#endif
  }
  server.handleClient();
#ifdef OTA_PASSWORD
  ArduinoOTA.handle();
#endif
  if (webLine.length()) {
    String line = webLine;
    Serial.printf("> %s\n", line.c_str());
    handleLine(line);
    webLine = "";
  }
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
    } else if (line.startsWith("word ") || line.startsWith("say ") || line.startsWith("reveal ") || line.startsWith("led") || line.startsWith("disp") || line.startsWith("grat") || line.startsWith("pat")) {   // a Mega would run w, s, r, l, d, g or p
      Serial.println("word, say, reveal, led, disp, grat and pat are ESP32 commands - type @ on its own first");
    } else if (line.length()) {
      sendTalkLine(line);
    }
    return;
  }
  if (line.length() == 0) return;
  if (line.charAt(0) == '@') {
    String a = line.substring(1);
    a.trim();
    String rest = "";               // "@3 q 220": q 220 is sent to the Mega too
    int sp = a.indexOf(' ');
    if (sp > 0) {
      rest = a.substring(sp + 1);
      rest.trim();
      a = a.substring(0, sp);
    }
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
    if (rest.length()) sendTalkLine(rest);
    return;
  }
  if (line.startsWith("say")) {
    sayWords(line.substring(3), false);
    return;
  }
  if (line.startsWith("reveal")) {
    sayWords(line.substring(6), true);
    return;
  }
  if (line.startsWith("grat")) {
    gratCommand(line.substring(4));
    return;
  }
  if (line.startsWith("pat")) {
    patCommand(line.substring(3));
    return;
  }
  if (line.startsWith("disp")) {
    dispCommand(line.substring(4));
    return;
  }
  if (line.startsWith("led")) {
    ledCommand(line.substring(3));
    return;
  }
  if (line.startsWith("word")) {
    showWord(line.substring(4));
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
  else if (cmd == 'q') {
    sendToAllMegas(arg.length() ? "q " + arg : String("q"));
  }
  else if (cmd == 'x') {            // time only - same result whatever state things were in
    patternMode = false;
    patternDelayed = false;
    wordMode = false;
    patternEndMs = 0;
    hourlyPattern = false;
    hourlyEveryMinute = false;
    if (everyMinutes) setEvery(everyPattern, 0, everySeconds);
    for (int b = 1; b <= 4; b++) { sentDigit[b] = -1; lastTry[b] = 0; }   // a digit stops each board's pattern
    Serial.println("Time only: pattern stopped, hourly and repeating patterns off, sending every board its digit");
  }
  else if (cmd == 'p' && arg.length() && !isDigit(arg.charAt(0))) namedPattern(arg);
  else if (cmd == 'p') {
    int sp = arg.indexOf(' ');
    int wait = sp > 0 ? arg.substring(sp + 1).toInt() : 0;
    if (patternMode) stopPattern();
    else if (patternDelayed) {
      patternDelayed = false;
      Serial.println("Pattern cancelled");
    }
    else if (wait > 0) {            // keep showing the time for a while first
      patternDelayed = true;
      patternSeconds = arg.toInt();
      patternDelayMs = millis() + wait * 1000UL;
      Serial.printf("The hands start moving in %d s (p or x cancels)\n", wait);
    }
    else startPattern(arg.toInt());
  }
  else if (cmd == 'h') {
    int sec = arg.toInt();
    if (arg.startsWith("m")) {      // h m [s]: test - every minute
      hourlyEveryMinute = !hourlyEveryMinute;
      sec = arg.substring(1).toInt();
      if (sec > 0) hourlySeconds = sec;
      if (hourlyEveryMinute) hourlyPattern = true;
    }
    else if (sec > 0) { hourlySeconds = sec; hourlyPattern = true; }
    else hourlyPattern = !hourlyPattern;
    if (!hourlyPattern) hourlyEveryMinute = false;
    Serial.printf("Hourly pattern %s (%u s %s)\n", hourlyPattern ? "ON" : "off", hourlySeconds,
                  hourlyEveryMinute ? "EVERY MINUTE - test, h m again = hourly" : "on the hour");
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
  else Serial.println("Commands: t, d [board] <0-9>, c [board] <letter>, s, b [board], a, q [us] [us] [us], p [s] [delay s], p <name> [s], p <name> <every min> <s>, p off, pat [name], h [s], h m [s], word <text> [s], say <words> [/s] [+pattern s], reveal <words> [/s] [+pattern s], led [0-100], disp [0-100/test], grat [on/off], x, @<board>[.2]");
}

// ================= SETUP / LOOP =================
void setup() {
  Serial.begin(115200);
  prefs.begin("clock");
  ledPercent = constrain(prefs.getInt("led", LED_DEFAULT), 0, 100);
  everyMinutes = constrain(prefs.getInt("everyMin", 0), 0, 720);
  everySeconds = max(1, (int)prefs.getInt("everySec", 20));
  String chosen = prefs.getString("pat", "");
  String repeating = prefs.getString("everyPat", "");
  for (int i = 0; i < PATTERN_COUNT; i++) {
    if (chosen == PATTERNS[i].name) patternChosen = i;
    if (repeating == PATTERNS[i].name) everyPattern = i;
  }
  setDatePattern(PATTERNS[everyPattern].name, everyMinutes, everySeconds);
  ledcAttach(LED_PIN, 5000, 12);
  holdDateDisplay();
  startDisplay(constrain(prefs.getInt("disp", 100), 0, 100), prefs.getBool("grat", true));
  startDateDisplay();
  esp_log_level_set("i2c.master", ESP_LOG_NONE);  // the ESP32 library's own "nack" messages
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(100000);

  Serial.println("ESP32 time master, compiled " __DATE__ " " __TIME__);
  configTzTime(TIME_ZONE, NTP_1, NTP_2);   // SNTP keeps the clock synced in the background
  connectWiFi();
}

void loop() {
  connectWiFi();
  updateNetwork();
  updatePattern();
  updateWords();
  updateClock();
  updateLed();
  if (!displayTestRunning()) {
    updateDisplay(!wordMode && !patternMode, timeValid);
    updateDateDisplay(!wordMode && !patternMode, timeValid);
  }
  pollTalkBoard();
  if (Serial.available()) handleLine(Serial.readStringUntil('\n'));
}
