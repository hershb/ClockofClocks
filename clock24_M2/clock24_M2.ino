// 24-hand clock controller - one Mega, 12 clocks in a 4 x 3 grid, 2 hands each.
//
//    1   2   3   4        Clock c has hand 2c-1 (top/front) and hand 2c
//    5   6   7   8        (bottom/back), and one IR sensor shared by both.
//    9  10  11  12
//
// CALIBRATE (once, and after any hardware change): type f to free the motors
// (or use j to jog), set every top (odd) hand pointing UP and every bottom
// (even) hand pointing DOWN, then type c. The results are saved in EEPROM, so
// they survive power-off and re-uploading - no values to paste.
//
// HOME: at power-on (once calibrated) and with h. Each hand runs CW to its
// sensor, then moves its calibrated angle, ending pointing up.
//
// Serial Monitor: 115200 baud, line ending "Newline". Commands:
//   h            home all hands
//   c            calibrate (top hands up, bottom hands down first)
//   d            show the stored calibration
//   n 5 -1.5     nudge hand 5's home position by -1.5° (saved); then h to check
//   j 5 10       jog hand 5 by 10° (- = CCW) - works before homing
//   w            wiring check: turns hands 1-24 90° CW one at a time, printing pins,
//                then a min/max voltage summary for every sensor
//   w 9          wiring check starting from hand 9
//   w 1 360      full turn per hand, so every hand passes its sensor
//   w 1 360 on Mega 1 runs hands 1-24, then signals Mega 2 (pin 18) to run 25-48
//   w 1 -360     same but CCW - a hand that goes CW instead has a DIR fault
//   v            fast sensor sweep (~3 s): all top hands turn once together, then allMega 2 is on port 23 and Mega 1 is 25

//                bottom hands, with background and peak voltage for every sensor
//   x            crosstalk test: each hand turns once alone; reports any other
//                clock's sensor that fires (~35 s)
//   i 3          one-clock sensor test: clock 3's top hand turns once, then its bottom
//                hand, showing the sensor voltage every 5° as a bar, then a summary
//   i 3 0        live sensor voltage for clock 3, motors still (wave paper in front)
//   g            staggered steps on/off (noise test - this Mega only, not saved)
//   l            this board's position (Mega 1): l 1-4 = hour tens, hour units,
//                minute tens, minute units - sets its I2C address 0x13-0x10, saved
//   q            pattern + digit speeds: q 180 = pattern, q 180 120 = pattern + digits,
//                q 400 400 400 = + homing/calibration (then c, h); q d = defaults (saved)
//   e            show which clocks are fitted (h c v x s t w skip the rest)
//   e 1 3        only clocks 1 and 3 are fitted - saved in EEPROM; e all = every clock.
//                Clock numbers are the display's (13-24 on Mega 2); set each Mega on its own USB
//   r 80         set the speed of the w, v and x tests (us per step, smaller =
//                faster; homing uses q's homing speed). Not saved.
//   t            test every hand in turn: should turn CW from UP to RIGHT
//   t 5          test hand 5 only
//   s            sensor monitor (any key to stop)
//   y            direction test: all hands turn 90° CW together, pause, then 90° CCW back
//   y 360        same with a full turn each way
//   a            alternate test: odd hands (tops) 90° CCW while even hands (bottoms) go
//                90° CW, pause, then each goes back the other way
//   a 360        same with a full turn
//   k 9          DIR finder for hand 9: steps it 20° 24 times, each time with only ONE
//                DIR pin set to CCW. The pin printed when the hand goes CCW is the
//                DIR pin its driver is really wired to
//   b            box around the edge of the grid
//   u            all hands up
//   0 - 9        show that digit (on Mega 1 this also tells Mega 2 to draw the bottom half)
//                h f u b c p o on Mega 1 are also passed on to Mega 2
//   m            show: 0-5 (5 s each), pattern 20 s, 6-9 (5 s each), 3 times (m 1 = once)
//   z            count 0-9, 2 s between digits (z 500 = 0.5 s); any key stops
//   o            pattern start position: six boxes (corners + middle pair)
//   p            start / pause the continuous pattern (starts from the six boxes)
//   f            free the motors so hands can be turned by hand
// Angles: 0 = up, 90 = right, 180 = down, 270 = left.

#include <EEPROM.h>
#include <Wire.h>

// ================= SERIAL MONITOR ON/OFF =================
// 1 = normal: commands and all the diagnostics over USB (115200 baud).
// 0 = no Serial Monitor: nothing is printed and USB commands are ignored, so no
//     time is spent printing. All the diagnostic code stays in the sketch - set
//     back to 1 to use it. The clock still homes at power-up (once calibrated) and
//     takes digits/commands from the ESP32 (Mega 1) and from Mega 1 (Mega 2).
#define SERIAL_MONITOR 1

#if !SERIAL_MONITOR
// Stands in for Serial: every call does nothing and is compiled away.
struct NoSerial {
  void begin(unsigned long) {}
  void setTimeout(unsigned long) {}
  int available() { return 0; }
  int read() { return -1; }
  String readStringUntil(char) { return String(); }
  size_t println() { return 0; }
  template <typename T> size_t print(const T &) { return 0; }
  template <typename T> size_t print(const T &, int) { return 0; }
  template <typename T> size_t println(const T &) { return 0; }
    template <typename T> size_t println(const T &, int) { return 0; }
  void remoteLine(const char *, uint8_t) {}
  uint8_t outRead(uint8_t *, uint8_t) { return 0; }
};
NoSerial noSerial;
#define Serial noSerial
#else
// Serial that also works over I2C (2026-12-16), so a Mega 1 with no USB can be used
// from the ESP32's Serial Monitor (its @ command). A command line from the ESP32
// ('T' message) arrives exactly as if typed in this Mega's Serial Monitor (so
// "any key stops" works too), and everything printed also goes into a buffer the
// ESP32 collects. The USB Serial Monitor works as before. Both Megas are on I2C.
class RemoteSerial : public Stream {
public:
  void begin(unsigned long baud) { Serial.begin(baud); }
  int available() { return Serial.available() + inCount; }
  int read() {
    if (Serial.available()) return Serial.read();
    if (!inCount) return -1;
    char c = inBuf[inPos++];
    if (inPos >= inCount) {
      inPos = 0;
      inCount = 0;  // last: the I2C interrupt only fills the buffer when this is 0
    }
    return c;
  }
  int peek() {
    if (Serial.available()) return Serial.peek();
    return inCount ? inBuf[inPos] : -1;
  }
  void flush() { Serial.flush(); }
  size_t write(uint8_t c) {
    Serial.write(c);
    outPush(c);
    return 1;
  }
  size_t write(const uint8_t *b, size_t n) {
    Serial.write(b, n);
    for (size_t i = 0; i < n; i++) outPush(b[i]);
    return n;
  }
  using Print::write;

  // From the I2C interrupt: a command line from the ESP32 (dropped if the last
  // one hasn't been read yet). Old unread output is thrown away, so the ESP32
  // sees the answer to this command.
  void remoteLine(const char *s, uint8_t n) {
    if (inCount) return;
    if (n > sizeof(inBuf) - 1) n = sizeof(inBuf) - 1;
    memcpy(inBuf, s, n);
    inBuf[n] = '\n';
    inPos = 0;
    outTail = outHead;
    inCount = n + 1;
  }
  // From the I2C interrupt: up to max bytes of printed output for the ESP32
  uint8_t outRead(uint8_t *dst, uint8_t max) {
    uint8_t n = 0;
    while (n < max && outTail != outHead) dst[n++] = outBuf[outTail++];
    return n;
  }
  uint16_t lost = 0;  // output bytes dropped because the ESP32 wasn't collecting

private:
  volatile uint8_t inCount = 0;
  uint8_t inPos = 0;
  char inBuf[40];
  volatile uint8_t outHead = 0, outTail = 0;  // 256-byte ring: uint8_t indexes wrap by themselves
  uint8_t outBuf[256];
  void outPush(uint8_t c) {
    uint8_t next = outHead + 1;
    if (next == outTail) {  // full - keep what's there, drop the new byte
      lost++;
      return;
    }
    outBuf[outHead] = c;
    outHead = next;
  }
};
RemoteSerial remoteSerial;
#define Serial remoteSerial
#endif

// ================= PINS =================
// ================= BOARD =================
// The display is two Megas: Mega 1 drives the top half (hands 1-24, clocks
// 1-12), Mega 2 the bottom half (hands 25-48, clocks 13-24). Set this per board.
const int BOARD_ID = 2;
const int HAND_BASE  = (BOARD_ID - 1) * 24;   // added to every hand number printed
const int CLOCK_BASE = (BOARD_ID - 1) * 12;   // added to every clock number printed
// Link wire: Mega 1 pin 18 -> Mega 2 pin 18, plus a GND wire between the boards.
// The wire rests HIGH (Mega 2's pull-up) and Mega 1 sends Mega 2 one LOW pulse;
// its length says what to do:
//   20, 30 ... 110 ms   show digit 0 ... 9 (sent before Mega 1 moves, so both
//                       halves draw together)
//   130 h  140 f  150 u  160 b  170 c  180 p  190 o   (Mega 2 runs the same command)
//   210 220 230 240 ms  board position 1-4 (see BOARD POSITION)
//   300 - 1260 ms       wiring check on hands 25-48, in 45 deg units (see signalMega2)
// 2026-12-16: was idle LOW / HIGH pulses, but while Mega 1 resets (e.g. plugging in
// its USB) it lets go of the wire, which floated HIGH for ~1 s and Mega 2 read it
// as w 25 360. Resting HIGH, a Mega 1 that lets go just leaves the wire idle.
// Both Megas must run this version (old + new don't understand each other).
const int LINK_PIN = 18;

// I2C from the ESP32 (Mega pins 20 SDA / 21 SCL, through the level shifter).
// Mega 1 takes digits and commands and passes them on to Mega 2 over the link.
// Both Megas take @ text lines (see RemoteSerial and BOARD POSITION).
// Messages: 'D', digit 0-9 -> show that digit (this board's digit of the time)
//            'S', anything    -> the next read returns 0xB1 = hands moving or about to,
//                                0xB0 = finished (the ESP32 times its words with it)
//            'L', A-Z or _    -> show that letter (sent to both Megas; _ = blank)
//            'C', letter      -> run that command, e.g. 'C','h' = home
// 2026-12-25: shapes and patterns kept on the ESP32 (its shapes.h) - see SHAPES AND PATTERNS
// FROM THE ESP32. Sent to both Megas, angles in 1.5 deg units (240 = a full turn):
//            'A', how, speed (2 bytes, low first), 24 angles -> move the hands there
//            'M', stage 0-15, times, span, speed (2 bytes), 24 signed turns -> store a stage
//            'G', number of stages -> run the stored stages over and over
//            'S', 1           -> the next read returns 0xA1 = this sketch knows A, M and G
// I2C address: 0x10-0x13 from the board position (l command, BOARD POSITION)
volatile int i2cDigit = -1;         // waiting to be shown (set in the I2C interrupt)
volatile char i2cLetter = 0;       // A-Z or _ (blank) waiting to be shown - sent to BOTH Megas
volatile bool handsMoving = false;  // true during a move
volatile uint8_t i2cAskBusy = 0;    // the ESP32 sent 'S': its next read gets "busy or not" (1) or the version (2) instead of text
volatile char i2cCommands[4];      // commands from the ESP32 waiting, oldest first (so o then p both arrive)
volatile uint8_t i2cCmdHead = 0, i2cCmdTail = 0;

// EN is ONE wire shared by all 48 drivers and BOTH Megas' pin 19. LOW = motors on.
// So the two Megas never fight, neither ever drives it HIGH: "on" = drive LOW,
// "off" = let go (input with pull-up). The motors are on while EITHER Mega wants
// them on, and off only once both have let go.
const int EN_PIN = 19;

const int NUM_PAIRS = 12;           // clocks
const int NUM_HANDS = NUM_PAIRS * 2;

// Shapes and patterns from the ESP32, filled in by the I2C interrupt
struct Stage {               // one stage of a pattern
  uint8_t times;             // how often the turns below are repeated
  uint8_t span;              // the largest turn of ANY hand on the whole display, so that
                             // every Mega takes equally long over it
  uint16_t speedUs;          // us per half-step, 0 = the pattern speed set with q
  int8_t turn[NUM_HANDS];    // + = CW, - = CCW, 1.5 deg units
};
const uint8_t MAX_STAGES = 16;
Stage stages[MAX_STAGES];
volatile uint16_t stagesLoaded = 0;       // bit n = stage n has arrived since the last shape
volatile uint8_t i2cGo = 0;               // number of stages to run, waiting to start
uint8_t i2cShape[3 + NUM_HANDS];          // how, speed low, speed high, angles
volatile bool i2cShapeWaiting = false;

// Odd hands are the top (front) hand on each shaft
//                    clock:   1       2       3       4       
//                             5       6       7       8       
//                             9      10      11      12
// Test wiring: clocks 5<->6 and 7<->8 are swapped on the cable, and on clocks
// 5-8 the top and bottom hands are swapped, so their pins are rearranged here
// Set PCB_REV3 to 1 when this Mega is plugged into the rev 3 clock PCB (Megas on the
// back). Its pins were re-assigned on 2026-11-29 so the PCB tracks don't cross -
// the order looks random but must match the board exactly. Hand n here = PCB hand 24+n.
#define PCB_REV3 1
#if PCB_REV3
// On the rev 3 PCB the driver the board calls hand 1 (net 1S/1D) turns the
// BOTTOM hand, so each clock's two entries are swapped here: odd hand = top.
//                     HAND NUMBER          1   2   3   4   5   6   7   8   9  10  11  12  13  14  15  16  17  18  19  20  21  22  23  24
const uint8_t STEP_PINS[NUM_HANDS]   = {   7,   8,  16,  17,  25,  29,  31,  42,  10,   6,  15,  24,  27,  40,  43,  50,  A0,  11,   2,  26,  37,  47,  51,  53 };
const uint8_t DIR_PINS[NUM_HANDS]    = {  A4,   4,  48,  23,  28,  32,  33,  39,  12,   5,  A3,  22,  30,  35,  44,  46,  13,   9,  14,  34,  36,  45,  49,  52 };
//                     CLOCK                1    2    3    4    5    6    7    8    9   10   11   12
const uint8_t SENSOR_PINS[NUM_PAIRS] = { A7, A12, A5, A11, A1, A6, A9, A10, A2, A8, A13, A14 };
#else
//                     HAND NUMBER        1   2    3   4    5   6    7   8   9   10   11   12   13  14   15  16   17  18   19  20   21  22   23  24
const uint8_t STEP_PINS[NUM_HANDS]   = {  3,  5,   7,  9,  11, 13,  15, 17, 31,  33,  35,  37,  23, 25,  27, 29,  53, 51,  49, 47,  39, 41,  43, 45 };
// MEGA 2 test wiring: the DIR wires are shifted by one row of clocks - each
// driver follows the DIR pin of the hand 8 further on (found with k: hand 1 -> 30,
// 9 -> 52, 10 -> 50, 11 -> 48). Hands 17-24 wrap round to the top row's pins
// 2-16. All 24 confirmed with w 1 -360 (2026-11-28).
// Normal DIR order was:                    2,  4,   6,  8,  10, 12,  14, 16, 30,  32,  34,  36,  22, 24,  26, 28,  52, 50,  48, 46,  44, 42,  40, 38
const uint8_t DIR_PINS[NUM_HANDS]    = {  30, 32,  34, 36,  22, 24,  26, 28, 52,  50,  48,  46,  38, 40,  42, 44,   2,  4,   6,  8,  10, 12,  14, 16 };
const uint8_t SENSOR_PINS[NUM_PAIRS] = { A0, A1,  A2, A3,  A4, A5,  A8, A9, A10, A11, A12, A13 };
#endif

// For Mega 2
// //                  HAND NUMBER        1   2     3   4   5   6    7   8   9   10   11   12   13  14   15  16   17  18   19  20   21  22   23  24
// const uint8_t STEP_PINS[NUM_HANDS]   = {  17,  11,  13,  3,  5,  7,  15, 9, 31,  33,  35,  37,  23, 25,  27, 29,  53, 51,  49, 47,  39, 41,  43, 45 };
// const uint8_t DIR_PINS[NUM_HANDS]    = {  16,  6,  12,  2,  4,  10,  14, 8, 30,  32,  34,  36,  22, 24,  26, 28,  52, 50,  48, 46,  38, 40,  42, 44 };
// const uint8_t SENSOR_PINS[NUM_PAIRS] = { A0, A1,  A2, A3,  A4, A5,  A8, A9, A10, A11, A12, A13 };

// Change pin assignment when using the shield
//                        HAND NUMBER        1   2    3   4    5   6    7   8    9  10   11   12   13  14   15  16   17  18   19  20   21  22   23  24
// const uint8_t STEP_PINS[NUM_HANDS]   = {  3,  5,   7,  9,  11, 13,  15, 17,  23, 25,  27,  29,  31, 33,  35, 37,  39, 41,  43, 45,  47, 49,  51, 53 };
// const uint8_t DIR_PINS[NUM_HANDS]    = {  2,  4,   6,  8,  10, 12,  14, 16,  22, 24,  26,  28,  30, 32,  34, 36,  38  40,  42, 44,  46, 48,  50, 52 };
// const uint8_t SENSOR_PINS[NUM_PAIRS] = { A0, A1,  A2, A3,  A4, A5,  A6, A7,  A8, A9,  A10, A11 };

const int DETECTED = HIGH;          // sensor reads 1 when a hand reflects
const int CW = LOW;                 // DIR level that turns the hands clockwise from the front

// ================= MOTOR SETUP =================
// Microstepping is set by the drivers' MS1/MS2 pins. The test rig left them open
// (pulled low inside the TMC2208 = 8x); the rev 3 PCB ties them to 5V = 16x, so
// a turn takes twice the steps. Step delays are divided by the same factor so
// the hands keep the same speed in degrees per second.
#if PCB_REV3
// 2026-12-06: MS1/MS2 read 5V on the rev 3 board, but every driver moves as 8x
// (j 1 90 = half turn with 2, exactly repeatable), so 8x is used. If j 1 90 ever
// moves only an eighth of a turn, the drivers have gone to 16x: set this to 2.
const int MICROSTEP_SCALE = 1;  // 8x (2 = 16x)
#else
const int MICROSTEP_SCALE = 1;  // 8x
#endif
const long STEPS_PER_REV = 180L * 64 * MICROSTEP_SCALE;  // steps per turn of the hand (11,520 at 8x, 23,040 at 16x)
// Speed: all step delays below are divided by this. On the rev 3 board the hands
// ran smoothly at twice the old speed (100 us/step at 8x) and chatter at 200 us,
// so rev 3 uses 2. The r command still changes the w, v, x and i test speed.
#if PCB_REV3
const int SPEED_FACTOR = 2;
#else
const int SPEED_FACTOR = 1;
#endif

// Where each hand is set by hand before calibrating: top hands up, bottom
// hands down, so each clock's pair forms one straight vertical line.
const float CAL_START_TOP    = 0;
const float CAL_START_BOTTOM = 180;

// ================= SHAPES =================
// Box around the edge of the grid. Top hands draw the top and bottom edges'
// joins on one layer and bottom hands on the other, so every line meets a
// hand at the same height. Clocks 6 and 7 are inside the box and park at
// 7:30 (225°).
//                            clock:      1        2        3        4        5        6        7        8        9       10       11       12
const float BOX_DEGREES[NUM_HANDS] = { 90,180, 270, 90,  90,270, 270,180, 180,  0, 225,225, 225,225, 180,  0,   0, 90,  90,270, 270, 90,   0,270 };
const float UP_DEGREES[NUM_HANDS]  = { 0 };

// Digits: this Mega's 12 clocks draw the top half of a digit (the other Mega
// draws the bottom half). One row per digit, two angles (top, bottom hand) per clock.
// MEGA 2 = BOTTOM HALF of each digit (clock 13 sits under clock 9, 21 is the
// bottom-left). Same style as the top half: outline strokes, 225 = unused clock.
// 0 and 3 are the top half mirrored (rows reversed, angle a -> 180 - a); 2 is the
// top half turned 180 deg (rows and columns reversed, angle a -> a + 180).
//                           clock:   13       14       15       16       17       18       19       20       21       22       23       24
const int16_t DIGITS[10][NUM_HANDS] PROGMEM = {     // stored in flash, not RAM
  /* 0 */                      {180,  0,   0,180,   0,180, 180,  0,   0,180,  90,  0, 270,  0,   0,180,  90,  0, 270, 90,  90,270, 270,  0 },
  /* 1 */                      { 225,225, 225,225, 180,  0, 180,  0, 225,225, 225,225,   0,180,   0,180, 225,225, 225,225,  90,  0, 270,  0 },   // right column ends
  /* 2 */                      {180,  0, 180, 90,  90,270, 270,  0,   0,180,   0, 90,  90,270, 270,180,  90,  0, 270, 90,  90,270, 270,  0 },   // 180 deg rotation of the top half
  /* 3 */                      { 90,  0, 270, 90, 180,270, 180,  0,  90,180, 270, 90,   0,270,   0,180,  90,  0, 270, 90,  90,270, 270,  0 },   // mirror of the top half
  /* 4 */                      {  90,  0, 270, 90, 180,270, 180,  0, 225,225, 225,225,   0,180,   0,180, 225,225, 225,225,  90,  0, 270,  0 },   // middle bar, then right column ends
  /* 5 */                      {  90,  0, 270, 90, 180,270, 180,  0,  90,180, 270, 90,   0,270,   0,180,  90,  0, 270, 90,  90,270, 270,  0 },   // middle bar, right column, bottom bar
  /* 6 */                      { 180,  0,  90,180, 270,180, 180,  0,   0,180,  90,  0, 270,  0,   0,180,  90,  0, 270, 90,  90,270, 270,  0 },   // closed bottom loop
  /* 7 */                      { 225,225, 225,225, 180,  0, 180,  0, 225,225, 225,225,   0,180,   0,180, 225,225, 225,225,  90,  0, 270,  0 },   // bottom half same as 1
  /* 8 */                      { 180, 45,  90,180, 270,180, 180,315,   0,180,  90,  0, 270,  0,   0,180,  90,  0, 270, 90,  90,270, 270,  0 },   // like 6, with waist hands 26/32 angled in
  /* 9 */                      {  90,  0, 270, 90, 180,270, 180,  0,  90,180, 270, 90,   0,270,   0,180,  90,  0, 270, 90,  90,270, 270,  0 },   // bottom half same as 5
};
const bool DIGIT_DEFINED[10] = { true, true, true, true, true, true, true, true, true, true };

// ================= LETTERS =================
// 2026-12-23: A-Z, one letter per board (the bottom half is on this Mega). Designed and
// drawn by letters/letters.py - change them there and copy letters_table.txt here.
const int16_t LETTERS[26][NUM_HANDS] PROGMEM = {  // stored in flash, not RAM
  /* A */ { 180,0, 90,0, 0,270, 0,180, 180,0, 90,180, 180,270, 0,180, 90,0, 0,270, 90,0, 0,270 },
  /* B */ { 180,0, 180,90, 270,180, 315,180, 180,0, 90,0, 0,270, 0,225, 90,0, 90,270, 45,270, 225,225 },
  /* C */ { 180,0, 0,180, 225,225, 225,225, 135,0, 0,90, 270,90, 270,180, 225,225, 90,315, 90,270, 0,270 },
  /* D */ { 180,0, 180,0, 0,180, 0,180, 180,0, 90,0, 0,270, 0,225, 90,0, 90,270, 45,270, 225,225 },
  /* E */ { 180,0, 90,180, 0,270, 225,225, 180,0, 0,90, 270,90, 270,180, 90,0, 90,270, 90,270, 0,270 },
  /* F */ { 180,0, 90,180, 0,270, 225,225, 180,0, 0,180, 225,225, 225,225, 90,0, 0,270, 225,225, 225,225 },
  /* G */ { 180,0, 0,180, 180,90, 270,180, 135,0, 0,90, 270,0, 0,180, 225,225, 90,315, 90,270, 0,270 },
  /* H */ { 180,0, 90,180, 180,270, 0,180, 180,0, 0,180, 180,0, 0,180, 90,0, 0,270, 90,0, 0,270 },
  /* I */ { 225,225, 180,0, 0,180, 225,225, 180,90, 270,0, 0,90, 270,180, 90,0, 90,270, 90,270, 0,270 },
  /* J */ { 180,90, 270,180, 180,0, 0,180, 135,0, 0,90, 270,0, 0,225, 225,225, 90,315, 45,270, 225,225 },
  /* K */ { 180,0, 135,180, 0,135, 225,225, 180,0, 0,180, 180,315, 315,180, 90,0, 0,270, 90,0, 0,270 },
  /* L */ { 180,0, 0,180, 225,225, 225,225, 180,0, 0,90, 270,90, 270,180, 90,0, 90,270, 90,270, 0,270 },
  /* M */ { 0,180, 180,0, 180,0, 0,180, 0,180, 180,0, 180,0, 0,180, 0,90, 270,0, 90,0, 0,270 },
  /* N */ { 180,0, 135,180, 225,225, 0,180, 180,0, 0,180, 180,315, 0,180, 90,0, 0,270, 90,0, 0,270 },
  /* O */ { 180,0, 180,0, 0,180, 0,180, 135,0, 90,0, 0,270, 0,225, 225,225, 90,315, 45,270, 225,225 },
  /* P */ { 180,0, 90,180, 45,270, 225,225, 180,0, 0,180, 225,225, 225,225, 90,0, 0,270, 225,225, 225,225 },
  /* Q */ { 180,0, 180,0, 0,225, 0,180, 135,0, 45,0, 315,135, 0,225, 225,225, 90,315, 45,270, 315,315 },
  /* R */ { 180,0, 135,180, 45,135, 225,225, 180,0, 0,180, 180,315, 315,180, 90,0, 0,270, 90,0, 0,270 },
  /* S */ { 225,225, 315,90, 270,180, 180,315, 90,180, 90,270, 0,270, 225,0, 0,90, 270,90, 270,45, 225,225 },
  /* T */ { 225,225, 180,0, 0,180, 225,225, 225,225, 180,0, 0,180, 225,225, 225,225, 90,0, 0,270, 225,225 },
  /* U */ { 180,0, 0,180, 180,0, 0,180, 180,0, 0,90, 270,0, 0,180, 90,0, 90,270, 90,270, 0,270 },
  /* V */ { 180,0, 0,180, 0,180, 180,0, 135,0, 0,135, 0,225, 225,0, 225,225, 315,135, 45,225, 225,225 },
  /* W */ { 180,0, 0,45, 0,315, 180,0, 180,0, 225,45, 135,315, 180,0, 45,0, 225,225, 225,225, 315,0 },
  /* X */ { 225,225, 0,225, 0,135, 225,225, 45,180, 180,45, 180,315, 315,180, 0,90, 270,0, 90,0, 0,270 },
  /* Y */ { 225,225, 0,180, 180,0, 225,225, 225,225, 0,180, 180,0, 225,225, 225,225, 0,90, 270,0, 225,225 },
  /* Z */ { 180,45, 45,180, 225,225, 225,225, 180,0, 0,90, 270,90, 270,180, 90,0, 90,270, 90,270, 0,270 },
};

// Pattern start: six equal 2 x 2 boxes over the whole 4 x 6 display - one in
// each corner and two in the middle (the middle pair straddles the two Megas).
// Both hands of every clock point at the centre of its box, so the four
// clocks of a box meet in the middle (135 / 225 / 45 / 315).
//   Mega 1 rows:  top of boxes / bottom of boxes / top of middle boxes
//   Mega 2 rows:  bottom of middle boxes / top of boxes / bottom of boxes
//                         clock:   13       14       15       16       17       18       19       20       21       22       23       24
const float PATTERN_START[NUM_HANDS] = {  45, 45, 315,315,  45, 45, 315,315, 135,135, 225,225, 135,135, 225,225,  45, 45, 315,315,  45, 45, 315,315 };

// Continuous pattern: every step turns each hand 45° (+ = CW, - = CCW).
// Top hands CW, bottom hands CCW, so each clock's hands scissor open and shut.
//                      clock:    1        2        3        4        5        6        7        8        9       10       11       12
const float SPIN_MOVE[NUM_HANDS]   = { 45,-45,  45,-45,  45,-45,  45,-45,  45,-45,  45,-45,  45,-45,  45,-45,  45,-45,  45,-45,  45,-45,  45,-45 };

// ================= TIMING =================
// Homing and calibration must use the same speed, or the sensor triggers at a
// slightly different point and the stored calibration no longer matches.
#if PCB_REV3
// ONE speed for everything on rev 3 (homing, calibration, shapes, digits, pattern and
// the starting r). 2026-12-09: the motors resonate and grind around r 90 (hand 43:
// 90 grinds, 108 quiet), so keep clear of that band. Changing it changes homing,
// so type c after uploading.
const unsigned int REV3_SPEED_US = 108;  // us per half-step (= r value); bigger = slower
const unsigned int STEP_DELAY_US = REV3_SPEED_US;          // homing + calibration (smaller = faster)
#else
const unsigned int STEP_DELAY_US = 200 / SPEED_FACTOR;  // homing + calibration - quietest speed (smaller = faster)
#endif
#define TICK_US (homeSpeedUs * 2UL)  // homing + calibration tick - q can change homeSpeedUs

#if PCB_REV3
const unsigned int PATTERN_STEP_DELAY_US = REV3_SPEED_US;  // shapes, digits and jog
// 2026-12-09: the running pattern (p, and the pattern in m) has its own, slower speed -
// 108 looked too fast and was noisy there. 180 = 4.1 s per turn, quietest (Hersh, r 180).
const unsigned int SPIN_STEP_DELAY_US = 180;  // bigger = slower; try it first with r 150 + w
#else
const unsigned int PATTERN_STEP_DELAY_US = 200 / SPEED_FACTOR;  // shapes, jog and test
const unsigned int SPIN_STEP_DELAY_US = 300 / SPEED_FACTOR;     // the running pattern (p) - bigger = slower
#endif
// What's actually used - q changes these while running (see SPEEDS YOU CAN CHANGE)
unsigned int shapeSpeedUs = PATTERN_STEP_DELAY_US;  // digits, shapes, jog
unsigned int homeSpeedUs = STEP_DELAY_US;           // homing + calibration (change = recalibrate)
unsigned int patternSpeedUs = SPIN_STEP_DELAY_US;  // the running pattern
#define PATTERN_TICK_US (shapeSpeedUs * 2UL)

const long HOME_MAX_STEPS = STEPS_PER_REV * 2;   // give up after 2 turns
const long CLEAR_MARGIN = 100L * MICROSTEP_SCALE;                 // extra steps past the sensor when clearing
const long CHECK_STEPS    = STEPS_PER_REV / 4;   // 90° - if still blocked after this, it's the other hand

// true = keep the motors powered after moves so hands can't drift
const bool HOLD_POSITION = true;

// ================= STATE =================
long remaining[NUM_HANDS];          // steps left in each hand's current homing move
long calSteps[NUM_HANDS];           // calibration: steps from the start position to the trigger
long handPos[NUM_HANDS];            // steps CW from "up" - valid once homed
bool homed = false;
long moved[NUM_HANDS];              // homing: steps each hand has turned so far
long triggerAt[NUM_HANDS];          // homing: value of moved[] when the sensor saw the hand

enum PairState : uint8_t {
  // homing
  H_CLEAR_A,    // moving the top hand off the sensor
  H_CLEAR_B,    // still blocked, so moving the bottom hand off
  H_SEEK_A,     // top hand running to the sensor
  H_LEAVE_B,    // making sure the bottom hand starts clear of the sensor
  H_SEEK_B,     // bottom hand running to the sensor
  // calibration
  C_LEAVE_A,    // top hand moving off the sensor (if it starts on it)
  C_SEEK_A,     // top hand running to the sensor, counting steps
  C_LEAVE_B,
  C_SEEK_B,
  // both
  S_FINISH,     // waiting for the last move to end
  S_DONE,
  S_ERROR
};
PairState pairState[NUM_PAIRS];
long pairCount[NUM_PAIRS];

// ================= FAST PIN ACCESS =================
// digitalWrite() takes ~4 µs; with 24 hands that's longer than a step tick.
// These write the port registers directly (well under 1 µs each).
volatile uint8_t *stepPort[NUM_HANDS];
volatile uint8_t *dirPort[NUM_HANDS];
volatile uint8_t *sensorPort[NUM_PAIRS];
uint8_t stepMask[NUM_HANDS], dirMask[NUM_HANDS], sensorMask[NUM_PAIRS];

void setupPins() {
  for (int m = 0; m < NUM_HANDS; m++) {
    pinMode(STEP_PINS[m], OUTPUT);
    pinMode(DIR_PINS[m], OUTPUT);
    stepPort[m] = portOutputRegister(digitalPinToPort(STEP_PINS[m]));
    stepMask[m] = digitalPinToBitMask(STEP_PINS[m]);
    dirPort[m]  = portOutputRegister(digitalPinToPort(DIR_PINS[m]));
    dirMask[m]  = digitalPinToBitMask(DIR_PINS[m]);
  }
  for (int p = 0; p < NUM_PAIRS; p++) {
    pinMode(SENSOR_PINS[p], INPUT);
    sensorPort[p] = portInputRegister(digitalPinToPort(SENSOR_PINS[p]));
    sensorMask[p] = digitalPinToBitMask(SENSOR_PINS[p]);
  }
}

inline void stepHigh(int m) { *stepPort[m] |= stepMask[m]; }
inline void stepLow(int m)  { *stepPort[m] &= ~stepMask[m]; }

inline void setDirection(int m, bool cw) {
  bool high = cw ? (CW == HIGH) : (CW != HIGH);
  if (high) *dirPort[m] |= dirMask[m];
  else      *dirPort[m] &= ~dirMask[m];
}

inline bool sensorDetected(int p) {
  bool high = (*sensorPort[p] & sensorMask[p]) != 0;
  return high == (DETECTED == HIGH);
}

// ================= ENABLE =================
bool steppersOn = false;

void enableSteppers() {
  if (steppersOn) return;           // already on - no delay, so back-to-back moves run smoothly
  digitalWrite(EN_PIN, LOW);        // pull-up off first, so the pin goes straight to LOW...
  pinMode(EN_PIN, OUTPUT);          // ...when it becomes an output
  delay(5);                         // let the drivers power up the coils
  steppersOn = true;
}

void disableSteppers() {
  pinMode(EN_PIN, INPUT_PULLUP);    // let go - never drive HIGH (the other Mega may be driving LOW)
  steppersOn = false;
}

long degreesToSteps(float degrees) {
  return (long)(STEPS_PER_REV * degrees / 360.0 + 0.5);
}

bool isTopHand(int m) { return m % 2 == 0; }

void printHand(int m) {
  Serial.print(F("Hand "));
  Serial.print(m + 1 + HAND_BASE);
  Serial.print(F(" (clock "));
  Serial.print(m / 2 + 1 + CLOCK_BASE);
  Serial.print(isTopHand(m) ? ", top)" : ", bottom)");
}

// ================= FITTED CLOCKS =================
// Which of this Mega's 12 clocks are fitted, so h, c, v, x, s, t and w can be
// used while the board is only partly built. Set with e; saved in EEPROM (after
// the calibration) so it survives power-off and re-uploading. Unfitted clocks
// are skipped by homing and calibration (their stored calibration is kept) and
// their sensors are ignored. Shapes still pulse their pins (harmless).
const uint16_t ALL_CLOCKS = (1u << NUM_PAIRS) - 1;
uint16_t fittedMask = ALL_CLOCKS;  // bit p = clock p+1 of this Mega
const int FITTED_EEPROM_ADDR = 200;  // the calibration uses the first 100 bytes
const uint32_t FITTED_MAGIC = 0xF1770001;
struct FittedData {
  uint32_t magic;
  uint16_t mask;
};

inline bool clockFitted(int p) {
  return fittedMask & (1u << p);
}
inline bool handFitted(int m) {
  return clockFitted(m / 2);
}

void loadFitted() {
  FittedData d;
  EEPROM.get(FITTED_EEPROM_ADDR, d);
  fittedMask = (d.magic == FITTED_MAGIC && (d.mask & ALL_CLOCKS)) ? (d.mask & ALL_CLOCKS) : ALL_CLOCKS;
}

void saveFitted() {
  FittedData d;
  d.magic = FITTED_MAGIC;
  d.mask = fittedMask;
  EEPROM.put(FITTED_EEPROM_ADDR, d);
}

void printFitted() {
  Serial.print(F("Fitted clocks:"));
  if (fittedMask == ALL_CLOCKS) {
    Serial.println(F(" all 12"));
    return;
  }
  for (int p = 0; p < NUM_PAIRS; p++) {
    if (!clockFitted(p)) continue;
    Serial.print(' ');
    Serial.print(p + 1 + CLOCK_BASE);
  }
  Serial.println(F("   (the others are skipped - e all to use every clock)"));
}

// e            show the fitted clocks
// e 1 3 4      only these clocks are fitted (display numbers; Mega 2 also takes 1-12)
// e all        every clock fitted
void fittedCommand(String args) {
  args.replace(',', ' ');
  args.trim();
  if (args.length() == 0) {
    printFitted();
    return;
  }
  if (args == "all") {
    fittedMask = ALL_CLOCKS;
  } else {
    uint16_t mask = 0;
    while (args.length()) {
      int sp = args.indexOf(' ');
      String tok = sp < 0 ? args : args.substring(0, sp);
      args = sp < 0 ? String() : args.substring(sp + 1);
      args.trim();
      int clk = tok.toInt();
      if (CLOCK_BASE && clk > CLOCK_BASE) clk -= CLOCK_BASE;
      if (clk < 1 || clk > NUM_PAIRS) {
        Serial.print(F("Clock "));
        Serial.print(tok);
        Serial.println(F(" is not on this Mega - ignored"));
        continue;
      }
      mask |= 1u << (clk - 1);
    }
    if (!mask) {
      Serial.println(BOARD_ID == 1 ? F("Usage: e <clocks 1-12> or e all - nothing changed")
                                   : F("Usage: e <clocks 13-24> or e all - nothing changed"));
      return;
    }
    fittedMask = mask;
  }
  saveFitted();
  printFitted();
  homed = false;  // a newly fitted clock's position isn't known yet
  Serial.println(F("Saved. Type h to home (or c to calibrate the new clocks)."));
}

// ================= BOARD POSITION =================
// Which digit of the clock this board shows. It sets both Megas' I2C addresses, so
// all four boards run the same sketch. Set it once with l on each board's Mega 1;
// saved in EEPROM. Mega 1 tells its Mega 2 over the link at power-up and after l
// (pulse 210/220/230/240 ms), and Mega 2 saves it too.
//   Mega 1: 1 = hour tens 0x13, 2 = hour units 0x12, 3 = minute tens 0x11, 4 = minute units 0x10
//   Mega 2: the same + 0x10 (0x23-0x20) - only for the ESP32's @ talk mode
const int POSITION_EEPROM_ADDR = 220;  // after the fitted clocks (200-205)
const uint32_t POSITION_MAGIC = 0xB0A2D001;
struct PositionData {
  uint32_t magic;
  uint8_t pos;
};
uint8_t boardPosition = 4;  // not set yet = minute units (0x10), the first board's address
const char *const POSITION_NAMES[5] = { "", "hour tens", "hour units", "minute tens", "minute units" };

uint8_t i2cAddress() {
  return (BOARD_ID == 1 ? 0x10 : 0x20) + (4 - boardPosition);
}

void loadPosition() {
  PositionData d;
  EEPROM.get(POSITION_EEPROM_ADDR, d);
  boardPosition = (d.magic == POSITION_MAGIC && d.pos >= 1 && d.pos <= 4) ? d.pos : 4;
}

void printPosition() {
  Serial.print(F("Board position "));
  Serial.print(boardPosition);
  Serial.print(F(" = "));
  Serial.print(POSITION_NAMES[boardPosition]);
  Serial.print(F(", I2C address 0x"));
  Serial.println(i2cAddress(), HEX);
}

// Starts (or restarts) I2C on this Mega's address
void startI2C() {
  Wire.begin(i2cAddress());
  Wire.onReceive(onI2CReceive);
  Wire.onRequest(onI2CRequest);  // ESP32 collects printed output
}

// Saves a new position and answers on the new address straight away
void setPosition(uint8_t p) {
  boardPosition = p;
  PositionData d;
  d.magic = POSITION_MAGIC;
  d.pos = boardPosition;
  EEPROM.put(POSITION_EEPROM_ADDR, d);
  startI2C();
}

// Mega 1: tells Mega 2 the position (Mega 2 decodes it in checkLink)
void sendPositionToMega2() {
  if (BOARD_ID == 1) sendLinkPulse(210 + (boardPosition - 1) * 10UL);
}

// l          show this board's position
// l 3        this board is position 3 (minute tens) - saved, new address used at once
void positionCommand(String args) {
  args.trim();
  if (args.length() == 0 || BOARD_ID != 1) {
    printPosition();
    if (BOARD_ID != 1) Serial.println(F("Mega 2 takes its position from Mega 1 - set it there with l"));
    else Serial.println(F("l <1-4> to change: 1 hour tens, 2 hour units, 3 minute tens, 4 minute units"));
    return;
  }
  int p = args.toInt();
  if (p < 1 || p > 4) {
    Serial.println(F("Usage: l <1-4>  (1 hour tens, 2 hour units, 3 minute tens, 4 minute units)"));
    return;
  }
  setPosition(p);
  sendPositionToMega2();
  Serial.print(F("Saved (and sent to Mega 2). "));
  printPosition();
}

// ================= SPEEDS YOU CAN CHANGE (q) =================
// 2026-12-16: the pattern speed and the digit/shape speed can be changed while
// running with q (the ESP32's q sends it to every Mega). Saved in EEPROM.
// 2026-12-20: homing/calibration speed too (third value). Calibration only holds at
// the speed it was done at, so after changing it: c, then h.
//   q              show both speeds
//   q 180          pattern speed (us per half-step, bigger = slower)
//   q 180 120      pattern speed, then digit/shape speed
//   q 400 400 400  pattern, digit/shape, then homing/calibration speed
//   q d            back to the sketch's defaults
const int SPEED_EEPROM_ADDR = 230;  // after the board position (220-224)
const uint32_t SPEED_MAGIC = 0x5BEED001;
struct SpeedData {
  uint32_t magic;
  uint16_t pattern;
  uint16_t shape;
  uint16_t home;  // added 2026-12-20 - older saves read 0xFFFF here = default
};
const unsigned int SPEED_MIN_US = 40, SPEED_MAX_US = 2000;

void loadSpeeds() {
  SpeedData d;
  EEPROM.get(SPEED_EEPROM_ADDR, d);
  if (d.magic != SPEED_MAGIC) return;  // never set - keep the defaults
  if (d.pattern >= SPEED_MIN_US && d.pattern <= SPEED_MAX_US) patternSpeedUs = d.pattern;
  if (d.shape >= SPEED_MIN_US && d.shape <= SPEED_MAX_US) shapeSpeedUs = d.shape;
  if (d.home >= SPEED_MIN_US && d.home <= SPEED_MAX_US) homeSpeedUs = d.home;
}

void printSpeed(const __FlashStringHelper *name, unsigned int us) {
  Serial.print(name);
  Serial.print(us);
  Serial.print(F(" us ("));
  Serial.print(STEPS_PER_REV * 2.0 * us / 1e6, 1);
  Serial.println(F(" s per turn)"));
}

void printSpeeds() {
  printSpeed(F("Pattern speed: "), patternSpeedUs);
  printSpeed(F("Digit/shape speed: "), shapeSpeedUs);
  printSpeed(F("Homing/calibration speed: "), homeSpeedUs);
}

void speedCommand(String args) {
  args.trim();
  if (args.length()) {
    unsigned int oldHome = homeSpeedUs;
    if (args == "d") {
      patternSpeedUs = SPIN_STEP_DELAY_US;
      shapeSpeedUs = PATTERN_STEP_DELAY_US;
      homeSpeedUs = STEP_DELAY_US;
    } else {
      long v[3] = { 0, 0, 0 };  // pattern, digit/shape, homing - 0 = not given
      int n = 0;
      String rest = args;
      while (rest.length() && n < 3) {
        v[n++] = rest.toInt();
        int sp = rest.indexOf(' ');
        if (sp < 0) break;
        rest = rest.substring(sp + 1);
        rest.trim();
      }
      for (int i = 0; i < n; i++)
        if (v[i] < SPEED_MIN_US || v[i] > SPEED_MAX_US) {
          Serial.println(F("Usage: q <pattern us> [digit us] [homing us]  (40-2000, bigger = slower), q d = defaults"));
          return;
        }
      patternSpeedUs = v[0];
      if (n > 1) shapeSpeedUs = v[1];
      if (n > 2) homeSpeedUs = v[2];
    }
    SpeedData d;
    d.magic = SPEED_MAGIC;
    d.pattern = patternSpeedUs;
    d.shape = shapeSpeedUs;
    d.home = homeSpeedUs;
    EEPROM.put(SPEED_EEPROM_ADDR, d);
    Serial.print(F("Saved. "));
    if (homeSpeedUs != oldHome)
      Serial.println(F("Homing speed CHANGED - the calibration was done at the old speed: type c, then h"));
  }
  printSpeeds();
}

// ================= CALIBRATION STORAGE (EEPROM) =================
// Angle each hand moves past its sensor trigger point to end up pointing up.
float homeDegrees[NUM_HANDS];
bool calibrated = false;

const uint32_t CAL_MAGIC = 0xC10C2402;   // changes if the stored layout changes (02: re-cal at 8x, 2026-12-06)
struct CalData {
  uint32_t magic;
  float homeDegrees[NUM_HANDS];
};

void loadCalibration() {
  CalData d;
  EEPROM.get(0, d);
  calibrated = d.magic == CAL_MAGIC;
  for (int m = 0; m < NUM_HANDS; m++) homeDegrees[m] = calibrated ? d.homeDegrees[m] : 0;
}

void saveCalibration() {
  CalData d;
  d.magic = CAL_MAGIC;
  for (int m = 0; m < NUM_HANDS; m++) d.homeDegrees[m] = homeDegrees[m];
  EEPROM.put(0, d);
  calibrated = true;
}

void printCalibration() {
  if (!calibrated) {
    Serial.println(F("Not calibrated yet - type c"));
    return;
  }
  Serial.println(F("Stored calibration (degrees past the sensor trigger to reach up):"));
  for (int m = 0; m < NUM_HANDS; m++) {
    printHand(m);
    Serial.print(F(": "));
    Serial.print(homeDegrees[m], 2);
    if (!handFitted(m)) Serial.print(F("   (clock not fitted)"));
    Serial.println();
  }
}

// ================= PAIR STATE MACHINE =================
void nextState(int p, PairState s) {
  pairState[p] = s;
  pairCount[p] = 0;
}

void fail(int p, const char *msg) {
  pairState[p] = S_ERROR;
  Serial.print(F("Clock "));
  Serial.print(p + 1 + CLOCK_BASE);
  Serial.print(F(" ERROR: "));
  Serial.println(msg);
}

// Advances one clock by at most one step
void pairTick(int p) {
  int a = p * 2;                    // top hand
  int b = p * 2 + 1;                // bottom hand
  PairState st = pairState[p];

  if (st == S_DONE || st == S_ERROR) return;
  if (remaining[a] > 0 || remaining[b] > 0) return;   // let the current move finish

  bool det = sensorDetected(p);
  long &cnt = pairCount[p];

  switch (st) {
    // ---------- homing ----------
    case H_CLEAR_A:
      if (!det) { remaining[a] = CLEAR_MARGIN; nextState(p, H_SEEK_A); }
      else if (++cnt <= CHECK_STEPS) remaining[a] = 1;
      else nextState(p, H_CLEAR_B);
      break;

    case H_CLEAR_B:
      if (!det) { remaining[b] = CLEAR_MARGIN; nextState(p, H_SEEK_A); }
      else if (++cnt <= HOME_MAX_STEPS) remaining[b] = 1;
      else fail(p, "sensor still blocked - check for obstruction or bright light");
      break;

    case H_SEEK_A:
      if (det) { triggerAt[a] = moved[a]; remaining[a] = degreesToSteps(homeDegrees[a]); nextState(p, H_LEAVE_B); }
      else if (++cnt <= HOME_MAX_STEPS) remaining[a] = 1;
      else fail(p, "top hand didn't reach the sensor");
      break;

    case H_LEAVE_B:
      if (!det) nextState(p, H_SEEK_B);
      else if (++cnt <= HOME_MAX_STEPS) remaining[b] = 1;
      else fail(p, "bottom hand stuck on the sensor");
      break;

    case H_SEEK_B:
      if (det) { triggerAt[b] = moved[b]; remaining[b] = degreesToSteps(homeDegrees[b]); nextState(p, S_FINISH); }
      else if (++cnt <= HOME_MAX_STEPS) remaining[b] = 1;
      else fail(p, "bottom hand didn't reach the sensor");
      break;

    // ---------- calibration (hands start at their CAL_START positions) ----------
    case C_LEAVE_A:
      if (!det) nextState(p, C_SEEK_A);
      else if (++calSteps[a] <= STEPS_PER_REV) remaining[a] = 1;
      else fail(p, "top hand stuck on the sensor");
      break;

    case C_SEEK_A:
      if (det) {
        remaining[a] = STEPS_PER_REV - calSteps[a];   // finish the turn, back to the start
        nextState(p, C_LEAVE_B);
      }
      else if (++calSteps[a] < STEPS_PER_REV) remaining[a] = 1;
      else fail(p, "top hand didn't reach the sensor in one turn");
      break;

    case C_LEAVE_B:
      if (!det) nextState(p, C_SEEK_B);
      else if (++calSteps[b] <= STEPS_PER_REV) remaining[b] = 1;
      else fail(p, "bottom hand stuck on the sensor");
      break;

    case C_SEEK_B:
      if (det) {
        remaining[b] = STEPS_PER_REV - calSteps[b];
        nextState(p, S_FINISH);
      }
      else if (++calSteps[b] < STEPS_PER_REV) remaining[b] = 1;
      else fail(p, "bottom hand didn't reach the sensor in one turn");
      break;

    case S_FINISH:
      nextState(p, S_DONE);
      break;

    default:
      break;
  }
}

// Steps every hand that has a homing move in progress, all at the same time
void stepTick() {
  bool stepped[NUM_HANDS];
  for (int m = 0; m < NUM_HANDS; m++) {
    stepped[m] = remaining[m] > 0;
    if (stepped[m]) {
      stepHigh(m);
      remaining[m]--;
      moved[m]++;
    }
  }
  delayMicroseconds(3);
  for (int m = 0; m < NUM_HANDS; m++) {
    if (stepped[m]) stepLow(m);
  }
}

// Runs every clock from firstState until all are done or failed.
// Returns true if every clock finished without an error.
bool runAllPairs(PairState firstState) {
  enableSteppers();

  // Always turn clockwise so each hand approaches its sensor from the same side
  for (int m = 0; m < NUM_HANDS; m++) {
    setDirection(m, true);
    remaining[m] = 0;
    calSteps[m] = 0;
    moved[m] = 0;
    triggerAt[m] = -1;
  }
  delayMicroseconds(10);
  for (int p = 0; p < NUM_PAIRS; p++) nextState(p, clockFitted(p) ? firstState : S_DONE);  // unfitted = done

  unsigned long lastTick = micros();
  while (true) {
    bool finished = true;
    for (int p = 0; p < NUM_PAIRS; p++) {
      if (pairState[p] != S_DONE && pairState[p] != S_ERROR) finished = false;
    }
    if (finished) break;

    while (micros() - lastTick < TICK_US) {}
    lastTick = micros();

    for (int p = 0; p < NUM_PAIRS; p++) pairTick(p);
    stepTick();
  }

  bool ok = true;
  for (int p = 0; p < NUM_PAIRS; p++) {
    if (pairState[p] == S_ERROR) ok = false;
  }
  if (!ok || !HOLD_POSITION) disableSteppers();
  return ok;
}

// ================= HOMING =================
// When we already knew where the hands were, checks that each sensor fired at
// the angle calibration found. A big difference means the sensor saw something
// other than the hand tip (the other hand, a hand's tail, glare...).
void printHomingCheck(const long startPos[]) {
  Serial.println(F("Homing check (angle each hand was at when its sensor fired):"));
  Serial.println(F("Hand  Clock  Expected  Actual   Diff"));
  int bad = 0;
  for (int m = 0; m < NUM_HANDS; m++) {
    if (!handFitted(m)) continue;
    long expected = (STEPS_PER_REV - degreesToSteps(homeDegrees[m])) % STEPS_PER_REV;
    Serial.print(m + 1 + HAND_BASE < 10 ? "  " : " ");
    Serial.print(m + 1 + HAND_BASE);
    Serial.print(isTopHand(m) ? "T" : "B");
    Serial.print(F("   "));
    Serial.print(m / 2 + 1 + CLOCK_BASE < 10 ? " " : "");
    Serial.print(m / 2 + 1 + CLOCK_BASE);
    Serial.print(F("    "));
    Serial.print(expected * 360.0 / STEPS_PER_REV, 1);
    Serial.print(F("    "));
    if (triggerAt[m] < 0) {
      Serial.println(F("  -   (not reached)"));
      continue;
    }
    long actual = (startPos[m] + triggerAt[m]) % STEPS_PER_REV;
    long diff = (actual - expected + STEPS_PER_REV + STEPS_PER_REV / 2) % STEPS_PER_REV - STEPS_PER_REV / 2;
    float diffDeg = diff * 360.0 / STEPS_PER_REV;
    Serial.print(actual * 360.0 / STEPS_PER_REV, 1);
    Serial.print(F("    "));
    Serial.print(diffDeg, 1);
    if (fabs(diffDeg) > 2.0) { Serial.print(F("   <- WRONG")); bad++; }
    Serial.println();
  }
  if (bad == 0) Serial.println(F("All sensors fired where expected."));
}

// Homes all hands from wherever they are, ending pointing up. Safe to call any time.
bool homeAll() {
  if (!calibrated) {
    Serial.println(F("Not calibrated yet - set top hands up, bottom hands down, then type c"));
    return false;
  }
  Serial.println(F("Homing all hands..."));
  if (fittedMask != ALL_CLOCKS) printFitted();
  bool wasHomed = homed;
  long startPos[NUM_HANDS];
  for (int m = 0; m < NUM_HANDS; m++) startPos[m] = handPos[m];

  bool ok = runAllPairs(H_CLEAR_A);
  Serial.println(ok ? "Homing done - all hands up" : "Homing finished with errors - motors off");
  if (wasHomed) printHomingCheck(startPos);

  homed = ok;
  if (ok) {
    for (int m = 0; m < NUM_HANDS; m++) handPos[m] = 0;
  }
  return ok;
}

// ================= CALIBRATION =================
// Top hands must be pointing up and bottom hands down before calling this.
bool calibrateAll() {
  Serial.println(F("Calibrating - top hands up, bottom hands down..."));
  if (fittedMask != ALL_CLOCKS) printFitted();
  bool ok = runAllPairs(C_LEAVE_A);

  if (!ok) {
    Serial.println(F("Calibration failed - nothing saved, motors off"));
    homed = false;
    return false;
  }

  // The trigger is calSteps CW from the start position, so the angle past the
  // trigger that brings the hand to up (0°) is 360 - start - trigger
  for (int m = 0; m < NUM_HANDS; m++) {
    if (!handFitted(m)) continue;  // keep its old calibration
    float start = isTopHand(m) ? CAL_START_TOP : CAL_START_BOTTOM;
    long homeSteps = (2 * STEPS_PER_REV - degreesToSteps(start) - calSteps[m]) % STEPS_PER_REV;
    homeDegrees[m] = homeSteps * 360.0 / STEPS_PER_REV;
  }
  saveCalibration();
  Serial.println(F("Calibration saved to EEPROM."));
  printCalibration();

  // Calibration finishes with each hand back at its start position
  homed = true;
  for (int m = 0; m < NUM_HANDS; m++) {
    handPos[m] = degreesToSteps(isTopHand(m) ? CAL_START_TOP : CAL_START_BOTTOM) % STEPS_PER_REV;
  }
  Serial.println(F("Type h to test homing."));
  return true;
}

// ================= MOVING =================
// Moves each hand by its own number of steps (+ = CW, - = CCW).
// FINISH_TOGETHER false (2026-12-09): every hand moves at the SAME speed and
// stops when it gets there, so short moves finish early. Slowing short moves
// down so all hands finish together put hands into the motors' noisy speed band.
// true = the old way: the longest move at full speed, the rest spread out.
const bool FINISH_TOGETHER = false;

// g toggles this (not saved, each Mega on its own USB). 2026-12-09: each hand is
// quiet alone but all together make a steady noise. Normally every hand steps at
// the same instant, so their sounds add up in step; staggered spreads the step
// pulses across the tick so they don't line up.
bool staggerSteps = false;
void moveSteps(const long signedSteps[]) {
  moveStepsAt(signedSteps, PATTERN_TICK_US);
}

// Same, at a chosen speed (microseconds between steps)
void moveStepsAt(const long signedSteps[], unsigned long tickUs) {
  moveStepsTimed(signedSteps, tickUs, 0, FINISH_TOGETHER);
}

// Same, but the move lasts at least minTicks steps, and with together = true every hand
// is slowed down to take exactly that long (ESP32 patterns: hands at different speeds)
void moveStepsTimed(const long signedSteps[], unsigned long tickUs, long minTicks, bool together) {
  long steps[NUM_HANDS];
  long acc[NUM_HANDS];
  long total = minTicks;
  for (int m = 0; m < NUM_HANDS; m++) {
    steps[m] = labs(signedSteps[m]);
    acc[m] = 0;
    if (steps[m] > total) total = steps[m];
    setDirection(m, signedSteps[m] >= 0);
    handPos[m] = ((handPos[m] + signedSteps[m]) % STEPS_PER_REV + STEPS_PER_REV) % STEPS_PER_REV;
  }
  if (total == 0) return;
  handsMoving = true;

  enableSteppers();
  delayMicroseconds(10);

  unsigned long lastTick = micros();
  unsigned long startUs = lastTick;
  for (long i = 0; i < total; i++) {
    while (micros() - lastTick < tickUs) {}
    lastTick = micros();

    bool stepped[NUM_HANDS];
    for (int m = 0; m < NUM_HANDS; m++) {
      if (together) {
        acc[m] += steps[m];
        stepped[m] = acc[m] >= total;
        if (stepped[m]) acc[m] -= total;
      } else {
        stepped[m] = i < steps[m];  // full speed until this hand is there
      }
    }
    if (staggerSteps) {
      // one hand after another, spread over about 3/4 of the tick
      unsigned int gap = tickUs * 3 / 4 / NUM_HANDS;
      gap = gap > 6 ? gap - 6 : 0;  // allow for the loop's own time
      for (int m = 0; m < NUM_HANDS; m++) {
        if (stepped[m]) {
          stepHigh(m);
          delayMicroseconds(2);
          stepLow(m);
        }
        delayMicroseconds(gap);  // also when not stepping, so each hand keeps its slot
      }
    } else {
      for (int m = 0; m < NUM_HANDS; m++)
        if (stepped[m]) stepHigh(m);
      delayMicroseconds(3);
      for (int m = 0; m < NUM_HANDS; m++)
        if (stepped[m]) stepLow(m);
    }
  }

  // Speed check (2026-12-09): if stepping all the hands takes longer than one tick,
  // the move runs slower than asked. Only checked on longer moves.
  unsigned long tookUs = micros() - startUs;
  unsigned long expectUs = (unsigned long)total * tickUs;
  if (total >= 100 && tookUs > expectUs + expectUs / 20) {
    Serial.print(F("Speed warning: "));
    Serial.print(total);
    Serial.print(F(" steps took "));
    Serial.print(tookUs / 1000);
    Serial.print(F(" ms, should be "));
    Serial.print(expectUs / 1000);
    Serial.print(F(" ms ("));
    Serial.print((float)tookUs / total / 2.0, 1);
    Serial.print(F(" us per half-step actual, "));
    Serial.print(tickUs / 2);
    Serial.println(F(" asked) - the Mega can't keep up"));
  }

  if (!HOLD_POSITION) disableSteppers();
  handsMoving = false;
}

// Moves every hand CW to its target angle (0 = up)
void moveHandsTo(const float targetDegrees[]) {
  if (!homed) {
    Serial.println(F("Not homed - type h first"));
    return;
  }
  long s[NUM_HANDS];
  for (int m = 0; m < NUM_HANDS; m++) {
    long target = degreesToSteps(targetDegrees[m] + 360.0) % STEPS_PER_REV;
    s[m] = (target - handPos[m] + STEPS_PER_REV) % STEPS_PER_REV;
  }
  moveSteps(s);
}

// Moves the hands to a digit from the DIGITS table (in flash)
void showDigit(int d, bool motorsOff = true) {
  float targets[NUM_HANDS];
  for (int m = 0; m < NUM_HANDS; m++) targets[m] = (int16_t)pgm_read_word(&DIGITS[d][m]);
  moveHandsTo(targets);
  if (motorsOff) disableSteppers();  // EN released once the digit is drawn - motors off
}

// Moves the hands to a letter A-Z from the LETTERS table, or _ = blank (all parked)
void showLetter(char c) {
  float targets[NUM_HANDS];
  for (int m = 0; m < NUM_HANDS; m++) targets[m] = c == '_' ? 225 : (int16_t)pgm_read_word(&LETTERS[c - 'A'][m]);
  moveHandsTo(targets);
  disableSteppers();  // like a digit: motors off once it's drawn
}

// Counts 0 to 9 with a pause between digits (any key stops). On Mega 1 each
// digit is also sent to Mega 2. Mega 1 keeps EN on (LOW) for the whole count,
// so the shared EN line only goes off at the end.
void countUp(unsigned long pauseMs) {
  Serial.println(F("Counting 0-9 - send any key to stop"));
  while (Serial.available()) Serial.read();
  for (int d = 0; d <= 9; d++) {
    if (!DIGIT_DEFINED[d]) continue;
    Serial.print(F("Digit "));
    Serial.println(d);
    signalMega2Digit(d);
    showDigit(d, false);
    unsigned long start = millis();
    while (millis() - start < pauseMs && !Serial.available()) {}
    if (Serial.available()) { while (Serial.available()) Serial.read(); Serial.println(F("Count stopped")); break; }
  }
  disableSteppers();
  Serial.println(F("Count done"));
}

// Moves each hand by its own angle: + = CW, - = CCW
void moveHandsBy(const float moveDegrees[]) {
  if (!homed) {
    Serial.println(F("Not homed - type h first"));
    return;
  }
  long s[NUM_HANDS];
  for (int m = 0; m < NUM_HANDS; m++) {
    s[m] = degreesToSteps(fabs(moveDegrees[m])) * (moveDegrees[m] < 0 ? -1 : 1);
  }
  moveStepsAt(s, patternSpeedUs * 2UL);   // only the pattern uses this - at pattern speed
}

// Moves one hand by an angle. Works before homing, e.g. to line hands up for calibration.
void jogHand(int m, float degrees, unsigned long tickUs) {
  long s[NUM_HANDS] = { 0 };
  s[m] = degreesToSteps(fabs(degrees)) * (degrees < 0 ? -1 : 1);
  moveStepsAt(s, tickUs);
}

// ================= HAND TEST =================
void waitForKey() {
  while (Serial.available()) Serial.read();
  while (!Serial.available()) {}
  delay(20);
  while (Serial.available()) Serial.read();
}

// Turns one hand a quarter turn CW, from up to right, then on round back to up
void testHand(int m) {
  float targets[NUM_HANDS];
  for (int i = 0; i < NUM_HANDS; i++) targets[i] = 0;
  targets[m] = 90;

  printHand(m);
  Serial.println(F(": should turn CW from UP to RIGHT. Send any key to continue."));
  moveHandsTo(targets);
  waitForKey();

  targets[m] = 0;
  moveHandsTo(targets);
}

void testHands(int only) {
  if (!homed && !homeAll()) return;
  if (only >= 0) {
    testHand(only);
  } else {
    for (int m = 0; m < NUM_HANDS; m++)
      if (handFitted(m)) testHand(m);
  }
  Serial.println(F("Hand test done"));
}

// ================= WIRING CHECK =================
// Turns each hand CW in order (default 90°), printing its clock and pins, so
// you can see whether the hand that moves is the one the code thinks it is.
// While each hand moves, its clock's sensor is read every degree, and a
// min/max summary for every sensor is printed at the end. Use w 1 360 so
// every hand passes its sensor - with 90° most hands never reach it.
// Needs no homing or calibration. Send any key to stop early.
// Speed for the w, v and x tests. Faster than homing so the tests are quick; change it while
// running with "r <us>" to find the quietest speed (not saved).
#if PCB_REV3
// 2026-12-09: starts at REV3_SPEED_US, the same as homing and patterns. r is NOT passed on to
// Mega 2 - set it on each Mega's own USB (w on Mega 1 hands 25-48 to Mega 2).
unsigned int testStepDelayUs = REV3_SPEED_US;  // smaller = faster
#else
unsigned int testStepDelayUs = 50 / SPEED_FACTOR;  // smaller = faster
#endif
#define WIRING_CHECK_TICK_US (testStepDelayUs * 2UL)
const unsigned long WIRING_CHECK_PAUSE_MS = 400;       // gap between hands
const long WIRING_SAMPLE_STEPS = STEPS_PER_REV / 360;  // read the sensor every 1°

float sensorMin[NUM_PAIRS], sensorMax[NUM_PAIRS];

float readSensorVolts(int p) {
  return analogRead(SENSOR_PINS[p]) * 5.0 / 1023.0;
}

void printSensorSummary() {
  Serial.println();
  Serial.println(F("Sensor summary (volts while each clock's hands were turning):"));
  Serial.println(F("Clock  Pin   Min    Max"));
  for (int p = 0; p < NUM_PAIRS; p++) {
    if (sensorMax[p] < 0) continue;   // clock not tested
    Serial.print(p + 1 + CLOCK_BASE < 10 ? "  " : " ");
    Serial.print(p + 1 + CLOCK_BASE);
    Serial.print(F("    A"));
    Serial.print(SENSOR_PINS[p] - A0);
    Serial.print(SENSOR_PINS[p] - A0 < 10 ? "   " : "  ");
    Serial.print(sensorMin[p], 2);
    Serial.print(F("   "));
    Serial.print(sensorMax[p], 2);
    if (sensorMax[p] < 3.0) Serial.print(F("   <- never above 3.0 V: hand not seen (or didn't pass the sensor)"));
    else if (sensorMin[p] > 1.0) Serial.print(F("   <- high background: stray light or wiring?"));
    Serial.println();
  }
}

bool wiringCheck(int first, float degrees) {   // false if stopped by a key
  Serial.print(F("Wiring check - each hand turns "));
  Serial.print(fabs(degrees), 0);
  Serial.println(degrees < 0 ? " CCW in turn. Send any key to stop." : " CW in turn. Send any key to stop.");
  while (Serial.available()) Serial.read();

  for (int p = 0; p < NUM_PAIRS; p++) {
    sensorMin[p] = 99;
    sensorMax[p] = -1;
  }

  bool stopped = false;
  for (int m = first; m < NUM_HANDS && !stopped; m++) {
    int p = m / 2;
    if (!handFitted(m)) continue;
    printHand(m);
    Serial.print(F("  STEP pin "));
    Serial.print(STEP_PINS[m]);
    Serial.print(F("  DIR pin "));
    Serial.print(DIR_PINS[m]);
    Serial.print(F("  sensor A"));
    Serial.println(SENSOR_PINS[p] - A0);

    // Turn in one smooth move at the r speed, reading this clock's sensor every 1°
    // on the way. (2026-12-09: it used to stop every 1°, so r hardly changed the speed
    // and the hand jerked along - about 3.1 s per turn whatever r was set to.)
    long total = degreesToSteps(fabs(degrees));
    bool cw = degrees >= 0;
    unsigned long tickUs = WIRING_CHECK_TICK_US;
    setDirection(m, cw);
    enableSteppers();
    delayMicroseconds(10);
    long done = 0;
    unsigned long startUs = micros();
    unsigned long lastTick = startUs;
    while (done < total) {
      while (micros() - lastTick < tickUs) {}
      lastTick = micros();
      stepHigh(m);
      delayMicroseconds(3);
      stepLow(m);
      done++;
      if (done % WIRING_SAMPLE_STEPS == 0) {
        float v = readSensorVolts(p);
        if (v < sensorMin[p]) sensorMin[p] = v;
        if (v > sensorMax[p]) sensorMax[p] = v;
        if (Serial.available()) break;  // a key stops it mid-turn (handled below)
      }
    }
    unsigned long tookUs = micros() - startUs;
    long moved = cw ? done : -done;
    handPos[m] = ((handPos[m] + moved) % STEPS_PER_REV + STEPS_PER_REV) % STEPS_PER_REV;
    // Speed check: actual time vs what r asks for
    Serial.print(F("    took "));
    Serial.print(tookUs / 1000);
    Serial.print(F(" ms (r "));
    Serial.print(testStepDelayUs);
    Serial.print(F(" should take "));
    Serial.print(done * tickUs / 1000);
    Serial.print(F(" ms; "));
    Serial.print(done ? (float)tookUs / done / 2.0 : 0, 1);
    Serial.println(F(" us per half-step actual)"));

    unsigned long start = millis();
    while (millis() - start < WIRING_CHECK_PAUSE_MS) {
      if (Serial.available()) {
        while (Serial.available()) Serial.read();
        Serial.println(F("Wiring check stopped"));
        stopped = true;
        break;
      }
    }
  }
  if (!stopped) Serial.println(F("Wiring check done"));
  printSensorSummary();
  return !stopped;
}

// ================= LINK BETWEEN THE MEGAS =================
// Mega 1: one pulse on LINK_PIN, 300 + (degrees/45 + 16) x 30 ms long, tells Mega 2 to
// run its wiring check (hands 25-48) with that many degrees.
void sendLinkPulse(unsigned long ms) {
  digitalWrite(LINK_PIN, LOW);   // the wire rests HIGH - a pulse is LOW
  delay(ms);
  digitalWrite(LINK_PIN, HIGH);
}

void signalMega2Digit(int d) {
  if (BOARD_ID != 1) return;
  sendLinkPulse(20 + d * 10UL);
}

void signalMega2(float degrees) {
  if (BOARD_ID != 1) return;
  // 2026-12-09: the angle goes in 45 deg units, 30 ms apart (300-1260 ms). It used to be
  // 1000 + degrees ms, but the two Megas' clocks differ by ~0.7%, so a 1360 ms pulse
  // arrived as 1370 and Mega 2 turned 370 deg. Now a ~1% clock difference is harmless.
  long units = constrain(lround(degrees / 45.0), -16L, 16L);
  Serial.print(F("Telling Mega 2 to continue with hands 25-48 ("));
  Serial.print(units * 45);
  Serial.print(F(" deg"));
  if (fabs(degrees - units * 45) > 0.5) Serial.print(F(" - Mega 2 only takes multiples of 45"));
  Serial.println(F(") - see Mega 2's Serial Monitor"));
  if (units == 0) return;
  sendLinkPulse(300 + (units + 16) * 30UL);
}

// Mega 2: pin 18 is an interrupt pin, so the pulse from Mega 1 is timed in
// the background - even while hands are moving - and acted on once the
// current move has finished. Lengths that mean nothing (noise) are ignored.
volatile unsigned long linkFallUs = 0;  // when the current LOW pulse started
volatile bool linkInPulse = false;      // a falling edge was seen (a rise without one is ignored)
volatile long linkPendingMs = -1;     // length of the last pulse not yet acted on

void linkISR() {
  if (digitalRead(LINK_PIN) == LOW) {
    linkFallUs = micros();
    linkInPulse = true;
  } else if (linkInPulse) {
    linkInPulse = false;
    linkPendingMs = (long)((micros() - linkFallUs + 500UL) / 1000UL);
    i2cLetter = 0;  // a digit or command from Mega 1 replaces a letter not yet shown
  }
}

void checkLink() {
  if (BOARD_ID != 2) return;
  noInterrupts();
  long ms = linkPendingMs;
  linkPendingMs = -1;
  interrupts();
  if (ms >= 0) {
    if (ms >= 125 && ms <= 195) {                      // h f u b c p o
      char cmd = "hfubcpo"[(ms - 125) / 10];
      Serial.print(F("Mega 1 says: "));
      Serial.println(cmd);
      handleCommand(String(cmd));
    }
    else if (ms >= 15 && ms < 125) {                   // digit
      int d = (ms - 15) / 10;
      Serial.print(F("Mega 1 says: digit "));
      Serial.println(d);
      handleCommand(String((char)('0' + d)));   // same as typing it: also stops a running pattern
    }
    else if (ms >= 205 && ms < 245) {  // board position from Mega 1 (see BOARD POSITION)
      uint8_t p = (ms - 205) / 10 + 1;
      if (p != boardPosition) setPosition(p);
      Serial.print(F("Mega 1 says: "));
      printPosition();
    }
    else if (ms >= 285 && ms < 1275 && (ms - 285) / 30 != 16) {  // w: 45 deg units (see signalMega2)
      float degrees = ((ms - 285) / 30 - 16) * 45.0;
      Serial.print(F("Mega 1 says: wiring check on hands 25-48, "));
      Serial.print(degrees, 0);
      Serial.print(F(" deg (pulse "));
      Serial.print(ms);
      Serial.println(F(" ms)"));
      homed = false;                // positions no longer known (pattern stays off until h)
      wiringCheck(0, degrees);
    }
  }
}

// ================= SENSOR SWEEP =================
// Fast sensor check: all 12 top hands turn one full turn together, then all
// 12 bottom hands, while every sensor is read each degree. Prints each
// clock's background (min) and the peak seen from its top and bottom hand.
// Takes about 3 seconds. Needs no homing or calibration.
void sensorSweep() {
  Serial.println(F("Sensor sweep - top hands turn once, then bottom hands..."));
  float minV[NUM_PAIRS], topMax[NUM_PAIRS], bottomMax[NUM_PAIRS];
  for (int p = 0; p < NUM_PAIRS; p++) {
    minV[p] = 99;
    topMax[p] = 0;
    bottomMax[p] = 0;
  }

  // Detection zones: every angle range where the digital input (what homing
  // uses) saw the sensor fire. A normal hand gives exactly one zone.
  const int MAX_ZONES = 4;
  static int16_t zoneStart[2][NUM_PAIRS][MAX_ZONES], zoneEnd[2][NUM_PAIRS][MAX_ZONES];
  static uint8_t zoneCount[2][NUM_PAIRS];
  static bool everClear[2][NUM_PAIRS];          // false = sensor stayed ON for the whole turn
  bool inZone[NUM_PAIRS];

  for (int layer = 0; layer < 2; layer++) {        // 0 = top hands, 1 = bottom hands
    long s[NUM_HANDS] = { 0 };
    for (int p = 0; p < NUM_PAIRS; p++) { zoneCount[layer][p] = 0; inZone[p] = false; everClear[layer][p] = false; }

    for (long done = 0; done < STEPS_PER_REV; done += WIRING_SAMPLE_STEPS) {
      for (int p = 0; p < NUM_PAIRS; p++) s[p * 2 + layer] = WIRING_SAMPLE_STEPS;
      moveStepsAt(s, WIRING_CHECK_TICK_US);

      for (int p = 0; p < NUM_PAIRS; p++) {
        float v = readSensorVolts(p);
        if (v < minV[p]) minV[p] = v;
        float &peak = layer == 0 ? topMax[p] : bottomMax[p];
        if (v > peak) peak = v;

        int16_t angle = (int16_t)(handPos[p * 2 + layer] * 360L / STEPS_PER_REV);
        bool det = sensorDetected(p);
        if (!det) everClear[layer][p] = true;
        uint8_t &n = zoneCount[layer][p];
        if (det && !inZone[p] && n < MAX_ZONES) { zoneStart[layer][p][n] = angle; zoneEnd[layer][p][n] = angle; n++; }
        if (det && n > 0) zoneEnd[layer][p][n - 1] = angle;
        inZone[p] = det;
      }
    }
  }

  Serial.println();
  Serial.println(F("Clock  Pin   Min    Top max  Bottom max"));
  for (int p = 0; p < NUM_PAIRS; p++) {
    if (!clockFitted(p)) continue;
    Serial.print(p + 1 + CLOCK_BASE < 10 ? "  " : " ");
    Serial.print(p + 1 + CLOCK_BASE);
    Serial.print(F("    A"));
    Serial.print(SENSOR_PINS[p] - A0);
    Serial.print(SENSOR_PINS[p] - A0 < 10 ? "   " : "  ");
    Serial.print(minV[p], 2);
    Serial.print(F("   "));
    Serial.print(topMax[p], 2);
    Serial.print(F("     "));
    Serial.print(bottomMax[p], 2);
    if (topMax[p] < 3.0)    Serial.print(F("   <- top hand not seen"));
    if (bottomMax[p] < 3.0) Serial.print(F("   <- bottom hand not seen"));
    if (minV[p] > 1.0)      Serial.print(F("   <- high background: stray light or wiring?"));
    Serial.println();
  }
  Serial.println(F("A hand needs to read above 3.0 V to be detected."));

  // Where each sensor fired. Homing stops at the FIRST zone a hand reaches
  // going CW, so any extra zone gives a wrong home from some start positions.
  Serial.println();
  Serial.println(homed ? "Angles where each sensor fired (0 = up, hand tip angle):"
                       : "Angles where each sensor fired (not homed - angles only relative):");
  for (int p = 0; p < NUM_PAIRS; p++) {
    if (!clockFitted(p)) continue;
    for (int layer = 0; layer < 2; layer++) {
      int m = p * 2 + layer;
      Serial.print(F("Clock "));
      Serial.print(p + 1 + CLOCK_BASE);
      Serial.print(p + 1 + CLOCK_BASE < 10 ? "  " : " ");
      Serial.print(layer == 0 ? "top    (hand " : "bottom (hand ");
      Serial.print(m + 1 + HAND_BASE);
      Serial.print(F("): "));
      uint8_t n = zoneCount[layer][p];
      if (n == 0) Serial.print(F("never"));
      if (n > 0 && !everClear[layer][p]) { Serial.print(F("ON the whole turn - sensor never cleared (stuck high: light or wiring)")); n = 0; }
      for (int z = 0; z < n; z++) {
        if (z) Serial.print(F(", "));
        Serial.print(zoneStart[layer][p][z]);
        Serial.print(F("-"));
        Serial.print(zoneEnd[layer][p][z]);
      }
      if (calibrated) {
        Serial.print(F("   (calibrated trigger "));
        float trig = 360.0 - homeDegrees[m];
        if (trig >= 360.0) trig -= 360.0;
        Serial.print(trig, 0);
        Serial.print(F(")"));
      }
      if (n > 1) Serial.print(F("   <- EXTRA ZONE"));
      Serial.println();
    }
  }
}

// ================= DIRECTION TEST =================
// All hands turn CW together, pause 1 s, then CCW back to where they started.
// Any hand going the wrong way (or the same way both times = DIR not reaching
// the driver) stands out. Works before homing; positions are unchanged after.
void directionTest(float degrees) {
  long s[NUM_HANDS];
  long n = degreesToSteps(degrees);
  Serial.print(F("Direction test - all hands "));
  Serial.print(degrees, 0);
  Serial.println(F(" deg CW..."));
  for (int m = 0; m < NUM_HANDS; m++) s[m] = n;
  moveStepsAt(s, PATTERN_TICK_US);
  delay(1000);
  Serial.println(F("...now CCW back"));
  for (int m = 0; m < NUM_HANDS; m++) s[m] = -n;
  moveStepsAt(s, PATTERN_TICK_US);
  Serial.println(F("Direction test done"));
  if (!HOLD_POSITION) disableSteppers();
}

// Odd hands (1, 3, 5... = top hands) turn CCW while even hands turn CW, then
// both reverse back. Half the DIR pins are high and half low, so any DIR line
// that is joined to another (or driven by the wrong pin) shows up as a hand
// going the wrong way. Works before homing; positions are unchanged after.
void alternateTest(float degrees) {
  long s[NUM_HANDS];
  long n = degreesToSteps(degrees);
  Serial.print(F("Alternate test - odd hands (tops) "));
  Serial.print(degrees, 0);
  Serial.println(F(" deg CCW, even hands (bottoms) CW..."));
  for (int m = 0; m < NUM_HANDS; m++) s[m] = (m % 2 == 0) ? -n : n;   // m 0 = hand 1 (odd)
  moveStepsAt(s, PATTERN_TICK_US);
  delay(1000);
  Serial.println(F("...now back: odd hands CW, even hands CCW"));
  for (int m = 0; m < NUM_HANDS; m++) s[m] = -s[m];
  moveStepsAt(s, PATTERN_TICK_US);
  Serial.println(F("Alternate test done"));
  if (!HOLD_POSITION) disableSteppers();
}

// DIR finder: which Mega pin really sets this hand's direction? For each of
// the 24 DIR pins in turn, that pin alone is set to CCW (all others CW) and
// the hand steps 20°. It turns CW every time except for the pin its driver is
// actually wired to. Hand positions are lost afterwards (home again).
void dirFinder(int m) {
  printHand(m);
  Serial.print(F(": DIR finder. Code expects DIR pin "));
  Serial.print(DIR_PINS[m]);
  Serial.println(F(". Watch the hand - note the pin printed when it goes CCW. Any key stops."));
  while (Serial.available()) Serial.read();
  homed = false;
  enableSteppers();
  long n = degreesToSteps(20);
  for (int k = 0; k < NUM_HANDS; k++) {
    for (int j = 0; j < NUM_HANDS; j++) setDirection(j, j != k);   // only DIR k = CCW
    delayMicroseconds(20);
    Serial.print(F("  only DIR pin "));
    Serial.print(DIR_PINS[k]);
    Serial.print(F(" (hand "));
    Serial.print(k + 1 + HAND_BASE);
    Serial.println(F(") set CCW"));
    unsigned long lastTick = micros();
    for (long i = 0; i < n; i++) {
      while (micros() - lastTick < PATTERN_TICK_US) {}
      lastTick = micros();
      stepHigh(m);
      delayMicroseconds(3);
      stepLow(m);
    }
    delay(1500);
    if (Serial.available()) { while (Serial.available()) Serial.read(); Serial.println(F("DIR finder stopped")); break; }
  }
  Serial.println(F("DIR finder done - home again (h) before using shapes"));
  if (!HOLD_POSITION) disableSteppers();
}

// ================= CROSSTALK TEST =================
// Turns each hand one full turn on its own while every other hand stays still,
// and reports any OTHER clock's sensor that fires meanwhile. With correct
// wiring only the hand's own sensor ever fires. About 35 seconds.
void crosstalkTest() {
  Serial.println(F("Crosstalk test - each hand turns once on its own. Keep your hands clear of the clock."));
  if (homed) moveHandsTo(UP_DEGREES);       // park everything away from the sensors

  bool startDet[NUM_PAIRS];
  for (int p = 0; p < NUM_PAIRS; p++) {
    startDet[p] = clockFitted(p) && sensorDetected(p);  // unfitted sensors float - ignored
    if (startDet[p]) {
      Serial.print(F("Clock "));
      Serial.print(p + 1 + CLOCK_BASE);
      Serial.print(F(" sensor already detected at the start ("));
      Serial.print(readSensorVolts(p), 2);
      Serial.println(F(" V) - ignored for crosstalk"));
    }
  }

  int problems = 0;
  unsigned long startMs = millis();
  for (int m = 0; m < NUM_HANDS; m++) {
    if (!handFitted(m)) continue;
    int own = m / 2;
    bool ownSeen = false, ownCleared = false;
    bool other[NUM_PAIRS] = { false };
    float ownMin = 99, ownMax = 0;        // own sensor voltage range during the turn

    // Steps just this one hand (much faster than the all-hands move routine),
    // checking every sensor after each step. A full turn, so handPos is unchanged.
    enableSteppers();
    setDirection(m, true);
    delayMicroseconds(10);
    unsigned long lastTick = micros();
    for (long i = 0; i < STEPS_PER_REV; i++) {
      while (micros() - lastTick < WIRING_CHECK_TICK_US) {}
      lastTick = micros();
      stepHigh(m);
      delayMicroseconds(3);
      stepLow(m);
      if ((i & 15) == 0) {                // analog read is slow - sample every 16 steps (0.5 deg)
        float v = readSensorVolts(own);
        if (v < ownMin) ownMin = v;
        if (v > ownMax) ownMax = v;
      }
      for (int p = 0; p < NUM_PAIRS; p++) {
        if (!clockFitted(p)) continue;
        if (!sensorDetected(p)) { if (p == own) ownCleared = true; continue; }
        if (p == own) ownSeen = true;
        else if (!startDet[p]) other[p] = true;
      }
    }

    printHand(m);
    bool ownOK = ownSeen && ownCleared;
    if (!ownSeen)        Serial.print(F(": own sensor NOT seen  "));
    else if (!ownCleared) Serial.print(F(": own sensor NEVER CLEARED (stuck high)"));
    else                 Serial.print(F(": own sensor OK        "));
    Serial.print(F("   "));
    Serial.print(ownMin, 2);
    Serial.print(F(" - "));
    Serial.print(ownMax, 2);
    Serial.print(F(" V"));
    if (ownMin > 1.0) Serial.print(F("  <- high background"));
    bool cross = false;
    for (int p = 0; p < NUM_PAIRS; p++) {
      if (!other[p]) continue;
      if (!cross) Serial.print(F("   also fired clock(s):"));
      Serial.print(F(" "));
      Serial.print(p + 1 + CLOCK_BASE);
      cross = true;
    }
    if (cross) Serial.print(F("   <- CROSSTALK"));
    if (cross || !ownOK) problems++;
    Serial.println();
  }
  Serial.println(problems ? "Problems found - see above." : "No crosstalk - every sensor only sees its own hands.");
  Serial.print(F("Took "));
  Serial.print((millis() - startMs) / 1000.0, 1);
  Serial.println(F(" s"));
  if (!HOLD_POSITION) disableSteppers();
}

// ================= ONE-CLOCK SENSOR TEST =================
// i <clock>     turns that clock's top hand one full turn CW, then its bottom
//               hand, printing the sensor voltage every 5 deg as a bar (and at
//               every change between clear and detected), then a summary for
//               each hand. Only this clock moves. Any key stops.
// i <clock> 0   live voltage with the motors still, 4 readings a second - for
//               waving paper or a hand in front of the sensor. Any key stops.
// Full turns, so the hands end where they started (homing is kept).
const int SENSOR_TEST_PRINT_DEG = 5;
const float SENSOR_TEST_THRESHOLD_V = 3.0;  // a hand needs to read above this
const int SENSOR_TEST_GAP_DEG = 10;  // clear for at least this long before a detection counts as a new place

bool sensorTestKey() {  // true (and the key is thrown away) if a key was sent
  if (!Serial.available()) return false;
  delay(5);
  while (Serial.available()) Serial.read();
  return true;
}

// "2.47 V |###################     |          " - 40 characters = 5 V, the
// extra | marks 3.0 V, the level a hand has to reach
void printVoltBar(float v) {
  Serial.print(v, 2);
  Serial.print(F(" V |"));
  int n = (int)(v * 8 + 0.5);
  for (int i = 0; i < 40; i++) {
    if (i < n) Serial.print('#');
    else Serial.print(i == (int)(SENSOR_TEST_THRESHOLD_V * 8) ? '|' : ' ');
  }
  Serial.print(F("|"));
}

void printSensorName(int p) {
  Serial.print(F("Clock "));
  Serial.print(p + 1 + CLOCK_BASE);
  Serial.print(F(" sensor (Mega pin A"));
  Serial.print(SENSOR_PINS[p] - A0);
  Serial.print(F(")"));
}

void sensorTestLive(int p) {
  printSensorName(p);
  Serial.println(F(" - live voltage, motors still. Any key stops."));
  while (Serial.available()) Serial.read();
  float lo = 99, hi = 0;
  while (!sensorTestKey()) {
    float v = readSensorVolts(p);
    if (v < lo) lo = v;
    if (v > hi) hi = v;
    printVoltBar(v);
    Serial.println(sensorDetected(p) ? F("  DETECTED") : F(""));
    delay(250);
  }
  Serial.print(F("Stopped. Lowest "));
  Serial.print(lo, 2);
  Serial.print(F(" V, highest "));
  Serial.print(hi, 2);
  Serial.println(F(" V"));
}

// One full CW turn of hand m, reading its clock's sensor every degree.
// Returns false if stopped by a key.
bool sensorTestHand(int m) {
  int p = m / 2;
  Serial.println();
  printHand(m);
  Serial.print(F(" - one full turn CW"));
  Serial.println(homed ? F(" (angle = where the hand points, 0 = up)") : F(" (angle = degrees turned so far - not homed)"));

  float lo = 99, hi = 0;
  int firstOn = -1, lastOn = -1, zones = 0;
  int clearRun = 0;  // degrees clear since the last detection
  bool everClear = false, lastDet = false;
  long s[NUM_HANDS] = { 0 };
  bool stopped = false;

  for (int deg = 1; deg <= 360; deg++) {
    s[m] = degreesToSteps(deg) - degreesToSteps(deg - 1);
    moveStepsAt(s, WIRING_CHECK_TICK_US);

    float v = readSensorVolts(p);
    bool det = sensorDetected(p);
    if (v < lo) lo = v;
    if (v > hi) hi = v;
    if (!det) everClear = true;
    int angle = homed ? (int)(handPos[m] * 360L / STEPS_PER_REV) : deg % 360;
    if (det) {
      // flicker at the sensor's edge is not a new place
      if (zones == 0 || clearRun >= SENSOR_TEST_GAP_DEG) zones++;
      clearRun = 0;
      if (firstOn < 0) firstOn = angle;
      lastOn = angle;
    } else clearRun++;

    if (deg % SENSOR_TEST_PRINT_DEG == 0 || det != lastDet) {
      Serial.print(angle < 10 ? F("    ") : angle < 100 ? F("   ") : F("  "));
      Serial.print(angle);
      Serial.print(F(" deg  "));
      printVoltBar(v);
      Serial.println(det ? F("  DETECTED") : F(""));
    }
    lastDet = det;

    if (sensorTestKey()) {
      stopped = true;
      break;
    }
  }

  printHand(m);
  Serial.print(stopped ? F(": STOPPED - lowest ") : F(": lowest "));
  Serial.print(lo, 2);
  Serial.print(F(" V, highest "));
  Serial.print(hi, 2);
  Serial.print(F(" V"));
  if (!everClear) Serial.print(F("   <- NEVER CLEARED (stuck high: light or wiring)"));
  else if (zones == 0) Serial.print(hi < SENSOR_TEST_THRESHOLD_V ? F("   <- never above 3.0 V: hand not seen") : F("   <- above 3.0 V but the digital input never fired"));
  else {
    Serial.print(F(", detected "));
    Serial.print(firstOn);
    Serial.print(F("-"));
    Serial.print(lastOn);
    Serial.print(F(" deg"));
    if (zones > 1) Serial.print(F("   <- fired in more than one place"));
  }
  if (lo > 1.0) Serial.print(F("   <- high background: stray light or wiring?"));
  Serial.println();
  return !stopped;
}

void sensorTestClock(int p) {
  printSensorName(p);
  Serial.println(F(" test - top hand turns once, then the bottom hand. Any key stops."));
  Serial.print(F("Before moving: "));
  printVoltBar(readSensorVolts(p));
  Serial.println(sensorDetected(p) ? F("  DETECTED") : F(""));
  while (Serial.available()) Serial.read();
  if (sensorTestHand(p * 2)) sensorTestHand(p * 2 + 1);
  if (!HOLD_POSITION) disableSteppers();
}

// ================= SENSOR MONITOR =================
// Prints a line only when a sensor changes between detected and clear (the
// digital reading homing uses), showing which clock changed and every clock
// that is detected at that moment, with its voltage.
void printDetectedList() {
  bool any = false;
  for (int p = 0; p < NUM_PAIRS; p++) {
    if (!clockFitted(p) || !sensorDetected(p)) continue;
    Serial.print(F("  "));
    Serial.print(p + 1 + CLOCK_BASE);
    Serial.print(F("("));
    Serial.print(readSensorVolts(p), 1);
    Serial.print(F("V)"));
    any = true;
  }
  if (!any) Serial.print(F("  none"));
  Serial.println();
}

void monitorSensors() {
  Serial.println(F("Sensor monitor - prints only when a sensor changes. Send any key to stop."));
  while (Serial.available()) Serial.read();

  bool last[NUM_PAIRS];
  for (int p = 0; p < NUM_PAIRS; p++) last[p] = sensorDetected(p);
  Serial.print(F("Detected now:"));
  printDetectedList();

  while (!Serial.available()) {
    for (int p = 0; p < NUM_PAIRS; p++) {
      if (!clockFitted(p)) continue;
      bool det = sensorDetected(p);
      if (det == last[p]) continue;
      last[p] = det;

      Serial.print(millis());
      Serial.print(F(" ms  clock "));
      Serial.print(p + 1 + CLOCK_BASE);
      Serial.print(F(" (A"));
      Serial.print(SENSOR_PINS[p] - A0);
      Serial.print(det ? ") ON " : ") off");
      Serial.print(F("   detected now:"));
      printDetectedList();
    }
    delay(2);
  }
  while (Serial.available()) Serial.read();
  Serial.println(F("Sensor monitor stopped"));
}

// ================= PATTERN =================
bool paused = true;                 // start paused - type p to run the pattern
bool inPattern = false;             // true once the hands have been put in the box

// ================= SHAPES AND PATTERNS FROM THE ESP32 =================
// 2026-12-25: the ESP32 keeps digits, letters and patterns in its shapes.h, so they can be
// changed without uploading to the Megas. It sends a shape as 24 angles, and a pattern as a
// start shape plus up to 16 stages. A stage is a turn for each hand, repeated a number of
// times; the stages run over and over with no pause until a digit, letter or command
// comes. The digits, letters and pattern in this sketch still work (0-9, A-Z, o, p).
const long UNIT_STEPS = STEPS_PER_REV / 240;  // 1.5 deg - a whole number of steps, so nothing drifts
bool remotePattern = false;  // true = the ESP32's stages are running, not SPIN_MOVE
uint8_t stageCount = 0, stageNow = 0, stageRepeat = 0;

// how: 0 = clockwise (like the digits), 1 = counter-clockwise, 2 = shortest way,
// + 4 = keep the motors on afterwards (the start of a pattern)
void showRemoteShape(const uint8_t *msg) {
  paused = true;
  inPattern = false;
  remotePattern = false;
  Serial.println(F("ESP32 says: shape"));
  if (!homed) {
    Serial.println(F("Not homed - type h first"));
    return;
  }
  uint8_t how = msg[0];
  unsigned int us = msg[1] | (msg[2] << 8);
  if (us < SPEED_MIN_US || us > SPEED_MAX_US) us = shapeSpeedUs;  // 0 = the digit speed set with q
  long s[NUM_HANDS];
  for (int m = 0; m < NUM_HANDS; m++) {
    long target = msg[3 + m] * UNIT_STEPS;
    s[m] = (target - handPos[m] + 2 * STEPS_PER_REV) % STEPS_PER_REV;  // clockwise
    uint8_t way = how & 3;
    if (s[m] && (way == 1 || (way == 2 && s[m] > STEPS_PER_REV / 2))) s[m] -= STEPS_PER_REV;
  }
  moveStepsAt(s, us * 2UL);
  if (!(how & 4)) disableSteppers();  // like a digit: motors off once it's drawn
}

void startRemotePattern(uint8_t count) {
  if (!homed) {
    Serial.println(F("Not homed - type h first"));
    return;
  }
  for (uint8_t i = 0; i < count; i++) {
    if (!(stagesLoaded & (1U << i))) {
      Serial.println(F("ESP32 pattern not started - part of it didn't arrive"));
      return;
    }
  }
  Serial.print(F("ESP32 says: pattern, stages: "));
  Serial.println(count);
  stageCount = count;
  stageNow = stageRepeat = 0;
  remotePattern = true;
  paused = false;  // loop() runs it; p pauses it, a digit or any other command ends it
}

void remotePatternStep() {
  noInterrupts();
  Stage st = stages[stageNow];
  interrupts();
  long s[NUM_HANDS];
  for (int m = 0; m < NUM_HANDS; m++) s[m] = st.turn[m] * UNIT_STEPS;
  unsigned int us = st.speedUs;
  if (us < SPEED_MIN_US || us > SPEED_MAX_US) us = patternSpeedUs;
  moveStepsTimed(s, us * 2UL, st.span * UNIT_STEPS, true);
  if (++stageRepeat >= st.times) {
    stageRepeat = 0;
    if (++stageNow >= stageCount) stageNow = 0;
  }
}

void patternStep() {
  if (remotePattern) {
    remotePatternStep();
    return;
  }
  if (!inPattern) {
    moveHandsTo(PATTERN_START);
    inPattern = true;
  }
  moveHandsBy(SPIN_MOVE);
}

// ================= SHOW MODE (m) =================
// Run on Mega 1: count 0-5 (5 s each), run the pattern for 20 s, count 6-9
// (5 s each), and repeat - 3 times by default. Mega 2 follows over the link
// (digits, and p to start its half of the pattern). Any key stops.
const unsigned long SHOW_DIGIT_MS   = 5000;
const unsigned long SHOW_PATTERN_MS = 20000;

bool keyPressed() {
  if (!Serial.available()) return false;
  while (Serial.available()) Serial.read();
  return true;
}

bool showWait(unsigned long ms) {
  unsigned long start = millis();
  while (millis() - start < ms) if (keyPressed()) return false;
  return true;
}

bool showDigits(int from, int to) {
  for (int d = from; d <= to; d++) {
    if (!DIGIT_DEFINED[d]) continue;
    Serial.print(F("  digit "));
    Serial.println(d);
    signalMega2Digit(d);
    showDigit(d, false);              // keep the motors on for the whole show
    if (!showWait(SHOW_DIGIT_MS)) return false;
  }
  return true;
}

bool showPattern() {
  Serial.println(F("  pattern"));
  if (BOARD_ID == 1) sendLinkPulse(180);   // Mega 2: p (its digit left it paused, so this starts it)
  inPattern = false;                       // start from the six boxes
  unsigned long start = millis();
  while (millis() - start < SHOW_PATTERN_MS) {
    patternStep();
    if (keyPressed()) {
      if (BOARD_ID == 1) sendLinkPulse(180);   // p again pauses Mega 2's pattern
      return false;
    }
  }
  return true;                             // the next digit stops Mega 2's pattern
}

void showMode(int cycles) {
  if (!homed) { Serial.println(F("Not homed - type h first")); return; }
  Serial.print(F("Show mode - "));
  Serial.print(cycles);
  Serial.println(F(" times: 0-5, pattern, 6-9. Send any key to stop."));
  while (Serial.available()) Serial.read();
  bool ok = true;
  for (int c = 1; c <= cycles && ok; c++) {
    Serial.print(F("Cycle "));
    Serial.println(c);
    ok = showDigits(0, 5) && showPattern() && showDigits(6, 9);
  }
  Serial.println(ok ? "Show done" : "Show stopped");
  paused = true;
  disableSteppers();
}

// ================= COMMANDS =================
// Reads "x", "x 5" or "x 5 -1.5" style commands
void handleCommand(String line) {
  line.trim();
  if (line.length() == 0) return;

  char c = line.charAt(0);
  String args = line.substring(1);
  args.trim();
  int space = args.indexOf(' ');
  int hand = args.length() ? args.toInt() : 0;                     // first number (1-24)
  float value = space > 0 ? args.substring(space + 1).toFloat() : 0;   // second number

  // On Mega 2, hand numbers 25-48 mean its local hands 1-24
  if (HAND_BASE && strchr("jntkw", c) && hand > HAND_BASE) hand -= HAND_BASE;

  if (c != 'p' && c != 'q') {
    inPattern = false;      // other commands restart the pattern from the box
    remotePattern = false;  // and end one from the ESP32
  }

  if (c >= '0' && c <= '9') {
    int d = c - '0';
    paused = true;
    if (!DIGIT_DEFINED[d]) { Serial.print(F("Digit ")); Serial.print(d); Serial.println(F(" not defined yet")); return; }
    Serial.print(F("Digit "));
    Serial.println(d);
    signalMega2Digit(d);            // Mega 1: tell Mega 2 to draw the bottom half
    showDigit(d);
    return;
  }

  // One capital letter on its own (or _ = blank, all hands parked): show it. Only this
  // Mega's half - the ESP32's word command sends the letter to both Megas.
  if (line.length() == 1 && ((c >= 'A' && c <= 'Z') || c == '_')) {
    paused = true;
    Serial.print(F("Letter "));
    Serial.println(c);
    showLetter(c);
    return;
  }

  // Mega 1 passes these straight on to Mega 2 (before doing them itself)
  if (BOARD_ID == 1) {
    const char *forward = "hfubcpo";
    const char *q = strchr(forward, c);
    if (q) sendLinkPulse(130 + (q - forward) * 10UL);
  }

  switch (c) {
    case 'h': homeAll(); break;
    case 'c': paused = true; calibrateAll(); break;
    case 'd': printCalibration(); break;
    case 's': paused = true; monitorSensors(); break;
    case 'b': paused = true; Serial.println(F("Box")); moveHandsTo(BOX_DEGREES); break;
    case 'u': paused = true; Serial.println(F("All hands up")); moveHandsTo(UP_DEGREES); break;
    case 'o': paused = true; inPattern = false; Serial.println(F("Pattern start - six boxes")); moveHandsTo(PATTERN_START); break;

    case 'm':
      paused = true;
      showMode(hand > 0 ? hand : 3);
      break;

    case 'z':
      paused = true;
      countUp(hand > 0 ? hand : 2000);
      break;

    case 'k':
      paused = true;
      if (hand < 1 || hand > NUM_HANDS) { Serial.println(F("Usage: k <hand 1-24>")); break; }
      dirFinder(hand - 1);
      break;

    case 'a':
      paused = true;
      alternateTest(hand > 0 ? hand : 90);
      break;

    case 'y':
      paused = true;
      directionTest(hand > 0 ? hand : 90);
      break;

    case 't':
      paused = true;
      if (hand >= 1 && hand <= NUM_HANDS) testHands(hand - 1);
      else testHands(-1);
      break;

    case 'w': {
      paused = true;
      homed = false;                // hands end up 90° on, so positions are no longer known
      float degrees = value != 0 ? value : 90;
      bool finished = true;
      if (BOARD_ID == 1 && hand > NUM_HANDS) Serial.println(F("Hands 25-48 are on Mega 2"));
      else finished = wiringCheck(hand >= 1 && hand <= NUM_HANDS ? hand - 1 : 0, degrees);
      if (finished) signalMega2(degrees);   // Mega 1 only: Mega 2 carries on with 25-48
      break;
    }

    case 'x':
      paused = true;
      crosstalkTest();              // full turns, so hands end where they started
      break;

    case 'v':
      paused = true;
      sensorSweep();                // hands end where they started (full turns)
      break;

    case 'i':
      {
        paused = true;
        int clk = hand;
        // Clock numbers are the display's: 1-12 on Mega 1, 13-24 on Mega 2
        // (Mega 2 also takes 1-12 as its own clocks)
        if (CLOCK_BASE && clk > CLOCK_BASE) clk -= CLOCK_BASE;
        if (clk < 1 || clk > NUM_PAIRS) {
          if (BOARD_ID == 1 && hand > NUM_PAIRS && hand <= 2 * NUM_PAIRS) Serial.println(F("Clocks 13-24 are on Mega 2 - use its USB"));
          else Serial.println(BOARD_ID == 1 ? F("Usage: i <clock 1-12> (add 0 for live voltage)") : F("Usage: i <clock 13-24> (add 0 for live voltage)"));
          break;
        }
        if (!clockFitted(clk - 1)) Serial.println(F("(this clock is marked not fitted - see e)"));
        if (space > 0 && value == 0) sensorTestLive(clk - 1);
        else sensorTestClock(clk - 1);
        break;
      }

    case 'g':
      staggerSteps = !staggerSteps;
      Serial.println(staggerSteps ? F("Staggered steps ON - hands step one after another (this Mega only)")
                                  : F("Staggered steps OFF - all hands step together"));
      break;

    case 'l':
      positionCommand(args);
      break;

        case 'q':
      speedCommand(args);  // doesn't stop a running pattern
      break;

    case 'e':
      paused = true;
      fittedCommand(args);
      break;

    case 'j':
      paused = true;
      if (hand < 1 || hand > NUM_HANDS || space < 0) { Serial.println(F("Usage: j <hand 1-24> <degrees, - = CCW>")); break; }
      printHand(hand - 1);
      Serial.print(F(": jog "));
      Serial.println(value, 1);
      jogHand(hand - 1, value, PATTERN_TICK_US);
      break;

    case 'n':
      if (!calibrated) { Serial.println(F("Not calibrated yet - type c")); break; }
      if (hand < 1 || hand > NUM_HANDS || space < 0) { Serial.println(F("Usage: n <hand 1-24> <degrees, + = further CW>")); break; }
      homeDegrees[hand - 1] += value;
      if (homeDegrees[hand - 1] < 0) homeDegrees[hand - 1] += 360;
      if (homeDegrees[hand - 1] >= 360) homeDegrees[hand - 1] -= 360;
      saveCalibration();
      printHand(hand - 1);
      Serial.print(F(": home now "));
      Serial.print(homeDegrees[hand - 1], 2);
      Serial.println(F(" (saved) - type h to check"));
      break;

    case 'p':
      if (!homed) { Serial.println(F("Not homed - type h first")); break; }
      paused = !paused;
      Serial.println(paused ? "Pattern paused" : "Pattern running");
      break;

    case 'r':
      if (hand >= 20 && hand <= 2000) testStepDelayUs = hand;
      else Serial.println(F("Usage: r <microseconds, 20-2000> - e.g. r 80"));
      Serial.print(F("Test speed (w, v, x): "));
      Serial.print(testStepDelayUs);
      Serial.print(F(" us per step = "));
      Serial.print(1000000.0 / (testStepDelayUs * 2.0) * 360.0 / STEPS_PER_REV, 0);
      Serial.println(F(" deg/s"));
      break;

    case 'f':
      paused = true;
      disableSteppers();
      homed = false;                // hands may be moved by hand, so positions are unknown
      Serial.println(F("Motors off - hands can be turned by hand. Type h to home again."));
      break;

    default:
      Serial.println(F("Commands: h c d n j w v x i e g l q r t s y a k z m b u o p f 0-9 (see the top of the sketch)"));
  }
}

// ================= SETUP =================
void setup() {
  pinMode(EN_PIN, INPUT_PULLUP);    // EN released (see EN_PIN)
  if (BOARD_ID == 1) {
    digitalWrite(LINK_PIN, HIGH);  // HIGH before OUTPUT, so the wire never dips LOW (= a pulse)
    pinMode(LINK_PIN, OUTPUT);
  } else {
    pinMode(LINK_PIN, INPUT_PULLUP);  // rests HIGH, also while Mega 1 resets
    attachInterrupt(digitalPinToInterrupt(LINK_PIN), linkISR, CHANGE);
  }
  loadPosition();  // both Megas are on I2C (see BOARD POSITION)
  startI2C();
  disableSteppers();                // motors off until a run starts
  setupPins();

  Serial.begin(115200);  // fast, so printing while hands move doesn't stall them
  Serial.setTimeout(100);
  delay(500);
  Serial.println(BOARD_ID == 1 ? "=== MEGA 1 - top half, hands 1-24 ===" : "=== MEGA 2 - bottom half, hands 25-48 ===");

  loadCalibration();
  loadFitted();
  loadSpeeds();
  printPosition();
  sendPositionToMega2();  // Mega 1 only
  if (fittedMask != ALL_CLOCKS) printFitted();
  if (!calibrated) {
    Serial.println(F("Not calibrated yet. Type f to free the motors (or use j to jog),"));
    Serial.println(F("set top (odd) hands UP and bottom (even) hands DOWN, then type c."));
    return;
  }

  if (homeAll()) Serial.println(F("Type p to start the pattern, or t to test the hands"));
}

// ================= LOOP =================
// I2C interrupt: just stores the message for checkI2C()
void onI2CReceive(int count) {
  if (count < 2) {
    while (Wire.available()) Wire.read();
    return;
  }
  char type = Wire.read();
  if (type == 'T') {  // a command line from the ESP32's @ mode (see RemoteSerial)
    char buf[32];
    uint8_t n = 0;
    while (Wire.available() && n < sizeof(buf)) buf[n++] = Wire.read();
    while (Wire.available()) Wire.read();
    Serial.remoteLine(buf, n);
    return;
  }
  if (type == 'A' || type == 'M') {  // a shape or a pattern stage (see SHAPES AND PATTERNS FROM THE ESP32)
    uint8_t b[5 + NUM_HANDS];
    uint8_t n = 0;
    while (Wire.available() && n < sizeof(b)) b[n++] = Wire.read();
    while (Wire.available()) Wire.read();
    if (type == 'A' && n == sizeof(i2cShape)) {
      memcpy(i2cShape, b, n);
      i2cShapeWaiting = true;
      stagesLoaded = 0;  // a pattern starts with a shape, then its stages
      i2cGo = 0;
      i2cDigit = -1;
      i2cLetter = 0;
    } else if (type == 'M' && n == sizeof(b) && b[0] < MAX_STAGES) {
      Stage &st = stages[b[0]];
      st.times = b[1];
      st.span = b[2];
      st.speedUs = b[3] | (b[4] << 8);
      memcpy(st.turn, b + 5, NUM_HANDS);
      stagesLoaded |= 1U << b[0];
    }
    return;
  }
  char value = Wire.read();
  while (Wire.available()) Wire.read();
  if (type == 'D' || type == 'L') {  // the newest one wins
    i2cShapeWaiting = false;
    i2cGo = 0;
  }
  if (type == 'D' && value >= 0 && value <= 9) {
    i2cDigit = value;
    i2cLetter = 0;    // the newest one wins
  } else if (type == 'S') i2cAskBusy = value == 1 ? 2 : 1;
  else if (type == 'G' && value >= 1 && value <= MAX_STAGES) i2cGo = value;
  else if (type == 'L' && ((value >= 'A' && value <= 'Z') || value == '_')) {
    i2cLetter = value;
    i2cDigit = -1;
  }
  else if (type == 'C') {
    uint8_t next = (i2cCmdHead + 1) & 3;
    if (next != i2cCmdTail) {  // full = dropped
      i2cCommands[i2cCmdHead] = value;
      i2cCmdHead = next;
    }
  }
}

// I2C interrupt: the ESP32 collects printed output - 1 count byte, then up to 31 bytes
void onI2CRequest() {
  if (i2cAskBusy) {
    bool version = i2cAskBusy == 2;
    i2cAskBusy = 0;
    if (version) {
      Wire.write((uint8_t)0xA1);
      return;
    }
    bool busy = handsMoving || i2cShapeWaiting || i2cLetter || i2cDigit >= 0 || linkPendingMs >= 0 || linkInPulse;
    Wire.write((uint8_t)(busy ? 0xB1 : 0xB0));
    return;
  }
  uint8_t buf[31];
  uint8_t n = Serial.outRead(buf, sizeof(buf));
  Wire.write(n);
  if (n) Wire.write(buf, n);
}

// Acts on the last message from the ESP32 (outside the interrupt, as the
// moves take seconds). A newer digit replaces one not yet shown.
void checkI2C() {
  char letter = i2cLetter;  // letters come to both Megas
  if (letter) {
    i2cLetter = 0;
    Serial.print(F("ESP32 says: "));
    handleCommand(String(letter));
  }
  if (BOARD_ID != 1) return;
  noInterrupts();
  int d = i2cDigit;     i2cDigit = -1;
  char c = 0;
  if (i2cCmdTail != i2cCmdHead) {  // one command per loop
    c = i2cCommands[i2cCmdTail];
    i2cCmdTail = (i2cCmdTail + 1) & 3;
  }
  interrupts();
  if (c) {
    Serial.print(F("ESP32 says: "));
    Serial.println(c);
    handleCommand(String(c));
  }
  if (d >= 0) {
    Serial.print(F("ESP32 says: digit "));
    Serial.println(d);
    handleCommand(String((char)('0' + d)));   // shows it here and on Mega 2
  }
}

// Shapes and patterns from the ESP32 (both Megas). After checkLink() and checkI2C(), so a
// command that was already waiting (e.g. h) is done first and the shape is what's left showing.
void checkShapes() {
  uint8_t shape[sizeof(i2cShape)];
  noInterrupts();
  bool gotShape = i2cShapeWaiting;
  i2cShapeWaiting = false;
  memcpy(shape, i2cShape, sizeof(shape));
  interrupts();
  if (gotShape) showRemoteShape(shape);
  noInterrupts();
  uint8_t go = i2cShapeWaiting ? 0 : i2cGo;  // a newer shape goes first
  if (go) i2cGo = 0;
  interrupts();
  if (go) startRemotePattern(go);
}

void loop() {
  if (Serial.available()) handleCommand(Serial.readStringUntil('\n'));

  checkLink();                      // Mega 2: start when Mega 1 says so
  checkI2C();                       // Mega 1: digit or command from the ESP32
  checkShapes();  // both: digit, letter or pattern from the ESP32's shapes.h

  if (paused || !homed) return;
  patternStep();
}
