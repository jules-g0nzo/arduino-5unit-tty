/*
 * Baudot (ITA2) <-> ASCII converter  --  Arduino MEGA 2560 version
 * Board: Arduino Mega 2560 Rev3 (ATmega2560, 16 MHz, 5 V)
 *
 * RECEIVE : 5-bit async serial in -> ASCII on an 8-bit Centronics port and an LCD
 * TRANSMIT: PS/2 keyboard (scan code set 2) -> ASCII -> 5-bit async serial out
 *
 * Serial format (both directions): 1 start, 5 data bits LSB-first, stop bit(s).
 * Idle/mark = HIGH on both pins (RX_INVERT / TX_INVERT flip this).
 * Transmit stop length is selectable; the receiver accepts any of them (it checks
 * the first stop bit only, then waits for the next start edge).
 *
 * Baud rate (shared by RX and TX), three select pins with pull-ups:
 *            all open (HIGH)    50 baud (default)
 *            D3  to GND         45.45 baud
 *            D4  to GND         75 baud
 *            D14 to GND         100 baud
 *            (if more than one is LOW, D3 wins over D4, and D4 over D14)
 *
 * Changing the baud rate or stop bits while running puts a line such as
 * "BAUD 75 STOP 1.5" on a new line of the LCD and printer; later text starts on the
 * line after it. A change must hold for 1 second. The new timing is used once the
 * receiver is between characters and the transmitter is idle.
 *
 * Transmit stop bits, two jumper pins (jumper to GND = 1):
 *            STOP1 STOP0
 *              0     0    1.5 stop bits (default, standard for 5-bit Baudot)
 *              0     1    1 stop bit
 *              1     0    2 stop bits
 *              1     1    1.5 stop bits (spare)
 *
 * Extras  : BELL char (FIGS+J) received -> 1 s HIGH pulse on PIN_BELL
 *           WRU  char (FIGS+D) received -> 1 s HIGH pulse on PIN_WRU
 *           Keyboard Ctrl+G sends BELL, Ctrl+E sends WRU
 *           Keyboard Up Arrow sends a Baudot NUL (code 0); it repeats while held
 *           Keyboard Down Arrow sends LF only (no CR)
 *           PIN_TEST low edge  -> sends the "quick brown fox" test message. With local
 *                            echo on it is echoed like other sent text. With the TX edit
 *                            line on, the test is shown there as it goes out (characters
 *                            already sent are inverted). Any key press stops the test and
 *                            flushes the unsent part; that key press is not typed or sent.
 *                            A test trigger is ignored while another line is still going out.
 *                            If PIN_TEST is still LOW when the message ends, it is sent
 *                            again (a key press stops it, repeats included).
 *           PIN_DBLSHIFT held low -> every LTRS / FIGS shift is transmitted twice
 *
 * Local echo (PIN_ECHO held low, or LOCAL_ECHO_TO_PRINTER = 1):
 *           each transmitted character is copied into the printer and LCD queues at
 *           the moment it goes out on the TX line, in line with received text.
 *
 * ASCII UART  9600 baud 8N1 on D16 (TX2, 5 V TTL level): the start-up message, the
 *           baud / stop bit lines, every decoded received character, and transmitted
 *           text while local echo is on (edit line or direct typing, each character
 *           as it goes out on TX, test message included).
 *
 * LCD       HD44780 (4-bit parallel or I2C) shows the same text as the printer,
 *           scrolls up on LF/newline and wraps at LCD_COLS. It never waits for the
 *           printer.
 *
 * TX edit line (PIN_EDIT held low):
 *           The bottom LCD line becomes a TX edit buffer. Received text and echo use
 *           the lines above it only. Typed characters go into the edit buffer and are
 *           NOT transmitted until Enter is pressed. The line scrolls sideways when
 *           the text is wider than the display.
 *             Left / Right   move the edit cursor      Home / End   start / end
 *             Backspace      delete before the cursor  Delete       delete at the cursor
 *             Insert         toggle insert / overtype (underline cursor = insert,
 *                            blinking block = overtype)
 *             Up Arrow       put a NUL in the line     Down Arrow   put a LF in the line
 *             Ctrl+G / Ctrl+E  put BELL / WRU in the line
 *             (NUL, LF, BELL and WRU show as small symbols and are sent in order on Enter)
 *             Enter          send the line (followed by CR LF). The line stays on the LCD
 *                            while it goes out: characters already sent on TX are shown
 *                            inverted and the row scrolls to follow the send position.
 *                            Typing a new line takes the row over; after 5 s without a key
 *                            the sending line is shown again (your text is kept) until the
 *                            next key. Once sent, the line stays (all inverted, window on the last character sent) until you
 *                            start typing or edit mode is switched off.
 *             Ctrl+X         while a line is being sent: stop it and flush the TX queue
 *                            (the stopped line stays on the LCD until the next key)
 *           Left / Right arrows only work in edit mode. With PIN_EDIT released, keys are
 *           transmitted directly again: Up Arrow sends NUL, Down Arrow sends LF only,
 *           Ctrl+G / Ctrl+E send BELL / WRU. The edit text is kept for next time.
 *
 * Pin map (Mega 2560)
 *   D2   Baudot RX in (PE4 / INT4)      D12  Baudot TX out (PB6)
 *   D3   45.45 baud select (to GND)    D18  PS/2 DATA in (PD3)
 *   D4   75 baud select (to GND)       D19  PS/2 CLOCK in (PD2 / INT2)
 *   D5   BELL out                       D30  Centronics /STROBE out (active low)
 *   D6   WRU out                        D31  Centronics BUSY in
 *   D7   TEST in (pull-up, button to GND)
 *   D8   ECHO in (pull-up, switch to GND)
 *   D14  100 baud select (to GND)
 *   D9   STOP0 (pull-up, jumper to GND)  D10  STOP1 (pull-up, jumper to GND)
 *   D11  DBLSHIFT in (pull-up, switch to GND = send each shift code twice)
 *   D16  ASCII UART out (TX2, 9600 8N1)
 *   D34  EDIT in (pull-up, switch to GND = TX edit line on)
 *   D22-D29  Centronics data bit 0..7 (PORTA bits 0..7, one register write)
 *   D33  LCD MODE in (pull-up). Read once at power-up:
 *          open (default) = I2C LCD: D20 = SDA and D21 = SCL (plus 5 V and GND) through a
 *                           PCF8574 backpack; D40-D45 are not used.
 *          grounded       = 4-bit parallel ("nybble") LCD:
 *   D40  LCD RS     D41  LCD E       (LCD RW -> GND, D0-D3 unconnected)
 *   D42  LCD D4     D43  LCD D5      D44  LCD D6     D45  LCD D7
 *   D0/D1 stay free for USB serial / DEBUG_SERIAL; D13 stays free (onboard LED).
 *
 * Centronics DB25 connector
 *   pin 1  /STROBE <- D30         pins 2-9 D0-D7 <- D22..D29
 *   pin 11 BUSY    -> D31         pins 18-25 GND
 *   pin 14 /AUTOFEED and pin 16 /INIT: tie HIGH (via 1k to +5V)
 *   pin 17 /SELECT IN: tie LOW (via 1k to GND)
 *   Buffer the data/strobe lines (74HCT244 / 74HC541) and keep the cable short.
 *
 * PS/2: power the keyboard from the Mega 5 V pin. Add 4.7k pull-ups from CLOCK
 *   and DATA to +5V (the internal pull-ups are too weak for some keyboards).
 *   The sketch only listens; it never sends commands, so Caps Lock LED is dark.
 *
 * Timers: Timer1 = RX bit sampling, Timer2 = TX bit timing (so full duplex works).
 */

#include <Arduino.h>
#include <LiquidCrystal.h>               // bundled with the Arduino IDE (HD44780 driver)
#include <Wire.h>                        // bundled; used when the LCD MODE pin (D33) is open

#if !defined(__AVR_ATmega2560__)
#error "This sketch is for the Arduino Mega 2560."
#endif

// ----------------------------- Configuration -----------------------------
#define RX_INVERT                 0     // 0: idle HIGH, start bit LOW
#define TX_INVERT                 0     // 0: mark = HIGH, space = LOW
#define TX_LTRS_ON_START          1     // send LTRS at power-up to define shift state
#define ENTER_SENDS_CRLF          1     // Enter key sends CR + LF (0: CR only)
#define LOCAL_ECHO_TO_PRINTER     0     // 1: echo transmitted chars ALWAYS (ignores pin)
                                        // 0: echo only while PIN_ECHO (D8) is held LOW
#define UNSHIFT_ON_SPACE          0     // 1: space returns to LTRS (USOS), RX and TX
#define SEND_BEL_TO_PRINTER       1     // received BELL also sends ASCII BEL to printer
#define SEND_ENQ_TO_PRINTER       0     // received WRU also sends ASCII ENQ to printer
#define PRINTER_BUSY_ACTIVE_HIGH  1     // standard Centronics: BUSY high = busy
#define PULSE_MS                  1000UL
#define DEBUG_SERIAL              0     // 1: echo received ASCII to USB at 115200
#define AUX_SERIAL                Serial2    // ASCII output UART: Serial2 = TX on D16
#define AUX_BAUD                  9600UL
#define TEST_DEBOUNCE_MS          30UL
#define TEST_MESSAGE  "THE QUICK BROWN FOX JUMPS OVER THE LAZY DOG 1234567890\r\n"
#define LCD_ENABLE                1     // 0: leave the LCD out completely
#define LCD_COLS                  20    // display width in characters
#define LCD_ROWS                  4     // display height in lines (4x20 initially)
                                        // I2C or 4-bit parallel is chosen by PIN_LCD_MODE (D33)
#define LCD_I2C_ADDR              0x27  // PCF8574 is usually 0x27, PCF8574A usually 0x3F
#define LCD_I2C_CLOCK             100000UL   // Hz (400000UL is faster but beyond PCF8574 spec)
#define LCD_I2C_BACKLIGHT         1     // 1: backlight on
#define LCD_BANNER_TOP            "G0NZO RTTY V0.1 "           // start-up message, top row, left justified
#define LCD_BANNER_SUB            "Out of cheese error"        // second row, left justified (cut to LCD_COLS)
#define LCD_BANNER_MS             3000UL  // second row clears after this long
#define TX_EDIT_ENABLE            1     // 1: TX edit line on the LCD bottom row (needs LCD_ROWS >= 2)
#define TX_EDIT_MAX               80    // edit buffer size in characters (max 200)
#define EDIT_CURSOR_INSERT        0x0E  // HD44780 display-control command: underline cursor = insert
#define EDIT_CURSOR_OVERTYPE      0x0D  // blinking block = overtype
#define EDIT_DEBOUNCE_MS          30UL
#define EDIT_REVERT_MS            5000UL  // no key for this long: edit row shows the sending line again

#if LCD_ENABLE && TX_EDIT_ENABLE && (LCD_ROWS >= 2)
#define EDIT_FEATURE 1
#else
#define EDIT_FEATURE 0
#endif
#if TX_EDIT_MAX > 200
#error "TX_EDIT_MAX must be 200 or less"
#endif

// -------------------------------- Pins -----------------------------------
const uint8_t PIN_RX       = 2;         // PE4 / INT4
const uint8_t PIN_BAUD45   = 3;         // hold LOW for 45.45 baud (all three HIGH = 50)
const uint8_t PIN_BAUD75   = 4;         // hold LOW for 75 baud
const uint8_t PIN_BAUD100  = 14;        // hold LOW for 100 baud
const uint8_t PIN_BELL     = 5;
const uint8_t PIN_WRU      = 6;
const uint8_t PIN_TEST     = 7;         // pull LOW to send test message
const uint8_t PIN_ECHO     = 8;         // hold LOW to echo transmitted text
const uint8_t PIN_STOP0    = 9;         // stop-bit select (jumper to GND = 1)
const uint8_t PIN_STOP1    = 10;
const uint8_t PIN_DBLSHIFT = 11;        // hold LOW to send LTRS/FIGS shifts twice
const uint8_t PIN_TX       = 12;        // PB6
const uint8_t PIN_PS2_DATA = 18;        // PD3
const uint8_t PIN_PS2_CLK  = 19;        // PD2 / INT2
const uint8_t PIN_STROBE   = 30;        // PC7
const uint8_t PIN_BUSY     = 31;        // PC6
const uint8_t PIN_EDIT     = 34;        // hold LOW for the TX edit line
const uint8_t PIN_LCD_MODE = 33;        // open = I2C LCD, ground = 4-bit parallel LCD (read at power-up)
const uint8_t PIN_LCD_RS   = 40;
const uint8_t PIN_LCD_E    = 41;
const uint8_t PIN_LCD_D4   = 42;
const uint8_t PIN_LCD_D5   = 43;
const uint8_t PIN_LCD_D6   = 44;
const uint8_t PIN_LCD_D7   = 45;
// Centronics data bits 0..7 = Mega pins 22..29 = PORTA bits 0..7 (see printerService)

// ------------------------------ Baud timing ------------------------------
// RX: Timer1 at 16 MHz / 64 = 250 kHz -> 4 us per tick.
// Table order: 50 (default), 45.45, 75, 100 baud.
// 50 baud = 20.0 ms = 5000 ticks, 45.45 baud = 22.0 ms = 5500,
// 75 baud = 13.33 ms = 3333, 100 baud = 10.0 ms = 2500
const uint16_t BIT_TICKS[4] = { 5000, 5500, 3333, 2500 };

// TX: Timer2 ticks every 125 us. One time unit = half a bit, measured in
// thirds of a tick so 75 baud (53.33 ticks per half bit) stays exact on average.
// Half bit: 50 = 80 ticks, 45.45 = 88, 75 = 53.33, 100 = 40
const uint16_t UNIT_THIRDS[4] = { 240, 264, 160, 120 };

// TX stop length in half-bit units, indexed by {STOP1,STOP0}: 1.5, 1, 2, 1.5 bits
const uint8_t STOP_UNITS[4] = { 3, 2, 4, 3 };

volatile uint16_t bitTicks     = 5000;
volatile uint16_t halfTicks    = 2500;
volatile uint16_t txUnitThirds = 240;

// Declared up here on purpose: the Arduino IDE inserts auto-generated function
// prototypes before the first function, so any type used in a function's
// parameter list must already be defined by then.
struct Pulse { uint8_t pin; bool active; uint32_t start; };

// ---------------------------- Current settings ---------------------------
uint8_t setNow = 0;                      // setting in use: (baud index << 2) | stop index
const char* const BAUD_NAMES[4] = { "50", "45.45", "75", "100" };
const char* const STOP_NAMES[4] = { "1.5", "1", "2", "1.5" };

static void statusText(char* out) {      // "BAUD x STOP y" (out needs 20 bytes)
  strcpy(out, "BAUD ");
  strcat(out, BAUD_NAMES[setNow >> 2]);
  strcat(out, " STOP ");
  strcat(out, STOP_NAMES[setNow & 3]);
}

// ---------------------------- ITA2 code tables ---------------------------
// Index = 5-bit code (first transmitted bit = bit 0). 0 = no output.
// BEL (0x07) and ENQ (0x05) mark the bell / WRU positions in the FIGS shift.
const char LTRS[32] = {
  0,   'E', '\n','A', ' ', 'S', 'I', 'U',
  '\r','D', 'R', 'J', 'N', 'F', 'C', 'K',
  'T', 'Z', 'L', 'W', 'H', 'Y', 'P', 'Q',
  'O', 'B', 'G', 0,   'M', 'X', 'V', 0      // 27 = FIGS, 31 = LTRS
};
const char FIGS[32] = {
  0,   '3', '\n','-', ' ', '\'','8', '7',
  '\r', 0x05,'4', 0x07,',', '!', ':', '(',   // 9 = WRU, 11 = BELL
  '5', '+', ')', '2', '#', '6', '0', '1',
  '9', '?', '&', 0,   '.', '/', '=', 0
};
const uint8_t CODE_FIGS  = 27;
const uint8_t CODE_LTRS  = 31;
const uint8_t CODE_SPACE = 4;

// ---- Line sending state (TX edit line after Enter, and the test message) ----------
// A "line" is a run of characters fed into the TX queue by sendLineService(). Each
// character entry carries a progress mark, so the TX interrupt can report how far the
// line has got (sendSent). This part is always compiled in: the test message needs it
// even when the LCD or the edit line are switched off.
char    sendBuf[TX_EDIT_MAX];            // line being sent (kept for the LCD until replaced)
uint8_t sendLen = 0, sendIdx = 0;
bool    sendActive = false;              // still feeding the line into the TX queue
uint8_t sendTotal = 0;                   // items to go out: the line plus CR (and LF)
volatile uint8_t sendSent = 0;           // items whose frame has started on the TX line (set by the TX interrupt)
volatile uint8_t sendLineId = 0;         // identifies the current line; queue entries of older lines are ignored
uint8_t sendShown = 0;                   // progress as last seen by the display code
uint8_t sendView = 0;                    // first visible item of the send line
bool    sendIsTest = false;              // this line is the test message
bool    sendAddLf = true;                // send LF after the CR
#define SEND_NONE    0
#define SEND_SENDING 1                   // being sent (queued or on the line)
#define SEND_DONE    2                   // finished: shown inverted, window on the last item sent
#define SEND_ABORTED 3                   // stopped with Ctrl+X or a key press: shown as far as it got
uint8_t sendState = SEND_NONE;

static void sendLineBegin(const char* text, uint8_t len, bool isTest, bool addLf) {
  if (len > TX_EDIT_MAX) len = TX_EDIT_MAX;
  memcpy(sendBuf, text, len);
  sendLen = len;
  sendTotal = len + (addLf ? 2 : 1);
  sendIdx = 0;
  sendIsTest = isTest;
  sendAddLf = addLf;
  sendLineId++;                          // progress marks of any earlier line are ignored from now on
  sendSent = 0;
  sendShown = 0;
  sendView = 0;
  sendState = SEND_SENDING;
  sendActive = true;                     // last, so the feeder always sees a complete line
}

// ===========================================================================
//                               RECEIVE PATH
// ===========================================================================
enum RxState : uint8_t { RX_START, RX_DATA, RX_STOP };
volatile RxState rxState = RX_START;
volatile bool    rxBusy = false;
volatile uint8_t rxBits = 0;
volatile uint8_t rxShift = 0;
volatile uint16_t framingErrors = 0;
volatile uint16_t rawOverflow = 0;

#define RAW_SIZE 32                      // power of 2
volatile uint8_t rawBuf[RAW_SIZE];
volatile uint8_t rawHead = 0, rawTail = 0;

static inline uint8_t rxMark() {         // logical level: 1 = mark
  uint8_t v = (PINE & _BV(PE4)) ? 1 : 0;
  return RX_INVERT ? !v : v;
}

static inline void rawPush(uint8_t c) {
  uint8_t n = (rawHead + 1) & (RAW_SIZE - 1);
  if (n != rawTail) { rawBuf[rawHead] = c; rawHead = n; }
  else rawOverflow++;
}

static bool rawPop(uint8_t &c) {
  if (rawHead == rawTail) return false;
  c = rawBuf[rawTail];
  rawTail = (rawTail + 1) & (RAW_SIZE - 1);
  return true;
}

static inline void rxFinish() {          // stop timer, re-arm start-bit detector
  TCCR1B = 0;
  TIMSK1 = 0;
  EIFR   = _BV(INTF4);
  EIMSK |= _BV(INT4);
  rxBusy = false;
}

// Start-bit edge: begin half-bit timer so we sample in the middle of each bit
ISR(INT4_vect) {
  EIMSK &= ~_BV(INT4);
  rxBusy  = true;
  rxState = RX_START;
  TCNT1   = 0;
  OCR1A   = halfTicks;
  TIFR1   = _BV(OCF1A);
  TIMSK1  = _BV(OCIE1A);
  TCCR1B  = _BV(WGM12) | _BV(CS11) | _BV(CS10);   // CTC, clk/64
}

ISR(TIMER1_COMPA_vect) {
  uint8_t mark = rxMark();
  switch (rxState) {
    case RX_START:
      if (mark) { rxFinish(); return; }           // glitch, not a real start bit
      OCR1A   = bitTicks;                         // from now on: one bit per interrupt
      rxBits  = 0;
      rxShift = 0;
      rxState = RX_DATA;
      break;
    case RX_DATA:
      if (mark) rxShift |= _BV(rxBits);
      if (++rxBits >= 5) rxState = RX_STOP;
      break;
    case RX_STOP:
      if (mark) rawPush(rxShift);
      else      framingErrors++;
      rxFinish();
      break;
  }
}

// ----------------------------- Printer output ----------------------------
// prnPush() is called from the main loop (received text) and from the transmit
// interrupt (echo), so it briefly disables interrupts to keep the queue intact.
#define PRN_SIZE 128                     // power of 2
uint8_t prnBuf[PRN_SIZE];
uint8_t prnHead = 0, prnTail = 0;
uint32_t lastStrobeUs = 0;

static void prnPush(uint8_t c) {
  uint8_t sreg = SREG;
  cli();
  uint8_t n = (prnHead + 1) & (PRN_SIZE - 1);
  if (n != prnTail) {                    // queue full: drop
    prnBuf[prnHead] = c;
    prnHead = n;
  }
  SREG = sreg;
}

static inline bool printerBusy() {
  bool hi = digitalRead(PIN_BUSY);
  return PRINTER_BUSY_ACTIVE_HIGH ? hi : !hi;
}

static void printerService() {
  if (prnHead == prnTail) return;
  if ((uint32_t)(micros() - lastStrobeUs) < 20) return;
  if (printerBusy()) return;

  PORTA = prnBuf[prnTail];               // whole data byte in one write (D22..D29)
  delayMicroseconds(2);                  // data setup
  digitalWrite(PIN_STROBE, LOW);
  delayMicroseconds(3);                  // strobe width (>= 1 us)
  digitalWrite(PIN_STROBE, HIGH);
  delayMicroseconds(3);                  // data hold
  lastStrobeUs = micros();
  prnTail = (prnTail + 1) & (PRN_SIZE - 1);
}

// ------------------------------- LCD display -----------------------------
// HD44780 in 4-bit mode (RW tied to GND), either wired directly (parallel) or
// through a PCF8574 I2C backpack, chosen at power-up by PIN_LCD_MODE (D33: open =
// I2C, grounded = parallel). Shows the same text as the printer.
//
// The LCD has its own queue, so it never waits for the printer: with no
// printer connected BUSY stays asserted, the printer queue simply fills and
// drops characters, and the LCD keeps updating. Characters are written one at
// a time from the main loop (one LCD operation per pass), as they arrive.
// lcdPush() may also be called from the transmit interrupt (echo), so it briefly
// disables interrupts, like prnPush().
//
// Behaviour: CR returns to column 0; LF / newline goes to column 0 of the next
// line and scrolls the text area up when already on its bottom line. Text wraps
// to the next line after LCD_COLS characters (the wrap happens when the next
// printable character arrives, so CR LF after a full line adds no blank line).
// The HD44780 cannot scroll vertically in hardware, so a RAM copy of the screen
// is kept and redrawn one character per pass after each scroll.
// Other control characters (BEL, ENQ, ...) are ignored.
//
// With the TX edit line on, the bottom row is reserved for editing: the text
// area shrinks by one row (lcdTextRows) and never touches the bottom row.
#if LCD_ENABLE
// Minimal HD44780 driver for a PCF8574 backpack, same methods as LiquidCrystal.
// Common backpack wiring: P0=RS, P1=RW (held low, write only), P2=E, P3=backlight,
// P4..P7=D4..D7. If your backpack is wired differently, change the masks below.
// Each byte goes out as one short I2C transaction (E pulsed high then low), which
// takes far longer than the 37 us the HD44780 needs, so no extra delay is required.
// A missing or unplugged display just returns a NACK: nothing hangs.
const uint8_t LCDI2C_RS = 0x01;
const uint8_t LCDI2C_EN = 0x04;
const uint8_t LCDI2C_BL = 0x08;

class LcdI2C {
 public:
  void begin(uint8_t cols, uint8_t rows) {
    _cols = cols;
    _rows = rows;
    _bl = LCD_I2C_BACKLIGHT ? LCDI2C_BL : 0;
    Wire.begin();
    Wire.setClock(LCD_I2C_CLOCK);
    expander(0);                         // all lines low, E low
    delay(50);                           // power-up wait (> 40 ms)
    nibble(0x30); delay(5);              // wake-up sequence: 8-bit mode three times
    nibble(0x30); delay(1);
    nibble(0x30); delay(1);
    nibble(0x20); delay(1);              // then switch to 4-bit mode
    command(_rows > 1 ? 0x28 : 0x20);    // function set: 4-bit, 2-line (or 1-line), 5x8
    command(0x08);                       // display off
    clear();
    command(0x06);                       // entry mode: increment, no shift
    command(0x0C);                       // display on, cursor off
  }
  void clear() { command(0x01); delay(2); }       // clear needs ~1.5 ms (init only)
  void setCursor(uint8_t col, uint8_t row) {
    uint8_t offs[4] = { 0x00, 0x40, (uint8_t)_cols, (uint8_t)(0x40 + _cols) };
    if (row >= _rows) row = _rows - 1;
    if (row > 3) row = 3;
    command(0x80 | (uint8_t)(col + offs[row]));
  }
  size_t write(uint8_t c) { send(c, LCDI2C_RS); return 1; }
  void command(uint8_t v) { send(v, 0); }
  void createChar(uint8_t loc, uint8_t* map) {   // load a custom character (codes 0-7)
    command(0x40 | ((loc & 7) << 3));
    for (uint8_t i = 0; i < 8; i++) send(map[i], LCDI2C_RS);
  }

 private:
  uint8_t _cols = 20, _rows = 4, _bl = LCDI2C_BL;

  void expander(uint8_t b) {
    Wire.beginTransmission(LCD_I2C_ADDR);
    Wire.write((uint8_t)(b | _bl));
    Wire.endTransmission();
  }
  void nibble(uint8_t n) {               // high nibble of n, pulse E
    uint8_t b = (n & 0xF0) | _bl;
    Wire.beginTransmission(LCD_I2C_ADDR);
    Wire.write((uint8_t)(b | LCDI2C_EN));
    Wire.write(b);
    Wire.endTransmission();
  }
  void send(uint8_t v, uint8_t rs) {     // whole byte as two nibbles in one transaction
    uint8_t hi = (v & 0xF0) | rs | _bl;
    uint8_t lo = ((v << 4) & 0xF0) | rs | _bl;
    Wire.beginTransmission(LCD_I2C_ADDR);
    Wire.write((uint8_t)(hi | LCDI2C_EN));
    Wire.write(hi);
    Wire.write((uint8_t)(lo | LCDI2C_EN));
    Wire.write(lo);
    Wire.endTransmission();
  }
};

// One object that forwards to whichever interface PIN_LCD_MODE selected. LiquidCrystal
// only claims its pins in begin(), so building it here does not disturb D40-D45
// (or leave them driven) when the I2C display is used.
class LcdDisplay {
 public:
  LcdDisplay() : _par(PIN_LCD_RS, PIN_LCD_E, PIN_LCD_D4, PIN_LCD_D5, PIN_LCD_D6, PIN_LCD_D7) {}
  void select(bool i2c) { _i2c = i2c; }
  void begin(uint8_t c, uint8_t r) { if (_i2c) _i2c_lcd.begin(c, r); else _par.begin(c, r); }
  void clear() { if (_i2c) _i2c_lcd.clear(); else _par.clear(); }
  void setCursor(uint8_t c, uint8_t r) { if (_i2c) _i2c_lcd.setCursor(c, r); else _par.setCursor(c, r); }
  size_t write(uint8_t v) { return _i2c ? _i2c_lcd.write(v) : _par.write(v); }
  void command(uint8_t v) { if (_i2c) _i2c_lcd.command(v); else _par.command(v); }
  void createChar(uint8_t l, uint8_t* m) { if (_i2c) _i2c_lcd.createChar(l, m); else _par.createChar(l, m); }
 private:
  bool _i2c = true;
  LcdI2C _i2c_lcd;
  LiquidCrystal _par;
};
LcdDisplay lcd;

// Start-up banner state (see bannerService below).
static uint8_t bnRows = 0;               // bit 0: top row showing, bit 1: second row showing
static uint8_t bnClear = 0;              // rows being cleared now
static uint8_t bnCol = 0;
static unsigned long bnStart = 0;

#define LCD_QSIZE 64                     // power of 2
char    lcdQ[LCD_QSIZE];
uint8_t lcdHead = 0, lcdTail = 0;
char    lcdBuf[LCD_ROWS][LCD_COLS];      // RAM copy of the screen
uint8_t lcdRow = 0, lcdCol = 0;          // text position (lcdCol == LCD_COLS: wrap pending)
uint8_t lcdTextRows = LCD_ROWS;          // rows used for received/echoed text
bool    lcdDirty = true;                 // hardware pointer must be repositioned before writing
bool    lcdRedraw = false;               // redraw of the text area in progress
uint8_t lcdRdRow = 0, lcdRdCol = 0;

#if EDIT_FEATURE
// ---- TX edit line state ----
char    editBuf[TX_EDIT_MAX];            // text being edited
uint8_t editLen = 0, editPos = 0, editView = 0;   // length, cursor index, first visible index
bool    editInsert = true;               // true = insert mode, false = overtype
bool    editMode = false;                // true while PIN_EDIT is held low
bool    editRowDirty = false;            // edit row must be redrawn
uint8_t edRdCol = 0;
bool    lcdNeedPark = false;             // visible cursor must be moved to the edit position
bool    lcdCursorShown = false;
bool    editShowsSend = false;           // edit row shows the send line (true) or the edit buffer (false)
uint32_t lastKeyMs = 0;                  // last key press in edit mode (for the 5 s revert)

// The visible cursor is hidden while text is written elsewhere and put back
// when the LCD queue is idle, so it never flickers around the screen.
static inline void lcdHideCursor() {
  if (lcdCursorShown) { lcd.command(0x0C); lcdCursorShown = false; lcdNeedPark = true; }
}

// ---- custom characters for the edit row ---------------------------------------
// The HD44780 cannot invert characters, and NUL, LF, BELL and WRU (which can sit
// in the edit line) have no printable form. Both are drawn with the 8 custom
// characters (LCD codes 0-7), handed out on demand for whatever the row needs.
// A glyph key is the code, plus 0x100 for the inverted version: code 0-3 is one of
// the four symbols, anything else is an ASCII character.
uint8_t GLYPH_SPECIAL[4][8] = {
  { 0x0E, 0x13, 0x15, 0x15, 0x19, 0x0E, 0x00, 0x00 },   // 0 NUL: slashed zero
  { 0x04, 0x04, 0x04, 0x15, 0x0E, 0x04, 0x00, 0x00 },   // 1 LF: down arrow
  { 0x04, 0x0E, 0x0E, 0x0E, 0x1F, 0x00, 0x04, 0x00 },   // 2 BELL: bell
  { 0x11, 0x11, 0x15, 0x15, 0x0A, 0x00, 0x1F, 0x00 }    // 3 WRU: underlined W
};

// 5x7 font for ASCII 0x20-0x5F (one byte per column, bit 0 = top row). Only used
// to build the inverted characters; normal characters come from the LCD's own ROM.
const uint8_t FONT5X7[64][5] PROGMEM = {
  {0x00,0x00,0x00,0x00,0x00}, {0x00,0x00,0x5F,0x00,0x00}, {0x00,0x07,0x00,0x07,0x00}, {0x14,0x7F,0x14,0x7F,0x14},  // sp ! " #
  {0x24,0x2A,0x7F,0x2A,0x12}, {0x23,0x13,0x08,0x64,0x62}, {0x36,0x49,0x55,0x22,0x50}, {0x00,0x05,0x03,0x00,0x00},  // $ % & '
  {0x00,0x1C,0x22,0x41,0x00}, {0x00,0x41,0x22,0x1C,0x00}, {0x14,0x08,0x3E,0x08,0x14}, {0x08,0x08,0x3E,0x08,0x08},  // ( ) * +
  {0x00,0x50,0x30,0x00,0x00}, {0x08,0x08,0x08,0x08,0x08}, {0x00,0x60,0x60,0x00,0x00}, {0x20,0x10,0x08,0x04,0x02},  // , - . /
  {0x3E,0x51,0x49,0x45,0x3E}, {0x00,0x42,0x7F,0x40,0x00}, {0x42,0x61,0x51,0x49,0x46}, {0x21,0x41,0x45,0x4B,0x31},  // 0 1 2 3
  {0x18,0x14,0x12,0x7F,0x10}, {0x27,0x45,0x45,0x45,0x39}, {0x3C,0x4A,0x49,0x49,0x30}, {0x01,0x71,0x09,0x05,0x03},  // 4 5 6 7
  {0x36,0x49,0x49,0x49,0x36}, {0x06,0x49,0x49,0x29,0x1E}, {0x00,0x36,0x36,0x00,0x00}, {0x00,0x56,0x36,0x00,0x00},  // 8 9 : ;
  {0x08,0x14,0x22,0x41,0x00}, {0x14,0x14,0x14,0x14,0x14}, {0x00,0x41,0x22,0x14,0x08}, {0x02,0x01,0x51,0x09,0x06},  // < = > ?
  {0x32,0x49,0x79,0x41,0x3E}, {0x7E,0x11,0x11,0x11,0x7E}, {0x7F,0x49,0x49,0x49,0x36}, {0x3E,0x41,0x41,0x41,0x22},  // @ A B C
  {0x7F,0x41,0x41,0x22,0x1C}, {0x7F,0x49,0x49,0x49,0x41}, {0x7F,0x09,0x09,0x09,0x01}, {0x3E,0x41,0x49,0x49,0x7A},  // D E F G
  {0x7F,0x08,0x08,0x08,0x7F}, {0x00,0x41,0x7F,0x41,0x00}, {0x20,0x40,0x41,0x3F,0x01}, {0x7F,0x08,0x14,0x22,0x41},  // H I J K
  {0x7F,0x40,0x40,0x40,0x40}, {0x7F,0x02,0x0C,0x02,0x7F}, {0x7F,0x04,0x08,0x10,0x7F}, {0x3E,0x41,0x41,0x41,0x3E},  // L M N O
  {0x7F,0x09,0x09,0x09,0x06}, {0x3E,0x41,0x51,0x21,0x5E}, {0x7F,0x09,0x19,0x29,0x46}, {0x46,0x49,0x49,0x49,0x31},  // P Q R S
  {0x01,0x01,0x7F,0x01,0x01}, {0x3F,0x40,0x40,0x40,0x3F}, {0x1F,0x20,0x40,0x20,0x1F}, {0x3F,0x40,0x38,0x40,0x3F},  // T U V W
  {0x63,0x14,0x08,0x14,0x63}, {0x07,0x08,0x70,0x08,0x07}, {0x61,0x51,0x49,0x45,0x43}, {0x00,0x7F,0x41,0x41,0x00},  // X Y Z [
  {0x02,0x04,0x08,0x10,0x20}, {0x00,0x41,0x41,0x7F,0x00}, {0x04,0x02,0x01,0x02,0x04}, {0x40,0x40,0x40,0x40,0x40}   // \ ] ^ _
};

uint16_t glyphKey[8] = { 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF };  // what each custom character holds
uint8_t  rowCodes[LCD_COLS];             // LCD character codes for the edit row being drawn

static void glyphLoad(uint8_t slot, uint16_t key) {
  uint8_t bmp[8];
  uint8_t code = key & 0xFF;
  if (code < 4) {
    memcpy(bmp, GLYPH_SPECIAL[code], 8);
  } else {
    if (code < 0x20 || code > 0x5F) code = '?';
    uint8_t col[5];
    for (uint8_t c = 0; c < 5; c++) col[c] = pgm_read_byte(&FONT5X7[code - 0x20][c]);
    for (uint8_t r = 0; r < 8; r++) {    // columns -> rows; row 7 stays blank
      uint8_t v = 0;
      if (r < 7) for (uint8_t c = 0; c < 5; c++) if (col[c] & (1 << r)) v |= 1 << (4 - c);
      bmp[r] = v;
    }
  }
  if (key & 0x100) for (uint8_t r = 0; r < 8; r++) bmp[r] = ~bmp[r] & 0x1F;   // inverted
  lcd.createChar(slot, bmp);
  glyphKey[slot] = key;
}

static uint8_t itemSpecial(uint8_t v) {  // 0-3 for NUL, LF, BELL, WRU; 0xFF for an ordinary character
  switch (v) {
    case 0x00: return 0;
    case '\n': return 1;
    case 0x07: return 2;
    case 0x05: return 3;
  }
  return 0xFF;
}

// Glyph key for one item, or 0xFFFF if the LCD's own character can be used.
static uint16_t itemKey(uint8_t v, bool sent) {
  uint8_t k = itemSpecial(v);
  if (k != 0xFF) return k | (sent ? 0x100 : 0);
  return sent ? (uint16_t)(0x100 | v) : (uint16_t)0xFFFF;
}

// Distinct custom characters the send row needs for a window starting at 'start'
// when the first 'sentCount' items are shown inverted.
static uint8_t sendNeeds(uint8_t start, uint8_t sentCount) {
  uint16_t seen[LCD_COLS];
  uint8_t n = 0;
  for (uint8_t col = 0; col < LCD_COLS; col++) {
    uint8_t idx = start + col;
    if (idx >= sendLen) break;
    uint16_t k = itemKey((uint8_t)sendBuf[idx], idx < sentCount);
    if (k == 0xFFFF) continue;
    bool dup = false;
    for (uint8_t j = 0; j < n; j++) if (seen[j] == k) { dup = true; break; }
    if (!dup) seen[n++] = k;
  }
  return n;
}

// Window for the send line: keeps the item about to go out (and a few after it) in
// view, scrolling no more than needed. At most 8 different custom characters can
// be on the display at once, so when more than 8 would be needed the oldest sent
// items scroll off the left. It never scrolls back.
static uint8_t sendComputeView(uint8_t b) {                        // b = items already sent
  uint8_t ahead = (uint8_t)(sendLen - b) < 4 ? (uint8_t)(sendLen - b) : 4;
  uint8_t v = (b + ahead > LCD_COLS) ? (uint8_t)(b + ahead - LCD_COLS) : 0;
  while (v < b && sendNeeds(v, b) > 8) v++;
  if (v < sendView) v = sendView;
  if (v > sendLen) v = sendLen;
  sendView = v;
  return v;
}

// Work out what the edit row shows (edit buffer or send line), hand out custom
// characters for the glyphs it needs and fill rowCodes[].
static void buildEditRow() {
  const char* buf;
  uint8_t len, start, sentCount;
  if (editShowsSend) {
    buf = sendBuf;
    len = sendLen;
    // Finished lines are all inverted, with the window kept on the last item sent.
    sentCount = (sendState == SEND_DONE || sendShown > sendLen) ? sendLen : sendShown;
    start = sendComputeView(sentCount);
  } else {
    buf = editBuf;
    len = editLen;
    start = editView;
    sentCount = 0;
  }

  uint16_t cellKey[LCD_COLS];
  for (uint8_t col = 0; col < LCD_COLS; col++) {
    uint8_t idx = start + col;
    if (idx >= len) { cellKey[col] = 0xFFFF; rowCodes[col] = ' '; continue; }
    uint8_t v = (uint8_t)buf[idx];
    cellKey[col] = itemKey(v, idx < sentCount);
    rowCodes[col] = (v >= 0x20 && v < 0x7F) ? v : '?';              // plain character (or fallback)
  }

  uint8_t used = 0;                                                  // custom characters this row uses
  for (uint8_t col = 0; col < LCD_COLS; col++) {                     // 1. reuse what is already loaded
    if (cellKey[col] == 0xFFFF) continue;
    for (uint8_t sl = 0; sl < 8; sl++) if (glyphKey[sl] == cellKey[col]) used |= 1 << sl;
  }
  for (uint8_t col = 0; col < LCD_COLS; col++) {                     // 2. load the missing ones
    uint16_t k = cellKey[col];
    if (k == 0xFFFF) continue;
    bool have = false;
    for (uint8_t sl = 0; sl < 8; sl++) if (glyphKey[sl] == k) have = true;
    if (have) continue;
    for (uint8_t sl = 0; sl < 8; sl++) {
      if (!(used & (1 << sl))) { glyphLoad(sl, k); used |= 1 << sl; break; }
    }
  }
  for (uint8_t col = 0; col < LCD_COLS; col++) {                     // 3. use them
    if (cellKey[col] == 0xFFFF) continue;
    for (uint8_t sl = 0; sl < 8; sl++) if (glyphKey[sl] == cellKey[col]) { rowCodes[col] = sl; break; }
  }
}
#else
static inline void lcdHideCursor() {}
#endif

// Start-up message. It is drawn straight to the display (not into lcdBuf, which stays
// blank). The second row clears after LCD_BANNER_MS. When the first character reaches
// the LCD queue (received text or echo) any banner row still showing is cleared first,
// one character per pass, then normal text output carries on.

static void bannerDraw(uint8_t row, const char* t) {   // left justified
  uint8_t n = (uint8_t)strlen(t);
  if (n > LCD_COLS) n = LCD_COLS;
  lcd.setCursor(0, row);
  for (uint8_t i = 0; i < n; i++) lcd.write((uint8_t)t[i]);
}

static bool statusOnTop = false;
static bool bannerService() {            // true if this pass was used
  if (!bnRows) return false;
  if (!bnClear) {
    if (lcdHead != lcdTail) bnClear = bnRows;                                   // text arrived
    else if ((bnRows & 2) && (millis() - bnStart) >= LCD_BANNER_MS) bnClear = 2; // timed out
    else return false;
  }
  uint8_t row = (bnClear & 1) ? 0 : 1;
  // The settings line replaces the second row after it times out. If text arrives
  // first, both rows are being cleared and the settings line goes on the top row.
  // Either way the text position is left on the line after it.
  bool status = (bnRows & 2) && (row == 0 ? (bnClear & 2) != 0 : !statusOnTop);
  if (row == 0 && bnCol == 0) statusOnTop = status;
  char line[20] = "";
  if (status) statusText(line);
  char c = (bnCol < strlen(line)) ? line[bnCol] : ' ';
  lcdHideCursor();
  if (bnCol == 0) lcd.setCursor(0, row);
  lcd.write((uint8_t)c);
  lcdBuf[row][bnCol] = c;
  if (status && bnCol == 0 && row + 1 < lcdTextRows) { lcdRow = row + 1; lcdCol = 0; }
  if (++bnCol >= LCD_COLS) {
    bnCol = 0;
    bnClear &= ~(1 << row);
    bnRows &= ~(1 << row);
    lcdDirty = true;                     // text pointer must be set again
  }
  return true;
}

static void lcdInit() {
  pinMode(PIN_LCD_MODE, INPUT_PULLUP);   // open = I2C, grounded = 4-bit parallel
  delay(2);
  lcd.select(digitalRead(PIN_LCD_MODE) != LOW);
  lcd.begin(LCD_COLS, LCD_ROWS);         // 4-bit initialisation sequence
  lcd.clear();                           // also returns the address pointer to the text area
  for (uint8_t r = 0; r < LCD_ROWS; r++) memset(lcdBuf[r], ' ', LCD_COLS);
  lcdRow = lcdCol = 0;
  lcdTextRows = LCD_ROWS;
  lcdDirty = true;
  bannerDraw(0, LCD_BANNER_TOP);
  bnRows = 1;
#if LCD_ROWS >= 2
  bannerDraw(1, LCD_BANNER_SUB);
  bnRows |= 2;
#endif
  bnStart = millis();
}

static void lcdPush(char c) {
  uint8_t sreg = SREG;
  cli();
  uint8_t n = (lcdHead + 1) & (LCD_QSIZE - 1);
  if (n != lcdTail) {                    // full: drop
    lcdQ[lcdHead] = c;
    lcdHead = n;
  }
  SREG = sreg;
}

static void lcdNewline() {
  lcdCol = 0;
  lcdDirty = true;
  if (lcdRow < lcdTextRows - 1) { lcdRow++; return; }
  for (uint8_t r = 0; r + 1 < lcdTextRows; r++) memcpy(lcdBuf[r], lcdBuf[r + 1], LCD_COLS);
  memset(lcdBuf[lcdTextRows - 1], ' ', LCD_COLS);   // new blank bottom line of the text area
  lcdRedraw = true;
  lcdRdRow = 0;
  lcdRdCol = 0;
}

#if EDIT_FEATURE
// ---- TX edit line operations (all run in the main loop) ----

// Keep the visible window on the cursor, and use the full width when text shrinks.
static void editFixView() {
  uint8_t maxView = (editLen + 1 > LCD_COLS) ? (uint8_t)(editLen + 1 - LCD_COLS) : 0;
  if (editView > maxView) editView = maxView;
  if (editPos < editView) editView = editPos;
  else if (editPos >= editView + LCD_COLS) editView = editPos - LCD_COLS + 1;
}

static void editContentChanged() {       // redraw the whole edit row, then park the cursor
  editFixView();
  editRowDirty = true;
  edRdCol = 0;
  lcdNeedPark = true;
}

static void editCursorMoved() {          // redraw only if the window scrolled
  uint8_t oldView = editView;
  editFixView();
  if (editView != oldView) { editRowDirty = true; edRdCol = 0; }
  lcdNeedPark = true;
}

static void editInsertChar(char c) {
  if (editInsert) {
    if (editLen >= TX_EDIT_MAX) return;
    memmove(&editBuf[editPos + 1], &editBuf[editPos], editLen - editPos);
    editBuf[editPos] = c;
    editLen++;
    editPos++;
  } else if (editPos < editLen) {        // overtype: replace the character under the cursor
    editBuf[editPos++] = c;
  } else {                               // overtype at the end: append
    if (editLen >= TX_EDIT_MAX) return;
    editBuf[editLen++] = c;
    editPos = editLen;
  }
  editContentChanged();
}

static void editDelete() {               // delete the character under the cursor
  if (editPos >= editLen) return;
  memmove(&editBuf[editPos], &editBuf[editPos + 1], editLen - editPos - 1);
  editLen--;
  editContentChanged();
}

static void editBackspace() {            // delete the character before the cursor
  if (editPos == 0) return;
  editPos--;
  editDelete();
}

// Extended (E0-prefixed) keys used while editing. Returns true if the key was used.
static bool editExtKey(uint8_t b) {
  switch (b) {
    case 0x6B: if (editPos > 0) editPos--;         editCursorMoved(); return true;   // Left
    case 0x74: if (editPos < editLen) editPos++;   editCursorMoved(); return true;   // Right
    case 0x6C: editPos = 0;                        editCursorMoved(); return true;   // Home
    case 0x69: editPos = editLen;                  editCursorMoved(); return true;   // End
    case 0x71: editDelete();                       return true;                      // Delete
    case 0x70: editInsert = !editInsert; lcdNeedPark = true; return true;            // Insert
    case 0x75: editInsertChar(0x00);               return true;                      // Up: NUL into the line
    case 0x72: editInsertChar('\n');               return true;                      // Down: LF into the line
    case 0x7D: case 0x7A: return true;                                               // PgUp/PgDn: ignored
  }
  return false;
}

static void editRowRedraw() {            // redraw the whole edit row
  editRowDirty = true;
  edRdCol = 0;
}

// Choose what the edit row shows: the send line (true) or the edit buffer (false).
static void editShowSend(bool on) {
  if (editShowsSend == on) return;
  editShowsSend = on;
  editRowRedraw();
  if (!on) lcdNeedPark = true;           // the cursor comes back with the edit buffer
}

// Any key press in edit mode takes the row back from the send line, and restarts
// the 5 s timer after which the sending line is shown again.
static void editKeyActivity() {
  lastKeyMs = millis();
  editShowSend(false);
}

// Enter: hand the line to the sender (fed into the TX queue as room allows) and
// start a fresh, empty edit line. The line stays on the LCD while it goes out.
static void editEnter() {
  if (sendActive) return;                // the main loop holds Enter back in this case
  sendLineBegin(editBuf, editLen, false, ENTER_SENDS_CRLF);
  editLen = editPos = editView = 0;      // fresh, empty edit line
  editShowsSend = true;                  // but the sent line stays on the display
  editRowRedraw();
}

// Switch the bottom row between text area and edit line.
static void lcdSetEditMode(bool on) {
  if (on == editMode) return;
  editMode = on;
  lcdHideCursor();
  if (on) {
    lcdTextRows = LCD_ROWS - 1;
    if (lcdRow >= lcdTextRows) {         // text cursor was on the row being reserved:
      for (uint8_t r = 0; r + 1 < LCD_ROWS; r++)     // scroll the text up one line
        memcpy(lcdBuf[r], lcdBuf[r + 1], LCD_COLS);
      lcdRow = lcdTextRows - 1;
    }
    memset(lcdBuf[LCD_ROWS - 1], ' ', LCD_COLS);
    bnRows &= (uint8_t)~(1 << (LCD_ROWS - 1));      // the edit row takes over a banner row on a small display
    editFixView();
    editShowsSend = (sendState == SEND_SENDING);   // a line still going out is shown, else the edit buffer
    lastKeyMs = millis();
    editRowDirty = true;
    edRdCol = 0;
    lcdNeedPark = true;
  } else {                               // bottom row goes back to the text area, blank
    lcdTextRows = LCD_ROWS;
    memset(lcdBuf[LCD_ROWS - 1], ' ', LCD_COLS);
    editShowsSend = false;               // a finished or stopped line is dropped from the display
    if (sendState != SEND_SENDING) sendState = SEND_NONE;
    editRowDirty = false;
    lcdNeedPark = false;
  }
  lcdRedraw = true;
  lcdRdRow = 0;
  lcdRdCol = 0;
  lcdDirty = true;
}
#endif  // EDIT_FEATURE

// One small LCD operation per call, so the main loop is never held up.
static void lcdService() {
  if (bannerService()) return;
  if (lcdRedraw) {                       // redraw the text area from the RAM copy
    if (lcdRdCol == 0) {                 // leave rows that still show the start-up banner alone
      while (lcdRdRow < lcdTextRows && (bnRows & (1 << lcdRdRow))) lcdRdRow++;
      if (lcdRdRow >= lcdTextRows) { lcdRedraw = false; lcdDirty = true; return; }
    }
    lcdHideCursor();
    if (lcdRdCol == 0) lcd.setCursor(0, lcdRdRow);
    lcd.write((uint8_t)lcdBuf[lcdRdRow][lcdRdCol]);
    if (++lcdRdCol >= LCD_COLS) {
      lcdRdCol = 0;
      if (++lcdRdRow >= lcdTextRows) { lcdRedraw = false; lcdDirty = true; }
    }
    return;
  }

#if EDIT_FEATURE
  if (editMode && editRowDirty) {        // redraw the edit row (edit buffer or send line)
    lcdHideCursor();
    if (edRdCol == 0) {
      buildEditRow();                    // may load custom characters
      lcd.setCursor(0, LCD_ROWS - 1);
    }
    lcd.write(rowCodes[edRdCol]);
    if (++edRdCol >= LCD_COLS) {
      edRdCol = 0;
      editRowDirty = false;
      lcdDirty = true;
      lcdNeedPark = true;
    }
    return;
  }
#endif

  if (lcdHead != lcdTail) {
    char c = lcdQ[lcdTail];

    if (c == '\r') {                     // carriage return
      lcdCol = 0;
      lcdDirty = true;
    } else if (c == '\n') {              // line feed / newline
      lcdNewline();
    } else if (c >= 0x20 && c < 0x7F) {  // printable
      if (lcdCol >= LCD_COLS) {          // line full: wrap first, then write on a later pass
        lcdNewline();
        return;                          // character stays queued
      }
      lcdHideCursor();
      if (lcdDirty) { lcd.setCursor(lcdCol, lcdRow); lcdDirty = false; }
      lcd.write((uint8_t)c);
      lcdBuf[lcdRow][lcdCol] = c;
      lcdCol++;
    }
    lcdTail = (lcdTail + 1) & (LCD_QSIZE - 1);   // character consumed
    return;
  }

#if EDIT_FEATURE
  if (editMode && lcdNeedPark && !editShowsSend) {   // queue idle: put the cursor on the edit position
    lcd.setCursor(editPos - editView, LCD_ROWS - 1);
    lcd.command(editInsert ? EDIT_CURSOR_INSERT : EDIT_CURSOR_OVERTYPE);
    lcdCursorShown = true;
    lcdNeedPark = false;
    lcdDirty = true;
  }
#endif
}
#else
static inline void lcdInit() {}
static inline void lcdPush(char) {}
static inline void lcdService() {}
#endif

// Received text goes into the LCD and printer queues here. Echo of transmitted
// text goes into the same queues from the transmit side (see txEchoStart), so
// the two simply interleave in the order they happen. There is no separate echo
// buffer.
// ---- ASCII UART output (AUX_SERIAL) ----
// Own queue so nothing ever waits for the UART, and so the transmit interrupt can add
// to it. auxService() (main loop) moves bytes to the UART only while it has room.
#define AUX_SIZE 128                     // power of 2
volatile uint8_t auxBuf[AUX_SIZE];
volatile uint8_t auxHead = 0, auxTail = 0;
volatile bool auxFresh = true;           // true: nothing sent since the last line feed

static void auxPush(uint8_t c) {
  uint8_t sreg = SREG;
  cli();
  if (c == '\n') auxFresh = true;
  else if (c >= 0x20) auxFresh = false;
  uint8_t n = (auxHead + 1) & (AUX_SIZE - 1);
  if (n != auxTail) { auxBuf[auxHead] = c; auxHead = n; }   // full: drop
  SREG = sreg;
}

static void auxText(const char* t) { while (*t) auxPush((uint8_t)*t++); }

static void auxService() {
  while (auxHead != auxTail && AUX_SERIAL.availableForWrite() > 0) {
    AUX_SERIAL.write(auxBuf[auxTail]);
    auxTail = (auxTail + 1) & (AUX_SIZE - 1);
  }
}

volatile bool lineFresh = true;          // true: nothing printed since the last line feed

// Start-up settings line for the printer and the UART. Sent when the second banner
// row times out, or just before the first character if one arrives sooner.
// (The LCD copy is drawn by bannerService.)
volatile bool startStatusSent = false;
unsigned long startStatusFrom = 0;
static void sendStartStatus() {
  uint8_t sreg = SREG;
  cli();
  if (!startStatusSent) {
    startStatusSent = true;
    char line[20];
    statusText(line);
    for (const char* t = line; *t; t++) prnPush((uint8_t)*t);
    prnPush('\r');
    prnPush('\n');
    auxText(line);
    auxText("\r\n");
  }
  SREG = sreg;
}
static inline void outputChar(uint8_t c) {
  if (!startStatusSent) sendStartStatus();
  if (c == '\n') lineFresh = true;
  else if (c >= 0x20) lineFresh = false;
  lcdPush((char)c);
  prnPush(c);
}

// ---------------------------- Bell / WRU pulses --------------------------
Pulse bellPulse = { PIN_BELL, false, 0 };
Pulse wruPulse  = { PIN_WRU,  false, 0 };

static void pulseTrigger(Pulse &p) {     // a new trigger restarts the 1 s timer
  digitalWrite(p.pin, HIGH);
  p.start  = millis();
  p.active = true;
}

static void pulseService(Pulse &p) {
  if (p.active && (uint32_t)(millis() - p.start) >= PULSE_MS) {
    digitalWrite(p.pin, LOW);
    p.active = false;
  }
}

// ------------------------------ Baudot decode ----------------------------
bool figsShiftRx = false;

static void handleRxCode(uint8_t code) {
  code &= 0x1F;
  if (code == CODE_FIGS) { figsShiftRx = true;  return; }
  if (code == CODE_LTRS) { figsShiftRx = false; return; }

  char ch = figsShiftRx ? FIGS[code] : LTRS[code];
  if (UNSHIFT_ON_SPACE && code == CODE_SPACE) figsShiftRx = false;
  if (ch == 0) return;                   // NUL
  if (!startStatusSent) sendStartStatus();
  auxPush((uint8_t)ch);                  // the UART gets every decoded character

  if (ch == 0x07) {                      // BELL
    pulseTrigger(bellPulse);
    if (SEND_BEL_TO_PRINTER) outputChar(ch);
  } else if (ch == 0x05) {               // WRU
    pulseTrigger(wruPulse);
    if (SEND_ENQ_TO_PRINTER) outputChar(ch);
  } else {
    outputChar(ch);
  }
#if DEBUG_SERIAL
  Serial.write(ch);
#endif
}

// ===========================================================================
//                              TRANSMIT PATH
// ===========================================================================
// Frame = start (2 units) + 5 data bits (10 units) + stop (2, 3 or 4 units).
// One unit = half a bit. Timer2 fires every 125 us while a frame is in progress.
// Each queued code carries a "tag": the ASCII character to echo when that code
// starts on the line (0 = nothing to echo, e.g. shift codes and NUL).
#define TX_SIZE 256                      // power of 2 (a whole 80-character edit line always fits)
volatile uint8_t txFrameUnits = 15;      // 12 + stop units; set from the STOP pins when idle

volatile uint8_t  txBuf[TX_SIZE];
volatile uint8_t  txTag[TX_SIZE];
volatile uint16_t txSrc[TX_SIZE];        // edit-line progress mark: (line id << 8) | item number, 0 = none
volatile uint8_t  txHead = 0, txTail = 0;
volatile bool     txActive = false;
volatile uint8_t  txCur = 0;
volatile uint8_t  txUnit = 0;
volatile uint16_t txAcc = 0;
bool figsShiftTx = false;                // shift state the encoder assumes the far end is in (as of the queue tail)
volatile bool txWireFigs = false;        // shift state of the last code that actually started on the line
uint16_t txSrcNext = 0;                  // progress mark for the next character entry (set by the line sender)

static inline void txLine(uint8_t mark) {
  if (TX_INVERT) mark = !mark;
  if (mark) PORTB |= _BV(PB6); else PORTB &= ~_BV(PB6);   // D12
}

// Local echo: LOCAL_ECHO_TO_PRINTER forces it on, otherwise PIN_ECHO held low.
// Read live, so the switch can be flipped at any time.
static inline bool localEchoOn() {
#if LOCAL_ECHO_TO_PRINTER
  return true;
#else
  return digitalRead(PIN_ECHO) == LOW;
#endif
}

// Called the moment a frame starts on the TX line (from the transmit interrupt or
// from txKick). The character goes straight into the LCD and printer queues, in
// line with received text.
static inline void txEchoStart(uint8_t tag) {
  if (tag && localEchoOn()) {
    outputChar(tag);
    auxPush(tag);
  }
}

// Called as each code starts on the line: tracks the shift state the far end is
// really in and, for the edit line, how many of its items have gone out.
static inline void txStarted(uint8_t code, uint16_t src) {
  if (code == CODE_FIGS) txWireFigs = true;
  else if (code == CODE_LTRS) txWireFigs = false;
  if (src && (uint8_t)(src >> 8) == sendLineId) sendSent = (uint8_t)src;
}

ISR(TIMER2_COMPA_vect) {
  txAcc += 3;
  if (txAcc < txUnitThirds) return;
  txAcc -= txUnitThirds;
  txUnit++;

  if (txUnit >= txFrameUnits) {          // frame finished
    if (txHead != txTail) {              // back-to-back: load next character
      txCur  = txBuf[txTail];
      uint8_t tag = txTag[txTail];
      uint16_t src = txSrc[txTail];
      txTail = (txTail + 1) & (TX_SIZE - 1);
      txUnit = 0;
      txEchoStart(tag);                  // its start bit begins now
      txStarted(txCur, src);
    } else {                             // queue empty: go idle (mark)
      TCCR2B = 0;
      TIMSK2 = 0;
      txLine(1);
      txActive = false;
      return;
    }
  }

  uint8_t level;
  if (txUnit < 2)       level = 0;                              // start bit
  else if (txUnit < 12) level = (txCur >> ((txUnit - 2) >> 1)) & 1;   // data
  else                  level = 1;                              // stop
  txLine(level);
}

static inline uint8_t txFree() {
  return (uint8_t)(txTail - txHead - 1) & (TX_SIZE - 1);
}

static void txPushEntry(uint8_t code, uint8_t tag, uint16_t src) {
  uint8_t n = (txHead + 1) & (TX_SIZE - 1);
  if (n == txTail) return;               // full: drop
  txBuf[txHead] = code & 0x1F;
  txTag[txHead] = tag;
  txSrc[txHead] = src;
  txHead = n;                            // published last, so the interrupt never sees half an entry
}

static void txPushTagged(uint8_t code, uint8_t tag) {
  txPushEntry(code, tag, 0);
}

static void txPush(uint8_t code) {       // raw code, nothing to echo
  txPushEntry(code, 0, 0);
}

static void txKick() {                   // start the transmitter if idle and data waiting
  if (txActive || txHead == txTail) return;
  noInterrupts();
  if (!txActive && txHead != txTail) {
    txCur    = txBuf[txTail];
    uint8_t tag = txTag[txTail];
    uint16_t src = txSrc[txTail];
    txTail   = (txTail + 1) & (TX_SIZE - 1);
    txUnit   = 0;
    txAcc    = 0;
    txActive = true;
    txLine(0);                           // start bit begins now
    TCNT2  = 0;
    TIFR2  = _BV(OCF2A);
    TIMSK2 = _BV(OCIE2A);
    TCCR2B = _BV(CS21);                  // clk/8 = 2 MHz, OCR2A=249 -> 125 us
    txEchoStart(tag);
    txStarted(txCur, src);
  }
  interrupts();
}

// Drop everything that has not started on the line yet. The frame in progress
// finishes normally. The encoder's shift state is set back to what the far end
// really received, so the next character gets the right shift.
static void txFlush() {
  noInterrupts();
  txTail = txHead;
  figsShiftTx = txWireFigs;
  interrupts();
}

// Queue a LTRS or FIGS shift code. With PIN_DBLSHIFT held low it is queued twice,
// so a shift corrupted on a noisy line is still caught by the second copy.
// (Receivers treat repeated shifts as harmless, so this is always safe.)
static void txPushShift(uint8_t code) {
  txPush(code);
  if (digitalRead(PIN_DBLSHIFT) == LOW) txPush(code);
}

// Uppercase and apply the nearest ITA2 substitutes. Returns 0 if the character
// has no ITA2 equivalent. This is exactly what will go out on the line, so the
// TX edit line stores and shows the normalised character.
static uint8_t txNormalize(uint8_t c) {
  if (c >= 'a' && c <= 'z') c -= 32;
  switch (c) {
    case '"': c = '\''; break;
    case '[': case '{': c = '('; break;
    case ']': case '}': c = ')'; break;
  }
  if (c == 0) return 0;
  for (uint8_t i = 1; i < 32; i++) {
    if (i == CODE_FIGS || i == CODE_LTRS) continue;
    if (LTRS[i] == (char)c || FIGS[i] == (char)c) return c;
  }
  return 0;
}

// ASCII -> Baudot. Characters with no ITA2 equivalent are ignored. The queue entry
// is tagged with the ASCII character so it is echoed when it is actually sent.
static void txSendAscii(uint8_t c) {
  c = txNormalize(c);
  if (c == 0) return;

  int8_t inL = -1, inF = -1;
  for (uint8_t i = 1; i < 32; i++) {
    if (i == CODE_FIGS || i == CODE_LTRS) continue;
    if (LTRS[i] == (char)c) inL = i;
    if (FIGS[i]  == (char)c) inF = i;
  }
  if (inL < 0 && inF < 0) return;        // not representable: ignore
  if (txFree() < 4) return;              // never queue half a character, so the TX shift state stays exact

  uint8_t code;
  bool needFigs;
  if (inL >= 0 && inF >= 0) { code = inL; needFigs = figsShiftTx; }   // SP/CR/LF: any shift
  else if (inL >= 0)        { code = inL; needFigs = false; }
  else                      { code = inF; needFigs = true;  }

  if (needFigs != figsShiftTx) {
    txPushShift(needFigs ? CODE_FIGS : CODE_LTRS);
    figsShiftTx = needFigs;
  }
  uint8_t tag = (c >= 0x20 || c == '\r' || c == '\n') ? c : 0;   // other control codes are not echoed
  txPushEntry(code, tag, txSrcNext);
  if (UNSHIFT_ON_SPACE && code == CODE_SPACE) figsShiftTx = false;
}

// Feed the current line into the TX queue as room becomes available, followed by CR
// (and LF). Each character entry is marked with the line id and its position, so the
// TX interrupt can report how far the line has got.
static void sendLineFeed() {
  if (!sendActive) return;
  while (txFree() >= 5) {
    uint16_t id = (uint16_t)sendLineId << 8;
    if (sendIdx < sendLen) {
      uint8_t v = (uint8_t)sendBuf[sendIdx];
      txSrcNext = id | (uint8_t)(sendIdx + 1);
      sendIdx++;
      if (v == 0) txPushEntry(0, 0, txSrcNext);   // NUL: raw code 0, nothing to echo
      else        txSendAscii(v);                 // letters, digits, LF, BELL, WRU ...
    } else if (sendIdx == sendLen) {
      txSrcNext = id | (uint8_t)(sendLen + 1);
      txSendAscii('\r');
      sendIdx++;
      if (!sendAddLf) { sendActive = false; txSrcNext = 0; return; }
    } else {
      txSrcNext = id | (uint8_t)(sendLen + 2);
      txSendAscii('\n');
      sendActive = false;
      txSrcNext = 0;
      return;
    }
    txSrcNext = 0;
  }
}

static void sendLineService() {
  sendLineFeed();
}

// Stop the line being sent (Ctrl+X, or any key while the test runs): stop feeding it
// and flush the TX queue. With the edit line on, the line stays on the LCD, as far as
// it got, until the next key press.
static void abortSend() {
  sendActive = false;
  txFlush();
  sendState = SEND_ABORTED;
#if EDIT_FEATURE
  editShowSend(true);
  editRowRedraw();
#endif
}

// Follows the line being sent (runs whether or not edit mode is on): redraws the
// progress, notices when the last item has started on the line, and after 5 s
// without a key shows the sending line again in place of a half-typed new line.
static void sendProgressService() {
  if (sendState != SEND_SENDING) return;
  uint8_t sent = sendSent;
  if (sent != sendShown) {
    sendShown = sent;
#if EDIT_FEATURE
    if (editMode && editShowsSend) editRowRedraw();
#endif
  }
  bool onWire = !sendActive && (sent >= sendTotal || (txHead == txTail && !txActive));
  if (onWire) {                          // last item has started on the line: done
    sendState = SEND_DONE;
#if EDIT_FEATURE
    if (editMode && editShowsSend) editRowRedraw();
#endif
  }
#if EDIT_FEATURE
  else if (editMode && !editShowsSend && (uint32_t)(millis() - lastKeyMs) >= EDIT_REVERT_MS) {
    editShowSend(true);
  }
#endif
}

#if EDIT_FEATURE
// PIN_EDIT held low = TX edit line on (debounced).
static void editModeService() {
  static bool     lastLevel = true;
  static uint32_t lastChange = 0;
  bool level = digitalRead(PIN_EDIT);
#if DEBUG_SERIAL
  static int8_t shownLevel = -1, shownMode = -1;     // report changes on the USB serial port
  if (shownLevel != (int8_t)level || shownMode != (int8_t)editMode) {
    shownLevel = level;
    shownMode  = editMode;
    Serial.print(F("D34=")); Serial.print((int)level);
    Serial.print(F(" editMode=")); Serial.println((int)editMode);
  }
#endif
  if (level != lastLevel) {
    lastLevel = level;
    lastChange = millis();
  } else if ((uint32_t)(millis() - lastChange) >= EDIT_DEBOUNCE_MS && (level == LOW) != editMode) {
    lcdSetEditMode(level == LOW);
  }
}
#endif

// ===========================================================================
//                              PS/2 KEYBOARD
// ===========================================================================
// Clock falling edge (INT2) -> sample DATA. Frame: start(0), 8 data LSB-first,
// odd parity, stop(1).
#define PS2_SIZE 16                      // power of 2
volatile uint8_t  ps2Buf[PS2_SIZE];
volatile uint8_t  ps2Head = 0, ps2Tail = 0;
volatile uint8_t  ps2Bit = 0, ps2Shift = 0, ps2Ones = 0;
volatile uint32_t ps2Last = 0;

ISR(INT2_vect) {                         // configured for falling edge only
  uint32_t now = micros();
  if (ps2Bit != 0 && (uint32_t)(now - ps2Last) > 2000) ps2Bit = 0;   // lost sync
  ps2Last = now;
  uint8_t d = (PIND & _BV(PD3)) ? 1 : 0;                              // D18

  if (ps2Bit == 0) {                     // start bit must be 0
    if (!d) { ps2Bit = 1; ps2Shift = 0; ps2Ones = 0; }
  } else if (ps2Bit <= 8) {              // data bits
    if (d) { ps2Shift |= _BV(ps2Bit - 1); ps2Ones++; }
    ps2Bit++;
  } else if (ps2Bit == 9) {              // parity
    if (d) ps2Ones++;
    ps2Bit++;
  } else {                               // stop bit
    if (d && (ps2Ones & 1)) {            // odd parity OK
      uint8_t n = (ps2Head + 1) & (PS2_SIZE - 1);
      if (n != ps2Tail) { ps2Buf[ps2Head] = ps2Shift; ps2Head = n; }
    }
    ps2Bit = 0;
  }
}

static bool ps2Pop(uint8_t &b) {
  if (ps2Head == ps2Tail) return false;
  b = ps2Buf[ps2Tail];
  ps2Tail = (ps2Tail + 1) & (PS2_SIZE - 1);
  return true;
}

// Scan code set 2, US layout: { make code, normal, shifted }
struct KeyEntry { uint8_t sc; char n; char s; };
const KeyEntry KEYMAP[] = {
  {0x0E,'`','~'},{0x16,'1','!'},{0x1E,'2','@'},{0x26,'3','#'},{0x25,'4','$'},
  {0x2E,'5','%'},{0x36,'6','^'},{0x3D,'7','&'},{0x3E,'8','*'},{0x46,'9','('},
  {0x45,'0',')'},{0x4E,'-','_'},{0x55,'=','+'},
  {0x15,'q','Q'},{0x1D,'w','W'},{0x24,'e','E'},{0x2D,'r','R'},{0x2C,'t','T'},
  {0x35,'y','Y'},{0x3C,'u','U'},{0x43,'i','I'},{0x44,'o','O'},{0x4D,'p','P'},
  {0x54,'[','{'},{0x5B,']','}'},{0x5D,'\\','|'},
  {0x1C,'a','A'},{0x1B,'s','S'},{0x23,'d','D'},{0x2B,'f','F'},{0x34,'g','G'},
  {0x33,'h','H'},{0x3B,'j','J'},{0x42,'k','K'},{0x4B,'l','L'},{0x4C,';',':'},
  {0x52,'\'','"'},
  {0x1A,'z','Z'},{0x22,'x','X'},{0x21,'c','C'},{0x2A,'v','V'},{0x32,'b','B'},
  {0x31,'n','N'},{0x3A,'m','M'},{0x41,',','<'},{0x49,'.','>'},{0x4A,'/','?'},
  {0x29,' ',' '},{0x5A,'\r','\r'},
  // keypad (NumLock assumed on)
  {0x70,'0','0'},{0x69,'1','1'},{0x72,'2','2'},{0x7A,'3','3'},{0x6B,'4','4'},
  {0x73,'5','5'},{0x74,'6','6'},{0x6C,'7','7'},{0x75,'8','8'},{0x7D,'9','9'},
  {0x71,'.','.'},{0x79,'+','+'},{0x7B,'-','-'},{0x7C,'*','*'}
};

bool kbBreak = false, kbExt = false;
bool kbShiftL = false, kbShiftR = false, kbCtrlL = false, kbCtrlR = false;
bool kbCaps = false;
uint8_t kbSkip = 0;

static void ps2Handle(uint8_t b) {
  if (kbSkip) { kbSkip--; return; }

  switch (b) {
    case 0xE0: kbExt = true;  return;
    case 0xF0: kbBreak = true; return;
    case 0xE1: kbSkip = 7;    return;    // Pause/Break: swallow the rest
    case 0xAA:                           // BAT OK: reset modifier state
      kbShiftL = kbShiftR = kbCtrlL = kbCtrlR = false;
      kbBreak = kbExt = false;
      return;
    case 0x00: case 0xFA: case 0xFC: case 0xEE: case 0xFF:
      kbBreak = kbExt = false;
      return;
  }

  bool brk = kbBreak, ext = kbExt;
  kbBreak = kbExt = false;

  bool consumed = false;
  if (!brk && sendIsTest && sendState == SEND_SENDING) {   // any key press stops a running test message
    abortSend();
    consumed = true;                     // the key that stopped it is not also typed or sent
  }

  switch (b) {                           // modifiers (their state is still tracked)
    case 0x12: if (!ext) kbShiftL = !brk; return;     // E0 12 is a fake shift
    case 0x59: if (!ext) kbShiftR = !brk; return;
    case 0x14: if (ext) kbCtrlR = !brk; else kbCtrlL = !brk; return;
    case 0x58: if (!ext && !brk) kbCaps = !kbCaps; return;
  }
  if (brk) return;                       // ignore key releases
  if (consumed) return;

  bool shift = kbShiftL || kbShiftR;
  char c = 0;
  if (ext) {
#if EDIT_FEATURE
    if (editMode) {
      editKeyActivity();                 // a key press takes the edit row back from the sending line
      if (editExtKey(b)) return;         // arrows, Home/End, Delete, Insert edit the line
    }
#endif
    if (b == 0x5A) c = '\r';             // keypad Enter
    else if (b == 0x4A) c = '/';         // keypad /
    else if (b == 0x75) {                // Up arrow: send Baudot NUL (code 0, all-space)
      txPush(0);                         // raw code: no shift change, nothing echoed
      return;
    }
    else if (b == 0x72) {                // Down arrow: LF only (no CR)
      txSendAscii('\n');
      return;
    }                                    // Left / Right arrows do nothing outside edit mode
  } else {
#if EDIT_FEATURE
    if (editMode && b == 0x66) { editKeyActivity(); editBackspace(); return; }
#endif
    for (uint8_t i = 0; i < sizeof(KEYMAP) / sizeof(KEYMAP[0]); i++) {
      if (KEYMAP[i].sc == b) {
        char n = KEYMAP[i].n;
        bool up = shift;
        if (n >= 'a' && n <= 'z') up = shift ^ kbCaps;
        c = up ? KEYMAP[i].s : n;
        break;
      }
    }
  }
  if (!c) return;                        // Tab, Esc, arrows, F-keys etc. are ignored

  if (kbCtrlL || kbCtrlR) {              // Ctrl+letter -> control code (G=BEL, E=ENQ/WRU)
    uint8_t lc = (uint8_t)c | 0x20;
    if (lc >= 'a' && lc <= 'z') c = (char)(lc - 'a' + 1);
  }

#if EDIT_FEATURE
  if (editMode) {                        // keys go to the edit line, not to the TX queue
    if (c == 0x18 && sendState == SEND_SENDING) { abortSend(); return; }   // Ctrl+X: stop the line
    editKeyActivity();
    if (c == '\r') { editEnter(); return; }
    if (c < 0x20) {                      // Ctrl+E (WRU), Ctrl+G (BELL), Ctrl+J (LF) join the line
      if (c == 0x05 || c == 0x07 || c == '\n') editInsertChar(c);
      return;
    }
    uint8_t n = txNormalize((uint8_t)c);
    if (n) editInsertChar((char)n);
    return;
  }
#endif

  txSendAscii((uint8_t)c);
  if (c == '\r' && ENTER_SENDS_CRLF) txSendAscii('\n');
}

// ------------------------------ Transmit test ----------------------------
// A HIGH->LOW transition on PIN_TEST sends TEST_MESSAGE on the Baudot output.
// Holding the line low does not repeat; release and press again to resend.
// The test goes out through the same line sender as the TX edit line, so:
//  * with local echo on it is echoed to the printer, LCD and UART like other sent text,
//  * with the edit line on it is shown there as it goes out (sent characters inverted),
//  * any key press stops it and flushes what has not been sent yet (that key press is
//    not typed or sent),
//  * a trigger is ignored while another line is still being sent.
const char TEST_TEXT[] = TEST_MESSAGE;

static void testStart() {
  if (sendState == SEND_SENDING) return;
  uint8_t n = 0;
  while (TEST_TEXT[n] && n < TX_EDIT_MAX) n++;
  while (n > 0 && (TEST_TEXT[n - 1] == '\r' || TEST_TEXT[n - 1] == '\n')) n--;   // the sender adds CR LF
  sendLineBegin(TEST_TEXT, n, true, true);
#if EDIT_FEATURE
  if (editMode) { editShowsSend = true; editRowRedraw(); }   // show the test on the edit line
#endif
}

static void testService() {
  static bool     lastLevel = true;
  static uint32_t lastChange = 0;

  bool level = digitalRead(PIN_TEST);
  if (level != lastLevel && (uint32_t)(millis() - lastChange) >= TEST_DEBOUNCE_MS) {
    lastChange = millis();
    lastLevel  = level;
    if (!level) testStart();             // falling edge
  }
  // Repeat: the message has finished and the line is still held low. (A key press
  // leaves the state ABORTED, so a stopped test does not restart.)
  if (sendIsTest && sendState == SEND_DONE && level == LOW) testStart();
}

// ------------------------ Baud rate / stop bit selection ------------------
#define SETTINGS_DEBOUNCE_MS 1000UL       // a new setting must hold this long
uint8_t setCandidate = 0;
unsigned long setSince = 0;

static uint8_t readSettings() {
  uint8_t baud = 0;                      // all open: 50 baud
  if (digitalRead(PIN_BAUD45) == LOW)       baud = 1;
  else if (digitalRead(PIN_BAUD75) == LOW)  baud = 2;
  else if (digitalRead(PIN_BAUD100) == LOW) baud = 3;
  uint8_t stop = ((digitalRead(PIN_STOP1) == LOW) << 1) | (digitalRead(PIN_STOP0) == LOW);
  return (uint8_t)((baud << 2) | stop);
}

static void outputText(const char* t) { while (*t) outputChar((uint8_t)*t++); }

// New line, "BAUD x STOP y", new line. Interrupts are off so echo cannot land inside it.
static void announceSettings() {
  uint8_t sreg = SREG;
  cli();
  bool fresh = lineFresh;
  auxPush('\r');
  if (!auxFresh) auxPush('\n');
  auxText("BAUD ");
  auxText(BAUD_NAMES[setNow >> 2]);
  auxText(" STOP ");
  auxText(STOP_NAMES[setNow & 3]);
  auxText("\r\n");
  outputChar('\r');
  if (!fresh) outputChar('\n');          // no blank line if already on a new one
  outputText("BAUD ");
  outputText(BAUD_NAMES[setNow >> 2]);
  outputText(" STOP ");
  outputText(STOP_NAMES[setNow & 3]);
  outputChar('\r');
  outputChar('\n');
  SREG = sreg;
}

static void updateBaud() {
  uint8_t pins = readSettings();
  if (pins != setCandidate) { setCandidate = pins; setSince = millis(); }
  else if (pins != setNow && (millis() - setSince) >= SETTINGS_DEBOUNCE_MS) {
    setNow = pins;
    announceSettings();
  }

  uint16_t t = BIT_TICKS[setNow >> 2];
  uint16_t u = UNIT_THIRDS[setNow >> 2];
  uint8_t frame = 12 + STOP_UNITS[setNow & 3];
  noInterrupts();
  if (!rxBusy)   { bitTicks = t; halfTicks = t / 2; }   // never change timing mid-character
  if (!txActive) { txUnitThirds = u; txFrameUnits = frame; }
  interrupts();
}

// ---------------------------------- Setup --------------------------------
void setup() {
#if DEBUG_SERIAL
  Serial.begin(115200);
#endif
  pinMode(PIN_BAUD45, INPUT_PULLUP);
  pinMode(PIN_BAUD75, INPUT_PULLUP);
  pinMode(PIN_BAUD100, INPUT_PULLUP);
  pinMode(PIN_STOP0, INPUT_PULLUP);
  pinMode(PIN_STOP1, INPUT_PULLUP);
  pinMode(PIN_DBLSHIFT, INPUT_PULLUP);

  pinMode(PIN_BELL, OUTPUT); digitalWrite(PIN_BELL, LOW);
  pinMode(PIN_WRU,  OUTPUT); digitalWrite(PIN_WRU,  LOW);

  digitalWrite(PIN_STROBE, HIGH);        // /STROBE idles high
  pinMode(PIN_STROBE, OUTPUT);
  pinMode(PIN_BUSY, INPUT_PULLUP);       // unconnected printer reads as busy (safe)

  PORTA = 0x00;                          // Centronics data bus D22..D29
  DDRA  = 0xFF;

  pinMode(PIN_RX, INPUT_PULLUP);

  txLine(1);                             // TX idles at mark
  pinMode(PIN_TX, OUTPUT);

  pinMode(PIN_PS2_CLK,  INPUT_PULLUP);
  pinMode(PIN_PS2_DATA, INPUT_PULLUP);

  pinMode(PIN_TEST, INPUT_PULLUP);
  pinMode(PIN_ECHO, INPUT_PULLUP);
  pinMode(PIN_EDIT, INPUT_PULLUP);

  lcdInit();                             // ~50 ms; done before the interrupts are enabled

  AUX_SERIAL.begin(AUX_BAUD, SERIAL_8N1);
  auxText(LCD_BANNER_TOP "\r\n" LCD_BANNER_SUB "\r\n");   // start-up message
  startStatusFrom = millis();

  // Timer1 (RX) stopped until a start bit arrives
  TCCR1A = 0;
  TCCR1B = 0;
  TIMSK1 = 0;

  // Timer2 (TX): CTC, 125 us period once started with clk/8
  TCCR2A = _BV(WGM21);
  TCCR2B = 0;
  OCR2A  = 249;
  TIMSK2 = 0;

  delay(2);                              // let the pull-ups settle
  setNow = setCandidate = readSettings(); // the setting at power-up is not announced
  updateBaud();

#if TX_LTRS_ON_START
  txPushShift(CODE_LTRS);
  figsShiftTx = false;
#endif

  // INT4 (D2): trigger on start-bit edge (falling normally, rising if inverted)
  EICRB &= ~(_BV(ISC41) | _BV(ISC40));
#if RX_INVERT
  EICRB |= _BV(ISC41) | _BV(ISC40);
#else
  EICRB |= _BV(ISC41);
#endif
  EIFR  = _BV(INTF4);
  EIMSK |= _BV(INT4);

  // INT2 (D19): PS/2 clock, falling edge
  EICRA &= ~(_BV(ISC21) | _BV(ISC20));
  EICRA |= _BV(ISC21);
  EIFR  = _BV(INTF2);
  EIMSK |= _BV(INT2);
}

// ----------------------------------- Loop --------------------------------
void loop() {
  uint8_t c;
  while (rawPop(c)) handleRxCode(c);     // first, so earlier text precedes a settings line
  updateBaud();
  if (!startStatusSent && (uint32_t)(millis() - startStatusFrom) >= LCD_BANNER_MS) sendStartStatus();

  testService();
#if EDIT_FEATURE
  editModeService();
#endif
  sendLineService();
  sendProgressService();

  // Keyboard. Direct typing needs room in the TX queue (shift + char + CR/LF);
  // typing into the edit line does not, so it stays responsive while a line is
  // being sent. While the test message is going out the keyboard is always read, so
  // that a key press can stop it.
  while (ps2Head != ps2Tail) {
    bool testRun = sendIsTest && sendState == SEND_SENDING;
#if EDIT_FEATURE
    bool editing = editMode;
#else
    const bool editing = false;
#endif
    if (!testRun) {
      if (!editing && txFree() < 5) break;
      if (!editing && sendActive) break;   // direct typing waits for the line being sent to finish
      if (editing && sendActive && !kbBreak && ps2Buf[ps2Tail] == 0x5A) break;   // next Enter waits
    }
    uint8_t b;
    ps2Pop(b);
    ps2Handle(b);
  }

  txKick();
  lcdService();
  printerService();
  auxService();
  pulseService(bellPulse);
  pulseService(wruPulse);
}
