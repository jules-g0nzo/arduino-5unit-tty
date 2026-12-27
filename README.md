# arduino-5unit-tty
A simple 5unit teletype emulator for the Arduino Mega. This will T/R 5unit baudot at 45-100 baudrates. Taking input from a PC keyboard (PS2 at the mo) and outputting to a Centronics printer and 4x20 LCD.

Code and info generated with Claude AI.




# G0NZO RTTY user guide

_27 December 2026_

- [Overview and quick start](#overview-and-quick-start)
- [Connections](#connections)
- [Switches and settings](#switches-and-settings)
- [Receiving, LCD and printer](#receiving-lcd-and-printer)
- [Keyboard and typing](#keyboard-and-typing)
- [Transmit edit mode](#transmit-edit-mode)
- [Test message, echo and ASCII output](#test-message-echo-and-ascii-output)
- [Loading and configuration](#loading-and-configuration)
- [Troubleshooting](#troubleshooting)

## Overview and quick start

This Arduino Mega 2560 unit receives 5-bit Baudot (ITA2) and sends Baudot from a PS/2 keyboard.

- **Receive:** Baudot input goes to the LCD, a Centronics printer and a 9600 baud ASCII output.
- **Transmit:** keyboard typing goes out as Baudot, either at once or a line at a time.

Quick start:

1. Connect the LCD, PS/2 keyboard and Baudot lines. A printer is optional.
2. Leave the three baud pins open for 50 baud and the stop-bit pins open for 1.5 stop bits.
3. Power up. The LCD shows `G0NZO RTTY V0.1` and, for 3 seconds, `Out of cheese error`.
4. Type to transmit. Received text appears as it arrives.

## Connections

> [!WARNING]
> All signals are 5 V logic. Do not connect a current loop or RS-232 line directly; use a suitable interface.

| Mega pin | Function | Notes |
| --- | --- | --- |
| D2 | Baudot receive | Idles high |
| D12 | Baudot transmit | Idles high |
| D3, D4, D14 | Baud select | Connect to GND to select |
| D5 | BELL output | 1 s high pulse on received BELL |
| D6 | WRU output | 1 s high pulse on received WRU |
| D7 | Test message | Button to GND |
| D8 | Local echo | Switch to GND for on |
| D9, D10 | Stop bits | Jumpers to GND |
| D11 | Double shift | Switch to GND for on |
| D16 | ASCII output | 9600 baud, 8N1 |
| D18, D19 | PS/2 data, clock | Add 4.7 kΩ pull-ups to +5 V |
| D20, D21 | LCD I2C SDA, SCL | PCF8574 backpack |
| D22–D29 | Printer data 0–7 | DB25 pins 2–9 |
| D30 | Printer /STROBE | DB25 pin 1 |
| D31 | Printer BUSY | DB25 pin 11 |
| D32 | Edit mode | Switch to GND for on |
| D33 | LCD type | Open: I2C. GND: 4-bit parallel |
| D40, D41 | Parallel LCD RS, E | LCD RW to GND |
| D42–D45 | Parallel LCD D4–D7 | LCD D0–D3 unconnected |

On the printer’s DB25 connector:

- Connect pins 18–25 to GND.
- Pull pins 14 and 16 to +5 V through 1 kΩ.
- Pull pin 17 to GND through 1 kΩ.
- Buffer the data and strobe lines (74HCT244 or 74HC541) and keep the cable short.

Power the keyboard from the Mega’s 5 V pin.

## Switches and settings

Baud rate and stop bits can be changed while running; receive and transmit share the baud rate.

| Pin connected to GND | Baud rate |
| --- | --- |
| None | 50 (default) |
| D3 | 45.45 |
| D4 | 75 |
| D14 | 100 |

If more than one is grounded, D3 takes priority over D4, and D4 over D14.

| D9 | D10 | Transmit stop bits |
| --- | --- | --- |
| Open | Open | 1.5 (default) |
| GND | Open | 1 |
| Open | GND | 2 |
| GND | GND | 1.5 |

A change must hold for 1 second. The unit then prints a line such as `BAUD 75 STOP 1.5` on the LCD, printer and ASCII output. The new timing applies once the line is idle. Nothing is printed for the setting at power-up.

| Switch | When grounded |
| --- | --- |
| D8 local echo | Transmitted text also appears on the LCD, printer and ASCII output |
| D11 double shift | Each LTRS or FIGS shift is sent twice |
| D32 edit mode | The bottom LCD row becomes a transmit edit line |
| D33 LCD type | 4-bit parallel LCD instead of I2C (read only at power-up) |

## Receiving, LCD and printer

The LCD and printer show the same text, and the LCD keeps working with no printer connected.

- The LCD is 20 characters by 4 rows. Long lines wrap and the screen scrolls upwards.
- In edit mode, received text uses only the top 3 rows.
- The startup message’s top line stays until the first character is shown.
- A received BELL pulses D5 and is also passed to the printer.
- A received WRU (who are you) pulses D6. It is not sent to the printer.
- The ASCII output receives every decoded character, including BELL and WRU.

## Keyboard and typing

With edit mode off, each key is transmitted as you type it.

| Key | Sends |
| --- | --- |
| Enter | Carriage return and line feed |
| Up arrow | NUL (repeats while held) |
| Down arrow | Line feed only |
| Ctrl+G | BELL |
| Ctrl+E | WRU |

Baudot has no lower case, so letters go out as capitals.

- **Also available:** digits, space and `- ' , . ! : ( ) + # ? & / =`
- **Substituted:** `"` becomes `'`, and square or curly brackets become round brackets.
- **Ignored:** any other character, such as `$ % * ; @`.

The number pad assumes Num Lock is on. The keyboard’s Caps Lock light does not come on.

## Transmit edit mode

Ground D32 to compose a line on the bottom LCD row; nothing is sent until you press Enter. A line holds up to 80 characters and scrolls sideways.

| Key | Action |
| --- | --- |
| Left, Right | Move the cursor |
| Home, End | Go to the start or end |
| Backspace, Delete | Delete before or at the cursor |
| Insert | Switch insert (underline cursor) or overtype (blinking block) |
| Up arrow | Add a NUL |
| Down arrow or Ctrl+J | Add a line feed |
| Ctrl+G, Ctrl+E | Add BELL or WRU |
| Enter | Send the line, followed by CR LF |
| Ctrl+X | Stop the line being sent |

NUL, line feed, BELL and WRU show as small symbols.

**While a line is being sent**

- Sent characters show inverted and the row follows the sending position.
- You can type the next line. After 5 seconds without a key, the row shows the sending line again. Your typing is kept.
- A finished line stays on screen, inverted, until you press a key or leave edit mode.
- A line stopped with Ctrl+X stays on screen until the next key.

> [!NOTE]
> The LCD can show only 8 different special characters at once, including inverted ones. On a varied line, older sent characters therefore scroll off the left.

## Test message, echo and ASCII output

Ground D7 to send `THE QUICK BROWN FOX JUMPS OVER THE LAZY DOG 1234567890`.

- It repeats if D7 is still grounded when it ends.
- Any key stops it, and that key is not sent. To restart, release D7 and ground it again.
- It does not start while another line is being sent.
- It is not copied to the printer, ASCII output or LCD text area. In edit mode it shows on the edit row.

**Local echo** (D8 grounded) adds each transmitted character to the output as it goes out. If transmit is looped back to receive, each character appears twice.

**ASCII output** (D16, 9600 baud, 8N1) carries:

- the startup message and baud or stop-bit lines;
- all received characters;
- transmitted text, only while local echo is on.

## Loading and configuration

Open `baudot_to_centronics_mega.ino` in the Arduino IDE, select **Arduino Mega 2560**, then upload. The two libraries it uses, LiquidCrystal and Wire, come with the IDE.

These settings are near the top of the sketch. Upload again after changing one.

| Setting | Default | Purpose |
| --- | --- | --- |
| `RX_INVERT`, `TX_INVERT` | 0 | Set to 1 to invert the Baudot line |
| `LCD_COLS`, `LCD_ROWS` | 20, 4 | Display size |
| `LCD_I2C_ADDR` | 0x27 | Often 0x3F on PCF8574A backpacks |
| `ENTER_SENDS_CRLF` | 1 | 0 sends CR only |
| `UNSHIFT_ON_SPACE` | 0 | 1 returns to letters after a space |
| `LOCAL_ECHO_TO_PRINTER` | 0 | 1 keeps local echo always on |
| `TEST_MESSAGE` | Quick brown fox | Test text |
| `AUX_SERIAL` | `Serial2` | Port for the ASCII output |
| `DEBUG_SERIAL` | 0 | 1 copies received text to USB at 115200 baud |

## Troubleshooting

| Symptom | Check |
| --- | --- |
| LCD blank | D33 matches the LCD type (restart after changing it); I2C address; contrast control |
| Garbled received text | Baud rate matches the sender; try `RX_INVERT` |
| Figures appear as letters at the far end | Ground D11 to send shifts twice |
| Nothing prints | BUSY on D31 and /STROBE on D30; an unconnected BUSY reads as busy |
| Keyboard does nothing | PS/2 wiring and the 4.7 kΩ pull-ups |
| Typing not transmitted | Edit mode may be on: press Enter or open D32 |
| Transmitted text not shown | Ground D8 for local echo |


