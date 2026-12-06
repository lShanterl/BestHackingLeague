"""Minimal HD44780 16x2 LCD driver over PCF8574 I2C backpack for MicroPython."""

import time

# PCF8574 pin mapping: P0=RS, P1=RW, P2=E, P3=Backlight, P4-P7=D4-D7
_MASK_RS = 0x01
_MASK_E = 0x04
_MASK_BACKLIGHT = 0x08

_CMD_CLEAR = 0x01
_CMD_HOME = 0x02
_CMD_ENTRY_MODE = 0x04
_CMD_DISPLAY_CTRL = 0x08
_CMD_FUNCTION_SET = 0x20
_CMD_SET_DDRAM = 0x80

_ROW_OFFSETS = (0x00, 0x40, 0x14, 0x54)


class I2cLcd:
    def __init__(self, i2c, addr=0x27, rows=2, cols=16, backlight_active_low=False):
        self.i2c = i2c
        self.addr = addr
        self.rows = rows
        self.cols = cols
        self._bl_active_low = backlight_active_low
        self._backlight = 0x00 if backlight_active_low else _MASK_BACKLIGHT
        self._buf = bytearray(1)
        self._init_display()

    def _write_byte(self, value):
        self._buf[0] = value | self._backlight
        self.i2c.writeto(self.addr, self._buf)

    def _pulse_enable(self, data):
        self._write_byte(data | _MASK_E)
        time.sleep_us(500)
        self._write_byte(data & ~_MASK_E)
        time.sleep_us(500)

    def _write_nibble(self, nibble, rs=0):
        data = (nibble & 0xF0) | rs
        self._write_byte(data)
        self._pulse_enable(data)

    def _send(self, value, rs=0):
        self._write_nibble(value & 0xF0, rs)
        self._write_nibble((value << 4) & 0xF0, rs)

    def _init_display(self):
        time.sleep_ms(100)
        self._write_byte(0x00)
        time.sleep_ms(20)
        # HD44780 4-bit initialization sequence
        self._write_nibble(0x30)
        time.sleep_ms(5)
        self._write_nibble(0x30)
        time.sleep_ms(5)
        self._write_nibble(0x30)
        time.sleep_ms(1)
        self._write_nibble(0x20)  # Switch to 4-bit mode
        time.sleep_ms(5)

        self.command(_CMD_FUNCTION_SET | 0x08)  # 4-bit, 2 lines, 5x8 font
        time.sleep_ms(2)
        self.command(_CMD_DISPLAY_CTRL | 0x00)  # Display off
        time.sleep_ms(2)
        self.clear()
        time.sleep_ms(5)
        self.command(_CMD_ENTRY_MODE | 0x02)    # Left-to-right, no shift
        time.sleep_ms(2)
        self.command(_CMD_DISPLAY_CTRL | 0x04)  # Display on, cursor off
        time.sleep_ms(2)

    def command(self, cmd):
        self._send(cmd, rs=0)
        if cmd in (_CMD_CLEAR, _CMD_HOME):
            time.sleep_ms(2)

    def clear(self):
        self.command(_CMD_CLEAR)

    def backlight_on(self):
        self._backlight = 0x00 if self._bl_active_low else _MASK_BACKLIGHT
        self._write_byte(0x00)

    def backlight_off(self):
        self._backlight = _MASK_BACKLIGHT if self._bl_active_low else 0x00
        self._write_byte(0x00)

    def move_to(self, col, row):
        row = max(0, min(row, self.rows - 1))
        col = max(0, min(col, self.cols - 1))
        self.command(_CMD_SET_DDRAM | (col + _ROW_OFFSETS[row]))

    def putstr(self, text):
        for ch in text:
            self._send(ord(ch), rs=_MASK_RS)

    def write_line(self, row, text):
        """Write a string to a specific row, padded/truncated to LCD width."""
        padded = (text[:self.cols] + (" " * self.cols))[:self.cols]
        self.move_to(0, row)
        self.putstr(padded)
