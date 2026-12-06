"""ESP32 MicroPython mockup: 16x2 I2C LCD + SPI LoRa 3-byte SOS transceiver.

REPL helpers available immediately on boot:
    send_sos(sos_type, device_id=config.DEVICE_ID)
    recv(timeout_ms=None)
    listen(duration_s=None)
    lcd_print(line0, line1="")
"""

import struct
import time
from machine import I2C, Pin, SPI

import config
from lib.lcd_i2c import I2cLcd
from lib.sx127x import SX127x

# C++ enum bhl::SignalType on Pico W (uint8_t)
SOS_UNKNOWN = 0
SOS_MANUAL = 1
SOS_KINETIC = 2
SOS_GAS = 3

SOS_NAMES = {
    SOS_MANUAL: "Manual",
    SOS_KINETIC: "Kinetic",
    SOS_GAS: "Gas",
}

_SOS_BY_NAME = {
    "manual": SOS_MANUAL,
    "kinetic": SOS_KINETIC,
    "gas": SOS_GAS,
}

lcd = None
lora = None


def sos_name(sos_type):
    return SOS_NAMES.get(sos_type, "Unknown({})".format(sos_type))


def _resolve_sos_type(sos_type):
    if isinstance(sos_type, str):
        key = sos_type.strip().lower()
        if key not in _SOS_BY_NAME:
            raise ValueError("Unknown SOS type {!r} (use Manual, Gas, or Kinetic)".format(sos_type))
        return _SOS_BY_NAME[key]
    return int(sos_type) & 0xFF


def build_frame(device_id, sos_type):
    """Build an unpadded 3-byte SOS LoRa frame matching Pico W bhl::SosPacket:
    [0]   signal_type (uint8: 1=Manual, 2=Kinetic, 3=Gas)
    [1:3] device_id   (int16 big-endian)
    """
    fmt = config.FRAME_BYTE_ORDER + "BH"
    return struct.pack(fmt, _resolve_sos_type(sos_type), int(device_id) & 0xFFFF)


def parse_frame(data):
    """Parse a 3-byte SOS LoRa frame into (device_id, sos_type)."""
    if len(data) != 3:
        return None
    fmt = config.FRAME_BYTE_ORDER + "Bh"
    sos_type, device_id = struct.unpack(fmt, data)
    if sos_type not in SOS_NAMES:
        return None
    return device_id, sos_type


def init_lcd():
    i2c = I2C(
        config.I2C_ID,
        scl=Pin(config.I2C_SCL_PIN),
        sda=Pin(config.I2C_SDA_PIN),
        freq=config.I2C_FREQ,
    )
    devices = i2c.scan()
    print("I2C devices found:", [hex(d) for d in devices])

    if not devices:
        print("WARNING: No I2C devices found. Continuing without LCD.")
        return None

    addr = config.LCD_I2C_ADDR if config.LCD_I2C_ADDR in devices else devices[0]
    display = I2cLcd(
        i2c,
        addr=addr,
        rows=config.LCD_ROWS,
        cols=config.LCD_COLS,
        backlight_active_low=config.LCD_BACKLIGHT_ACTIVE_LOW,
    )
    display.write_line(0, "ESP32 LoRa Mock")
    display.write_line(1, "Init radio...")
    return display


def init_lora():
    if config.LORA_VCC_PIN is not None:
        vcc = Pin(config.LORA_VCC_PIN, Pin.OUT, value=1)
        vcc.value(1)
        time.sleep_ms(100)

    spi = SPI(
        config.SPI_ID,
        baudrate=config.SPI_BAUDRATE,
        polarity=0,
        phase=0,
        sck=Pin(config.SPI_SCK_PIN),
        mosi=Pin(config.SPI_MOSI_PIN),
        miso=Pin(config.SPI_MISO_PIN),
    )
    cs = Pin(config.LORA_CS_PIN, Pin.OUT, value=1)
    rst = Pin(config.LORA_RST_PIN, Pin.OUT, value=1)

    radio = SX127x(
        spi=spi,
        cs=cs,
        rst=rst,
        freq_hz=config.LORA_FREQ_HZ,
        tx_power=config.LORA_TX_POWER,
        sf=config.LORA_SF,
        bw=config.LORA_BW,
        cr=config.LORA_CR,
        sync_word=config.LORA_SYNC_WORD,
    )
    radio.start_receive()
    print("LoRa SX127x ready at {:.1f} MHz".format(config.LORA_FREQ_HZ / 1e6))
    return radio


def lcd_print(line0, line1=""):
    """Display up to two 16-char lines on the LCD."""
    if lcd is not None:
        lcd.write_line(0, str(line0))
        lcd.write_line(1, str(line1))


def init():
    """Initialize (or re-initialize) LCD and LoRa hardware."""
    global lcd, lora
    lcd = init_lcd()
    try:
        lora = init_lora()
    except Exception as exc:
        print("ERROR initializing LoRa:", exc)
        lcd_print("LoRa Init Error", str(exc)[:16])
        raise
    lcd_print("LoRa Ready", "{:.1f}MHz SF{}".format(config.LORA_FREQ_HZ / 1e6, config.LORA_SF))


def _ensure_radio():
    if lora is None:
        init()


def send_sos(sos_type, device_id=None):
    """Transmit a 3-byte SOS frame.

    sos_type: SOS_MANUAL (1), SOS_KINETIC (2), SOS_GAS (3), or "manual"/"kinetic"/"gas".
    device_id: 16-bit integer (defaults to config.DEVICE_ID).
    """
    _ensure_radio()
    raw_id = config.DEVICE_ID if device_id is None else int(device_id)
    u16_id = raw_id & 0xFFFF
    dev_id = u16_id - 65536 if u16_id >= 0x8000 else u16_id
    code = _resolve_sos_type(sos_type)
    frame = build_frame(dev_id, code)
    name = sos_name(code)

    lora.send(frame)
    print("TX [3B] ID=0x{:04X} ({}) SOS={}({}) hex={}".format(
        u16_id, dev_id, name, code, frame.hex()
    ))
    lcd_print("TX ID:{:04X}".format(u16_id), "SOS: {}".format(name))
    return frame


def _handle_packet(packet):
    payload, rssi, snr = packet
    parsed = parse_frame(payload)
    if parsed is not None:
        dev_id, code = parsed
        u16_id = dev_id & 0xFFFF
        name = sos_name(code)
        print("RX [{}B] ID=0x{:04X} ({}) SOS={}({}) RSSI={}dBm SNR={:.1f}dB hex={}".format(
            len(payload), u16_id, dev_id, name, code, rssi, snr, payload.hex()
        ))
        lcd_print("RX {:04X} {}dB".format(u16_id, rssi), "SOS: {}".format(name))
        return dev_id, code, name, rssi, snr
    print("RX [{}B] invalid/short RSSI={}dBm hex={}".format(
        len(payload), rssi, payload.hex()
    ))
    lcd_print("RX {}B (short)".format(len(payload)), "RSSI:{}dBm".format(rssi))
    return None


def recv(timeout_ms=None):
    """Wait for one incoming SOS packet.

    timeout_ms: None to wait until a packet arrives (Ctrl+C to stop), or ms timeout.
    Returns (device_id, sos_type, sos_name, rssi, snr) or None on timeout.
    """
    _ensure_radio()
    lora.start_receive()
    start = time.ticks_ms()

    while True:
        packet = lora.poll_receive()
        if packet is not None:
            return _handle_packet(packet)
        if timeout_ms is not None and time.ticks_diff(time.ticks_ms(), start) >= timeout_ms:
            return None
        time.sleep_ms(10)


def listen(duration_s=None):
    """Continuously listen for incoming SOS packets (Ctrl+C to stop)."""
    _ensure_radio()
    lora.start_receive()
    lcd_print("Listening...", "{:.1f}MHz SF{}".format(config.LORA_FREQ_HZ / 1e6, config.LORA_SF))
    print("Listening for SOS frames (Ctrl+C to stop)...")

    start = time.ticks_ms()
    limit_ms = None if duration_s is None else int(duration_s * 1000)
    try:
        while True:
            packet = lora.poll_receive()
            if packet is not None:
                _handle_packet(packet)
            if limit_ms is not None and time.ticks_diff(time.ticks_ms(), start) >= limit_ms:
                print("Listen finished.")
                return
            time.sleep_ms(10)
    except KeyboardInterrupt:
        print("Stopped listening.")
        lcd_print("LoRa Ready", "REPL mode")


# Initialize on boot so REPL has send_sos(), recv(), listen() ready immediately.
init()
