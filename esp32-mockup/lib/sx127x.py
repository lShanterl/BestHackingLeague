"""Minimal SX1276/SX1278 (RFM95) LoRa SPI driver for MicroPython."""

import time

# Register addresses
_REG_FIFO = 0x00
_REG_OP_MODE = 0x01
_REG_FRF_MSB = 0x06
_REG_FRF_MID = 0x07
_REG_FRF_LSB = 0x08
_REG_PA_CONFIG = 0x09
_REG_OCP = 0x0B
_REG_LNA = 0x0C
_REG_FIFO_ADDR_PTR = 0x0D
_REG_FIFO_TX_BASE_ADDR = 0x0E
_REG_FIFO_RX_BASE_ADDR = 0x0F
_REG_FIFO_RX_CURRENT_ADDR = 0x10
_REG_IRQ_FLAGS_MASK = 0x11
_REG_IRQ_FLAGS = 0x12
_REG_RX_NB_BYTES = 0x13
_REG_PKT_SNR_VALUE = 0x19
_REG_PKT_RSSI_VALUE = 0x1A
_REG_MODEM_CONFIG_1 = 0x1D
_REG_MODEM_CONFIG_2 = 0x1E
_REG_PREAMBLE_MSB = 0x20
_REG_PREAMBLE_LSB = 0x21
_REG_PAYLOAD_LENGTH = 0x22
_REG_MAX_PAYLOAD_LENGTH = 0x23
_REG_HOP_PERIOD = 0x24
_REG_MODEM_CONFIG_3 = 0x26
_REG_DETECT_OPTIMIZE = 0x31
_REG_INVERT_IQ = 0x33
_REG_DETECTION_THRESHOLD = 0x37
_REG_SYNC_WORD = 0x39
_REG_INVERT_IQ2 = 0x3B
_REG_DIO_MAPPING_1 = 0x40
_REG_VERSION = 0x42
_REG_PA_DAC = 0x4D

# Operating mode bits
_MODE_LORA = 0x80
_MODE_LOW_FREQ = 0x08
_MODE_SLEEP = 0x00
_MODE_STDBY = 0x01
_MODE_TX = 0x03
_MODE_RX_CONTINUOUS = 0x05

_LOW_FREQ_BAND_LIMIT_HZ = 525_000_000

# IRQ flags
_IRQ_TX_DONE = 0x08
_IRQ_VALID_HEADER = 0x10
_IRQ_PAYLOAD_CRC_ERROR = 0x20
_IRQ_RX_DONE = 0x40

_BW_TABLE = {
    7_800: 0x00,
    10_400: 0x10,
    15_600: 0x20,
    20_800: 0x30,
    31_250: 0x40,
    41_700: 0x50,
    62_500: 0x60,
    125_000: 0x70,
    250_000: 0x80,
    500_000: 0x90,
}


class SX127x:
    def __init__(
        self,
        spi,
        cs,
        rst=None,
        freq_hz=433_000_000,
        tx_power=14,
        sf=7,
        bw=125_000,
        cr=5,
        sync_word=0x12,
    ):
        self.spi = spi
        self.cs = cs
        self.rst = rst
        self.freq_hz = freq_hz

        self.cs.value(1)
        if self.rst is not None:
            self.reset()

        version = self._read_reg(_REG_VERSION)
        if version != 0x12:
            raise RuntimeError(
                "SX127x not detected (REG_VERSION=0x{:02X}, expected 0x12)".format(version)
            )

        # LongRangeMode (bit 7) can only be changed while already in Sleep mode.
        lf_bit = self._low_freq_bit()
        self._write_reg(_REG_OP_MODE, _MODE_SLEEP | lf_bit)
        self._write_reg(_REG_OP_MODE, _MODE_LORA | _MODE_SLEEP | lf_bit)
        if (self._read_reg(_REG_OP_MODE) & _MODE_LORA) == 0:
            raise RuntimeError("SX127x failed to enter LoRa mode")

        self.set_frequency(freq_hz)
        self._write_reg(_REG_FIFO_TX_BASE_ADDR, 0x00)
        self._write_reg(_REG_FIFO_RX_BASE_ADDR, 0x00)
        self._write_reg(_REG_MAX_PAYLOAD_LENGTH, 0xFF)
        self._write_reg(_REG_LNA, 0x23)
        self._write_reg(_REG_HOP_PERIOD, 0x00)
        self._write_reg(_REG_IRQ_FLAGS_MASK, 0x00)
        self._write_reg(_REG_IRQ_FLAGS, 0xFF)
        self._write_reg(_REG_PREAMBLE_MSB, 0x00)
        self._write_reg(_REG_PREAMBLE_LSB, 0x08)

        self.set_modem_config(sf=sf, bw=bw, cr=cr, crc=True)
        self._write_reg(_REG_INVERT_IQ, 0x27)
        self._write_reg(_REG_INVERT_IQ2, 0x1D)
        self.set_sync_word(sync_word)
        self.set_tx_power(tx_power)
        self.standby()

    def reset(self):
        self.rst.value(0)
        time.sleep_ms(10)
        self.rst.value(1)
        time.sleep_ms(10)

    def _read_reg(self, addr):
        self.cs.value(0)
        self.spi.write(bytes([addr & 0x7F]))
        val = self.spi.read(1)[0]
        self.cs.value(1)
        return val

    def _write_reg(self, addr, val):
        self.cs.value(0)
        self.spi.write(bytes([addr | 0x80, val & 0xFF]))
        self.cs.value(1)

    def _write_fifo(self, data):
        self.cs.value(0)
        self.spi.write(bytes([_REG_FIFO | 0x80]))
        self.spi.write(data)
        self.cs.value(1)

    def _read_fifo(self, length):
        self.cs.value(0)
        self.spi.write(bytes([_REG_FIFO & 0x7F]))
        data = self.spi.read(length)
        self.cs.value(1)
        return data

    def _low_freq_bit(self):
        return _MODE_LOW_FREQ if self.freq_hz <= _LOW_FREQ_BAND_LIMIT_HZ else 0x00

    def _set_op_mode(self, mode):
        self._write_reg(_REG_OP_MODE, _MODE_LORA | self._low_freq_bit() | (mode & 0x07))

    def sleep(self):
        self._set_op_mode(_MODE_SLEEP)

    def standby(self):
        self._set_op_mode(_MODE_STDBY)

    def set_frequency(self, freq_hz):
        self.freq_hz = freq_hz
        frf = ((freq_hz << 19) + 16_000_000) // 32_000_000
        self._write_reg(_REG_FRF_MSB, (frf >> 16) & 0xFF)
        self._write_reg(_REG_FRF_MID, (frf >> 8) & 0xFF)
        self._write_reg(_REG_FRF_LSB, frf & 0xFF)

    def set_tx_power(self, level):
        level = max(2, min(20, level))
        self._write_reg(_REG_OCP, 0x31)  # 140 mA OCP for PA_BOOST
        if level > 17:
            self._write_reg(_REG_PA_DAC, 0x87)
            out_power = (level - 5) & 0x0F
        else:
            self._write_reg(_REG_PA_DAC, 0x84)
            out_power = (level - 2) & 0x0F
        self._write_reg(_REG_PA_CONFIG, 0x80 | 0x70 | out_power)

    def set_sync_word(self, sw):
        self._write_reg(_REG_SYNC_WORD, sw)

    def set_modem_config(self, sf=7, bw=125_000, cr=5, crc=True):
        if bw not in _BW_TABLE:
            raise ValueError("Unsupported bandwidth: {}".format(bw))
        sf = max(7, min(12, sf))
        cr = max(5, min(8, cr))

        bw_bits = _BW_TABLE[bw]
        cr_bits = (cr - 4) << 1
        self._write_reg(_REG_MODEM_CONFIG_1, bw_bits | cr_bits)

        crc_bit = 0x04 if crc else 0x00
        self._write_reg(_REG_MODEM_CONFIG_2, (sf << 4) | crc_bit)

        # Enable AGC auto and LowDataRateOptimize if symbol time > 16ms
        mc3 = 0x04
        if ((1 << sf) * 1000) > (16 * bw):
            mc3 |= 0x08
        self._write_reg(_REG_MODEM_CONFIG_3, mc3)
        self._write_reg(_REG_DETECT_OPTIMIZE, 0xC3)
        self._write_reg(_REG_DETECTION_THRESHOLD, 0x0A)

    def start_receive(self):
        """Enter continuous RX mode."""
        self._write_reg(_REG_DIO_MAPPING_1, 0x00)  # DIO0 = RxDone
        self._write_reg(_REG_IRQ_FLAGS, 0xFF)
        self._write_reg(_REG_FIFO_ADDR_PTR, 0x00)
        self._set_op_mode(_MODE_RX_CONTINUOUS)

    def send(self, payload, timeout_ms=5000):
        """Transmit a byte frame (blocks until TX_DONE), then returns to RX mode."""
        if not isinstance(payload, (bytes, bytearray)):
            raise TypeError("payload must be bytes or bytearray")
        if len(payload) == 0 or len(payload) > 255:
            raise ValueError("payload length must be 1..255 bytes")

        self.standby()
        self._write_reg(_REG_DIO_MAPPING_1, 0x40)  # DIO0 = TxDone
        self._write_reg(_REG_IRQ_FLAGS, 0xFF)
        self._write_reg(_REG_FIFO_ADDR_PTR, 0x00)
        self._write_fifo(payload)
        self._write_reg(_REG_PAYLOAD_LENGTH, len(payload))
        self._set_op_mode(_MODE_TX)

        start = time.ticks_ms()
        while (self._read_reg(_REG_IRQ_FLAGS) & _IRQ_TX_DONE) == 0:
            if time.ticks_diff(time.ticks_ms(), start) > timeout_ms:
                self.standby()
                raise RuntimeError("LoRa TX timeout")
            time.sleep_ms(2)

        self._write_reg(_REG_IRQ_FLAGS, _IRQ_TX_DONE)
        self.start_receive()

    def poll_receive(self):
        """Non-blocking check for a received frame.

        Returns (payload_bytes, rssi_dbm, snr_db) or None if no valid packet.
        """
        irq = self._read_reg(_REG_IRQ_FLAGS)
        if not (irq & _IRQ_RX_DONE):
            return None

        # Clear RX_DONE, CRC_ERROR, and VALID_HEADER flags
        self._write_reg(
            _REG_IRQ_FLAGS,
            _IRQ_RX_DONE | _IRQ_PAYLOAD_CRC_ERROR | _IRQ_VALID_HEADER,
        )

        if irq & _IRQ_PAYLOAD_CRC_ERROR:
            return None

        length = self._read_reg(_REG_RX_NB_BYTES)
        rx_addr = self._read_reg(_REG_FIFO_RX_CURRENT_ADDR)
        self._write_reg(_REG_FIFO_ADDR_PTR, rx_addr)
        payload = self._read_fifo(length)

        raw_rssi = self._read_reg(_REG_PKT_RSSI_VALUE)
        rssi = raw_rssi - (164 if self.freq_hz <= _LOW_FREQ_BAND_LIMIT_HZ else 157)

        raw_snr = self._read_reg(_REG_PKT_SNR_VALUE)
        if raw_snr > 127:
            raw_snr -= 256
        snr = raw_snr / 4.0

        return payload, rssi, snr
