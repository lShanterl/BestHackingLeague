# ESP32 MicroPython Mockup (I2C 16x2 LCD + SPI LoRa 40-byte Frames)

## 1. Install Host Tools (Linux)

```bash
python3 -m pip install --user esptool mpremote
```

Make sure your user has serial port access (re-login after running):

```bash
# Debian / Ubuntu / Fedora
sudo usermod -aG dialout $USER
# Arch Linux
sudo usermod -aG uucp $USER
```

## 2. Flash MicroPython onto the ESP32

1. Download the latest `.bin` firmware for your chip from https://micropython.org/download/ESP32_GENERIC/
   (pick `ESP32_GENERIC-S3` or `ESP32_GENERIC-C3` if you have an S3/C3 board).
2. Find your serial port (`ls /dev/ttyUSB* /dev/ttyACM*`).
3. Erase and flash (replace `/dev/ttyUSB0` and the `.bin` filename):

```bash
esptool --chip esp32 --port /dev/ttyUSB0 erase-flash
esptool --chip esp32 --port /dev/ttyUSB0 --baud 460800 write-flash -z 0x1000 ESP32_GENERIC-*.bin
```

*(Note: For ESP32-S3 or ESP32-C3, change `--chip` to `esp32s3`/`esp32c3` and flash offset from `0x1000` to `0x0`.)*

## 3. Default Wiring

Edit `config.py` if your board uses different GPIOs or a different LoRa frequency (`868_000_000`, `915_000_000`, or `433_000_000`).

### I2C 16x2 LCD (PCF8574)
| LCD Pin | ESP32 GPIO |
|---------|------------|
| VCC     | 5V (VIN)   |
| GND     | GND        |
| SDA     | GPIO 21    |
| SCL     | GPIO 22    |

### SPI LoRa (SX1276 / SX1278 / RFM95)
> **Power with 3.3V only** (5V will damage the LoRa module).

| LoRa Pin | ESP32 GPIO |
|----------|------------|
| VCC      | 3.3V       |
| GND      | GND        |
| SCK      | GPIO 18    |
| MOSI     | GPIO 23    |
| MISO     | GPIO 19    |
| NSS / CS | GPIO 5     |
| RST      | GPIO 14    |
| DIO0     | GPIO 26 (optional) |

## 4. Upload & Run

Copy the files onto the ESP32 and open the serial console:

```bash
mpremote connect /dev/ttyUSB0 fs mkdir :lib
mpremote connect /dev/ttyUSB0 fs cp config.py main.py :
mpremote connect /dev/ttyUSB0 fs cp lib/lcd_i2c.py lib/sx127x.py :lib/
mpremote connect /dev/ttyUSB0 reset
mpremote connect /dev/ttyUSB0 repl
```
