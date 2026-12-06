# Hardware configuration for ESP32 MicroPython mockup
# Adjust pins and LoRa region parameters to match your wiring and module.

# --- I2C LCD 16x2 (PCF8574 backpack) ---
I2C_ID = 0
I2C_SDA_PIN = 21
I2C_SCL_PIN = 22
I2C_FREQ = 100_000
LCD_I2C_ADDR = 0x27  # Common addresses: 0x27 or 0x3F
LCD_ROWS = 2
LCD_COLS = 16
LCD_BACKLIGHT_ACTIVE_LOW = False  # Set True if P3=0 turns your backpack LED on

# --- SPI LoRa (SX1276 / SX1278 / RFM95) ---
SPI_ID = 2  # VSPI on classic ESP32
SPI_SCK_PIN = 18
SPI_MOSI_PIN = 23
SPI_MISO_PIN = 19
SPI_BAUDRATE = 2_000_000

LORA_CS_PIN = 5
LORA_RST_PIN = 32
LORA_VCC_PIN = None  # Set to None when LoRa VCC is wired directly to 3.3V
LORA_DIO0_PIN = 26  # Optional (polling works without it, IRQ uses it)

# --- LoRa Radio Parameters ---
# 433_000_000 (SX1278 433 MHz), 868_000_000 (EU868), 915_000_000 (US915)
LORA_FREQ_HZ = 433_000_000
LORA_TX_POWER = 14        # dBm (2..17)
LORA_SF = 7               # Spreading factor (7..12)
LORA_BW = 125_000         # Bandwidth in Hz (125_000, 250_000, 500_000)
LORA_CR = 5               # Coding rate denominator (5..8 -> 4/5..4/8)
LORA_SYNC_WORD = 0x12     # 0x12 = private network, 0x34 = LoRaWAN

# --- Application ---
FRAME_BYTE_ORDER = ">"    # ">" big-endian (matches Pico W SosPacket wire format)
DEVICE_ID = 0x0001        # Default 16-bit device ID (0..65535)
