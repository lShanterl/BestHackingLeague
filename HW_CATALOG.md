# BEST Hacking League — Hardware Catalog & Project Picks

> **Source:** [besthackingleague.pl/HWcatalog](https://besthackingleague.pl/HWcatalog/) (`HWshop-catalog.xlsx` · 102 items · 7 categories)
> **Jump to:** [Rules & Legend](#rules--legend) · [Recommended Picks](#recommended-picks-earthquake-beacon--first-responder-assistant) · [Sample BOM](#sample-compliant-bom) · [Full Catalog](#full-catalog)

## Rules & Legend

- **Per-Team Limit (`Limit`)**: Maximum units a single team may order (`limit_na_druzyne`).
- **Stock (`Stock`)**: Total warehouse units across all teams (`stan_poczatkowy`); `Low` marks items with `<= 2` units.
- **Currency (`Tokens`)**: Catalog price in hackathon tokens (`cena_pkt` / *żetony*).
- **BHL Rules Compliance**: All project hardware must be built during the event (Rule §5.2); optional team-owned parts up to 400 PLN must be pre-declared (Rule §5.6); 3.3V MCUs require level shifting or voltage dividers for 5V sensors/heaters.
- **Markers**: `★` **Core pick** (MVP essential) · `◆` **Useful pick** (high-value upgrade)

## Recommended Picks: Earthquake Beacon + First Responder Assistant

**System Flow:** `Sleep on Grid` → *Wake on grid loss, smoke/gas, or tremor* → `Beacon` assesses structural safety + air/gas + listens/hosts local Wi-Fi SOS → `LoRa 433 MHz` relays stats & GPS to `First Responder Assistant` before anyone enters the ruins.

### 1. Compute & Long-Range / Local Comms

| Pick | ID | Component | Tokens | Stock | Limit | Project Role |
|:---:|:---:|---|---:|---:|---:|---|
| ★ | `HW-003` | **ESP32-DevKit (ESP-WROOM-32, 30-pin, CP2102)** | 30 | 12 | 3 | Beacon / Responder MCU (Wi-Fi AP + BLE + deep sleep) |
| ★ | `HW-006` | **Raspberry Pi Pico W (RP2040 + WiFi)** | 25 | 6 | 2 | Alt. MCU (Pico W — matches repo CMake setup) |
| ★ | `HW-007` | **Moduł LoRa SX1278 433 MHz (zlutowany z anteną i pinami)** | 35 | 16 | 3 | Long-range 433 MHz LoRa link (Beacon ↔ Responder) |
| ★ | `HW-009` | **Moduł GPS Ublox NEO-8M z anteną ceramiczną** | 55 | 6 | 1 | Exact collapse coordinates sent over LoRa |
| ◆ | `HW-002` | **ESP32-S3-DevKit-N8R8 (WiFi + BLE, Waveshare)** | 55 | 8 | 2 | ESP32-S3 (more RAM/PSRAM for Wi-Fi portal + audio/ML) |
| ◆ | `HW-074` | **DFRobot FireBeetle Board ESP32** | 35 | 1 `Low` | 1 | FireBeetle ESP32 (ultra-low deep sleep + LiPo port) |
| ◆ | `HW-001` | **Zestaw Raspberry Pi 4B 2GB + 32GB microSD + zasilacz + obudowa** | 350 | 7 | 1 | First Responder base station / offline map & AI dashboard |

### 2. Structural Stability & Wakeup Sensors

| Pick | ID | Component | Tokens | Stock | Limit | Project Role |
|:---:|:---:|---|---:|---:|---:|---|
| ★ | `HW-015` | **Akcelerometr i żyroskop 6-osiowy MPU-6050** | 15 | 10 | 2 | 6-axis vibration, tilt & aftershock wakeup (MPU-6050) |
| ◆ | `HW-018` | **Laserowy czujnik odległości ToF VL53L0X (do 2 m)** | 30 | 6 | 1 | Laser ToF distance (wall/ceiling crack shift <= 2 m) |
| ◆ | `HW-019` | **Ultradźwiękowy czujnik odległości HC-SR04 + uchwyt** | 15 | 10 | 2 | Ultrasonic distance (structural displacement) |
| ◆ | `HW-029` | **Czujnik magnetyczny - kontaktron (CMD1423 / moduł)** | 15 | 19 | 3 | Reed switch (door/beam displacement or tamper) |
| ◆ | `HW-032` | **Wyłącznik krańcowy mini z dźwignią (WK612 / WK320)** | 5 | 17 | 4 | Limit switch (mechanical collapse / grid-cut trigger) |

### 3. Environment, Smoke, Gas & Life Detection

| Pick | ID | Component | Tokens | Stock | Limit | Project Role |
|:---:|:---:|---|---:|---:|---:|---|
| ★ | `HW-014` | **Czujnik środowiskowy BME280 (temp., wilg., ciśnienie)** | 30 | 10 | 2 | Temp, humidity & pressure (fire heat / flooding) |
| ★ | `HW-016` | **Czujnik dymu i gazów łatwopalnych MQ-2** | 15 | 10 | 2 | Smoke & flammable gas leaks (LPG/CH4/H2) |
| ★ | `HW-017` | **Czujnik jakości powietrza MQ-135 (NH3, dym, benzen)** | 10 | 21 | 3 | Toxic air quality (NH3, smoke, benzene) |
| ◆ | `HW-013` | **Czujnik CO2 SCD41 Gravity (400-5000 ppm, I2C)** | 200 | 2 `Low` | 1 | Accurate NDIR CO2 (trapped breathing / suffocation risk) |
| ◆ | `HW-021` | **Czujnik ruchu mini PIR HC-SR505** | 10 | 8 | 2 | Low-power mini PIR motion (survivor presence) |
| ◆ | `HW-012` | **Kamera M5Stack CamS3 5 MP (ESP32-S3 + WiFi)** | 90 | 2 `Low` | 1 | Wi-Fi 5 MP camera (visual rubble/smoke check) |

### 4. Survivor Comms & Responder UI

| Pick | ID | Component | Tokens | Stock | Limit | Project Role |
|:---:|:---:|---|---:|---:|---:|---|
| ★ | `HW-024` | **Mikrofon analogowy MEMS Fermion (DFRobot SEN0487)** | 15 | 5 | 1 | Analog MEMS mic (detect survivor tapping/voice) |
| ★ | `HW-036` | **Wyświetlacz OLED graficzny 1,3" 128x64 px (I2C)** | 20 | 12 | 2 | Compact I2C OLED for Responder handheld / Beacon status |
| ◆ | `HW-034` | **Wyświetlacz E-Paper E-Ink 2,9" 296x128 px (SPI)** | 65 | 4 | 1 | E-Paper display (persists last hazard/SOS on power loss) |
| ★ | `HW-041` | **Moduł z buzzerem aktywnym z generatorem (5V)** | 5 | 18 | 2 | Audible locating / alarm buzzer (5V) |
| ◆ | `HW-038` | **Wzmacniacz audio stereo PAM8403 (2x3 W, 5V)** | 5 | 12 | 2 | 2x3W audio amp (voice/instructions to survivors) |
| ◆ | `HW-040` | **Głośnik miniaturowy 0,5W 8 Ohm (24x15 mm lub 40 mm YD36)** | 5 | 22 | 2 | Mini 0.5W speaker (two-way audio / acoustic ping) |
| ◆ | `HW-072` | **Listwa LED RGB WS2812 5050 (8 diod, 53 mm)** | 15 | 4 | 1 | WS2812 RGB LED bar (SOS / hazard beacon in dark smoke) |
| ◆ | `HW-100` | **Duży przycisk Arcade 6 cm (niebieski)** | 10 | 4 | 2 | Large 6 cm SOS button for trapped survivors |

### 5. Power, Grid-Cut Detection & Prototyping

| Pick | ID | Component | Tokens | Stock | Limit | Project Role |
|:---:|:---:|---|---:|---:|---:|---|
| ★ | `HW-049` | **Ogniwo 18650 Li-Ion Akyga 3500 mAh z PCM** | 25 | 10 | 2 | 3500 mAh 18650 Li-Ion backup cell (with PCM) |
| ★ | `HW-051` | **Ładowarka akumulatorów Li-Ion TP4056 1A (microUSB)** | 5 | 22 | 3 | TP4056 Li-Ion charger (grid-to-battery charging) |
| ★ | `HW-055` | **Przetwornica Step-Up DC-DC 5-28V 2A** | 5 | 12 | 2 | 5V Step-Up boost (powers 5V gas sensors from 18650) |
| ★ | `HW-057` | **Koszyk na 1 akumulator 18650 (z przewodami)** | 5 | 13 | 3 | Single 18650 cell holder with leads |
| ◆ | `HW-053` | **Zasilacz sieciowy 12V / 2,5A (wtyk DC 5,5/2,1 mm)** | 35 | 5 | 1 | 12V PSU (simulates mains grid; loss triggers wakeup) |
| ◆ | `HW-054` | **Przetwornica Step-Down LM2596 (1,25-37V) z woltomierzem** | 10 | 12 | 2 | LM2596 Step-Down (steps 12V grid down to 5V/3.3V) |
| ◆ | `HW-047` | **Moduł przekaźników 2-kanałowy 5V z optoizolacją** | 10 | 12 | 2 | 2-ch 5V relay (power-gate 5V gas heaters during sleep) |
| ◆ | `HW-052` | **Ogniwo słoneczne 5,5 V (0,7 W / 0,4 W)** | 20 | 12 | 2 | 5.5V solar panel (trickle backup near surface) |
| ★ | `HW-065` | **Konwerter poziomów logicznych 3,3V/5V (4-kan. UART/I2C)** | 5 | 12 | 2 | 3.3V ↔ 5V bidirectional shifter (protects MCU pins) |
| ★ | `HW-061` | **Zestaw płytka stykowa 830 + przewody + moduł MB102** | 25 | 12 | 2 | 830-pt breadboard + jumpers + MB102 supply |
| ★ | `HW-064` | **Zestaw przewodów połączeniowych 20 cm (120 szt.: M-M, Ż-Ż, M-Ż)** | 20 | 11 | 1 | 120x jumper wires (M-M / F-F / M-F) |
| ◆ | `HW-068` | **Płytka uniwersalna dwustronna do lutowania (mix rozmiarów)** | 5 | 24 | 3 | Double-sided perfboard (rugged permanent Beacon build) |
| ◆ | `HW-069` | **Przewód USB-A - USB-C (1 m lub 1,8 m)** | 5 | 25 | 3 | USB-A to USB-C cable (ESP32-S3 / RPi 4B) |
| ◆ | `HW-070` | **Przewód USB-A - microUSB (1 m)** | 5 | 11 | 2 | USB-A to microUSB cable (Pico W / ESP32 / TP4056) |
| ◆ | `HW-101` | **Czytnik kart SD (moduł SPI)** | 10 | 2 `Low` | 1 | SPI SD card module (black-box sensor log if link drops) |

### Sample Compliant BOM

Every quantity strictly abides by `Limit` (`<= limit_na_druzyne`) and warehouse `Stock`.

| ID | Component | Qty | Limit | Unit | Subtotal | Purpose |
|:---:|---|---:|---:|---:|---:|---|
| `HW-003` | ESP32-DevKit (ESP-WROOM-32, 30-pin, CP2102) | 2 | 3 | 30 | 60 | 1x Beacon + 1x Responder (or swap 1x for `HW-006` Pico W) |
| `HW-007` | Moduł LoRa SX1278 433 MHz (zlutowany z anteną i pinami) | 2 | 3 | 35 | 70 | 1x Beacon TX/RX + 1x Responder TX/RX (433 MHz LoRa) |
| `HW-009` | Moduł GPS Ublox NEO-8M z anteną ceramiczną | 1 | 1 | 55 | 55 | Beacon GPS coordinates |
| `HW-014` | Czujnik środowiskowy BME280 (temp., wilg., ciśnienie) | 1 | 2 | 30 | 30 | Temp, humidity, pressure |
| `HW-015` | Akcelerometr i żyroskop 6-osiowy MPU-6050 | 1 | 2 | 15 | 15 | Vibration, tilt, aftershock wake interrupt |
| `HW-016` | Czujnik dymu i gazów łatwopalnych MQ-2 | 1 | 2 | 15 | 15 | Smoke & flammable gas (LPG/methane) |
| `HW-017` | Czujnik jakości powietrza MQ-135 (NH3, dym, benzen) | 1 | 3 | 10 | 10 | Toxic air / smoke confirmation |
| `HW-024` | Mikrofon analogowy MEMS Fermion (DFRobot SEN0487) | 1 | 1 | 15 | 15 | Acoustic survivor tapping/voice detection |
| `HW-036` | Wyświetlacz OLED graficzny 1,3" 128x64 px (I2C) | 1 | 2 | 20 | 20 | Responder handheld OLED readout |
| `HW-041` | Moduł z buzzerem aktywnym z generatorem (5V) | 1 | 2 | 5 | 5 | Audible locating / alarm buzzer |
| `HW-049` | Ogniwo 18650 Li-Ion Akyga 3500 mAh z PCM | 2 | 2 | 25 | 50 | 18650 3500 mAh Li-Ion cells (Beacon + Responder) |
| `HW-051` | Ładowarka akumulatorów Li-Ion TP4056 1A (microUSB) | 2 | 3 | 5 | 10 | TP4056 Li-Ion chargers |
| `HW-055` | Przetwornica Step-Up DC-DC 5-28V 2A | 1 | 2 | 5 | 5 | 5V Step-Up for MQ-2 / MQ-135 / buzzer |
| `HW-057` | Koszyk na 1 akumulator 18650 (z przewodami) | 2 | 3 | 5 | 10 | 18650 battery holders |
| `HW-065` | Konwerter poziomów logicznych 3,3V/5V (4-kan. UART/I2C) | 1 | 2 | 5 | 5 | 3.3V ↔ 5V logic level shifter |
| `HW-061` | Zestaw płytka stykowa 830 + przewody + moduł MB102 | 1 | 2 | 25 | 25 | Breadboard + wires + MB102 |
| `HW-064` | Zestaw przewodów połączeniowych 20 cm (120 szt.: M-M, Ż-Ż, M-Ż) | 1 | 1 | 20 | 20 | Extra M-M / F-F / M-F jumper wires |
| `HW-070` | Przewód USB-A - microUSB (1 m) | 2 | 2 | 5 | 10 | microUSB cables |
| | **Core MVP Total** | **24** | | | **430** | *All team limits & stock respected* |

**High-Impact Add-ons (if token budget allows):**
- `+10` tokens: `HW-047` (2-ch relay to cut power to MQ gas heaters during sleep so battery lasts days)
- `+45` tokens: `HW-053` + `HW-054` (12V PSU + Step-Down to demo real grid-power cut wakeup)
- `+30` tokens: `HW-018` (ToF laser distance to detect ceiling sag / crack widening)
- `+65` tokens: `HW-034` (2.9" E-Paper to retain last hazard report even on dead battery)
- `+200` tokens: `HW-013` (SCD41 CO2 sensor — high-confidence breathing/suffocation detection; `Low` stock: 2)

## Full Catalog

### Categories Overview

| Category | Items | Price Range (Tokens) |
|---|---:|---:|
| [Boards & Microcontrollers (Płytki i mikrokontrolery)](#boards--microcontrollers) | 8 | 25–350 |
| [Communication & GPS (Komunikacja i GPS)](#communication--gps) | 6 | 5–55 |
| [Sensors & Cameras (Czujniki i kamery)](#sensors--cameras) | 33 | 5–200 |
| [Displays & Audio (Wyświetlacze i audio)](#displays--audio) | 11 | 5–70 |
| [Motors & Actuators (Napędy i wykonawcze)](#motors--actuators) | 13 | 5–40 |
| [Power (Zasilanie)](#power) | 14 | 5–35 |
| [Prototyping & Cables (Prototypowanie i kable)](#prototyping--cables) | 17 | 5–25 |

### Boards & Microcontrollers

*Płytki i mikrokontrolery — 8 items*

| Pick | ID | Name | Tokens | Stock | Limit |
|:---:|:---:|---|---:|---:|---:|
| ◆ | `HW-001` | **Zestaw Raspberry Pi 4B 2GB + 32GB microSD + zasilacz + obudowa** | 350 | 7 | 1 |
| ◆ | `HW-002` | **ESP32-S3-DevKit-N8R8 (WiFi + BLE, Waveshare)** | 55 | 8 | 2 |
| ★ | `HW-003` | **ESP32-DevKit (ESP-WROOM-32, 30-pin, CP2102)** | 30 | 12 | 3 |
|  | `HW-004` | STM32 NUCLEO-F446RE (ARM Cortex-M4) | 105 | 4 | 1 |
|  | `HW-005` | Arduino Uno R4 WiFi (ABX00087) | 100 | 2 `Low` | 1 |
| ★ | `HW-006` | **Raspberry Pi Pico W (RP2040 + WiFi)** | 25 | 6 | 2 |
|  | `HW-073` | Arduino Portenta H7 Lite Pro (STM32H747) | 250 | 3 | 1 |
| ◆ | `HW-074` | **DFRobot FireBeetle Board ESP32** | 35 | 1 `Low` | 1 |

### Communication & GPS

*Komunikacja i GPS — 6 items*

| Pick | ID | Name | Tokens | Stock | Limit |
|:---:|:---:|---|---:|---:|---:|
| ★ | `HW-007` | **Moduł LoRa SX1278 433 MHz (zlutowany z anteną i pinami)** | 35 | 16 | 3 |
|  | `HW-008` | Moduł radiowy nRF24L01+ 2,4 GHz (THT) | 10 | 10 | 3 |
| ★ | `HW-009` | **Moduł GPS Ublox NEO-8M z anteną ceramiczną** | 55 | 6 | 1 |
|  | `HW-075` | Moduł Bluetooth HC-06 (UART) | 15 | 1 `Low` | 1 |
|  | `HW-076` | Zestaw nadajnik + odbiornik radiowy 433 MHz | 10 | 1 `Low` | 1 |
|  | `HW-077` | Brelok RFID 13,56 MHz (S303B-BE) | 5 | 10 | 3 |

### Sensors & Cameras

*Czujniki i kamery — 33 items*

| Pick | ID | Name | Tokens | Stock | Limit |
|:---:|:---:|---|---:|---:|---:|
|  | `HW-010` | Kamera Raspberry Pi Camera Module 3 (12 MP, AF) | 120 | 2 `Low` | 1 |
|  | `HW-011` | Kamera ArduCAM 5 MP OV5647 do Raspberry Pi | 20 | 3 | 1 |
| ◆ | `HW-012` | **Kamera M5Stack CamS3 5 MP (ESP32-S3 + WiFi)** | 90 | 2 `Low` | 1 |
| ◆ | `HW-013` | **Czujnik CO2 SCD41 Gravity (400-5000 ppm, I2C)** | 200 | 2 `Low` | 1 |
| ★ | `HW-014` | **Czujnik środowiskowy BME280 (temp., wilg., ciśnienie)** | 30 | 10 | 2 |
| ★ | `HW-015` | **Akcelerometr i żyroskop 6-osiowy MPU-6050** | 15 | 10 | 2 |
| ★ | `HW-016` | **Czujnik dymu i gazów łatwopalnych MQ-2** | 15 | 10 | 2 |
| ★ | `HW-017` | **Czujnik jakości powietrza MQ-135 (NH3, dym, benzen)** | 10 | 21 | 3 |
| ◆ | `HW-018` | **Laserowy czujnik odległości ToF VL53L0X (do 2 m)** | 30 | 6 | 1 |
| ◆ | `HW-019` | **Ultradźwiękowy czujnik odległości HC-SR04 + uchwyt** | 15 | 10 | 2 |
|  | `HW-020` | Czujnik odległości odbiciowy Waveshare 9523 (do 30 mm) | 15 | 4 | 2 |
| ◆ | `HW-021` | **Czujnik ruchu mini PIR HC-SR505** | 10 | 8 | 2 |
|  | `HW-022` | Czujnik ruchu PIR HC-SR501 (z regulacją) | 10 | 3 | 1 |
|  | `HW-023` | Detektor deszczu i śniegu CJMCU-606 | 10 | 8 | 2 |
| ★ | `HW-024` | **Mikrofon analogowy MEMS Fermion (DFRobot SEN0487)** | 15 | 5 | 1 |
|  | `HW-025` | Czujnik dźwięku - mikrofon Iduino ST1146 | 5 | 8 | 2 |
|  | `HW-026` | Czujnik siły nacisku FSR-402 (okrągły 18 mm, do 2 kg) | 55 | 4 | 1 |
|  | `HW-027` | Belka tensometryczna NA1 8 kg (80 N) | 60 | 2 `Low` | 1 |
|  | `HW-028` | Wzmacniacz do belki tensometrycznej HX711 | 10 | 9 | 2 |
| ◆ | `HW-029` | **Czujnik magnetyczny - kontaktron (CMD1423 / moduł)** | 15 | 19 | 3 |
|  | `HW-030` | Czujnik szczelinowy optyczny 10 mm (LM393) | 5 | 15 | 3 |
|  | `HW-031` | Transoptor odbiciowy CNY70 | 5 | 12 | 4 |
| ◆ | `HW-032` | **Wyłącznik krańcowy mini z dźwignią (WK612 / WK320)** | 5 | 17 | 4 |
|  | `HW-033` | Enkoder obrotowy z przyciskiem (KY-040 / Waveshare 9533) | 10 | 20 | 3 |
|  | `HW-078` | Pojemnościowy skaner linii papilarnych Grove | 80 | 3 | 1 |
|  | `HW-079` | Czujnik indukcyjny zbliżeniowy LJ12A3-2-J/DZ | 20 | 4 | 2 |
|  | `HW-080` | Belka tensometryczna NA27 1 kg (10 N) | 25 | 3 | 1 |
|  | `HW-081` | Czujnik gazu Grove (Gas Sensor) | 20 | 3 | 1 |
|  | `HW-082` | Czujnik temperatury i wilgotności Grove (Temp&Humi) | 15 | 2 `Low` | 1 |
|  | `HW-083` | Cyfrowy czujnik temperatury DS18B20 (moduł 1-Wire) | 10 | 2 `Low` | 1 |
|  | `HW-084` | Czujnik wilgotności gleby (moduł) | 10 | 2 `Low` | 1 |
|  | `HW-085` | Czujnik poziomu cieczy (moduł) | 10 | 2 `Low` | 1 |
|  | `HW-086` | Czujnik kąta obrotu Grove Rotary Angle Sensor (P) | 10 | 11 | 2 |

### Displays & Audio

*Wyświetlacze i audio — 11 items*

| Pick | ID | Name | Tokens | Stock | Limit |
|:---:|:---:|---|---:|---:|---:|
| ◆ | `HW-034` | **Wyświetlacz E-Paper E-Ink 2,9" 296x128 px (SPI)** | 65 | 4 | 1 |
|  | `HW-035` | Wyświetlacz graficzny TFT LCD 2,2" 320x240 px (SPI) | 70 | 2 `Low` | 1 |
| ★ | `HW-036` | **Wyświetlacz OLED graficzny 1,3" 128x64 px (I2C)** | 20 | 12 | 2 |
|  | `HW-037` | Wyświetlacz znakowy LCD 2x16 niebieski + konwerter I2C | 25 | 8 | 1 |
| ◆ | `HW-038` | **Wzmacniacz audio stereo PAM8403 (2x3 W, 5V)** | 5 | 12 | 2 |
|  | `HW-039` | Zestaw głośników 5W 8 Ohm (para 2 szt., Waveshare) | 20 | 5 | 1 |
| ◆ | `HW-040` | **Głośnik miniaturowy 0,5W 8 Ohm (24x15 mm lub 40 mm YD36)** | 5 | 22 | 2 |
| ★ | `HW-041` | **Moduł z buzzerem aktywnym z generatorem (5V)** | 5 | 18 | 2 |
| ◆ | `HW-072` | **Listwa LED RGB WS2812 5050 (8 diod, 53 mm)** | 15 | 4 | 1 |
|  | `HW-087` | Wyświetlacz OLED graficzny 0,96" I2C (niebieski) | 15 | 8 | 2 |
|  | `HW-088` | Wyświetlacz znakowy LCD (magazyn BEST) | 15 | 11 | 2 |

### Motors & Actuators

*Napędy i wykonawcze — 13 items*

| Pick | ID | Name | Tokens | Stock | Limit |
|:---:|:---:|---|---:|---:|---:|
|  | `HW-042` | Serwo standard PowerHD HD-3001HB (duży moment) | 40 | 4 | 2 |
|  | `HW-043` | Serwo micro MG-90S (180 st., metalowa przekładnia) | 25 | 12 | 3 |
|  | `HW-044` | Koło 65x26 mm + silnik DC 5V z przekładnią 48:1 | 10 | 12 | 4 |
|  | `HW-045` | Silnik krokowy 28BYJ-48 5V ze sterownikiem ULN2003 | 15 | 12 | 2 |
|  | `HW-046` | Sterownik silników DC dwukanałowy L298N (mostek H) | 10 | 11 | 2 |
| ◆ | `HW-047` | **Moduł przekaźników 2-kanałowy 5V z optoizolacją** | 10 | 12 | 2 |
|  | `HW-048` | Mini silnik wibracyjny 10x3,4 mm (5V) | 5 | 3 | 1 |
|  | `HW-089` | Sterownik silników Grove I2C (TB6612FNG) | 35 | 3 | 1 |
|  | `HW-090` | Serwo micro SG-90 (180 st.) / Feetech FT90R (360 st.) | 15 | 4 | 2 |
|  | `HW-091` | Uchwyt Pan/Tilt do serw micro z miejscem na kamerę | 15 | 4 | 1 |
|  | `HW-092` | Obrotowe kółko podporowe do podwozia robota | 10 | 6 | 2 |
|  | `HW-093` | Zestaw kół zębatych i zębatek (tworzywo) | 20 | 4 | 1 |
|  | `HW-094` | Ogniwo Peltiera TEC1-12706 (12 V / 6 A) | 20 | 3 | 1 |

### Power

*Zasilanie — 14 items*

| Pick | ID | Name | Tokens | Stock | Limit |
|:---:|:---:|---|---:|---:|---:|
| ★ | `HW-049` | **Ogniwo 18650 Li-Ion Akyga 3500 mAh z PCM** | 25 | 10 | 2 |
|  | `HW-050` | Ogniwo 18650 Li-Ion Akyga 2900 mAh z PCM | 20 | 10 | 2 |
| ★ | `HW-051` | **Ładowarka akumulatorów Li-Ion TP4056 1A (microUSB)** | 5 | 22 | 3 |
| ◆ | `HW-052` | **Ogniwo słoneczne 5,5 V (0,7 W / 0,4 W)** | 20 | 12 | 2 |
| ◆ | `HW-053` | **Zasilacz sieciowy 12V / 2,5A (wtyk DC 5,5/2,1 mm)** | 35 | 5 | 1 |
| ◆ | `HW-054` | **Przetwornica Step-Down LM2596 (1,25-37V) z woltomierzem** | 10 | 12 | 2 |
| ★ | `HW-055` | **Przetwornica Step-Up DC-DC 5-28V 2A** | 5 | 12 | 2 |
|  | `HW-056` | Przetwornica Step-Up DC-DC 5-40V 5A | 10 | 5 | 1 |
| ★ | `HW-057` | **Koszyk na 1 akumulator 18650 (z przewodami)** | 5 | 13 | 3 |
|  | `HW-058` | Koszyk na 2 akumulatory 18650 (szeregowy 7,4V) | 5 | 11 | 2 |
|  | `HW-059` | Koszyk na 4 baterie AA (6V) | 5 | 17 | 2 |
|  | `HW-060` | Baterie alkaliczne AA (LR6) Akyga - blister 4 szt. | 5 | 15 | 2 |
|  | `HW-095` | Przetwornica Step-Up 50 W (regulowana 12-35 V) | 25 | 1 `Low` | 1 |
|  | `HW-096` | Koszyk na 2 baterie AA (3 V) | 5 | 4 | 2 |

### Prototyping & Cables

*Prototypowanie i kable — 17 items*

| Pick | ID | Name | Tokens | Stock | Limit |
|:---:|:---:|---|---:|---:|---:|
| ★ | `HW-061` | **Zestaw płytka stykowa 830 + przewody + moduł MB102** | 25 | 12 | 2 |
|  | `HW-062` | Płytka stykowa (bez przewodów) | 15 | 13 | 2 |
|  | `HW-063` | Moduł zasilający MB102 do płytki stykowej (3,3V / 5V) | 10 | 7 | 1 |
| ★ | `HW-064` | **Zestaw przewodów połączeniowych 20 cm (120 szt.: M-M, Ż-Ż, M-Ż)** | 20 | 11 | 1 |
| ★ | `HW-065` | **Konwerter poziomów logicznych 3,3V/5V (4-kan. UART/I2C)** | 5 | 12 | 2 |
|  | `HW-066` | Konwerter poziomów logicznych dwukierunkowy 8-kanałowy | 10 | 4 | 1 |
|  | `HW-067` | Moduł generatora częstotliwości NE555 (regulowany) | 5 | 7 | 2 |
| ◆ | `HW-068` | **Płytka uniwersalna dwustronna do lutowania (mix rozmiarów)** | 5 | 24 | 3 |
| ◆ | `HW-069` | **Przewód USB-A - USB-C (1 m lub 1,8 m)** | 5 | 25 | 3 |
| ◆ | `HW-070` | **Przewód USB-A - microUSB (1 m)** | 5 | 11 | 2 |
|  | `HW-071` | Przewód USB-A - miniUSB (0,3 m) | 5 | 8 | 2 |
|  | `HW-097` | Multiplekser analogowo-cyfrowy 16-kan. 74HC4067 | 10 | 11 | 2 |
|  | `HW-098` | Klawiatura membranowa matrycowa | 10 | 5 | 1 |
|  | `HW-099` | Klawiatura dotykowa / moduł dotykowy 4-przyciskowy TTP224 | 10 | 6 | 2 |
| ◆ | `HW-100` | **Duży przycisk Arcade 6 cm (niebieski)** | 10 | 4 | 2 |
| ◆ | `HW-101` | **Czytnik kart SD (moduł SPI)** | 10 | 2 `Low` | 1 |
|  | `HW-102` | Konwerter USB-UART (FT232RL / PL2303) | 15 | 3 | 1 |

---

**Data & Assets:**
- Spreadsheet: `https://besthackingleague.pl/HWcatalog/productList/HWshop-catalog.xlsx`
- Product photos: `https://besthackingleague.pl/HWcatalog/productPhotos/<ID>.jpg` (fallbacks: `.png`, `.webp`)
