#pragma once                                                                                                                    pragma once

#include <algorithm>
#include <array>
#include <cstdarg>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <type_traits>
#include <utility>

#if defined(PICO_BOARD) || defined(RASPBERRYPI_PICO_W) || \
    __has_include("pico/stdlib.h")
#define BHL_HAS_PICO_SDK 1
#include "hardware/dma.h"
#include "hardware/gpio.h"
#include "hardware/spi.h"
#include "pico/stdlib.h"
#else
#define BHL_HAS_PICO_SDK 0
#endif

namespace bhl {

// Sentinel for optional GPIO pins (e.g. hardware reset or backlight).
inline constexpr uint8_t kNoPin = 0xFFU;

// ============================================================================
// 1. Color & Geometry Primitives (RGB565, Integer-Only for Cortex-M0+)
// ============================================================================
namespace color {

constexpr uint16_t Rgb565(uint8_t r, uint8_t g, uint8_t b) {
    return static_cast<uint16_t>(((static_cast<uint16_t>(r) & 0xF8U) << 8U) |
                                 ((static_cast<uint16_t>(g) & 0xFCU) << 3U) |
                                 (static_cast<uint16_t>(b) >> 3U));
}

inline constexpr uint16_t kBlack = 0x0000U;
inline constexpr uint16_t kWhite = 0xFFFFU;
inline constexpr uint16_t kRed = 0xF800U;
inline constexpr uint16_t kGreen = 0x07E0U;
inline constexpr uint16_t kBlue = 0x001FU;
inline constexpr uint16_t kCyan = 0x07FFU;
inline constexpr uint16_t kMagenta = 0xF81FU;
inline constexpr uint16_t kYellow = 0xFFE0U;
inline constexpr uint16_t kOrange = 0xFD20U;
inline constexpr uint16_t kGray = 0x8410U;
inline constexpr uint16_t kDarkGray = 0x4208U;
inline constexpr uint16_t kDarkBg = 0x0841U;
inline constexpr uint16_t kNavy = 0x000FU;
inline constexpr uint16_t kDarkGreen = 0x03E0U;

}  // namespace color

enum class Rotation : uint8_t {
    kPortrait0 = 0,     // 240x320 (MADCTL: MX | BGR)
    kLandscape90 = 1,   // 320x240 (MADCTL: MV | BGR)
    kPortrait180 = 2,   // 240x320 (MADCTL: MY | BGR)
    kLandscape270 = 3,  // 320x240 (MADCTL: MX | MY | MV | BGR)
};

// ============================================================================
// 2. Hardware Abstraction Layer (HAL) for Raspberry Pi Pico W (RP2040)
// ============================================================================
// DNG-16724 (2.2" 320x240 SPI TFT, ILI9341 controller) <-> Pico W (3.3 V GPIO):
//   - VCC  -> Pin 36 (3V3 OUT, <300 mA total external load per Pico W
//   datasheet)
//   - LED  -> GP13 (Pin 17, backlight control) or Pin 36 (3V3 OUT)
//   - GND  -> Pin 23 / 38 (GND)
//   - MISO -> GP8  (Pin 11, SPI1 RX, optional / unused by write-only driver)
//   - CS   -> GP9  (Pin 12, SPI1 CSn)
//   - SCK  -> GP10 (Pin 14, SPI1 SCK)
//   - MOSI -> GP11 (Pin 15, SPI1 TX)
//   - DC   -> GP12 (Pin 16)
//   - RST  -> GP14 (Pin 19)
// Note: Pico W GPIO23, GPIO24, GPIO25, GPIO29 are reserved for CYW43 wireless.
//
// Any custom HAL for another MCU or host test must provide:
//   bool Init();
//   void Deinit();
//   void SetCs(bool active);
//   void SetDc(bool is_data);
//   void SetReset(bool active);
//   void SetBacklight(bool on);
//   void DelayMs(uint32_t ms) const;
//   void DelayUs(uint32_t us) const;
//   void WriteByte(uint8_t byte);
//   void WriteBytes(const uint8_t* data, size_t len);
//   void WriteRepeat16(uint16_t word, uint32_t count);
//   void WritePixels16(const uint16_t* pixels, uint32_t count);

#if BHL_HAS_PICO_SDK

struct PicoSpiConfig {
    spi_inst_t* spi = spi1;
    uint8_t cs = 9U;
    uint8_t reset = 14U;
    uint8_t dc = 12U;
    uint8_t mosi = 11U;
    uint8_t sck = 10U;
    uint8_t backlight = 13U;
    // ILI9341 datasheet specifies 100 ns min write clock cycle (10 MHz).
    // Most modules also work reliably at 20-31.25 MHz with short leads.
    uint32_t baudrate_hz = 10'000'000U;
    bool use_dma = true;

    static PicoSpiConfig Default() { return PicoSpiConfig{}; }
};

class PicoSpiHal {
  public:
    explicit PicoSpiHal(const PicoSpiConfig& config = PicoSpiConfig::Default())
        : config_(config) {}

    ~PicoSpiHal() { Deinit(); }

    PicoSpiHal(const PicoSpiHal&) = delete;
    PicoSpiHal& operator=(const PicoSpiHal&) = delete;

    PicoSpiHal(PicoSpiHal&& other) noexcept
        : config_(other.config_),
          dma_chan_(other.dma_chan_),
          spi_bits_(other.spi_bits_),
          dma_fill_word_(other.dma_fill_word_),
          dma_busy_(false),
          initialized_(other.initialized_) {
        other.WaitAsync();
        other.dma_chan_ = -1;
        other.initialized_ = false;
    }

    PicoSpiHal& operator=(PicoSpiHal&& other) noexcept {
        if (this != &other) {
            Deinit();
            other.WaitAsync();
            config_ = other.config_;
            dma_chan_ = other.dma_chan_;
            spi_bits_ = other.spi_bits_;
            dma_fill_word_ = other.dma_fill_word_;
            dma_busy_ = false;
            initialized_ = other.initialized_;
            other.dma_chan_ = -1;
            other.initialized_ = false;
        }
        return *this;
    }

    static constexpr bool IsValidUserGpio(uint8_t pin) {
        return (pin <= 22U) || (pin >= 26U && pin <= 28U);
    }

    static bool IsValidSpiSckPin(const spi_inst_t* spi, uint8_t pin) {
        if (spi == spi0) {
            return pin == 2U || pin == 6U || pin == 18U;
        }
        if (spi == spi1) {
            return pin == 10U || pin == 14U || pin == 26U;
        }
        return false;
    }

    static bool IsValidSpiMosiPin(const spi_inst_t* spi, uint8_t pin) {
        if (spi == spi0) {
            return pin == 3U || pin == 7U || pin == 19U;
        }
        if (spi == spi1) {
            return pin == 11U || pin == 15U || pin == 27U;
        }
        return false;
    }

    bool Init() {
        if (initialized_) {
            return true;
        }
        if ((config_.spi != spi0 && config_.spi != spi1) ||
            config_.baudrate_hz == 0U || !IsValidUserGpio(config_.cs) ||
            !IsValidUserGpio(config_.dc) ||
            !IsValidSpiMosiPin(config_.spi, config_.mosi) ||
            !IsValidSpiSckPin(config_.spi, config_.sck)) {
            return false;
        }
        if (config_.reset != kNoPin && !IsValidUserGpio(config_.reset)) {
            return false;
        }
        if (config_.backlight != kNoPin &&
            !IsValidUserGpio(config_.backlight)) {
            return false;
        }

        // Ensure no two configured GPIO pins collide.
        const std::array<uint8_t, 6> kPins = {
            config_.cs,  config_.dc,    config_.mosi,
            config_.sck, config_.reset, config_.backlight,
        };
        for (size_t i = 0; i < kPins.size(); ++i) {
            if (kPins[i] == kNoPin) {
                continue;
            }
            for (size_t j = i + 1U; j < kPins.size(); ++j) {
                if (kPins[i] == kPins[j]) {
                    return false;
                }
            }
        }

        spi_init(config_.spi, config_.baudrate_hz);
        spi_set_format(config_.spi, 8U, SPI_CPOL_0, SPI_CPHA_0, SPI_MSB_FIRST);
        spi_bits_ = 8U;

        gpio_set_function(config_.sck, GPIO_FUNC_SPI);
        gpio_set_function(config_.mosi, GPIO_FUNC_SPI);

        InitOutputPin(config_.cs, true);
        InitOutputPin(config_.dc, false);
        if (config_.reset != kNoPin) {
            InitOutputPin(config_.reset, true);
        }
        if (config_.backlight != kNoPin) {
            InitOutputPin(config_.backlight, false);
            gpio_set_drive_strength(config_.backlight,
                                    GPIO_DRIVE_STRENGTH_12MA);
        }

        if (config_.use_dma) {
            dma_chan_ = dma_claim_unused_channel(false);
        }

        initialized_ = true;
        return true;
    }

    void Deinit() {
        if (!initialized_) {
            return;
        }
        if (dma_chan_ >= 0) {
            const uint kCh = static_cast<uint>(dma_chan_);
            dma_channel_abort(kCh);
            dma_channel_unclaim(kCh);
            dma_chan_ = -1;
            dma_busy_ = false;
        }
        WaitSpiIdle();
        spi_deinit(config_.spi);
        initialized_ = false;
    }

    void SetCs(bool active) const { gpio_put(config_.cs, !active); }

    void SetDc(bool is_data) const { gpio_put(config_.dc, is_data); }

    void SetReset(bool active) const {
        if (config_.reset != kNoPin) {
            gpio_put(config_.reset, !active);
        }
    }

    void SetBacklight(bool on) const {
        if (config_.backlight != kNoPin) {
            gpio_put(config_.backlight, on);
        }
    }

    void DelayMs(uint32_t ms) const { sleep_ms(ms); }

    void DelayUs(uint32_t us) const { sleep_us(us); }

    void WriteByte(uint8_t byte) {
        WaitAsync();
        SetSpiBits(8U);
        spi_hw_t* hw = spi_get_hw(config_.spi);
        while ((hw->sr & SPI_SSPSR_TNF_BITS) == 0U) {
            tight_loop_contents();
        }
        hw->dr = byte;
        WaitSpiIdle();
    }

    void WriteBytes(const uint8_t* data, size_t len) {
        if (len == 0U || data == nullptr) {
            return;
        }
        WaitAsync();
        SetSpiBits(8U);
        spi_hw_t* hw = spi_get_hw(config_.spi);
        for (size_t i = 0; i < len; ++i) {
            while ((hw->sr & SPI_SSPSR_TNF_BITS) == 0U) {
                tight_loop_contents();
            }
            hw->dr = data[i];
        }
        WaitSpiIdle();
    }

    void WriteRepeat16(uint16_t word, uint32_t count) {
        if (count == 0U) {
            return;
        }
        WaitAsync();
        SetSpiBits(16U);
        spi_hw_t* hw = spi_get_hw(config_.spi);

        if (dma_chan_ >= 0 && count >= kDmaThreshold) {
            dma_fill_word_ = word;
            StartDma16(&dma_fill_word_, count, false);
            dma_channel_wait_for_finish_blocking(static_cast<uint>(dma_chan_));
        } else {
            for (uint32_t i = 0; i < count; ++i) {
                while ((hw->sr & SPI_SSPSR_TNF_BITS) == 0U) {
                    tight_loop_contents();
                }
                hw->dr = word;
            }
        }
        WaitSpiIdle();
    }

    void WritePixels16(const uint16_t* pixels, uint32_t count) {
        if (count == 0U || pixels == nullptr) {
            return;
        }
        WaitAsync();
        SetSpiBits(16U);
        spi_hw_t* hw = spi_get_hw(config_.spi);

        if (dma_chan_ >= 0 && count >= kDmaThreshold) {
            StartDma16(pixels, count, true);
            dma_channel_wait_for_finish_blocking(static_cast<uint>(dma_chan_));
        } else {
            for (uint32_t i = 0; i < count; ++i) {
                while ((hw->sr & SPI_SSPSR_TNF_BITS) == 0U) {
                    tight_loop_contents();
                }
                hw->dr = pixels[i];
            }
        }
        WaitSpiIdle();
    }

    void WritePixels16Async(const uint16_t* pixels, uint32_t count) {
        if (count == 0U || pixels == nullptr) {
            return;
        }
        WaitAsync();
        if (dma_chan_ >= 0 && count >= kDmaThreshold) {
            SetSpiBits(16U);
            StartDma16(pixels, count, true);
            dma_busy_ = true;
            return;
        }
        WritePixels16(pixels, count);
    }

    void WaitAsync() {
        if (!dma_busy_) {
            return;
        }
        if (dma_chan_ >= 0) {
            dma_channel_wait_for_finish_blocking(static_cast<uint>(dma_chan_));
        }
        WaitSpiIdle();
        dma_busy_ = false;
    }

    uint32_t ActualBaudrateHz() const { return spi_get_baudrate(config_.spi); }

    bool HasDma() const { return dma_chan_ >= 0; }

  private:
    static constexpr uint32_t kDmaThreshold = 16U;

    PicoSpiConfig config_{};
    int dma_chan_ = -1;
    uint8_t spi_bits_ = 8U;
    uint16_t dma_fill_word_ = 0U;
    bool dma_busy_ = false;
    bool initialized_ = false;

    static void InitOutputPin(uint8_t pin, bool initial_high) {
        gpio_init(pin);
        gpio_set_dir(pin, true);
        gpio_put(pin, initial_high);
    }

    void WaitSpiIdle() const {
        spi_hw_t* hw = spi_get_hw(config_.spi);
        while ((hw->sr & SPI_SSPSR_BSY_BITS) != 0U) {
            tight_loop_contents();
        }
        while ((hw->sr & SPI_SSPSR_RNE_BITS) != 0U) {
            (void)hw->dr;
        }
    }

    void SetSpiBits(uint8_t bits) {
        if (spi_bits_ == bits) {
            return;
        }
        WaitSpiIdle();
        spi_set_format(config_.spi, bits, SPI_CPOL_0, SPI_CPHA_0,
                       SPI_MSB_FIRST);
        spi_bits_ = bits;
    }

    void StartDma16(const uint16_t* src, uint32_t count, bool incr_read) const {
        const uint kCh = static_cast<uint>(dma_chan_);
        dma_channel_config cfg = dma_channel_get_default_config(kCh);
        channel_config_set_transfer_data_size(&cfg, DMA_SIZE_16);
        channel_config_set_dreq(&cfg, spi_get_dreq(config_.spi, true));
        channel_config_set_read_increment(&cfg, incr_read);
        channel_config_set_write_increment(&cfg, false);

        dma_channel_configure(kCh, &cfg, &spi_get_hw(config_.spi)->dr, src,
                              dma_encode_transfer_count(count), true);
    }
};

#endif  // BHL_HAS_PICO_SDK

// ============================================================================
// 3. Compact 5x7 ASCII Font (0x20..0x7E, 475 bytes in Flash)
// ============================================================================
namespace detail {

// Column-major 5x7 bitmap: bit 0 = top pixel, bit 6 = bottom pixel.
inline constexpr std::array<std::array<uint8_t, 5>, 95> kFont5x7 = {{
    {{0x00, 0x00, 0x00, 0x00, 0x00}},  // ' '
    {{0x00, 0x00, 0x5F, 0x00, 0x00}},  // '!'
    {{0x00, 0x07, 0x00, 0x07, 0x00}},  // '"'
    {{0x14, 0x7F, 0x14, 0x7F, 0x14}},  // '#'
    {{0x24, 0x2A, 0x7F, 0x2A, 0x12}},  // '$'
    {{0x23, 0x13, 0x08, 0x64, 0x62}},  // '%'
    {{0x36, 0x49, 0x55, 0x22, 0x50}},  // '&'
    {{0x00, 0x05, 0x03, 0x00, 0x00}},  // '\''
    {{0x00, 0x1C, 0x22, 0x41, 0x00}},  // '('
    {{0x00, 0x41, 0x22, 0x1C, 0x00}},  // ')'
    {{0x14, 0x08, 0x3E, 0x08, 0x14}},  // '*'
    {{0x08, 0x08, 0x3E, 0x08, 0x08}},  // '+'
    {{0x00, 0x50, 0x30, 0x00, 0x00}},  // ','
    {{0x08, 0x08, 0x08, 0x08, 0x08}},  // '-'
    {{0x00, 0x60, 0x60, 0x00, 0x00}},  // '.'
    {{0x20, 0x10, 0x08, 0x04, 0x02}},  // '/'
    {{0x3E, 0x51, 0x49, 0x45, 0x3E}},  // '0'
    {{0x00, 0x42, 0x7F, 0x40, 0x00}},  // '1'
    {{0x42, 0x61, 0x51, 0x49, 0x46}},  // '2'
    {{0x21, 0x41, 0x45, 0x4B, 0x31}},  // '3'
    {{0x18, 0x14, 0x12, 0x7F, 0x10}},  // '4'
    {{0x27, 0x45, 0x45, 0x45, 0x39}},  // '5'
    {{0x3C, 0x4A, 0x49, 0x49, 0x30}},  // '6'
    {{0x01, 0x71, 0x09, 0x05, 0x03}},  // '7'
    {{0x36, 0x49, 0x49, 0x49, 0x36}},  // '8'
    {{0x06, 0x49, 0x49, 0x29, 0x1E}},  // '9'
    {{0x00, 0x36, 0x36, 0x00, 0x00}},  // ':'
    {{0x00, 0x56, 0x36, 0x00, 0x00}},  // ';'
    {{0x08, 0x14, 0x22, 0x41, 0x00}},  // '<'
    {{0x14, 0x14, 0x14, 0x14, 0x14}},  // '='
    {{0x00, 0x41, 0x22, 0x14, 0x08}},  // '>'
    {{0x02, 0x01, 0x51, 0x09, 0x06}},  // '?'
    {{0x32, 0x49, 0x79, 0x41, 0x3E}},  // '@'
    {{0x7E, 0x11, 0x11, 0x11, 0x7E}},  // 'A'
    {{0x7F, 0x49, 0x49, 0x49, 0x36}},  // 'B'
    {{0x3E, 0x41, 0x41, 0x41, 0x22}},  // 'C'
    {{0x7F, 0x41, 0x41, 0x22, 0x1C}},  // 'D'
    {{0x7F, 0x49, 0x49, 0x49, 0x41}},  // 'E'
    {{0x7F, 0x09, 0x09, 0x09, 0x01}},  // 'F'
    {{0x3E, 0x41, 0x49, 0x49, 0x7A}},  // 'G'
    {{0x7F, 0x08, 0x08, 0x08, 0x7F}},  // 'H'
    {{0x00, 0x41, 0x7F, 0x41, 0x00}},  // 'I'
    {{0x20, 0x40, 0x41, 0x3F, 0x01}},  // 'J'
    {{0x7F, 0x08, 0x14, 0x22, 0x41}},  // 'K'
    {{0x7F, 0x40, 0x40, 0x40, 0x40}},  // 'L'
    {{0x7F, 0x02, 0x0C, 0x02, 0x7F}},  // 'M'
    {{0x7F, 0x04, 0x08, 0x10, 0x7F}},  // 'N'
    {{0x3E, 0x41, 0x41, 0x41, 0x3E}},  // 'O'
    {{0x7F, 0x09, 0x09, 0x09, 0x06}},  // 'P'
    {{0x3E, 0x41, 0x51, 0x21, 0x5E}},  // 'Q'
    {{0x7F, 0x09, 0x19, 0x29, 0x46}},  // 'R'
    {{0x46, 0x49, 0x49, 0x49, 0x31}},  // 'S'
    {{0x01, 0x01, 0x7F, 0x01, 0x01}},  // 'T'
    {{0x3F, 0x40, 0x40, 0x40, 0x3F}},  // 'U'
    {{0x1F, 0x20, 0x40, 0x20, 0x1F}},  // 'V'
    {{0x3F, 0x40, 0x38, 0x40, 0x3F}},  // 'W'
    {{0x63, 0x14, 0x08, 0x14, 0x63}},  // 'X'
    {{0x07, 0x08, 0x70, 0x08, 0x07}},  // 'Y'
    {{0x61, 0x51, 0x49, 0x45, 0x43}},  // 'Z'
    {{0x00, 0x7F, 0x41, 0x41, 0x00}},  // '['
    {{0x02, 0x04, 0x08, 0x10, 0x20}},  // '\\'
    {{0x00, 0x41, 0x41, 0x7F, 0x00}},  // ']'
    {{0x04, 0x02, 0x01, 0x02, 0x04}},  // '^'
    {{0x40, 0x40, 0x40, 0x40, 0x40}},  // '_'
    {{0x00, 0x01, 0x02, 0x04, 0x00}},  // '`'
    {{0x20, 0x54, 0x54, 0x54, 0x78}},  // 'a'
    {{0x7F, 0x48, 0x44, 0x44, 0x38}},  // 'b'
    {{0x38, 0x44, 0x44, 0x44, 0x20}},  // 'c'
    {{0x38, 0x44, 0x44, 0x48, 0x7F}},  // 'd'
    {{0x38, 0x54, 0x54, 0x54, 0x18}},  // 'e'
    {{0x08, 0x7E, 0x09, 0x01, 0x02}},  // 'f'
    {{0x0C, 0x52, 0x52, 0x52, 0x3E}},  // 'g'
    {{0x7F, 0x08, 0x04, 0x04, 0x78}},  // 'h'
    {{0x00, 0x44, 0x7D, 0x40, 0x00}},  // 'i'
    {{0x20, 0x40, 0x44, 0x3D, 0x00}},  // 'j'
    {{0x7F, 0x10, 0x28, 0x44, 0x00}},  // 'k'
    {{0x00, 0x41, 0x7F, 0x40, 0x00}},  // 'l'
    {{0x7C, 0x04, 0x18, 0x04, 0x78}},  // 'm'
    {{0x7C, 0x08, 0x04, 0x04, 0x78}},  // 'n'
    {{0x38, 0x44, 0x44, 0x44, 0x38}},  // 'o'
    {{0x7C, 0x14, 0x14, 0x14, 0x08}},  // 'p'
    {{0x08, 0x14, 0x14, 0x18, 0x7C}},  // 'q'
    {{0x7C, 0x08, 0x04, 0x04, 0x08}},  // 'r'
    {{0x48, 0x54, 0x54, 0x54, 0x20}},  // 's'
    {{0x04, 0x3F, 0x44, 0x40, 0x20}},  // 't'
    {{0x3C, 0x40, 0x40, 0x20, 0x7C}},  // 'u'
    {{0x1C, 0x20, 0x40, 0x20, 0x1C}},  // 'v'
    {{0x3C, 0x40, 0x30, 0x40, 0x3C}},  // 'w'
    {{0x44, 0x28, 0x10, 0x28, 0x44}},  // 'x'
    {{0x0C, 0x50, 0x50, 0x50, 0x3C}},  // 'y'
    {{0x44, 0x64, 0x54, 0x4C, 0x44}},  // 'z'
    {{0x00, 0x08, 0x36, 0x41, 0x00}},  // '{'
    {{0x00, 0x00, 0x7F, 0x00, 0x00}},  // '|'
    {{0x00, 0x41, 0x36, 0x08, 0x00}},  // '}'
    {{0x10, 0x08, 0x08, 0x10, 0x08}},  // '~'
}};

}  // namespace detail

namespace detail {

template <typename Hal, typename = void>
struct HasAsyncSpi : std::false_type {};

template <typename Hal>
struct HasAsyncSpi<
    Hal, std::void_t<decltype(std::declval<Hal&>().WritePixels16Async(
                         static_cast<const uint16_t*>(nullptr), uint32_t{0U})),
                     decltype(std::declval<Hal&>().WaitAsync())>>
    : std::true_type {};

}  // namespace detail

// ============================================================================
// 4. DNG-16724 / ILI9341 Display Driver (Zero-Heap, Zero-Float, HAL-Backed)
// ============================================================================
template <typename Hal>
class Dng16724 {
  public:
    static constexpr uint16_t kNativeWidth = 240U;
    static constexpr uint16_t kNativeHeight = 320U;

    Dng16724() = default;

    explicit Dng16724(Hal hal) : hal_(std::move(hal)) {}

    template <typename Config>
    explicit Dng16724(const Config& config) : hal_(config) {}

    bool Init(Rotation rotation = Rotation::kLandscape90) {
        if (!hal_.Init()) {
            return false;
        }

        // ILI9341 datasheet: RESX low >= 10 us, wait up to 120 ms for reset.
        hal_.SetReset(false);
        hal_.DelayMs(5U);
        hal_.SetReset(true);
        hal_.DelayUs(20U);
        hal_.SetReset(false);
        hal_.DelayMs(120U);

        // Software reset + wait 120 ms per datasheet before commands.
        WriteCommand(kCmdSwReset);
        hal_.DelayMs(120U);

        RunPackedInit();
        SetRotation(rotation);

        // Sleep Out requires 120 ms wait before Display On / GRAM writes.
        WriteCommand(kCmdSleepOut);
        hal_.DelayMs(120U);
        WriteCommand(kCmdDispOn);
        hal_.DelayMs(20U);

        hal_.SetBacklight(true);
        return true;
    }

    void Deinit() {
        Flush();
        hal_.Deinit();
    }

    uint16_t Width() const { return width_; }
    uint16_t Height() const { return height_; }
    Rotation GetRotation() const { return rotation_; }
    Hal& GetHal() { return hal_; }
    const Hal& GetHal() const { return hal_; }

    void SetRotation(Rotation rotation) {
        rotation_ = rotation;
        uint8_t madctl = 0x28U;
        switch (rotation) {
            case Rotation::kPortrait0:
                madctl = 0x48U;  // MX | BGR
                width_ = kNativeWidth;
                height_ = kNativeHeight;
                break;
            case Rotation::kLandscape90:
                madctl = 0x28U;  // MV | BGR
                width_ = kNativeHeight;
                height_ = kNativeWidth;
                break;
            case Rotation::kPortrait180:
                madctl = 0x88U;  // MY | BGR
                width_ = kNativeWidth;
                height_ = kNativeHeight;
                break;
            case Rotation::kLandscape270:
                madctl = 0xE8U;  // MX | MY | MV | BGR
                width_ = kNativeHeight;
                height_ = kNativeWidth;
                break;
        }
        WriteCommandData(kCmdMadctl, &madctl, 1U);
    }

    void SetBacklight(bool on) { hal_.SetBacklight(on); }

    void SetDisplayOn(bool on) {
        WriteCommand(on ? kCmdDispOn : kCmdDispOff);
        hal_.SetBacklight(on);
    }

    void SetSleep(bool sleep) {
        if (sleep) {
            hal_.SetBacklight(false);
            WriteCommand(kCmdDispOff);
            WriteCommand(kCmdSleepIn);
            hal_.DelayMs(5U);
        } else {
            WriteCommand(kCmdSleepOut);
            hal_.DelayMs(120U);
            WriteCommand(kCmdDispOn);
            hal_.DelayMs(20U);
            hal_.SetBacklight(true);
        }
    }

    void SetInverted(bool invert) {
        WriteCommand(invert ? kCmdInvOn : kCmdInvOff);
    }

    void SetIdleMode(bool idle) {
        WriteCommand(idle ? kCmdIdleOn : kCmdIdleOff);
    }

    void Clear(uint16_t color = color::kBlack) {
        FillRect(0, 0, static_cast<int16_t>(width_),
                 static_cast<int16_t>(height_), color);
    }

    void DrawPixel(int16_t x, int16_t y, uint16_t color) {
        if (x < 0 || y < 0 || x >= static_cast<int16_t>(width_) ||
            y >= static_cast<int16_t>(height_)) {
            return;
        }
        const uint16_t kUx = static_cast<uint16_t>(x);
        const uint16_t kUy = static_cast<uint16_t>(y);
        SetAddrWindow(kUx, kUy, kUx, kUy);
        BeginData();
        hal_.WriteRepeat16(color, 1U);
        EndTransfer();
    }

    void DrawHLine(int16_t x, int16_t y, int16_t w, uint16_t color) {
        FillRect(x, y, w, 1, color);
    }

    void DrawVLine(int16_t x, int16_t y, int16_t h, uint16_t color) {
        FillRect(x, y, 1, h, color);
    }

    void FillRect(int16_t x, int16_t y, int16_t w, int16_t h, uint16_t color) {
        if (w <= 0 || h <= 0) {
            return;
        }
        const int32_t kX0 = std::max<int32_t>(0, x);
        const int32_t kY0 = std::max<int32_t>(0, y);
        const int32_t kX1 =
            std::min<int32_t>(width_, static_cast<int32_t>(x) + w);
        const int32_t kY1 =
            std::min<int32_t>(height_, static_cast<int32_t>(y) + h);
        if (kX0 >= kX1 || kY0 >= kY1) {
            return;
        }

        SetAddrWindow(static_cast<uint16_t>(kX0), static_cast<uint16_t>(kY0),
                      static_cast<uint16_t>(kX1 - 1),
                      static_cast<uint16_t>(kY1 - 1));
        const uint32_t kPixels =
            static_cast<uint32_t>(kX1 - kX0) * static_cast<uint32_t>(kY1 - kY0);
        BeginData();
        hal_.WriteRepeat16(color, kPixels);
        EndTransfer();
    }

    void DrawRect(int16_t x, int16_t y, int16_t w, int16_t h, uint16_t color,
                  uint8_t thickness = 1U) {
        if (w <= 0 || h <= 0 || thickness == 0U) {
            return;
        }
        const int16_t kT = static_cast<int16_t>(thickness);
        if (kT * 2 >= w || kT * 2 >= h) {
            FillRect(x, y, w, h, color);
            return;
        }
        FillRect(x, y, w, kT, color);
        FillRect(x, static_cast<int16_t>(y + h - kT), w, kT, color);
        FillRect(x, static_cast<int16_t>(y + kT), kT,
                 static_cast<int16_t>(h - 2 * kT), color);
        FillRect(static_cast<int16_t>(x + w - kT), static_cast<int16_t>(y + kT),
                 kT, static_cast<int16_t>(h - 2 * kT), color);
    }

    void DrawLine(int16_t x0, int16_t y0, int16_t x1, int16_t y1,
                  uint16_t color, uint8_t thickness = 1U) {
        if (thickness == 0U) {
            return;
        }
        const int16_t kT = static_cast<int16_t>(thickness);
        if (y0 == y1) {
            const int32_t kStartX = std::max<int32_t>(0, std::min(x0, x1));
            const int32_t kEndX = std::min<int32_t>(
                static_cast<int32_t>(width_) - 1, std::max(x0, x1));
            if (kStartX <= kEndX) {
                FillRect(static_cast<int16_t>(kStartX), y0,
                         static_cast<int16_t>(kEndX - kStartX + 1), kT, color);
            }
            return;
        }
        if (x0 == x1) {
            const int32_t kStartY = std::max<int32_t>(0, std::min(y0, y1));
            const int32_t kEndY = std::min<int32_t>(
                static_cast<int32_t>(height_) - 1, std::max(y0, y1));
            if (kStartY <= kEndY) {
                FillRect(x0, static_cast<int16_t>(kStartY), kT,
                         static_cast<int16_t>(kEndY - kStartY + 1), color);
            }
            return;
        }

        int32_t dx = (x1 > x0) ? (x1 - x0) : (x0 - x1);
        const int32_t kSx = (x0 < x1) ? 1 : -1;
        int32_t dy = (y1 > y0) ? -(y1 - y0) : -(y0 - y1);
        const int32_t kSy = (y0 < y1) ? 1 : -1;
        int32_t err = dx + dy;

        while (true) {
            if (thickness == 1U) {
                DrawPixel(x0, y0, color);
            } else {
                FillRect(x0, y0, kT, kT, color);
            }
            if (x0 == x1 && y0 == y1) {
                break;
            }
            const int32_t kE2 = 2 * err;
            if (kE2 >= dy) {
                err += dy;
                x0 = static_cast<int16_t>(x0 + kSx);
            }
            if (kE2 <= dx) {
                err += dx;
                y0 = static_cast<int16_t>(y0 + kSy);
            }
        }
    }

    void DrawCircle(int16_t cx, int16_t cy, int16_t r, uint16_t color) {
        if (r < 0) {
            return;
        }
        if (r == 0) {
            DrawPixel(cx, cy, color);
            return;
        }
        int32_t x = r;
        int32_t y = 0;
        int32_t err = 1 - x;

        while (x >= y) {
            DrawPixel(static_cast<int16_t>(cx + x),
                      static_cast<int16_t>(cy + y), color);
            DrawPixel(static_cast<int16_t>(cx + y),
                      static_cast<int16_t>(cy + x), color);
            DrawPixel(static_cast<int16_t>(cx - y),
                      static_cast<int16_t>(cy + x), color);
            DrawPixel(static_cast<int16_t>(cx - x),
                      static_cast<int16_t>(cy + y), color);
            DrawPixel(static_cast<int16_t>(cx - x),
                      static_cast<int16_t>(cy - y), color);
            DrawPixel(static_cast<int16_t>(cx - y),
                      static_cast<int16_t>(cy - x), color);
            DrawPixel(static_cast<int16_t>(cx + y),
                      static_cast<int16_t>(cy - x), color);
            DrawPixel(static_cast<int16_t>(cx + x),
                      static_cast<int16_t>(cy - y), color);
            ++y;
            if (err < 0) {
                err += 2 * y + 1;
            } else {
                --x;
                err += 2 * (y - x) + 1;
            }
        }
    }

    void FillCircle(int16_t cx, int16_t cy, int16_t r, uint16_t color) {
        if (r < 0) {
            return;
        }
        if (r == 0) {
            DrawPixel(cx, cy, color);
            return;
        }
        DrawHLine(static_cast<int16_t>(cx - r), cy,
                  static_cast<int16_t>(2 * r + 1), color);

        int32_t x = r;
        int32_t y = 0;
        int32_t err = 1 - x;

        while (x > y) {
            ++y;
            if (err < 0) {
                err += 2 * y + 1;
            } else {
                if (x >= y) {
                    const int16_t kW = static_cast<int16_t>(2 * (y - 1) + 1);
                    DrawHLine(static_cast<int16_t>(cx - (y - 1)),
                              static_cast<int16_t>(cy + x), kW, color);
                    DrawHLine(static_cast<int16_t>(cx - (y - 1)),
                              static_cast<int16_t>(cy - x), kW, color);
                }
                --x;
                err += 2 * (y - x) + 1;
            }
            if (x >= y) {
                const int16_t kW = static_cast<int16_t>(2 * x + 1);
                DrawHLine(static_cast<int16_t>(cx - x),
                          static_cast<int16_t>(cy + y), kW, color);
                DrawHLine(static_cast<int16_t>(cx - x),
                          static_cast<int16_t>(cy - y), kW, color);
            }
        }
    }

    void Flush() {
        if (!async_transfer_) {
            return;
        }
        if constexpr (detail::HasAsyncSpi<Hal>::value) {
            hal_.WaitAsync();
        }
        EndTransfer();
        async_transfer_ = false;
    }

    void DrawBitmapAsync(int16_t x, int16_t y, int16_t w, int16_t h,
                         const uint16_t* rgb565) {
        if (rgb565 == nullptr || w <= 0 || h <= 0) {
            return;
        }
        if constexpr (!detail::HasAsyncSpi<Hal>::value) {
            DrawBitmap(x, y, w, h, rgb565);
            return;
        } else {
            Flush();
            const int32_t kX0 = std::max<int32_t>(0, x);
            const int32_t kY0 = std::max<int32_t>(0, y);
            const int32_t kX1 =
                std::min<int32_t>(width_, static_cast<int32_t>(x) + w);
            const int32_t kY1 =
                std::min<int32_t>(height_, static_cast<int32_t>(y) + h);
            if (kX0 >= kX1 || kY0 >= kY1) {
                return;
            }
            if (kX0 == x && kX1 == static_cast<int32_t>(x) + w) {
                SetAddrWindow(static_cast<uint16_t>(kX0),
                              static_cast<uint16_t>(kY0),
                              static_cast<uint16_t>(kX1 - 1),
                              static_cast<uint16_t>(kY1 - 1));
                BeginData();
                const uint32_t kOffset =
                    static_cast<uint32_t>(kY0 - y) * static_cast<uint32_t>(w);
                const uint32_t kPixels =
                    static_cast<uint32_t>(kY1 - kY0) * static_cast<uint32_t>(w);
                hal_.WritePixels16Async(rgb565 + kOffset, kPixels);
                async_transfer_ = true;
            } else {
                DrawBitmap(x, y, w, h, rgb565);
            }
        }
    }

    void DrawBitmap(int16_t x, int16_t y, int16_t w, int16_t h,
                    const uint16_t* rgb565) {
        Flush();
        if (rgb565 == nullptr || w <= 0 || h <= 0) {
            return;
        }
        const int32_t kX0 = std::max<int32_t>(0, x);
        const int32_t kY0 = std::max<int32_t>(0, y);
        const int32_t kX1 =
            std::min<int32_t>(width_, static_cast<int32_t>(x) + w);
        const int32_t kY1 =
            std::min<int32_t>(height_, static_cast<int32_t>(y) + h);
        if (kX0 >= kX1 || kY0 >= kY1) {
            return;
        }

        SetAddrWindow(static_cast<uint16_t>(kX0), static_cast<uint16_t>(kY0),
                      static_cast<uint16_t>(kX1 - 1),
                      static_cast<uint16_t>(kY1 - 1));
        BeginData();
        if (kX0 == x && kX1 == static_cast<int32_t>(x) + w) {
            const uint32_t kOffset =
                static_cast<uint32_t>(kY0 - y) * static_cast<uint32_t>(w);
            const uint32_t kPixels =
                static_cast<uint32_t>(kY1 - kY0) * static_cast<uint32_t>(w);
            hal_.WritePixels16(rgb565 + kOffset, kPixels);
        } else {
            const uint32_t kRowPixels = static_cast<uint32_t>(kX1 - kX0);
            const int32_t kLeftSkip = kX0 - x;
            for (int32_t row = kY0; row < kY1; ++row) {
                const uint32_t kOffset =
                    static_cast<uint32_t>(row - y) * static_cast<uint32_t>(w) +
                    static_cast<uint32_t>(kLeftSkip);
                hal_.WritePixels16(rgb565 + kOffset, kRowPixels);
            }
        }
        EndTransfer();
    }

    void DrawChar(int16_t x, int16_t y, char ch, uint16_t fg,
                  uint16_t bg = color::kBlack, uint8_t scale = 2U) {
        if (scale == 0U) {
            return;
        }
        const int16_t kCharW = static_cast<int16_t>(6 * scale);
        const int16_t kCharH = static_cast<int16_t>(7 * scale);
        if (x + kCharW <= 0 || y + kCharH <= 0 ||
            x >= static_cast<int16_t>(width_) ||
            y >= static_cast<int16_t>(height_)) {
            return;
        }

        const uint8_t kCode = static_cast<uint8_t>(ch);
        const uint8_t kIdx = (kCode >= 0x20U && kCode <= 0x7EU)
                                 ? static_cast<uint8_t>(kCode - 0x20U)
                                 : static_cast<uint8_t>('?' - 0x20U);
        const auto& kGlyph = detail::kFont5x7[kIdx];

        // Fast single-transaction scanline stream for unclipped scale 1..4.
        if (scale <= kMaxFastTextScale && x >= 0 && y >= 0 &&
            x + kCharW <= static_cast<int16_t>(width_) &&
            y + kCharH <= static_cast<int16_t>(height_)) {
            SetAddrWindow(static_cast<uint16_t>(x), static_cast<uint16_t>(y),
                          static_cast<uint16_t>(x + kCharW - 1),
                          static_cast<uint16_t>(y + kCharH - 1));

            std::array<uint16_t, 6U * kMaxFastTextScale> row_buf{};
            BeginData();
            for (uint8_t row = 0; row < 7U; ++row) {
                size_t pos = 0U;
                for (uint8_t col = 0; col < 5U; ++col) {
                    const uint16_t kPx =
                        ((kGlyph[col] >> row) & 0x01U) != 0U ? fg : bg;
                    for (uint8_t sx = 0; sx < scale; ++sx) {
                        row_buf[pos++] = kPx;
                    }
                }
                for (uint8_t sx = 0; sx < scale; ++sx) {
                    row_buf[pos++] = bg;
                }
                for (uint8_t sy = 0; sy < scale; ++sy) {
                    hal_.WritePixels16(row_buf.data(),
                                       static_cast<uint32_t>(kCharW));
                }
            }
            EndTransfer();
            return;
        }

        // Clipped or large-scale fallback.
        const int16_t kS = static_cast<int16_t>(scale);
        for (uint8_t col = 0; col < 5U; ++col) {
            const uint8_t kBits = kGlyph[col];
            for (uint8_t row = 0; row < 7U; ++row) {
                const uint16_t kPx = ((kBits >> row) & 0x01U) != 0U ? fg : bg;
                FillRect(static_cast<int16_t>(x + col * kS),
                         static_cast<int16_t>(y + row * kS), kS, kS, kPx);
            }
        }
        FillRect(static_cast<int16_t>(x + 5 * kS), y, kS, kCharH, bg);
    }

    void DrawText(int16_t x, int16_t y, const char* text, uint16_t fg,
                  uint16_t bg = color::kBlack, uint8_t scale = 2U) {
        if (text == nullptr || scale == 0U) {
            return;
        }
        const int16_t kStepX = static_cast<int16_t>(6 * scale);
        const int16_t kStepY = static_cast<int16_t>(8 * scale);
        int16_t cursor_x = x;
        int16_t cursor_y = y;

        while (*text != '\0') {
            if (*text == '\n') {
                cursor_x = x;
                cursor_y = static_cast<int16_t>(cursor_y + kStepY);
                ++text;
                continue;
            }
            if (cursor_x < static_cast<int16_t>(width_) &&
                cursor_y < static_cast<int16_t>(height_)) {
                DrawChar(cursor_x, cursor_y, *text, fg, bg, scale);
            }
            cursor_x = static_cast<int16_t>(cursor_x + kStepX);
            ++text;
        }
    }

    __attribute__((format(printf, 7, 8))) void DrawTextf(int16_t x, int16_t y,
                                                         uint16_t fg,
                                                         uint16_t bg,
                                                         uint8_t scale,
                                                         const char* fmt, ...) {
        if (fmt == nullptr) {
            return;
        }
        std::array<char, 96> buf{};
        va_list args;
        va_start(args, fmt);
        std::vsnprintf(buf.data(), buf.size(), fmt, args);
        va_end(args);
        DrawText(x, y, buf.data(), fg, bg, scale);
    }

    void DrawProgressBar(int16_t x, int16_t y, int16_t w, int16_t h,
                         uint8_t percent, uint16_t fg,
                         uint16_t bg = color::kDarkGray,
                         uint16_t border = color::kWhite) {
        if (w <= 4 || h <= 4) {
            return;
        }
        if (percent > 100U) {
            percent = 100U;
        }
        DrawRect(x, y, w, h, border, 1U);
        const int16_t kInnerW = static_cast<int16_t>(w - 2);
        const int16_t kInnerH = static_cast<int16_t>(h - 2);
        const int16_t kFillW = static_cast<int16_t>(
            (static_cast<int32_t>(kInnerW) * percent) / 100);
        if (kFillW > 0) {
            FillRect(static_cast<int16_t>(x + 1), static_cast<int16_t>(y + 1),
                     kFillW, kInnerH, fg);
        }
        if (kFillW < kInnerW) {
            FillRect(static_cast<int16_t>(x + 1 + kFillW),
                     static_cast<int16_t>(y + 1),
                     static_cast<int16_t>(kInnerW - kFillW), kInnerH, bg);
        }
    }

    static constexpr uint16_t TextWidth(const char* text, uint8_t scale = 2U) {
        if (text == nullptr || scale == 0U) {
            return 0U;
        }
        uint16_t len = 0U;
        while (text[len] != '\0' && text[len] != '\n') {
            ++len;
        }
        return static_cast<uint16_t>(len * 6U * scale);
    }

  private:
    static constexpr uint8_t kMaxFastTextScale = 4U;

    // ILI9341 Command Set
    static constexpr uint8_t kCmdSwReset = 0x01U;
    static constexpr uint8_t kCmdSleepIn = 0x10U;
    static constexpr uint8_t kCmdSleepOut = 0x11U;
    static constexpr uint8_t kCmdInvOff = 0x20U;
    static constexpr uint8_t kCmdInvOn = 0x21U;
    static constexpr uint8_t kCmdDispOff = 0x28U;
    static constexpr uint8_t kCmdDispOn = 0x29U;
    static constexpr uint8_t kCmdCaset = 0x2AU;
    static constexpr uint8_t kCmdPaset = 0x2BU;
    static constexpr uint8_t kCmdRamWr = 0x2CU;
    static constexpr uint8_t kCmdMadctl = 0x36U;
    static constexpr uint8_t kCmdIdleOff = 0x38U;
    static constexpr uint8_t kCmdIdleOn = 0x39U;

    Hal hal_{};
    uint16_t width_ = kNativeHeight;
    uint16_t height_ = kNativeWidth;
    Rotation rotation_ = Rotation::kLandscape90;
    bool async_transfer_ = false;

    void BeginCommand() {
        Flush();
        hal_.SetDc(false);
        hal_.SetCs(true);
    }

    void BeginData() {
        hal_.SetDc(true);
        hal_.SetCs(true);
    }

    void EndTransfer() { hal_.SetCs(false); }

    void WriteCommand(uint8_t cmd) {
        BeginCommand();
        hal_.WriteByte(cmd);
        EndTransfer();
    }

    void WriteCommandData(uint8_t cmd, const uint8_t* data, size_t len) {
        WriteCommand(cmd);
        if (len > 0U && data != nullptr) {
            BeginData();
            hal_.WriteBytes(data, len);
            EndTransfer();
        }
    }

    void RunPackedInit() {
        // {command, arg_count, args...}, terminated by 0x00.
        static constexpr uint8_t kInitTable[] = {
            0xCB, 5, 0x39, 0x2C, 0x00, 0x34, 0x02,  // Power control A
            0xCF, 3, 0x00, 0xC1, 0x30,              // Power control B
            0xE8, 3, 0x85, 0x00, 0x78,              // Driver timing A
            0xEA, 2, 0x00, 0x00,                    // Driver timing B
            0xED, 4, 0x64, 0x03, 0x12, 0x81,        // Power on sequence
            0xF7, 1, 0x20,                          // Pump ratio
            0xC0, 1, 0x23,                          // Power control 1
            0xC1, 1, 0x10,                          // Power control 2
            0xC5, 2, 0x3E, 0x28,                    // VCOM control 1
            0xC7, 1, 0x86,                          // VCOM control 2
            0x3A, 1, 0x55,                          // COLMOD: 16-bit RGB565
            0xB1, 2, 0x00, 0x18,                    // Frame rate control
            0xB6, 3, 0x08, 0x82, 0x27,              // Display function
            0xF2, 1, 0x00,                          // 3Gamma disable
            0x26, 1, 0x01,                          // Gamma curve 1
            0x00,
        };

        size_t i = 0U;
        while (kInitTable[i] != 0x00U) {
            const uint8_t kCmd = kInitTable[i++];
            const uint8_t kLen = kInitTable[i++];
            WriteCommandData(kCmd, &kInitTable[i], kLen);
            i += kLen;
        }
    }

    void SetAddrWindow(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1) {
        const std::array<uint8_t, 4> kCol = {
            static_cast<uint8_t>(x0 >> 8U),
            static_cast<uint8_t>(x0 & 0xFFU),
            static_cast<uint8_t>(x1 >> 8U),
            static_cast<uint8_t>(x1 & 0xFFU),
        };
        const std::array<uint8_t, 4> kRow = {
            static_cast<uint8_t>(y0 >> 8U),
            static_cast<uint8_t>(y0 & 0xFFU),
            static_cast<uint8_t>(y1 >> 8U),
            static_cast<uint8_t>(y1 & 0xFFU),
        };
        WriteCommandData(kCmdCaset, kCol.data(), kCol.size());
        WriteCommandData(kCmdPaset, kRow.data(), kRow.size());
        WriteCommand(kCmdRamWr);
    }
};

#if BHL_HAS_PICO_SDK
using Display = Dng16724<PicoSpiHal>;
#endif

}  // namespace bhl
