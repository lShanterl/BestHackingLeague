#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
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
inline constexpr uint16_t kCyan = 0x07FFU;
inline constexpr uint16_t kYellow = 0xFFE0U;
inline constexpr uint16_t kGray = 0x8410U;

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

  private:
    static constexpr uint32_t kDmaThreshold = 16U;

    PicoSpiConfig config_{};
    int dma_chan_ = -1;
    uint8_t spi_bits_ = 8U;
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

namespace detail {

inline constexpr std::array<std::array<uint8_t, 5>, 95> kFont5x7 = {{
    {{0x00, 0x00, 0x00, 0x00, 0x00}}, {{0x00, 0x00, 0x5F, 0x00, 0x00}},
    {{0x00, 0x07, 0x00, 0x07, 0x00}}, {{0x14, 0x7F, 0x14, 0x7F, 0x14}},
    {{0x24, 0x2A, 0x7F, 0x2A, 0x12}}, {{0x23, 0x13, 0x08, 0x64, 0x62}},
    {{0x36, 0x49, 0x55, 0x22, 0x50}}, {{0x00, 0x05, 0x03, 0x00, 0x00}},
    {{0x00, 0x1C, 0x22, 0x41, 0x00}}, {{0x00, 0x41, 0x22, 0x1C, 0x00}},
    {{0x14, 0x08, 0x3E, 0x08, 0x14}}, {{0x08, 0x08, 0x3E, 0x08, 0x08}},
    {{0x00, 0x50, 0x30, 0x00, 0x00}}, {{0x08, 0x08, 0x08, 0x08, 0x08}},
    {{0x00, 0x60, 0x60, 0x00, 0x00}}, {{0x20, 0x10, 0x08, 0x04, 0x02}},
    {{0x3E, 0x51, 0x49, 0x45, 0x3E}}, {{0x00, 0x42, 0x7F, 0x40, 0x00}},
    {{0x42, 0x61, 0x51, 0x49, 0x46}}, {{0x21, 0x41, 0x45, 0x4B, 0x31}},
    {{0x18, 0x14, 0x12, 0x7F, 0x10}}, {{0x27, 0x45, 0x45, 0x45, 0x39}},
    {{0x3C, 0x4A, 0x49, 0x49, 0x30}}, {{0x01, 0x71, 0x09, 0x05, 0x03}},
    {{0x36, 0x49, 0x49, 0x49, 0x36}}, {{0x06, 0x49, 0x49, 0x29, 0x1E}},
    {{0x00, 0x36, 0x36, 0x00, 0x00}}, {{0x00, 0x56, 0x36, 0x00, 0x00}},
    {{0x08, 0x14, 0x22, 0x41, 0x00}}, {{0x14, 0x14, 0x14, 0x14, 0x14}},
    {{0x00, 0x41, 0x22, 0x14, 0x08}}, {{0x02, 0x01, 0x51, 0x09, 0x06}},
    {{0x32, 0x49, 0x79, 0x41, 0x3E}}, {{0x7E, 0x11, 0x11, 0x11, 0x7E}},
    {{0x7F, 0x49, 0x49, 0x49, 0x36}}, {{0x3E, 0x41, 0x41, 0x41, 0x22}},
    {{0x7F, 0x41, 0x41, 0x22, 0x1C}}, {{0x7F, 0x49, 0x49, 0x49, 0x41}},
    {{0x7F, 0x09, 0x09, 0x09, 0x01}}, {{0x3E, 0x41, 0x49, 0x49, 0x7A}},
    {{0x7F, 0x08, 0x08, 0x08, 0x7F}}, {{0x00, 0x41, 0x7F, 0x41, 0x00}},
    {{0x20, 0x40, 0x41, 0x3F, 0x01}}, {{0x7F, 0x08, 0x14, 0x22, 0x41}},
    {{0x7F, 0x40, 0x40, 0x40, 0x40}}, {{0x7F, 0x02, 0x0C, 0x02, 0x7F}},
    {{0x7F, 0x04, 0x08, 0x10, 0x7F}}, {{0x3E, 0x41, 0x41, 0x41, 0x3E}},
    {{0x7F, 0x09, 0x09, 0x09, 0x06}}, {{0x3E, 0x41, 0x51, 0x21, 0x5E}},
    {{0x7F, 0x09, 0x19, 0x29, 0x46}}, {{0x46, 0x49, 0x49, 0x49, 0x31}},
    {{0x01, 0x01, 0x7F, 0x01, 0x01}}, {{0x3F, 0x40, 0x40, 0x40, 0x3F}},
    {{0x1F, 0x20, 0x40, 0x20, 0x1F}}, {{0x3F, 0x40, 0x38, 0x40, 0x3F}},
    {{0x63, 0x14, 0x08, 0x14, 0x63}}, {{0x07, 0x08, 0x70, 0x08, 0x07}},
    {{0x61, 0x51, 0x49, 0x45, 0x43}}, {{0x00, 0x7F, 0x41, 0x41, 0x00}},
    {{0x02, 0x04, 0x08, 0x10, 0x20}}, {{0x00, 0x41, 0x41, 0x7F, 0x00}},
    {{0x04, 0x02, 0x01, 0x02, 0x04}}, {{0x40, 0x40, 0x40, 0x40, 0x40}},
    {{0x00, 0x01, 0x02, 0x04, 0x00}}, {{0x20, 0x54, 0x54, 0x54, 0x78}},
    {{0x7F, 0x48, 0x44, 0x44, 0x38}}, {{0x38, 0x44, 0x44, 0x44, 0x20}},
    {{0x38, 0x44, 0x44, 0x48, 0x7F}}, {{0x38, 0x54, 0x54, 0x54, 0x18}},
    {{0x08, 0x7E, 0x09, 0x01, 0x02}}, {{0x0C, 0x52, 0x52, 0x52, 0x3E}},
    {{0x7F, 0x08, 0x04, 0x04, 0x78}}, {{0x00, 0x44, 0x7D, 0x40, 0x00}},
    {{0x20, 0x40, 0x44, 0x3D, 0x00}}, {{0x7F, 0x10, 0x28, 0x44, 0x00}},
    {{0x00, 0x41, 0x7F, 0x40, 0x00}}, {{0x7C, 0x04, 0x18, 0x04, 0x78}},
    {{0x7C, 0x08, 0x04, 0x04, 0x78}}, {{0x38, 0x44, 0x44, 0x44, 0x38}},
    {{0x7C, 0x14, 0x14, 0x14, 0x08}}, {{0x08, 0x14, 0x14, 0x18, 0x7C}},
    {{0x7C, 0x08, 0x04, 0x04, 0x08}}, {{0x48, 0x54, 0x54, 0x54, 0x20}},
    {{0x04, 0x3F, 0x44, 0x40, 0x20}}, {{0x3C, 0x40, 0x40, 0x20, 0x7C}},
    {{0x1C, 0x20, 0x40, 0x20, 0x1C}}, {{0x3C, 0x40, 0x30, 0x40, 0x3C}},
    {{0x44, 0x28, 0x10, 0x28, 0x44}}, {{0x0C, 0x50, 0x50, 0x50, 0x3C}},
    {{0x44, 0x64, 0x54, 0x4C, 0x44}}, {{0x00, 0x08, 0x36, 0x41, 0x00}},
    {{0x00, 0x00, 0x7F, 0x00, 0x00}}, {{0x00, 0x41, 0x36, 0x08, 0x00}},
    {{0x10, 0x08, 0x08, 0x10, 0x08}},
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

    static constexpr uint16_t TextWidth(const char* text,
                                        uint8_t scale = 2U) {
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
    void SetRotation(Rotation rotation) {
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

  public:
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

  private:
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

    // ILI9341 Command Set
    static constexpr uint8_t kCmdSwReset = 0x01U;
    static constexpr uint8_t kCmdSleepOut = 0x11U;
    static constexpr uint8_t kCmdDispOn = 0x29U;
    static constexpr uint8_t kCmdCaset = 0x2AU;
    static constexpr uint8_t kCmdPaset = 0x2BU;
    static constexpr uint8_t kCmdRamWr = 0x2CU;
    static constexpr uint8_t kCmdMadctl = 0x36U;

    Hal hal_{};
    uint16_t width_ = kNativeHeight;
    uint16_t height_ = kNativeWidth;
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
