#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <type_traits>
#include <utility>

#if defined(PICO_BOARD) || defined(RASPBERRYPI_PICO_W) || \
    __has_include("pico/stdlib.h")
#define BHL_LORA_HAS_PICO_SDK 1
#include "hardware/gpio.h"
#include "hardware/spi.h"
#include "pico/stdlib.h"
#else
#define BHL_LORA_HAS_PICO_SDK 0
#endif

namespace bhl {

// Sentinel for optional LoRa GPIO pins (e.g. RESET or DIO0).
inline constexpr uint8_t kLoraNoPin = 0xFFU;

// ============================================================================
// 1. LoRa SOS Packet Protocol (8-bit Signal Type + 16-bit Signed Device ID)
// ============================================================================
// Wire frame layout (big-endian / network byte order, 3 bytes total):
//   Byte 0     : uint8_t signal_type (SOS manual / kinetic / gas)
//   Bytes 1..2 : int16_t device_id   (MSB first, LSB second)

enum class SignalType : uint8_t {
    kUnknown = 0x00U,
    kSosManual = 0x01U,
    kSosKinetic = 0x02U,
    kSosGas = 0x03U,
};

constexpr bool IsValidSignalType(uint8_t raw) {
    return raw >= static_cast<uint8_t>(SignalType::kSosManual) &&
           raw <= static_cast<uint8_t>(SignalType::kSosGas);
}

constexpr bool IsSosSignal(SignalType type) {
    return IsValidSignalType(static_cast<uint8_t>(type));
}

inline const char* SignalTypeToString(SignalType type) {
    switch (type) {
        case SignalType::kSosManual:
            return "SOS_MANUAL";
        case SignalType::kSosKinetic:
            return "SOS_KINETIC";
        case SignalType::kSosGas:
            return "SOS_GAS";
        case SignalType::kUnknown:
        default:
            return "UNKNOWN";
    }
}

struct SosPacket {
    static constexpr size_t kEncodedSize = 3U;

    SignalType signal_type = SignalType::kUnknown;
    int16_t device_id = 0;

    constexpr bool IsValid() const { return IsSosSignal(signal_type); }

    constexpr std::array<uint8_t, kEncodedSize> Encode() const {
        const uint16_t kRawId = static_cast<uint16_t>(device_id);
        return {
            static_cast<uint8_t>(signal_type),
            static_cast<uint8_t>((kRawId >> 8U) & 0xFFU),
            static_cast<uint8_t>(kRawId & 0xFFU),
        };
    }

    bool EncodeTo(uint8_t* out, size_t capacity, size_t& out_len) const {
        if (out == nullptr || capacity < kEncodedSize || !IsValid()) {
            out_len = 0U;
            return false;
        }
        const std::array<uint8_t, kEncodedSize> kBytes = Encode();
        for (size_t i = 0; i < kEncodedSize; ++i) {
            out[i] = kBytes[i];
        }
        out_len = kEncodedSize;
        return true;
    }

    static constexpr bool Decode(const uint8_t* data, size_t len,
                                 SosPacket& out, bool exact_length = true) {
        if (data == nullptr) {
            return false;
        }
        if (exact_length ? (len != kEncodedSize) : (len < kEncodedSize)) {
            return false;
        }
        if (!IsValidSignalType(data[0])) {
            return false;
        }
        const uint16_t kRawId =
            static_cast<uint16_t>((static_cast<uint16_t>(data[1]) << 8U) |
                                  static_cast<uint16_t>(data[2]));
        const int16_t kSignedId =
            (kRawId >= 0x8000U)
                ? static_cast<int16_t>(static_cast<int32_t>(kRawId) - 65536)
                : static_cast<int16_t>(kRawId);
        out.signal_type = static_cast<SignalType>(data[0]);
        out.device_id = kSignedId;
        return true;
    }

    constexpr bool operator==(const SosPacket& other) const {
        return signal_type == other.signal_type && device_id == other.device_id;
    }

    constexpr bool operator!=(const SosPacket& other) const {
        return !(*this == other);
    }
};

// ============================================================================
// 2. LoRa Radio Configuration & RX Metadata
// ============================================================================

enum class LoRaBandwidth : uint8_t {
    kBw7_8kHz = 0U,
    kBw10_4kHz = 1U,
    kBw15_6kHz = 2U,
    kBw20_8kHz = 3U,
    kBw31_25kHz = 4U,
    kBw41_7kHz = 5U,
    kBw62_5kHz = 6U,
    kBw125kHz = 7U,
    kBw250kHz = 8U,
    kBw500kHz = 9U,
};

enum class LoRaCodingRate : uint8_t {
    kCr4_5 = 1U,
    kCr4_6 = 2U,
    kCr4_7 = 3U,
    kCr4_8 = 4U,
};

enum class LoRaSpreadingFactor : uint8_t {
    kSf6 = 6U,
    kSf7 = 7U,
    kSf8 = 8U,
    kSf9 = 9U,
    kSf10 = 10U,
    kSf11 = 11U,
    kSf12 = 12U,
};

constexpr uint32_t BandwidthToHz(LoRaBandwidth bw) {
    switch (bw) {
        case LoRaBandwidth::kBw7_8kHz:
            return 7'800U;
        case LoRaBandwidth::kBw10_4kHz:
            return 10'400U;
        case LoRaBandwidth::kBw15_6kHz:
            return 15'600U;
        case LoRaBandwidth::kBw20_8kHz:
            return 20'800U;
        case LoRaBandwidth::kBw31_25kHz:
            return 31'250U;
        case LoRaBandwidth::kBw41_7kHz:
            return 41'700U;
        case LoRaBandwidth::kBw62_5kHz:
            return 62'500U;
        case LoRaBandwidth::kBw125kHz:
            return 125'000U;
        case LoRaBandwidth::kBw250kHz:
            return 250'000U;
        case LoRaBandwidth::kBw500kHz:
            return 500'000U;
        default:
            return 125'000U;
    }
}

struct LoRaConfig {
    static constexpr uint32_t kDefaultFrequencyHz = 433'000'000UL;
    static constexpr uint8_t kPrivateSyncWord = 0x12U;
    static constexpr uint8_t kPublicSyncWord = 0x34U;

    uint32_t frequency_hz = kDefaultFrequencyHz;
    LoRaSpreadingFactor spreading_factor = LoRaSpreadingFactor::kSf7;
    LoRaBandwidth bandwidth = LoRaBandwidth::kBw125kHz;
    LoRaCodingRate coding_rate = LoRaCodingRate::kCr4_5;
    uint16_t preamble_length = 8U;
    uint8_t sync_word = kPrivateSyncWord;
    int8_t tx_power_dbm = 14;
    bool use_pa_boost = true;
    bool crc_enabled = true;
    bool implicit_header = false;
    bool invert_iq = false;
    bool verify_version = true;
    uint16_t rx_symbol_timeout = 100U;

    static constexpr LoRaConfig Default() { return LoRaConfig{}; }
};

struct RxMetadata {
    int16_t rssi_dbm = 0;
    float snr_db = 0.0F;
    int8_t snr_quarter_db = 0;
    uint8_t raw_rssi = 0U;
    bool crc_ok = true;
};

// ============================================================================
// 3. Hardware Abstraction Layer (HAL) for Raspberry Pi Pico W (RP2040)
// ============================================================================
// SX127x LoRa Module (433 MHz) <-> Pico W (3.3 V GPIO, SPI0):
//   - VCC  -> Pin 36 (3V3 OUT)
//   - GND  -> Pin 23 / 28 / 38 (GND)
//   - MISO -> GP16 (Pin 21, SPI0 RX)
//   - NSS  -> GP17 (Pin 22, SPI0 CSn, software-driven for multi-byte bursts)
//   - SCK  -> GP18 (Pin 24, SPI0 SCK)
//   - MOSI -> GP19 (Pin 25, SPI0 TX)
//   - RST  -> GP20 (Pin 26, active-low hardware reset)
//   - DIO0 -> GP21 (Pin 27, TxDone / RxDone status input)
// Note: Pico W GPIO23, GPIO24, GPIO25, GPIO29 are reserved for CYW43 wireless.
//
// Any custom HAL for another MCU or host unit test must provide:
//   bool Init();
//   void Deinit();
//   bool ReadReg(uint8_t reg, uint8_t& value);
//   bool WriteReg(uint8_t reg, uint8_t value);
//   bool ReadBurst(uint8_t start_reg, uint8_t* data, size_t len);
//   bool WriteBurst(uint8_t start_reg, const uint8_t* data, size_t len);
//   void SetReset(bool active) const;
//   bool HasDio0() const;
//   bool ReadDio0() const;
//   bool AttachDio0Irq(void (*callback)(void*), void* context);
//   void DetachDio0Irq();
//   void DelayMs(uint32_t ms) const;
//   void DelayUs(uint32_t us) const;

#if BHL_LORA_HAS_PICO_SDK

struct PicoLoraSpiConfig {
    spi_inst_t* spi = spi0;
    uint8_t miso = 16U;
    uint8_t nss = 17U;
    uint8_t sck = 18U;
    uint8_t mosi = 19U;
    uint8_t reset = 20U;
    uint8_t dio0 = 21U;
    // SX127x supports up to 10 MHz SPI clock; 4 MHz gives clean margins.
    uint32_t baudrate_hz = 4'000'000U;

    static PicoLoraSpiConfig Default() { return PicoLoraSpiConfig{}; }
};

class PicoLoraSpiHal {
  public:
    explicit PicoLoraSpiHal(
        const PicoLoraSpiConfig& config = PicoLoraSpiConfig::Default())
        : config_(config) {}

    ~PicoLoraSpiHal() { Deinit(); }

    PicoLoraSpiHal(const PicoLoraSpiHal&) = delete;
    PicoLoraSpiHal& operator=(const PicoLoraSpiHal&) = delete;

    PicoLoraSpiHal(PicoLoraSpiHal&& other) noexcept
        : config_(other.config_),
          initialized_(other.initialized_),
          irq_attached_(other.irq_attached_) {
        other.initialized_ = false;
        other.irq_attached_ = false;
    }

    PicoLoraSpiHal& operator=(PicoLoraSpiHal&& other) noexcept {
        if (this != &other) {
            Deinit();
            config_ = other.config_;
            initialized_ = other.initialized_;
            irq_attached_ = other.irq_attached_;
            other.initialized_ = false;
            other.irq_attached_ = false;
        }
        return *this;
    }

    static constexpr bool IsValidUserGpio(uint8_t pin) {
        return (pin <= 22U) || (pin >= 26U && pin <= 28U);
    }

    static bool IsValidSpiMisoPin(const spi_inst_t* spi, uint8_t pin) {
        if (spi == spi0) {
            return pin == 0U || pin == 4U || pin == 16U;
        }
        if (spi == spi1) {
            return pin == 8U || pin == 12U;
        }
        return false;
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
            config_.baudrate_hz == 0U || config_.baudrate_hz > 10'000'000U ||
            !IsValidUserGpio(config_.nss) ||
            !IsValidSpiMisoPin(config_.spi, config_.miso) ||
            !IsValidSpiSckPin(config_.spi, config_.sck) ||
            !IsValidSpiMosiPin(config_.spi, config_.mosi)) {
            return false;
        }
        if (config_.reset != kLoraNoPin && !IsValidUserGpio(config_.reset)) {
            return false;
        }
        if (config_.dio0 != kLoraNoPin && !IsValidUserGpio(config_.dio0)) {
            return false;
        }

        const std::array<uint8_t, 6> kPins = {
            config_.miso, config_.nss,   config_.sck,
            config_.mosi, config_.reset, config_.dio0,
        };
        for (size_t i = 0; i < kPins.size(); ++i) {
            if (kPins[i] == kLoraNoPin) {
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

        gpio_set_function(config_.miso, GPIO_FUNC_SPI);
        gpio_set_function(config_.sck, GPIO_FUNC_SPI);
        gpio_set_function(config_.mosi, GPIO_FUNC_SPI);

        InitOutputPin(config_.nss, true);
        if (config_.reset != kLoraNoPin) {
            InitOutputPin(config_.reset, true);
        }
        if (config_.dio0 != kLoraNoPin) {
            gpio_init(config_.dio0);
            gpio_set_dir(config_.dio0, GPIO_IN);
            gpio_pull_down(config_.dio0);
        }

        initialized_ = true;
        return true;
    }

    void Deinit() {
        if (!initialized_) {
            return;
        }
        DetachDio0Irq();
        gpio_put(config_.nss, true);
        WaitSpiIdle();
        spi_deinit(config_.spi);
        initialized_ = false;
    }

    bool ReadReg(uint8_t reg, uint8_t& value) {
        return ReadBurst(reg, &value, 1U);
    }

    bool WriteReg(uint8_t reg, uint8_t value) {
        return WriteBurst(reg, &value, 1U);
    }

    bool ReadBurst(uint8_t start_reg, uint8_t* data, size_t len) {
        if (!initialized_ || data == nullptr || len == 0U) {
            return false;
        }
        const uint8_t kAddr = static_cast<uint8_t>(start_reg & 0x7FU);
        SetNss(true);
        const int kAddrWritten = spi_write_blocking(config_.spi, &kAddr, 1U);
        const int kRead = (kAddrWritten == 1)
                              ? spi_read_blocking(config_.spi, 0x00U, data, len)
                              : -1;
        SetNss(false);
        return kAddrWritten == 1 && kRead == static_cast<int>(len);
    }

    bool WriteBurst(uint8_t start_reg, const uint8_t* data, size_t len) {
        if (!initialized_ || data == nullptr || len == 0U) {
            return false;
        }
        const uint8_t kAddr = static_cast<uint8_t>(start_reg | 0x80U);
        SetNss(true);
        const int kAddrWritten = spi_write_blocking(config_.spi, &kAddr, 1U);
        const int kWritten = (kAddrWritten == 1)
                                 ? spi_write_blocking(config_.spi, data, len)
                                 : -1;
        SetNss(false);
        return kAddrWritten == 1 && kWritten == static_cast<int>(len);
    }

    void SetReset(bool active) const {
        if (config_.reset != kLoraNoPin) {
            gpio_put(config_.reset, !active);
        }
    }

    bool HasDio0() const { return config_.dio0 != kLoraNoPin; }

    bool ReadDio0() const { return HasDio0() ? gpio_get(config_.dio0) : false; }

    uint8_t Dio0Pin() const { return config_.dio0; }

    bool AttachDio0Irq(void (*callback)(void*), void* context) {
        if (!initialized_ || !HasDio0() || callback == nullptr ||
            config_.dio0 >= kMaxRp2040Gpio) {
            return false;
        }
        gpio_set_irq_enabled(config_.dio0, GPIO_IRQ_EDGE_RISE, false);
        irq_slots_[config_.dio0] = IrqSlot{callback, context};
        irq_attached_ = true;
        gpio_set_irq_enabled_with_callback(config_.dio0, GPIO_IRQ_EDGE_RISE,
                                           true, &Dio0IsrTrampoline);
        return true;
    }

    void DetachDio0Irq() {
        if (irq_attached_ && HasDio0() && config_.dio0 < kMaxRp2040Gpio) {
            gpio_set_irq_enabled(config_.dio0, GPIO_IRQ_EDGE_RISE, false);
            irq_slots_[config_.dio0] = IrqSlot{};
        }
        irq_attached_ = false;
    }

    void DelayMs(uint32_t ms) const { sleep_ms(ms); }

    void DelayUs(uint32_t us) const { sleep_us(us); }

    const PicoLoraSpiConfig& Config() const { return config_; }

  private:
    static constexpr uint8_t kMaxRp2040Gpio = 30U;

    struct IrqSlot {
        void (*callback)(void*);
        void* context;
    };

    inline static std::array<IrqSlot, kMaxRp2040Gpio> irq_slots_{};

    PicoLoraSpiConfig config_{};
    bool initialized_ = false;
    bool irq_attached_ = false;

    static void Dio0IsrTrampoline(uint gpio, uint32_t event_mask) {
        if ((event_mask & GPIO_IRQ_EDGE_RISE) == 0U || gpio >= kMaxRp2040Gpio) {
            return;
        }
        const IrqSlot kSlot = irq_slots_[gpio];
        if (kSlot.callback != nullptr) {
            kSlot.callback(kSlot.context);
        }
    }

    static void InitOutputPin(uint8_t pin, bool initial_high) {
        gpio_init(pin);
        gpio_put(pin, initial_high);
        gpio_set_dir(pin, GPIO_OUT);
    }

    void SetNss(bool active) const {
        gpio_put(config_.nss, !active);
        if (!active) {
            // Ensure >= 50 ns NSS high hold time between consecutive bursts.
            __asm volatile("nop");
        }
    }

    void WaitSpiIdle() const {
        spi_hw_t* hw = spi_get_hw(config_.spi);
        while ((hw->sr & SPI_SSPSR_BSY_BITS) != 0U) {
        }
    }
};

#endif  // BHL_LORA_HAS_PICO_SDK

// ============================================================================
// 4. Semtech SX127x (SX1276 / SX1278 / RFM95W) LoRa Driver (Zero-Heap)
// ============================================================================

template <typename SpiHal>
class Sx127x {
  public:
    enum class InitStatus : uint8_t {
        kOk = 0,
        kInvalidConfig,
        kHalInitFailed,
        kVersionReadFailed,
        kVersionMismatch,
        kModeSetFailed,
        kConfigWriteFailed,
        kVerifyFailed,
    };

    using Dio0Callback = void (*)(void* context);

    static constexpr uint8_t kExpectedVersion = 0x12U;
    static constexpr size_t kMaxPayloadBytes = 255U;
    static constexpr uint32_t kMinFreqHz = 137'000'000UL;
    static constexpr uint32_t kMaxFreqHz = 1'020'000'000UL;
    static constexpr uint32_t kLowFreqBandLimitHz = 525'000'000UL;

    Sx127x() = default;

    explicit Sx127x(SpiHal hal) : hal_(std::move(hal)) {}

    template <typename HalConfig, typename = std::enable_if_t<!std::is_same<
                                      std::decay_t<HalConfig>, SpiHal>::value>>
    explicit Sx127x(const HalConfig& hal_config) : hal_(hal_config) {}

    ~Sx127x() { Deinit(); }

    Sx127x(const Sx127x&) = delete;
    Sx127x& operator=(const Sx127x&) = delete;

    Sx127x(Sx127x&& other) noexcept
        : hal_(std::move(other.hal_)),
          config_(other.config_),
          last_init_status_(other.last_init_status_),
          chip_version_(other.chip_version_),
          initialized_(other.initialized_),
          tx_busy_(other.tx_busy_),
          rx_active_(other.rx_active_),
          dio0_irq_enabled_(false),
          dio0_irq_pending_(other.dio0_irq_pending_),
          user_dio0_cb_(other.user_dio0_cb_),
          user_dio0_ctx_(other.user_dio0_ctx_),
          tx_count_(other.tx_count_),
          rx_count_(other.rx_count_),
          crc_error_count_(other.crc_error_count_),
          tx_timeout_count_(other.tx_timeout_count_),
          invalid_packet_count_(other.invalid_packet_count_) {
        const bool kWasIrqEnabled = other.dio0_irq_enabled_;
        other.DisableDio0Irq();
        other.initialized_ = false;
        other.tx_busy_ = false;
        other.rx_active_ = false;
        other.dio0_irq_pending_ = false;
        if (kWasIrqEnabled && initialized_) {
            (void)EnableDio0Irq(user_dio0_cb_, user_dio0_ctx_);
        }
    }

    Sx127x& operator=(Sx127x&& other) noexcept {
        if (this != &other) {
            Deinit();
            const bool kWasIrqEnabled = other.dio0_irq_enabled_;
            const Dio0Callback kUserCb = other.user_dio0_cb_;
            const auto kUserCtx = other.user_dio0_ctx_;
            other.DisableDio0Irq();

            hal_ = std::move(other.hal_);
            config_ = other.config_;
            last_init_status_ = other.last_init_status_;
            chip_version_ = other.chip_version_;
            initialized_ = other.initialized_;
            tx_busy_ = other.tx_busy_;
            rx_active_ = other.rx_active_;
            dio0_irq_enabled_ = false;
            dio0_irq_pending_ = other.dio0_irq_pending_;
            user_dio0_cb_ = kUserCb;
            user_dio0_ctx_ = kUserCtx;
            tx_count_ = other.tx_count_;
            rx_count_ = other.rx_count_;
            crc_error_count_ = other.crc_error_count_;
            tx_timeout_count_ = other.tx_timeout_count_;
            invalid_packet_count_ = other.invalid_packet_count_;

            other.initialized_ = false;
            other.tx_busy_ = false;
            other.rx_active_ = false;
            other.dio0_irq_pending_ = false;

            if (kWasIrqEnabled && initialized_) {
                (void)EnableDio0Irq(user_dio0_cb_, user_dio0_ctx_);
            }
        }
        return *this;
    }

    bool Init(const LoRaConfig& config = LoRaConfig::Default()) {
        if (!IsValidConfig(config)) {
            last_init_status_ = InitStatus::kInvalidConfig;
            return false;
        }
        if (!hal_.Init()) {
            last_init_status_ = InitStatus::kHalInitFailed;
            return false;
        }

        config_ = config;
        if (config_.spreading_factor == LoRaSpreadingFactor::kSf6) {
            config_.implicit_header = true;
        }
        initialized_ = false;
        tx_busy_ = false;
        rx_active_ = false;

        // Hardware reset: >= 100 us low pulse, then >= 5 ms recovery.
        hal_.SetReset(true);
        hal_.DelayMs(2U);
        hal_.SetReset(false);
        hal_.DelayMs(10U);

        uint8_t version = 0U;
        if (!hal_.ReadReg(kRegVersion, version)) {
            last_init_status_ = InitStatus::kVersionReadFailed;
            return false;
        }
        chip_version_ = version;
        if (config_.verify_version && version != kExpectedVersion) {
            last_init_status_ = InitStatus::kVersionMismatch;
            return false;
        }

        // LongRangeMode bit (7) may only be modified while in Sleep mode.
        const uint8_t kLowFreqBit =
            (config_.frequency_hz <= kLowFreqBandLimitHz) ? kModeLowFreqBit
                                                          : 0x00U;
        if (!hal_.WriteReg(kRegOpMode,
                           static_cast<uint8_t>(kModeSleep | kLowFreqBit))) {
            last_init_status_ = InitStatus::kModeSetFailed;
            return false;
        }
        const uint8_t kLoRaSleep =
            static_cast<uint8_t>(kModeLongRangeBit | kModeSleep | kLowFreqBit);
        if (!hal_.WriteReg(kRegOpMode, kLoRaSleep)) {
            last_init_status_ = InitStatus::kModeSetFailed;
            return false;
        }

        uint8_t op_mode_rb = 0U;
        if (!hal_.ReadReg(kRegOpMode, op_mode_rb) ||
            (op_mode_rb & kModeLongRangeBit) == 0U) {
            last_init_status_ = InitStatus::kModeSetFailed;
            return false;
        }

        // Initialize full-range FIFO base addresses (256-byte shared FIFO).
        if (!hal_.WriteReg(kRegFifoTxBaseAddr, 0x00U) ||
            !hal_.WriteReg(kRegFifoRxBaseAddr, 0x00U) ||
            !hal_.WriteReg(kRegMaxPayloadLength,
                           static_cast<uint8_t>(kMaxPayloadBytes))) {
            last_init_status_ = InitStatus::kConfigWriteFailed;
            return false;
        }

        if (!ApplyFrequency(config_.frequency_hz) ||
            !ApplyTxPower(config_.tx_power_dbm, config_.use_pa_boost) ||
            !ApplyModemConfig() || !ApplyPreambleAndSync() ||
            !ApplyInvertIq()) {
            last_init_status_ = InitStatus::kConfigWriteFailed;
            return false;
        }

        // Max LNA gain (G1) with 150% LNA current boost for HF/LF sensitivity.
        if (!hal_.WriteReg(kRegLna, 0x23U) ||
            !hal_.WriteReg(kRegHopPeriod, 0x00U) ||
            !hal_.WriteReg(kRegIrqFlagsMask, 0x00U) ||
            !hal_.WriteReg(kRegIrqFlags, kIrqAllMask)) {
            last_init_status_ = InitStatus::kConfigWriteFailed;
            return false;
        }

        if (!VerifyConfiguration()) {
            last_init_status_ = InitStatus::kVerifyFailed;
            return false;
        }

        if (!SetOpMode(kModeStdby)) {
            last_init_status_ = InitStatus::kModeSetFailed;
            return false;
        }

        last_init_status_ = InitStatus::kOk;
        initialized_ = true;
        return true;
    }

    void Deinit() {
        DisableDio0Irq();
        if (initialized_) {
            (void)SetOpMode(kModeSleep);
        }
        hal_.Deinit();
        initialized_ = false;
        tx_busy_ = false;
        rx_active_ = false;
        dio0_irq_pending_ = false;
    }

    // Enables RP2040/HAL rising-edge interrupt on DIO0 (GP21 by default).
    bool EnableDio0Irq(Dio0Callback user_callback = nullptr,
                       void* user_context = nullptr) {
        if (!initialized_ || !hal_.HasDio0()) {
            return false;
        }
        user_dio0_cb_ = user_callback;
        user_dio0_ctx_ = user_context;
        dio0_irq_pending_ = false;
        if (!hal_.AttachDio0Irq(&Sx127x::HalDio0Trampoline, this)) {
            user_dio0_cb_ = nullptr;
            user_dio0_ctx_ = nullptr;
            return false;
        }
        dio0_irq_enabled_ = true;
        // Latch if DIO0 was already asserted before the edge IRQ was armed.
        if (hal_.ReadDio0()) {
            dio0_irq_pending_ = true;
        }
        return true;
    }

    void DisableDio0Irq() {
        if (dio0_irq_enabled_) {
            hal_.DetachDio0Irq();
        }
        dio0_irq_enabled_ = false;
        user_dio0_cb_ = nullptr;
        user_dio0_ctx_ = nullptr;
    }

    bool IsDio0IrqEnabled() const { return dio0_irq_enabled_; }

    bool HasPendingDio0Irq() const { return dio0_irq_pending_; }

    void ClearPendingDio0Irq() { dio0_irq_pending_ = false; }

    // ISR-safe handler; called automatically via EnableDio0Irq() or from a
    // shared application GPIO IRQ dispatcher on DIO0 rising edge.
    void OnDio0Irq() {
        dio0_irq_pending_ = true;
        if (user_dio0_cb_ != nullptr) {
            user_dio0_cb_(user_dio0_ctx_);
        }
    }

    bool IsInitialized() const { return initialized_; }

    InitStatus LastInitStatus() const { return last_init_status_; }

    uint8_t ChipVersion() const { return chip_version_; }

    const LoRaConfig& Config() const { return config_; }

    SpiHal& Hal() { return hal_; }
    const SpiHal& Hal() const { return hal_; }

    bool Sleep() {
        if (!initialized_) {
            return false;
        }
        tx_busy_ = false;
        rx_active_ = false;
        dio0_irq_pending_ = false;
        return SetOpMode(kModeSleep);
    }

    bool Standby() {
        if (!initialized_) {
            return false;
        }
        tx_busy_ = false;
        rx_active_ = false;
        dio0_irq_pending_ = false;
        return SetOpMode(kModeStdby);
    }

    bool SetFrequency(uint32_t frequency_hz) {
        if (!initialized_ || frequency_hz < kMinFreqHz ||
            frequency_hz > kMaxFreqHz) {
            return false;
        }
        if (!Standby()) {
            return false;
        }
        config_.frequency_hz = frequency_hz;
        if (!SetOpMode(kModeStdby)) {
            return false;
        }
        return ApplyFrequency(frequency_hz);
    }

    bool SetTxPower(int8_t tx_power_dbm, bool use_pa_boost = true) {
        if (!initialized_) {
            return false;
        }
        if (!Standby()) {
            return false;
        }
        config_.tx_power_dbm = tx_power_dbm;
        config_.use_pa_boost = use_pa_boost;
        return ApplyTxPower(tx_power_dbm, use_pa_boost);
    }

    bool SetSyncWord(uint8_t sync_word) {
        if (!initialized_) {
            return false;
        }
        if (!Standby()) {
            return false;
        }
        config_.sync_word = sync_word;
        return hal_.WriteReg(kRegSyncWord, sync_word);
    }

    // Blocking raw packet transmission.
    bool SendPacket(const uint8_t* data, size_t len,
                    uint32_t timeout_ms = 2000U) {
        if (!StartSendAsync(data, len)) {
            return false;
        }
        const uint32_t kMaxWaitMs = std::max<uint32_t>(timeout_ms, 1U);
        for (uint32_t elapsed = 0U; elapsed < kMaxWaitMs; ++elapsed) {
            bool done = false;
            if (!PollTxDone(&done)) {
                (void)Standby();
                return false;
            }
            if (done) {
                return true;
            }
            hal_.DelayMs(1U);
        }

        ++tx_timeout_count_;
        (void)hal_.WriteReg(kRegIrqFlags, kIrqAllMask);
        (void)Standby();
        return false;
    }

    // Non-blocking raw packet transmission (check completion with PollTxDone).
    bool StartSendAsync(const uint8_t* data, size_t len) {
        if (!initialized_ || data == nullptr || len == 0U ||
            len > kMaxPayloadBytes) {
            return false;
        }
        if (!Standby()) {
            return false;
        }
        // Map DIO0 = 01 (TxDone).
        if (!hal_.WriteReg(kRegDioMapping1, kDio0TxDone) ||
            !hal_.WriteReg(kRegIrqFlags, kIrqAllMask) ||
            !hal_.WriteReg(kRegFifoAddrPtr, 0x00U) ||
            !hal_.WriteBurst(kRegFifo, data, len) ||
            !hal_.WriteReg(kRegPayloadLength, static_cast<uint8_t>(len))) {
            return false;
        }
        dio0_irq_pending_ = false;
        if (!SetOpMode(kModeTx)) {
            return false;
        }
        tx_busy_ = true;
        rx_active_ = false;
        return true;
    }

    bool PollTxDone(bool* out_done = nullptr) {
        if (out_done != nullptr) {
            *out_done = false;
        }
        if (!initialized_) {
            return false;
        }
        if (!tx_busy_) {
            if (out_done != nullptr) {
                *out_done = true;
            }
            return true;
        }
        if (hal_.HasDio0() && !dio0_irq_pending_ && !hal_.ReadDio0()) {
            return true;
        }
        dio0_irq_pending_ = false;

        uint8_t irq_flags = 0U;
        if (!hal_.ReadReg(kRegIrqFlags, irq_flags)) {
            return false;
        }
        if ((irq_flags & kIrqTxDone) == 0U) {
            return true;
        }

        (void)hal_.WriteReg(kRegIrqFlags, kIrqTxDone);
        (void)SetOpMode(kModeStdby);
        tx_busy_ = false;
        dio0_irq_pending_ = false;
        ++tx_count_;
        if (out_done != nullptr) {
            *out_done = true;
        }
        return true;
    }

    bool IsTxBusy() const { return tx_busy_; }

    // Typed SOS frame transmission (8-bit SignalType + 16-bit int16 device ID).
    bool SendSos(SignalType type, int16_t device_id,
                 uint32_t timeout_ms = 2000U) {
        return SendSos(SosPacket{type, device_id}, timeout_ms);
    }

    bool SendSos(const SosPacket& packet, uint32_t timeout_ms = 2000U) {
        if (!packet.IsValid()) {
            return false;
        }
        const std::array<uint8_t, SosPacket::kEncodedSize> kBytes =
            packet.Encode();
        return SendPacket(kBytes.data(), kBytes.size(), timeout_ms);
    }

    bool StartSendSosAsync(const SosPacket& packet) {
        if (!packet.IsValid()) {
            return false;
        }
        const std::array<uint8_t, SosPacket::kEncodedSize> kBytes =
            packet.Encode();
        return StartSendAsync(kBytes.data(), kBytes.size());
    }

    // Enter RX Continuous or RX Single mode.
    bool StartReceive(bool continuous = true) {
        if (!initialized_) {
            return false;
        }
        if (!Standby()) {
            return false;
        }
        // Map DIO0 = 00 (RxDone).
        if (!hal_.WriteReg(kRegDioMapping1, kDio0RxDone) ||
            !hal_.WriteReg(kRegIrqFlags, kIrqAllMask) ||
            !hal_.WriteReg(kRegFifoAddrPtr, 0x00U)) {
            return false;
        }
        dio0_irq_pending_ = false;
        if (!SetOpMode(continuous ? kModeRxContinuous : kModeRxSingle)) {
            return false;
        }
        rx_active_ = true;
        return true;
    }

    bool IsRxActive() const { return rx_active_; }

    // Checks whether an RX packet has finished arriving (via DIO0 IRQ/pin or
    // IRQ register).
    bool IsRxReady() {
        if (!initialized_ || tx_busy_) {
            return false;
        }
        if (hal_.HasDio0() && !dio0_irq_pending_ && !hal_.ReadDio0()) {
            return false;
        }
        uint8_t irq_flags = 0U;
        if (!hal_.ReadReg(kRegIrqFlags, irq_flags)) {
            return false;
        }
        if ((irq_flags & kIrqRxTimeout) != 0U) {
            (void)hal_.WriteReg(kRegIrqFlags, kIrqRxTimeout);
            rx_active_ = false;
        }
        if ((irq_flags & kIrqRxDone) == 0U) {
            dio0_irq_pending_ = false;
            return false;
        }
        return true;
    }

    // Reads a pending received packet if ready; discards CRC-failed packets.
    bool ReadPacket(uint8_t* out_buf, size_t max_len, size_t& out_len,
                    RxMetadata* out_meta = nullptr) {
        out_len = 0U;
        if (!initialized_ || out_buf == nullptr || max_len == 0U || tx_busy_) {
            return false;
        }
        if (hal_.HasDio0() && !dio0_irq_pending_ && !hal_.ReadDio0()) {
            return false;
        }
        dio0_irq_pending_ = false;

        uint8_t irq_flags = 0U;
        if (!hal_.ReadReg(kRegIrqFlags, irq_flags)) {
            return false;
        }
        if ((irq_flags & kIrqRxDone) == 0U) {
            return false;
        }

        const bool kCrcError =
            config_.crc_enabled && ((irq_flags & kIrqPayloadCrcError) != 0U);
        if (kCrcError) {
            ++crc_error_count_;
            (void)hal_.WriteReg(
                kRegIrqFlags,
                static_cast<uint8_t>(kIrqRxDone | kIrqPayloadCrcError |
                                     kIrqValidHeader));
            return false;
        }

        uint8_t nb_bytes = 0U;
        uint8_t cur_addr = 0U;
        if (!hal_.ReadReg(kRegRxNbBytes, nb_bytes) ||
            !hal_.ReadReg(kRegFifoRxCurrentAddr, cur_addr)) {
            return false;
        }

        if (nb_bytes == 0U || static_cast<size_t>(nb_bytes) > max_len) {
            (void)hal_.WriteReg(
                kRegIrqFlags,
                static_cast<uint8_t>(kIrqRxDone | kIrqValidHeader));
            return false;
        }

        if (!hal_.WriteReg(kRegFifoAddrPtr, cur_addr) ||
            !hal_.ReadBurst(kRegFifo, out_buf, nb_bytes)) {
            return false;
        }

        if (out_meta != nullptr) {
            uint8_t raw_snr = 0U;
            uint8_t raw_rssi = 0U;
            (void)hal_.ReadReg(kRegPktSnrValue, raw_snr);
            (void)hal_.ReadReg(kRegPktRssiValue, raw_rssi);
            *out_meta = ComputeRxMetadata(raw_rssi, raw_snr, !kCrcError);
        }

        (void)hal_.WriteReg(kRegIrqFlags, static_cast<uint8_t>(
                                              kIrqRxDone | kIrqPayloadCrcError |
                                              kIrqValidHeader));
        out_len = nb_bytes;
        ++rx_count_;
        return true;
    }

    // Receives and decodes a typed 3-byte SOS packet if one is ready.
    bool ReceiveSos(SosPacket& out_packet, RxMetadata* out_meta = nullptr) {
        std::array<uint8_t, kMaxPayloadBytes> rx_buf{};
        size_t rx_len = 0U;
        if (!ReadPacket(rx_buf.data(), rx_buf.size(), rx_len, out_meta)) {
            return false;
        }
        if (!SosPacket::Decode(rx_buf.data(), rx_len, out_packet, true)) {
            ++invalid_packet_count_;
            return false;
        }
        return true;
    }

    bool ReadCurrentRssiDbm(int16_t& out_rssi_dbm) {
        if (!initialized_) {
            return false;
        }
        uint8_t raw_rssi = 0U;
        if (!hal_.ReadReg(kRegRssiValue, raw_rssi)) {
            return false;
        }
        out_rssi_dbm = static_cast<int16_t>(RssiOffsetDbm() + raw_rssi);
        return true;
    }

    uint32_t TxCount() const { return tx_count_; }
    uint32_t RxCount() const { return rx_count_; }
    uint32_t CrcErrorCount() const { return crc_error_count_; }
    uint32_t TxTimeoutCount() const { return tx_timeout_count_; }
    uint32_t InvalidPacketCount() const { return invalid_packet_count_; }

  private:
    // SX127x LoRa Register Map
    static constexpr uint8_t kRegFifo = 0x00U;
    static constexpr uint8_t kRegOpMode = 0x01U;
    static constexpr uint8_t kRegFrfMsb = 0x06U;
    static constexpr uint8_t kRegFrfMid = 0x07U;
    static constexpr uint8_t kRegFrfLsb = 0x08U;
    static constexpr uint8_t kRegPaConfig = 0x09U;
    static constexpr uint8_t kRegPaRamp = 0x0AU;
    static constexpr uint8_t kRegOcp = 0x0BU;
    static constexpr uint8_t kRegLna = 0x0CU;
    static constexpr uint8_t kRegFifoAddrPtr = 0x0DU;
    static constexpr uint8_t kRegFifoTxBaseAddr = 0x0EU;
    static constexpr uint8_t kRegFifoRxBaseAddr = 0x0FU;
    static constexpr uint8_t kRegFifoRxCurrentAddr = 0x10U;
    static constexpr uint8_t kRegIrqFlagsMask = 0x11U;
    static constexpr uint8_t kRegIrqFlags = 0x12U;
    static constexpr uint8_t kRegRxNbBytes = 0x13U;
    static constexpr uint8_t kRegPktSnrValue = 0x19U;
    static constexpr uint8_t kRegPktRssiValue = 0x1AU;
    static constexpr uint8_t kRegRssiValue = 0x1BU;
    static constexpr uint8_t kRegModemConfig1 = 0x1DU;
    static constexpr uint8_t kRegModemConfig2 = 0x1EU;
    static constexpr uint8_t kRegSymbTimeoutLsb = 0x1FU;
    static constexpr uint8_t kRegPreambleMsb = 0x20U;
    static constexpr uint8_t kRegPreambleLsb = 0x21U;
    static constexpr uint8_t kRegPayloadLength = 0x22U;
    static constexpr uint8_t kRegMaxPayloadLength = 0x23U;
    static constexpr uint8_t kRegHopPeriod = 0x24U;
    static constexpr uint8_t kRegModemConfig3 = 0x26U;
    static constexpr uint8_t kRegDetectOptimize = 0x31U;
    static constexpr uint8_t kRegInvertIq = 0x33U;
    static constexpr uint8_t kRegDetectionThreshold = 0x37U;
    static constexpr uint8_t kRegSyncWord = 0x39U;
    static constexpr uint8_t kRegInvertIq2 = 0x3BU;
    static constexpr uint8_t kRegDioMapping1 = 0x40U;
    static constexpr uint8_t kRegDioMapping2 = 0x41U;
    static constexpr uint8_t kRegVersion = 0x42U;
    static constexpr uint8_t kRegPaDac = 0x4DU;

    // OpMode bits
    static constexpr uint8_t kModeLongRangeBit = 0x80U;
    static constexpr uint8_t kModeLowFreqBit = 0x08U;
    static constexpr uint8_t kModeSleep = 0x00U;
    static constexpr uint8_t kModeStdby = 0x01U;
    static constexpr uint8_t kModeTx = 0x03U;
    static constexpr uint8_t kModeRxContinuous = 0x05U;
    static constexpr uint8_t kModeRxSingle = 0x06U;

    // IRQ flags
    static constexpr uint8_t kIrqRxTimeout = 0x80U;
    static constexpr uint8_t kIrqRxDone = 0x40U;
    static constexpr uint8_t kIrqPayloadCrcError = 0x20U;
    static constexpr uint8_t kIrqValidHeader = 0x10U;
    static constexpr uint8_t kIrqTxDone = 0x08U;
    static constexpr uint8_t kIrqAllMask = 0xFFU;

    // DIO0 mapping (bits 7..6 of RegDioMapping1)
    static constexpr uint8_t kDio0RxDone = 0x00U;
    static constexpr uint8_t kDio0TxDone = 0x40U;

    SpiHal hal_{};
    LoRaConfig config_{};
    InitStatus last_init_status_ = InitStatus::kOk;
    uint8_t chip_version_ = 0U;
    bool initialized_ = false;
    bool tx_busy_ = false;
    bool rx_active_ = false;
    bool dio0_irq_enabled_ = false;
    volatile bool dio0_irq_pending_ = false;
    Dio0Callback user_dio0_cb_ = nullptr;
    void* user_dio0_ctx_ = nullptr;
    uint32_t tx_count_ = 0U;
    uint32_t rx_count_ = 0U;
    uint32_t crc_error_count_ = 0U;
    uint32_t tx_timeout_count_ = 0U;
    uint32_t invalid_packet_count_ = 0U;

    static void HalDio0Trampoline(void* context) {
        if (context != nullptr) {
            static_cast<Sx127x*>(context)->OnDio0Irq();
        }
    }

    static constexpr bool IsValidConfig(const LoRaConfig& cfg) {
        if (cfg.frequency_hz < kMinFreqHz || cfg.frequency_hz > kMaxFreqHz) {
            return false;
        }
        const uint8_t kSf = static_cast<uint8_t>(cfg.spreading_factor);
        if (kSf < 6U || kSf > 12U) {
            return false;
        }
        if (static_cast<uint8_t>(cfg.bandwidth) >
            static_cast<uint8_t>(LoRaBandwidth::kBw500kHz)) {
            return false;
        }
        const uint8_t kCr = static_cast<uint8_t>(cfg.coding_rate);
        if (kCr < 1U || kCr > 4U) {
            return false;
        }
        if (cfg.preamble_length < 6U || cfg.rx_symbol_timeout < 4U ||
            cfg.rx_symbol_timeout > 1023U) {
            return false;
        }
        return true;
    }

    static constexpr uint32_t FrequencyToFrf(uint32_t freq_hz) {
        constexpr uint64_t kFxoscHz = 32'000'000ULL;
        return static_cast<uint32_t>(
            ((static_cast<uint64_t>(freq_hz) << 19U) + (kFxoscHz / 2ULL)) /
            kFxoscHz);
    }

    static constexpr bool NeedsLowDataRateOptimize(LoRaSpreadingFactor sf,
                                                   LoRaBandwidth bw) {
        const uint64_t kSymbolNum = 1ULL << static_cast<uint8_t>(sf);
        const uint64_t kBwHz = BandwidthToHz(bw);
        // Enable when T_sym = 2^SF / BW > 16 ms.
        return (kSymbolNum * 1000ULL) > (16ULL * kBwHz);
    }

    int16_t RssiOffsetDbm() const {
        return (config_.frequency_hz <= kLowFreqBandLimitHz) ? -164 : -157;
    }

    RxMetadata ComputeRxMetadata(uint8_t raw_rssi, uint8_t raw_snr,
                                 bool crc_ok) const {
        RxMetadata meta{};
        meta.raw_rssi = raw_rssi;
        meta.snr_quarter_db = static_cast<int8_t>(raw_snr);
        meta.snr_db = static_cast<float>(meta.snr_quarter_db) * 0.25F;
        meta.crc_ok = crc_ok;

        const int32_t kOffset = RssiOffsetDbm();
        if (meta.snr_quarter_db < 0) {
            meta.rssi_dbm = static_cast<int16_t>(
                kOffset + static_cast<int32_t>(raw_rssi) +
                (static_cast<int32_t>(meta.snr_quarter_db) / 4));
        } else {
            meta.rssi_dbm = static_cast<int16_t>(
                kOffset + ((static_cast<int32_t>(raw_rssi) * 16) / 15));
        }
        return meta;
    }

    bool SetOpMode(uint8_t mode) {
        const uint8_t kLowFreqBit =
            (config_.frequency_hz <= kLowFreqBandLimitHz) ? kModeLowFreqBit
                                                          : 0x00U;
        const uint8_t kRegVal = static_cast<uint8_t>(
            kModeLongRangeBit | kLowFreqBit | (mode & 0x07U));
        return hal_.WriteReg(kRegOpMode, kRegVal);
    }

    bool ApplyFrequency(uint32_t frequency_hz) {
        const uint32_t kFrf = FrequencyToFrf(frequency_hz);
        const std::array<uint8_t, 3> kFrfBytes = {
            static_cast<uint8_t>((kFrf >> 16U) & 0xFFU),
            static_cast<uint8_t>((kFrf >> 8U) & 0xFFU),
            static_cast<uint8_t>(kFrf & 0xFFU),
        };
        return hal_.WriteBurst(kRegFrfMsb, kFrfBytes.data(), kFrfBytes.size());
    }

    bool ApplyTxPower(int8_t power_dbm, bool use_pa_boost) {
        if (use_pa_boost) {
            const int8_t kClamped =
                std::clamp<int8_t>(power_dbm, int8_t{2}, int8_t{20});
            const bool kHighPower = kClamped > 17;
            // 140 mA OCP threshold (0x20 | 0x11) for PA_BOOST reliability.
            if (!hal_.WriteReg(kRegOcp, 0x31U) ||
                !hal_.WriteReg(kRegPaDac, kHighPower ? 0x87U : 0x84U)) {
                return false;
            }
            const uint8_t kOutPower = static_cast<uint8_t>(
                kHighPower ? (kClamped - 5) : (kClamped - 2));
            const uint8_t kPaConfig = static_cast<uint8_t>(
                0x80U | (0x07U << 4U) | (kOutPower & 0x0FU));
            return hal_.WriteReg(kRegPaConfig, kPaConfig);
        }

        const int8_t kClamped =
            std::clamp<int8_t>(power_dbm, int8_t{0}, int8_t{14});
        if (!hal_.WriteReg(kRegOcp, 0x2BU) ||
            !hal_.WriteReg(kRegPaDac, 0x84U)) {
            return false;
        }
        const uint8_t kPaConfig = static_cast<uint8_t>(
            (0x04U << 4U) | (static_cast<uint8_t>(kClamped) & 0x0FU));
        return hal_.WriteReg(kRegPaConfig, kPaConfig);
    }

    uint8_t ExpectedModemConfig1() const {
        const uint8_t kBw = static_cast<uint8_t>(config_.bandwidth) & 0x0FU;
        const uint8_t kCr = static_cast<uint8_t>(config_.coding_rate) & 0x07U;
        const uint8_t kImplicit = config_.implicit_header ? 0x01U : 0x00U;
        return static_cast<uint8_t>((kBw << 4U) | (kCr << 1U) | kImplicit);
    }

    bool ApplyModemConfig() {
        const uint8_t kCfg1 = ExpectedModemConfig1();
        const uint8_t kSf =
            static_cast<uint8_t>(config_.spreading_factor) & 0x0FU;
        const uint8_t kCrcBit = config_.crc_enabled ? 0x04U : 0x00U;
        const uint8_t kTimeoutMsb =
            static_cast<uint8_t>((config_.rx_symbol_timeout >> 8U) & 0x03U);
        const uint8_t kCfg2 =
            static_cast<uint8_t>((kSf << 4U) | kCrcBit | kTimeoutMsb);
        const uint8_t kTimeoutLsb =
            static_cast<uint8_t>(config_.rx_symbol_timeout & 0xFFU);

        const bool kLdro = NeedsLowDataRateOptimize(config_.spreading_factor,
                                                    config_.bandwidth);
        // AgcAutoOn = bit 2 (0x04), LowDataRateOptimize = bit 3 (0x08).
        const uint8_t kCfg3 =
            static_cast<uint8_t>(0x04U | (kLdro ? 0x08U : 0x00U));

        const bool kIsSf6 =
            config_.spreading_factor == LoRaSpreadingFactor::kSf6;
        const uint8_t kDetectOpt = kIsSf6 ? 0xC5U : 0xC3U;
        const uint8_t kDetectThresh = kIsSf6 ? 0x0CU : 0x0AU;

        return hal_.WriteReg(kRegModemConfig1, kCfg1) &&
               hal_.WriteReg(kRegModemConfig2, kCfg2) &&
               hal_.WriteReg(kRegSymbTimeoutLsb, kTimeoutLsb) &&
               hal_.WriteReg(kRegModemConfig3, kCfg3) &&
               hal_.WriteReg(kRegDetectOptimize, kDetectOpt) &&
               hal_.WriteReg(kRegDetectionThreshold, kDetectThresh);
    }

    bool ApplyPreambleAndSync() {
        const std::array<uint8_t, 2> kPreamble = {
            static_cast<uint8_t>((config_.preamble_length >> 8U) & 0xFFU),
            static_cast<uint8_t>(config_.preamble_length & 0xFFU),
        };
        return hal_.WriteBurst(kRegPreambleMsb, kPreamble.data(),
                               kPreamble.size()) &&
               hal_.WriteReg(kRegSyncWord, config_.sync_word);
    }

    bool ApplyInvertIq() {
        return hal_.WriteReg(kRegInvertIq, config_.invert_iq ? 0x67U : 0x27U) &&
               hal_.WriteReg(kRegInvertIq2, config_.invert_iq ? 0x19U : 0x1DU);
    }

    bool VerifyConfiguration() {
        const uint32_t kExpectedFrf = FrequencyToFrf(config_.frequency_hz);
        std::array<uint8_t, 3> frf_rb{};
        uint8_t cfg1_rb = 0U;
        uint8_t sync_rb = 0U;
        if (!hal_.ReadBurst(kRegFrfMsb, frf_rb.data(), frf_rb.size()) ||
            !hal_.ReadReg(kRegModemConfig1, cfg1_rb) ||
            !hal_.ReadReg(kRegSyncWord, sync_rb)) {
            return false;
        }
        const uint32_t kActualFrf = (static_cast<uint32_t>(frf_rb[0]) << 16U) |
                                    (static_cast<uint32_t>(frf_rb[1]) << 8U) |
                                    static_cast<uint32_t>(frf_rb[2]);
        return kActualFrf == kExpectedFrf &&
               cfg1_rb == ExpectedModemConfig1() &&
               sync_rb == config_.sync_word;
    }
};

#if BHL_LORA_HAS_PICO_SDK
using LoRa = Sx127x<PicoLoraSpiHal>;
#endif

}  // namespace bhl
