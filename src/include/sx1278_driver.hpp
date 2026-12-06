#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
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

// ============================================================================
// 1. SOS Wire Protocol (3-byte big-endian frame matching esp32-mockup/main.py)
// ============================================================================
enum class SignalType : uint8_t {
    kUnknown = 0U,
    kManual = 1U,
    kKinetic = 2U,
    kGas = 3U,
};

struct SosPacket {
    SignalType signal_type = SignalType::kUnknown;
    int16_t device_id = 1;

    static constexpr size_t kWireSize = 3U;

    constexpr bool IsValid() const {
        return signal_type == SignalType::kManual ||
               signal_type == SignalType::kKinetic ||
               signal_type == SignalType::kGas;
    }

    bool Encode(uint8_t* out, size_t len) const {
        if (out == nullptr || len < kWireSize || !IsValid()) {
            return false;
        }
        const uint16_t kRawId = static_cast<uint16_t>(device_id);
        out[0] = static_cast<uint8_t>(signal_type);
        out[1] = static_cast<uint8_t>((kRawId >> 8U) & 0xFFU);
        out[2] = static_cast<uint8_t>(kRawId & 0xFFU);
        return true;
    }

    static bool Decode(const uint8_t* data, size_t len, SosPacket& out) {
        if (data == nullptr || len != kWireSize) {
            return false;
        }
        const uint8_t kType = data[0];
        if (kType < static_cast<uint8_t>(SignalType::kManual) ||
            kType > static_cast<uint8_t>(SignalType::kGas)) {
            return false;
        }
        const uint16_t kRawId =
            static_cast<uint16_t>((static_cast<uint16_t>(data[1]) << 8U) |
                                  static_cast<uint16_t>(data[2]));
        out.signal_type = static_cast<SignalType>(kType);
        out.device_id = static_cast<int16_t>(kRawId);
        return true;
    }
};

// ============================================================================
// 2. Pico W SPI0 Hardware Abstraction Layer (Strictly isolated from SPI1 LCD)
// ============================================================================
// SX1278 <-> Pico W (SPI0):
//   - MISO -> GP16 (SPI0 RX)
//   - CS   -> GP17 (software-controlled GPIO CSn)
//   - SCK  -> GP18 (SPI0 SCK)
//   - MOSI -> GP19 (SPI0 TX)
//   - RST  -> GP20 (GPIO active-low reset)
//
// Any custom HAL for host unit tests must provide:
//   bool Init();
//   void Deinit();
//   void SetCs(bool active);
//   void SetReset(bool active);
//   void DelayMs(uint32_t ms) const;
//   uint32_t NowMs() const;
//   bool WriteBytes(const uint8_t* data, size_t len);
//   bool ReadBytes(uint8_t* data, size_t len);

#if BHL_LORA_HAS_PICO_SDK

struct PicoLoRaSpiConfig {
    spi_inst_t* spi = spi0;
    uint8_t miso = 16U;
    uint8_t cs = 17U;
    uint8_t sck = 18U;
    uint8_t mosi = 19U;
    uint8_t reset = 20U;
    uint32_t baudrate_hz = 2'000'000U;

    static PicoLoRaSpiConfig Default() { return PicoLoRaSpiConfig{}; }
};

class PicoLoRaSpiHal {
  public:
    explicit PicoLoRaSpiHal(
        const PicoLoRaSpiConfig& config = PicoLoRaSpiConfig::Default())
        : config_(config) {}

    ~PicoLoRaSpiHal() { Deinit(); }

    PicoLoRaSpiHal(const PicoLoRaSpiHal&) = delete;
    PicoLoRaSpiHal& operator=(const PicoLoRaSpiHal&) = delete;

    PicoLoRaSpiHal(PicoLoRaSpiHal&& other) noexcept
        : config_(other.config_), initialized_(other.initialized_) {
        other.initialized_ = false;
    }

    PicoLoRaSpiHal& operator=(PicoLoRaSpiHal&& other) noexcept {
        if (this != &other) {
            Deinit();
            config_ = other.config_;
            initialized_ = other.initialized_;
            other.initialized_ = false;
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
            config_.baudrate_hz == 0U || !IsValidUserGpio(config_.cs) ||
            !IsValidSpiMisoPin(config_.spi, config_.miso) ||
            !IsValidSpiSckPin(config_.spi, config_.sck) ||
            !IsValidSpiMosiPin(config_.spi, config_.mosi)) {
            return false;
        }
        if (config_.reset != 0xFFU && !IsValidUserGpio(config_.reset)) {
            return false;
        }

        const std::array<uint8_t, 5> kPins = {
            config_.miso, config_.cs, config_.sck, config_.mosi, config_.reset,
        };
        for (size_t i = 0U; i < kPins.size(); ++i) {
            if (kPins[i] == 0xFFU) {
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

        // Software-controlled CS keeps NSS low across multi-byte transfers.
        gpio_init(config_.cs);
        gpio_set_dir(config_.cs, true);
        gpio_put(config_.cs, true);

        if (config_.reset != 0xFFU) {
            gpio_init(config_.reset);
            gpio_set_dir(config_.reset, true);
            gpio_put(config_.reset, true);
        }

        initialized_ = true;
        return true;
    }

    void Deinit() {
        if (!initialized_) {
            return;
        }
        gpio_put(config_.cs, true);
        spi_deinit(config_.spi);
        initialized_ = false;
    }

    void SetCs(bool active) const { gpio_put(config_.cs, !active); }

    void SetReset(bool active) const {
        if (config_.reset != 0xFFU) {
            gpio_put(config_.reset, !active);
        }
    }

    void DelayMs(uint32_t ms) const { sleep_ms(ms); }

    uint32_t NowMs() const { return to_ms_since_boot(get_absolute_time()); }

    bool WriteBytes(const uint8_t* data, size_t len) {
        if (!initialized_ || data == nullptr || len == 0U) {
            return false;
        }
        const int kWritten = spi_write_blocking(config_.spi, data, len);
        return kWritten == static_cast<int>(len);
    }

    bool ReadBytes(uint8_t* data, size_t len) {
        if (!initialized_ || data == nullptr || len == 0U) {
            return false;
        }
        const int kRead = spi_read_blocking(config_.spi, 0x00U, data, len);
        return kRead == static_cast<int>(len);
    }

  private:
    PicoLoRaSpiConfig config_{};
    bool initialized_ = false;
};

#endif  // BHL_LORA_HAS_PICO_SDK

// ============================================================================
// 3. SX1278 LoRa Radio Driver (Zero-Heap, Non-Blocking TX/RX Support)
// ============================================================================
struct LoRaConfig {
    uint32_t freq_hz = 433'000'000U;
    uint8_t tx_power_dbm = 2U;  // Minimum PA_BOOST power (2 dBm) to save power
    uint8_t spreading_factor = 7U;
    uint32_t bandwidth_hz = 125'000U;
    uint8_t coding_rate = 5U;
    uint8_t sync_word = 0x12U;
    bool crc_enabled = true;
    bool rx_after_tx = false;  // Sleep after TX by default (~0.2 uA idle)

    static LoRaConfig Default() { return LoRaConfig{}; }
};

template <typename Hal>
class Sx1278 {
  public:
    enum class TxStatus : uint8_t {
        kIdle = 0U,
        kInProgress = 1U,
        kDone = 2U,
        kTimeout = 3U,
    };

    struct RxPacket {
        std::array<uint8_t, 255> data{};
        uint8_t len = 0U;
        int16_t rssi_dbm = 0;
        int16_t snr_quarter_db = 0;
    };

    Sx1278() = default;
    explicit Sx1278(Hal hal) : hal_(std::move(hal)) {}

    template <typename HalConfig>
    explicit Sx1278(const HalConfig& config) : hal_(config) {}

    bool Init(const LoRaConfig& config = LoRaConfig::Default()) {
        if (BandwidthRegBits(config.bandwidth_hz) == 0xFFU) {
            return false;
        }
        if (!hal_.Init()) {
            return false;
        }

        config_ = config;
        initialized_ = false;
        tx_active_ = false;

        hal_.SetCs(false);
        Reset();

        version_ = ReadReg(kRegVersion);
        if (version_ != kExpectedVersion) {
            return false;
        }

        // LongRangeMode (bit 7) can only be changed while in Sleep mode.
        const uint8_t kLf = LowFreqBit();
        WriteReg(kRegOpMode, static_cast<uint8_t>(kModeSleep | kLf));
        WriteReg(kRegOpMode,
                 static_cast<uint8_t>(kModeLoRa | kModeSleep | kLf));
        if ((ReadReg(kRegOpMode) & kModeLoRa) == 0U) {
            return false;
        }

        SetFrequency(config_.freq_hz);
        WriteReg(kRegFifoTxBaseAddr, 0x00U);
        WriteReg(kRegFifoRxBaseAddr, 0x00U);
        WriteReg(kRegMaxPayloadLength, 0xFFU);
        WriteReg(kRegLna, 0x23U);
        WriteReg(kRegHopPeriod, 0x00U);
        WriteReg(kRegIrqFlagsMask, 0x00U);
        WriteReg(kRegIrqFlags, 0xFFU);
        WriteReg(kRegPreambleMsb, 0x00U);
        WriteReg(kRegPreambleLsb, 0x08U);

        if (!SetModemConfig(config_.spreading_factor, config_.bandwidth_hz,
                            config_.coding_rate, config_.crc_enabled)) {
            return false;
        }
        WriteReg(kRegInvertIq, 0x27U);
        WriteReg(kRegInvertIq2, 0x1DU);
        WriteReg(kRegSyncWord, config_.sync_word);
        SetTxPower(config_.tx_power_dbm);
        if (config_.rx_after_tx) {
            Standby();
        } else {
            Sleep();
        }

        initialized_ = true;
        return true;
    }

    void Deinit() {
        tx_active_ = false;
        initialized_ = false;
        hal_.Deinit();
    }

    bool IsInitialized() const { return initialized_; }
    uint8_t Version() const { return version_; }
    const LoRaConfig& Config() const { return config_; }
    Hal& GetHal() { return hal_; }
    const Hal& GetHal() const { return hal_; }

    void Reset() {
        hal_.SetReset(true);
        hal_.DelayMs(10U);
        hal_.SetReset(false);
        hal_.DelayMs(10U);
    }

    void Sleep() { SetOpMode(kModeSleep); }
    void Standby() { SetOpMode(kModeStdby); }

    bool StartReceive() {
        if (!initialized_) {
            return false;
        }
        WriteReg(kRegDioMapping1, 0x00U);  // DIO0 = RxDone
        WriteReg(kRegIrqFlags, 0xFFU);
        WriteReg(kRegFifoAddrPtr, 0x00U);
        SetOpMode(kModeRxContinuous);
        return true;
    }

    bool StartSend(const uint8_t* payload, uint8_t len,
                   uint32_t timeout_ms = 5000U) {
        if (!initialized_ || payload == nullptr || len == 0U) {
            return false;
        }
        Standby();
        WriteReg(kRegDioMapping1, 0x40U);  // DIO0 = TxDone
        WriteReg(kRegIrqFlags, 0xFFU);
        WriteReg(kRegFifoAddrPtr, 0x00U);
        WriteFifo(payload, len);
        WriteReg(kRegPayloadLength, len);
        SetOpMode(kModeTx);

        tx_active_ = true;
        tx_start_ms_ = hal_.NowMs();
        tx_timeout_ms_ = timeout_ms;
        return true;
    }

    bool StartSendSos(const SosPacket& pkt, uint32_t timeout_ms = 5000U) {
        std::array<uint8_t, SosPacket::kWireSize> frame{};
        if (!pkt.Encode(frame.data(), frame.size())) {
            return false;
        }
        return StartSend(frame.data(), static_cast<uint8_t>(frame.size()),
                         timeout_ms);
    }

    TxStatus PollTxDone() {
        if (!tx_active_) {
            return TxStatus::kIdle;
        }
        const uint8_t kIrq = ReadReg(kRegIrqFlags);
        if ((kIrq & kIrqTxDone) != 0U) {
            WriteReg(kRegIrqFlags, kIrqTxDone);
            tx_active_ = false;
            if (config_.rx_after_tx) {
                StartReceive();
            } else {
                Sleep();
            }
            return TxStatus::kDone;
        }
        const uint32_t kElapsedMs = hal_.NowMs() - tx_start_ms_;
        if (kElapsedMs > tx_timeout_ms_) {
            tx_active_ = false;
            if (config_.rx_after_tx) {
                Standby();
            } else {
                Sleep();
            }
            return TxStatus::kTimeout;
        }
        return TxStatus::kInProgress;
    }

    bool Send(const uint8_t* payload, uint8_t len,
              uint32_t timeout_ms = 5000U) {
        if (!StartSend(payload, len, timeout_ms)) {
            return false;
        }
        while (true) {
            const TxStatus kStatus = PollTxDone();
            if (kStatus == TxStatus::kDone) {
                return true;
            }
            if (kStatus == TxStatus::kTimeout || kStatus == TxStatus::kIdle) {
                return false;
            }
            hal_.DelayMs(2U);
        }
    }

    bool SendSos(const SosPacket& pkt, uint32_t timeout_ms = 5000U) {
        std::array<uint8_t, SosPacket::kWireSize> frame{};
        if (!pkt.Encode(frame.data(), frame.size())) {
            return false;
        }
        return Send(frame.data(), static_cast<uint8_t>(frame.size()),
                    timeout_ms);
    }

    bool PollReceive(RxPacket& out) {
        if (!initialized_ || tx_active_) {
            return false;
        }
        const uint8_t kIrq = ReadReg(kRegIrqFlags);
        if ((kIrq & kIrqRxDone) == 0U) {
            return false;
        }
        WriteReg(kRegIrqFlags,
                 static_cast<uint8_t>(kIrqRxDone | kIrqPayloadCrcError |
                                      kIrqValidHeader));
        if ((kIrq & kIrqPayloadCrcError) != 0U) {
            return false;
        }

        const uint8_t kLen = ReadReg(kRegRxNbBytes);
        const uint8_t kRxAddr = ReadReg(kRegFifoRxCurrentAddr);
        WriteReg(kRegFifoAddrPtr, kRxAddr);
        if (kLen > 0U) {
            ReadFifo(out.data.data(), kLen);
        }
        out.len = kLen;

        const uint8_t kRawRssi = ReadReg(kRegPktRssiValue);
        const int16_t kRssiOffset =
            (config_.freq_hz <= kLowFreqBandLimitHz) ? 164 : 157;
        out.rssi_dbm = static_cast<int16_t>(kRawRssi) - kRssiOffset;

        const uint8_t kRawSnr = ReadReg(kRegPktSnrValue);
        out.snr_quarter_db = static_cast<int16_t>(static_cast<int8_t>(kRawSnr));
        return true;
    }

  private:
    static constexpr uint8_t kExpectedVersion = 0x12U;
    static constexpr uint32_t kLowFreqBandLimitHz = 525'000'000U;

    // Register addresses
    static constexpr uint8_t kRegFifo = 0x00U;
    static constexpr uint8_t kRegOpMode = 0x01U;
    static constexpr uint8_t kRegFrfMsb = 0x06U;
    static constexpr uint8_t kRegFrfMid = 0x07U;
    static constexpr uint8_t kRegFrfLsb = 0x08U;
    static constexpr uint8_t kRegPaConfig = 0x09U;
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
    static constexpr uint8_t kRegModemConfig1 = 0x1DU;
    static constexpr uint8_t kRegModemConfig2 = 0x1EU;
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
    static constexpr uint8_t kRegVersion = 0x42U;
    static constexpr uint8_t kRegPaDac = 0x4DU;

    // Operating modes
    static constexpr uint8_t kModeLoRa = 0x80U;
    static constexpr uint8_t kModeLowFreq = 0x08U;
    static constexpr uint8_t kModeSleep = 0x00U;
    static constexpr uint8_t kModeStdby = 0x01U;
    static constexpr uint8_t kModeTx = 0x03U;
    static constexpr uint8_t kModeRxContinuous = 0x05U;

    // IRQ flags
    static constexpr uint8_t kIrqTxDone = 0x08U;
    static constexpr uint8_t kIrqValidHeader = 0x10U;
    static constexpr uint8_t kIrqPayloadCrcError = 0x20U;
    static constexpr uint8_t kIrqRxDone = 0x40U;

    Hal hal_{};
    LoRaConfig config_{};
    uint8_t version_ = 0U;
    bool initialized_ = false;
    bool tx_active_ = false;
    uint32_t tx_start_ms_ = 0U;
    uint32_t tx_timeout_ms_ = 5000U;

    static constexpr uint8_t BandwidthRegBits(uint32_t bw_hz) {
        switch (bw_hz) {
            case 7'800U:
                return 0x00U;
            case 10'400U:
                return 0x10U;
            case 15'600U:
                return 0x20U;
            case 20'800U:
                return 0x30U;
            case 31'250U:
                return 0x40U;
            case 41'700U:
                return 0x50U;
            case 62'500U:
                return 0x60U;
            case 125'000U:
                return 0x70U;
            case 250'000U:
                return 0x80U;
            case 500'000U:
                return 0x90U;
            default:
                return 0xFFU;
        }
    }

    uint8_t LowFreqBit() const {
        return (config_.freq_hz <= kLowFreqBandLimitHz) ? kModeLowFreq : 0x00U;
    }

    void SetOpMode(uint8_t mode) {
        WriteReg(kRegOpMode, static_cast<uint8_t>(kModeLoRa | LowFreqBit() |
                                                  (mode & 0x07U)));
    }

    void SetFrequency(uint32_t freq_hz) {
        config_.freq_hz = freq_hz;
        const uint64_t kFrf =
            ((static_cast<uint64_t>(freq_hz) << 19U) + 16'000'000ULL) /
            32'000'000ULL;
        WriteReg(kRegFrfMsb, static_cast<uint8_t>((kFrf >> 16U) & 0xFFU));
        WriteReg(kRegFrfMid, static_cast<uint8_t>((kFrf >> 8U) & 0xFFU));
        WriteReg(kRegFrfLsb, static_cast<uint8_t>(kFrf & 0xFFU));
    }

    void SetTxPower(uint8_t level) {
        const uint8_t kClamped = std::clamp<uint8_t>(level, 2U, 20U);
        WriteReg(kRegOcp, 0x31U);  // 140 mA OCP for PA_BOOST
        uint8_t out_power = 0U;
        if (kClamped > 17U) {
            WriteReg(kRegPaDac, 0x87U);
            out_power = static_cast<uint8_t>((kClamped - 5U) & 0x0FU);
        } else {
            WriteReg(kRegPaDac, 0x84U);
            out_power = static_cast<uint8_t>((kClamped - 2U) & 0x0FU);
        }
        WriteReg(kRegPaConfig, static_cast<uint8_t>(0x80U | 0x70U | out_power));
    }

    bool SetModemConfig(uint8_t sf, uint32_t bw_hz, uint8_t cr, bool crc) {
        const uint8_t kBwBits = BandwidthRegBits(bw_hz);
        if (kBwBits == 0xFFU) {
            return false;
        }
        const uint8_t kSf = std::clamp<uint8_t>(sf, 7U, 12U);
        const uint8_t kCr = std::clamp<uint8_t>(cr, 5U, 8U);
        const uint8_t kCrBits = static_cast<uint8_t>((kCr - 4U) << 1U);
        WriteReg(kRegModemConfig1, static_cast<uint8_t>(kBwBits | kCrBits));

        const uint8_t kCrcBit = crc ? 0x04U : 0x00U;
        WriteReg(kRegModemConfig2, static_cast<uint8_t>((kSf << 4U) | kCrcBit));

        // Enable AGC auto and LowDataRateOptimize if symbol time > 16 ms.
        uint8_t mc3 = 0x04U;
        if (((uint64_t{1U} << kSf) * 1000ULL) >
            (16ULL * static_cast<uint64_t>(bw_hz))) {
            mc3 |= 0x08U;
        }
        WriteReg(kRegModemConfig3, mc3);
        WriteReg(kRegDetectOptimize, 0xC3U);
        WriteReg(kRegDetectionThreshold, 0x0AU);
        return true;
    }

    uint8_t ReadReg(uint8_t addr) {
        const uint8_t kAddr = static_cast<uint8_t>(addr & 0x7FU);
        uint8_t val = 0U;
        hal_.SetCs(true);
        (void)hal_.WriteBytes(&kAddr, 1U);
        (void)hal_.ReadBytes(&val, 1U);
        hal_.SetCs(false);
        return val;
    }

    void WriteReg(uint8_t addr, uint8_t val) {
        const std::array<uint8_t, 2> kBuf = {
            static_cast<uint8_t>(addr | 0x80U),
            val,
        };
        hal_.SetCs(true);
        (void)hal_.WriteBytes(kBuf.data(), kBuf.size());
        hal_.SetCs(false);
    }

    void WriteFifo(const uint8_t* data, uint8_t len) {
        const uint8_t kAddr = static_cast<uint8_t>(kRegFifo | 0x80U);
        hal_.SetCs(true);
        (void)hal_.WriteBytes(&kAddr, 1U);
        (void)hal_.WriteBytes(data, len);
        hal_.SetCs(false);
    }

    void ReadFifo(uint8_t* data, uint8_t len) {
        const uint8_t kAddr = static_cast<uint8_t>(kRegFifo & 0x7FU);
        hal_.SetCs(true);
        (void)hal_.WriteBytes(&kAddr, 1U);
        (void)hal_.ReadBytes(data, len);
        hal_.SetCs(false);
    }
};

#if BHL_LORA_HAS_PICO_SDK
using LoRaRadio = Sx1278<PicoLoRaSpiHal>;
#endif

}  // namespace bhl
