#include <array>
#include <cctype>
#include <cstdint>
#include <cstdio>

#include "lora.hpp"
#include "pico/cyw43_arch.h"
#include "pico/stdio_usb.h"
#include "pico/stdlib.h"

namespace {

constexpr int16_t kDefaultDeviceId = 101;
constexpr uint32_t kAutoTxPeriodMs = 3000U;

const char* InitStatusToString(bhl::LoRa::InitStatus status) {
    switch (status) {
        case bhl::LoRa::InitStatus::kOk:
            return "OK";
        case bhl::LoRa::InitStatus::kInvalidConfig:
            return "INVALID_CONFIG";
        case bhl::LoRa::InitStatus::kHalInitFailed:
            return "HAL_INIT_FAILED";
        case bhl::LoRa::InitStatus::kVersionReadFailed:
            return "VERSION_READ_FAILED";
        case bhl::LoRa::InitStatus::kVersionMismatch:
            return "VERSION_MISMATCH";
        case bhl::LoRa::InitStatus::kModeSetFailed:
            return "MODE_SET_FAILED";
        case bhl::LoRa::InitStatus::kConfigWriteFailed:
            return "CONFIG_WRITE_FAILED";
        case bhl::LoRa::InitStatus::kVerifyFailed:
            return "VERIFY_FAILED";
        default:
            return "UNKNOWN";
    }
}

void SetBoardLed(bool cyw43_ok, bool on) {
    if (cyw43_ok) {
        cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, on);
    }
}

void PrintBanner(const bhl::LoRa& lora, int16_t device_id, bool auto_tx) {
    const bhl::LoRaConfig& kCfg = lora.Config();
    std::printf("\n====================================================\n");
    std::printf(" BHL LoRa SX127x 868 MHz TX/RX Terminal Test\n");
    std::printf("====================================================\n");
    std::printf(" Pins : MISO=GP16 NSS=GP17 SCK=GP18 MOSI=GP19\n");
    std::printf("        RST=GP20 DIO0=GP21 (IRQ=%s)\n",
                lora.IsDio0IrqEnabled() ? "ON" : "OFF");
    std::printf(" RF   : %lu Hz | SF%u | BW=125kHz | CR=4/%u | Sync=0x%02X\n",
                static_cast<unsigned long>(kCfg.frequency_hz),
                static_cast<unsigned>(kCfg.spreading_factor),
                static_cast<unsigned>(kCfg.coding_rate) + 4U, kCfg.sync_word);
    std::printf(" Node : device_id=%d | auto_tx=%s (every %lu ms)\n",
                static_cast<int>(device_id), auto_tx ? "ON" : "OFF",
                static_cast<unsigned long>(kAutoTxPeriodMs));
    std::printf(" Keys : [1]=SOS_MANUAL [2]=SOS_KINETIC [3]=SOS_GAS\n");
    std::printf("        [a]=toggle auto-TX [r]=stats+RSSI [h]=help\n");
    std::printf("====================================================\n");
    std::fflush(stdout);
}

void PrintStats(bhl::LoRa& lora) {
    int16_t rssi = 0;
    const bool kRssiOk = lora.ReadCurrentRssiDbm(rssi);
    std::printf("[STATS] tx=%lu rx=%lu crc_err=%lu tx_to=%lu bad_sos=%lu",
                static_cast<unsigned long>(lora.TxCount()),
                static_cast<unsigned long>(lora.RxCount()),
                static_cast<unsigned long>(lora.CrcErrorCount()),
                static_cast<unsigned long>(lora.TxTimeoutCount()),
                static_cast<unsigned long>(lora.InvalidPacketCount()));
    if (kRssiOk) {
        std::printf(" | noise_rssi=%d dBm\n", static_cast<int>(rssi));
    } else {
        std::printf(" | noise_rssi=ERR\n");
    }
    std::fflush(stdout);
}

bool TransmitSosAndResumeRx(bhl::LoRa& lora, bhl::SignalType type,
                            int16_t device_id, bool cyw43_ok) {
    const bhl::SosPacket kPkt{type, device_id};
    const auto kBytes = kPkt.Encode();

    SetBoardLed(cyw43_ok, true);
    const bool kSent = lora.SendSos(kPkt, 2000U);
    (void)lora.StartReceive(true);
    SetBoardLed(cyw43_ok, false);

    if (kSent) {
        std::printf("[TX #%lu] %s id=%d bytes=[%02X %02X %02X]\n",
                    static_cast<unsigned long>(lora.TxCount()),
                    bhl::SignalTypeToString(type), static_cast<int>(device_id),
                    kBytes[0], kBytes[1], kBytes[2]);
    } else {
        std::printf("[TX ERR] failed/timeout sending %s id=%d (tx_to=%lu)\n",
                    bhl::SignalTypeToString(type), static_cast<int>(device_id),
                    static_cast<unsigned long>(lora.TxTimeoutCount()));
    }
    std::fflush(stdout);
    return kSent;
}

void PrintReceivedPacket(const uint8_t* buf, size_t len,
                         const bhl::RxMetadata& meta, uint32_t rx_num) {
    bhl::SosPacket sos{};
    if (bhl::SosPacket::Decode(buf, len, sos, true)) {
        std::printf(
            "[RX #%lu] SOS type=%s id=%d | RSSI=%d dBm SNR=%.2f dB | "
            "bytes=[%02X %02X %02X]\n",
            static_cast<unsigned long>(rx_num),
            bhl::SignalTypeToString(sos.signal_type),
            static_cast<int>(sos.device_id), static_cast<int>(meta.rssi_dbm),
            static_cast<double>(meta.snr_db), buf[0], buf[1], buf[2]);
    } else {
        std::printf("[RX #%lu] RAW len=%u | RSSI=%d dBm SNR=%.2f dB | ascii=\"",
                    static_cast<unsigned long>(rx_num),
                    static_cast<unsigned>(len), static_cast<int>(meta.rssi_dbm),
                    static_cast<double>(meta.snr_db));
        for (size_t i = 0; i < len; ++i) {
            const unsigned char kCh = static_cast<unsigned char>(buf[i]);
            std::putchar(std::isprint(kCh) ? static_cast<int>(kCh) : '.');
        }
        std::printf("\" hex=[");
        for (size_t i = 0; i < len; ++i) {
            std::printf("%s%02X", (i == 0U) ? "" : " ", buf[i]);
        }
        std::printf("]\n");
    }
    std::fflush(stdout);
}

}  // namespace

int main() {
    stdio_init_all();
    const bool kCyw43Ok = (cyw43_arch_init() == 0);
    SetBoardLed(kCyw43Ok, true);

    bhl::LoRa lora;
    const bhl::LoRaConfig kRfCfg = bhl::LoRaConfig::Default();

    while (!lora.Init(kRfCfg)) {
        std::printf(
            "[INIT ERR] status=%s chip_ver=0x%02X (expected 0x12). "
            "Check SPI0 GP16..GP21 wiring, retrying...\n",
            InitStatusToString(lora.LastInitStatus()), lora.ChipVersion());
        std::fflush(stdout);
        SetBoardLed(kCyw43Ok, false);
        sleep_ms(1000U);
        SetBoardLed(kCyw43Ok, true);
        sleep_ms(1000U);
    }

    (void)lora.EnableDio0Irq();
    (void)lora.StartReceive(true);
    SetBoardLed(kCyw43Ok, false);

    bool auto_tx = true;
    bool usb_was_connected = stdio_usb_connected();
    if (usb_was_connected) {
        PrintBanner(lora, kDefaultDeviceId, auto_tx);
    }

    uint8_t signal_idx = 0U;
    constexpr std::array<bhl::SignalType, 3> kCycleTypes = {
        bhl::SignalType::kSosManual,
        bhl::SignalType::kSosKinetic,
        bhl::SignalType::kSosGas,
    };

    absolute_time_t last_auto_tx = get_absolute_time();
    uint32_t prev_crc_errors = 0U;

    while (true) {
        const bool kUsbConnected = stdio_usb_connected();
        if (kUsbConnected && !usb_was_connected) {
            sleep_ms(100U);
            PrintBanner(lora, kDefaultDeviceId, auto_tx);
        }
        usb_was_connected = kUsbConnected;

        if (lora.HasPendingDio0Irq() || lora.IsRxReady()) {
            std::array<uint8_t, bhl::LoRa::kMaxPayloadBytes> rx_buf{};
            size_t rx_len = 0U;
            bhl::RxMetadata meta{};
            if (lora.ReadPacket(rx_buf.data(), rx_buf.size(), rx_len, &meta)) {
                SetBoardLed(kCyw43Ok, true);
                PrintReceivedPacket(rx_buf.data(), rx_len, meta,
                                    lora.RxCount());
                sleep_ms(30U);
                SetBoardLed(kCyw43Ok, false);
            } else if (lora.CrcErrorCount() != prev_crc_errors) {
                prev_crc_errors = lora.CrcErrorCount();
                std::printf("[RX CRC_ERR] count=%lu\n",
                            static_cast<unsigned long>(prev_crc_errors));
                std::fflush(stdout);
            }
        }

        const int kCmd = getchar_timeout_us(0);
        if (kCmd == '1') {
            (void)TransmitSosAndResumeRx(lora, bhl::SignalType::kSosManual,
                                         kDefaultDeviceId, kCyw43Ok);
            last_auto_tx = get_absolute_time();
        } else if (kCmd == '2') {
            (void)TransmitSosAndResumeRx(lora, bhl::SignalType::kSosKinetic,
                                         kDefaultDeviceId, kCyw43Ok);
            last_auto_tx = get_absolute_time();
        } else if (kCmd == '3') {
            (void)TransmitSosAndResumeRx(lora, bhl::SignalType::kSosGas,
                                         kDefaultDeviceId, kCyw43Ok);
            last_auto_tx = get_absolute_time();
        } else if (kCmd == 'a' || kCmd == 'A') {
            auto_tx = !auto_tx;
            last_auto_tx = get_absolute_time();
            std::printf("[CFG] auto_tx=%s\n", auto_tx ? "ON" : "OFF");
            std::fflush(stdout);
        } else if (kCmd == 'r' || kCmd == 'R') {
            PrintStats(lora);
        } else if (kCmd == 'h' || kCmd == 'H' || kCmd == '?') {
            PrintBanner(lora, kDefaultDeviceId, auto_tx);
        }

        const absolute_time_t kNow = get_absolute_time();
        if (auto_tx &&
            absolute_time_diff_us(last_auto_tx, kNow) >=
                static_cast<int64_t>(kAutoTxPeriodMs) * 1000) {
            last_auto_tx = kNow;
            (void)TransmitSosAndResumeRx(lora, kCycleTypes[signal_idx],
                                         kDefaultDeviceId, kCyw43Ok);
            signal_idx = static_cast<uint8_t>((signal_idx + 1U) %
                                              kCycleTypes.size());
        }

        sleep_ms(5U);
    }
}
