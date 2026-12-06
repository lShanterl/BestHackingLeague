#include "lora.hpp"

// Verify all three hardware driver headers coexist in one translation unit.
#include "display_driver.hpp"
#include "mpu6050_driver.hpp"

#include <array>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>

namespace {

class MockLoraSpiHal {
  public:
    bool init_ok = true;
    bool fail_reads = false;
    bool fail_writes = false;
    bool has_dio0 = true;
    bool dio0_state = false;
    bool auto_tx_done = true;
    bool auto_clear_irq_on_write = true;
    bool corrupt_frf_readback = false;

    uint32_t reset_pulses = 0U;
    uint32_t delay_ms_total = 0U;
    uint32_t tx_enter_count = 0U;

    std::array<uint8_t, 128> regs{};
    std::array<uint8_t, 256> fifo{};
    std::vector<uint8_t> last_tx_fifo;

    MockLoraSpiHal() {
        regs[0x42] = 0x12U;  // RegVersion = SX1276/77/78/79
    }

    bool Init() { return init_ok; }

    void Deinit() {}

    bool ReadReg(uint8_t reg, uint8_t& value) {
        return ReadBurst(reg, &value, 1U);
    }

    bool WriteReg(uint8_t reg, uint8_t value) {
        return WriteBurst(reg, &value, 1U);
    }

    bool ReadBurst(uint8_t start_reg, uint8_t* data, size_t len) {
        if (fail_reads || data == nullptr || len == 0U) {
            return false;
        }
        if (start_reg == 0x00U) {
            uint8_t ptr = regs[0x0DU];
            for (size_t i = 0; i < len; ++i) {
                data[i] = fifo[ptr];
                ptr = static_cast<uint8_t>(ptr + 1U);
            }
            regs[0x0DU] = ptr;
            return true;
        }
        for (size_t i = 0; i < len; ++i) {
            const uint8_t kAddr = static_cast<uint8_t>((start_reg + i) & 0x7FU);
            uint8_t val = regs[kAddr];
            if (corrupt_frf_readback && kAddr == 0x06U) {
                val ^= 0xFFU;
            }
            data[i] = val;
        }
        return true;
    }

    bool WriteBurst(uint8_t start_reg, const uint8_t* data, size_t len) {
        if (fail_writes || data == nullptr || len == 0U) {
            return false;
        }
        if (start_reg == 0x00U) {
            uint8_t ptr = regs[0x0DU];
            last_tx_fifo.clear();
            for (size_t i = 0; i < len; ++i) {
                fifo[ptr] = data[i];
                last_tx_fifo.push_back(data[i]);
                ptr = static_cast<uint8_t>(ptr + 1U);
            }
            regs[0x0DU] = ptr;
            return true;
        }
        for (size_t i = 0; i < len; ++i) {
            const uint8_t kAddr = static_cast<uint8_t>((start_reg + i) & 0x7FU);
            const uint8_t kVal = data[i];
            if (kAddr == 0x12U && auto_clear_irq_on_write) {
                regs[0x12U] = static_cast<uint8_t>(regs[0x12U] & ~kVal);
                if (regs[0x12U] == 0U) {
                    dio0_state = false;
                }
                continue;
            }
            regs[kAddr] = kVal;
            if (kAddr == 0x01U && (kVal & 0x07U) == 0x03U) {
                ++tx_enter_count;
                if (auto_tx_done) {
                    regs[0x12U] |= 0x08U;  // kIrqTxDone
                    dio0_state = true;
                }
            }
        }
        return true;
    }

    void SetReset(bool active) {
        if (active) {
            ++reset_pulses;
        }
    }

    bool HasDio0() const { return has_dio0; }

    bool ReadDio0() const { return has_dio0 ? dio0_state : false; }

    bool AttachDio0Irq(void (*callback)(void*), void* context) {
        if (!has_dio0 || callback == nullptr) {
            return false;
        }
        irq_cb = callback;
        irq_ctx = context;
        return true;
    }

    void DetachDio0Irq() {
        irq_cb = nullptr;
        irq_ctx = nullptr;
    }

    void SimulateDio0RisingEdge() {
        dio0_state = true;
        if (irq_cb != nullptr) {
            irq_cb(irq_ctx);
        }
    }

    void (*irq_cb)(void*) = nullptr;
    void* irq_ctx = nullptr;

    void DelayMs(uint32_t ms) { delay_ms_total += ms; }

    void DelayUs(uint32_t) const {}

    void InjectRxPacket(const uint8_t* payload, uint8_t len, uint8_t raw_rssi,
                        int8_t snr_qdb, bool crc_error = false) {
        const uint8_t kBase = regs[0x0FU];  // RegFifoRxBaseAddr
        for (uint8_t i = 0; i < len; ++i) {
            fifo[static_cast<uint8_t>(kBase + i)] = payload[i];
        }
        regs[0x10U] = kBase;  // RegFifoRxCurrentAddr
        regs[0x13U] = len;    // RegRxNbBytes
        regs[0x19U] = static_cast<uint8_t>(snr_qdb);
        regs[0x1AU] = raw_rssi;
        regs[0x12U] = static_cast<uint8_t>(0x40U | 0x10U |
                                           (crc_error ? 0x20U : 0x00U));
        dio0_state = true;
    }
};

void TestSosPacketCodec() {
    {
        const bhl::SosPacket kPkt{bhl::SignalType::kSosManual, 1025};
        assert(kPkt.IsValid());
        const auto kBytes = kPkt.Encode();
        assert(kBytes.size() == 3U);
        assert(kBytes[0] == 0x01U);
        assert(kBytes[1] == 0x04U);
        assert(kBytes[2] == 0x01U);

        bhl::SosPacket decoded{};
        assert(bhl::SosPacket::Decode(kBytes.data(), kBytes.size(), decoded));
        assert(decoded == kPkt);
        assert(std::strcmp(bhl::SignalTypeToString(decoded.signal_type),
                           "SOS_MANUAL") == 0);
    }

    {
        const bhl::SosPacket kPkt{bhl::SignalType::kSosKinetic, -42};
        const auto kBytes = kPkt.Encode();
        assert(kBytes[0] == 0x02U);
        assert(kBytes[1] == 0xFFU);
        assert(kBytes[2] == 0xD6U);

        bhl::SosPacket decoded{};
        assert(bhl::SosPacket::Decode(kBytes.data(), kBytes.size(), decoded));
        assert(decoded.signal_type == bhl::SignalType::kSosKinetic);
        assert(decoded.device_id == -42);
        assert(std::strcmp(bhl::SignalTypeToString(decoded.signal_type),
                           "SOS_KINETIC") == 0);
    }

    {
        const bhl::SosPacket kPkt{bhl::SignalType::kSosGas, -32768};
        std::array<uint8_t, 4> buf{};
        size_t len = 99U;
        assert(kPkt.EncodeTo(buf.data(), buf.size(), len));
        assert(len == 3U);
        assert(buf[0] == 0x03U);
        assert(buf[1] == 0x80U);
        assert(buf[2] == 0x00U);

        bhl::SosPacket decoded{};
        assert(bhl::SosPacket::Decode(buf.data(), len, decoded));
        assert(decoded.signal_type == bhl::SignalType::kSosGas);
        assert(decoded.device_id == -32768);
        assert(std::strcmp(bhl::SignalTypeToString(decoded.signal_type),
                           "SOS_GAS") == 0);
        // Trailing bytes rejected when exact_length == true, accepted otherwise.
        assert(!bhl::SosPacket::Decode(buf.data(), 4U, decoded, true));
        assert(bhl::SosPacket::Decode(buf.data(), 4U, decoded, false));
    }

    {
        bhl::SosPacket decoded{};
        const std::array<uint8_t, 3> kZeroType = {0x00U, 0x00U, 0x01U};
        const std::array<uint8_t, 3> kBadType = {0x04U, 0x00U, 0x01U};
        const std::array<uint8_t, 2> kShort = {0x01U, 0x02U};
        assert(!bhl::SosPacket::Decode(nullptr, 3U, decoded));
        assert(!bhl::SosPacket::Decode(kZeroType.data(), 3U, decoded));
        assert(!bhl::SosPacket::Decode(kBadType.data(), 3U, decoded));
        assert(!bhl::SosPacket::Decode(kShort.data(), 2U, decoded));
    }
}

void TestInit868AndValidation() {
    {
        bhl::Sx127x<MockLoraSpiHal> lora;
        assert(lora.Init());
        assert(lora.IsInitialized());
        assert(lora.LastInitStatus() ==
               bhl::Sx127x<MockLoraSpiHal>::InitStatus::kOk);
        assert(lora.ChipVersion() == 0x12U);
        assert(lora.Hal().reset_pulses == 1U);

        // 433 MHz -> FRF = 0x6C4000, LF band (LowFrequencyModeOn bit 3 == 1).
        assert(lora.Hal().regs[0x06U] == 0x6CU);
        assert(lora.Hal().regs[0x07U] == 0x40U);
        assert(lora.Hal().regs[0x08U] == 0x00U);
        assert((lora.Hal().regs[0x01U] & 0x88U) == 0x88U);
        assert((lora.Hal().regs[0x01U] & 0x07U) == 0x01U);  // Standby

        // Default 14 dBm on PA_BOOST: PaConfig = 0xFC, PaDac = 0x84, Ocp = 0x31.
        assert(lora.Hal().regs[0x09U] == 0xFCU);
        assert(lora.Hal().regs[0x4DU] == 0x84U);
        assert(lora.Hal().regs[0x0BU] == 0x31U);

        // SF7 / 125 kHz: LDRO off, AgcAutoOn on -> RegModemConfig3 = 0x04.
        assert(lora.Hal().regs[0x26U] == 0x04U);
        assert(lora.Hal().regs[0x39U] == 0x12U);
    }

    {
        // 868 MHz HF band -> FRF = 0xD90000, LF bit off.
        bhl::Sx127x<MockLoraSpiHal> lora;
        bhl::LoRaConfig cfg = bhl::LoRaConfig::Default();
        cfg.frequency_hz = 868'000'000UL;
        assert(lora.Init(cfg));
        assert(lora.Hal().regs[0x06U] == 0xD9U);
        assert(lora.Hal().regs[0x07U] == 0x00U);
        assert(lora.Hal().regs[0x08U] == 0x00U);
        assert((lora.Hal().regs[0x01U] & 0x88U) == 0x80U);
    }

    {
        // 433 MHz + 20 dBm + SF12/125kHz -> LF bit on, PaDac 0x87, LDRO on.
        bhl::Sx127x<MockLoraSpiHal> lora;
        bhl::LoRaConfig cfg = bhl::LoRaConfig::Default();
        cfg.frequency_hz = 433'000'000UL;
        cfg.tx_power_dbm = 20;
        cfg.spreading_factor = bhl::LoRaSpreadingFactor::kSf12;
        assert(lora.Init(cfg));
        assert((lora.Hal().regs[0x01U] & 0x08U) == 0x08U);
        assert(lora.Hal().regs[0x09U] == 0xFFU);
        assert(lora.Hal().regs[0x4DU] == 0x87U);
        assert(lora.Hal().regs[0x26U] == 0x0CU);
    }

    {
        // SF6 enforces implicit header and SF6 detection registers.
        bhl::Sx127x<MockLoraSpiHal> lora;
        bhl::LoRaConfig cfg = bhl::LoRaConfig::Default();
        cfg.spreading_factor = bhl::LoRaSpreadingFactor::kSf6;
        assert(lora.Init(cfg));
        assert(lora.Config().implicit_header);
        assert((lora.Hal().regs[0x1DU] & 0x01U) == 0x01U);
        assert(lora.Hal().regs[0x31U] == 0xC5U);
        assert(lora.Hal().regs[0x37U] == 0x0CU);
    }

    {
        // Version mismatch.
        MockLoraSpiHal hal;
        hal.regs[0x42U] = 0x99U;
        bhl::Sx127x<MockLoraSpiHal> lora(std::move(hal));
        assert(!lora.Init());
        assert(lora.LastInitStatus() ==
               bhl::Sx127x<MockLoraSpiHal>::InitStatus::kVersionMismatch);
    }

    {
        // Readback verification failure.
        MockLoraSpiHal hal;
        hal.corrupt_frf_readback = true;
        bhl::Sx127x<MockLoraSpiHal> lora(std::move(hal));
        assert(!lora.Init());
        assert(lora.LastInitStatus() ==
               bhl::Sx127x<MockLoraSpiHal>::InitStatus::kVerifyFailed);
    }

    {
        // Invalid frequency rejected.
        bhl::Sx127x<MockLoraSpiHal> lora;
        bhl::LoRaConfig cfg = bhl::LoRaConfig::Default();
        cfg.frequency_hz = 50'000'000UL;
        assert(!lora.Init(cfg));
        assert(lora.LastInitStatus() ==
               bhl::Sx127x<MockLoraSpiHal>::InitStatus::kInvalidConfig);
    }
}

void TestTxAndAsyncSos() {
    {
        bhl::Sx127x<MockLoraSpiHal> lora;
        assert(lora.Init());

        assert(lora.SendSos(bhl::SignalType::kSosManual, 777));
        assert(lora.TxCount() == 1U);
        assert(!lora.IsTxBusy());
        assert(lora.Hal().regs[0x40U] == 0x40U);  // DIO0 mapped to TxDone
        assert(lora.Hal().regs[0x22U] == 3U);     // PayloadLength = 3
        assert(lora.Hal().last_tx_fifo.size() == 3U);
        assert(lora.Hal().last_tx_fifo[0] == 0x01U);
        assert(lora.Hal().last_tx_fifo[1] == 0x03U);
        assert(lora.Hal().last_tx_fifo[2] == 0x09U);
    }

    {
        // Non-blocking async TX lifecycle.
        MockLoraSpiHal hal;
        hal.auto_tx_done = false;
        bhl::Sx127x<MockLoraSpiHal> lora(std::move(hal));
        assert(lora.Init());

        assert(lora.StartSendSosAsync(
            bhl::SosPacket{bhl::SignalType::kSosKinetic, -100}));
        assert(lora.IsTxBusy());

        bool done = true;
        assert(lora.PollTxDone(&done));
        assert(!done);
        assert(lora.IsTxBusy());

        // Simulate hardware TxDone interrupt.
        lora.Hal().regs[0x12U] |= 0x08U;
        lora.Hal().dio0_state = true;
        assert(lora.PollTxDone(&done));
        assert(done);
        assert(!lora.IsTxBusy());
        assert(lora.TxCount() == 1U);
    }

    {
        // TX timeout returns false and increments timeout counter.
        MockLoraSpiHal hal;
        hal.auto_tx_done = false;
        bhl::Sx127x<MockLoraSpiHal> lora(std::move(hal));
        assert(lora.Init());
        assert(!lora.SendSos(bhl::SignalType::kSosGas, 1, 5U));
        assert(lora.TxTimeoutCount() == 1U);
        assert(!lora.IsTxBusy());
    }
}

void TestRxSosAndMetadata() {
    bhl::Sx127x<MockLoraSpiHal> lora;
    assert(lora.Init());
    assert(lora.StartReceive(true));
    assert(lora.IsRxActive());
    assert(lora.Hal().regs[0x40U] == 0x00U);       // DIO0 mapped to RxDone
    assert((lora.Hal().regs[0x01U] & 0x07U) == 0x05U);  // RxContinuous

    // No packet yet.
    bhl::SosPacket pkt{};
    assert(!lora.IsRxReady());
    assert(!lora.ReceiveSos(pkt));

    // Inject valid SOS gas packet with device_id = -1234.
    const bhl::SosPacket kExpected{bhl::SignalType::kSosGas, -1234};
    const auto kWire = kExpected.Encode();
    lora.Hal().InjectRxPacket(kWire.data(), 3U, 90U, 24, false);
    assert(lora.IsRxReady());

    bhl::RxMetadata meta{};
    assert(lora.ReceiveSos(pkt, &meta));
    assert(pkt == kExpected);
    assert(meta.crc_ok);
    assert(std::fabs(meta.snr_db - 6.0F) < 1e-4F);
    assert(meta.rssi_dbm == -164 + (90 * 16) / 15);
    assert(lora.RxCount() == 1U);

    // Inject CRC error packet -> dropped.
    lora.Hal().InjectRxPacket(kWire.data(), 3U, 80U, -16, true);
    assert(!lora.ReceiveSos(pkt, &meta));
    assert(lora.CrcErrorCount() == 1U);
    assert(lora.RxCount() == 1U);

    // Inject invalid signal type -> dropped and counted as invalid packet.
    const std::array<uint8_t, 3> kBadFrame = {0x7FU, 0x00U, 0x01U};
    lora.Hal().InjectRxPacket(kBadFrame.data(), 3U, 80U, 0, false);
    assert(!lora.ReceiveSos(pkt, &meta));
    assert(lora.InvalidPacketCount() == 1U);

    // Current RSSI check at 433 MHz.
    lora.Hal().regs[0x1BU] = 60U;
    int16_t rssi = 0;
    assert(lora.ReadCurrentRssiDbm(rssi));
    assert(rssi == -104);
}

void TestDio0Interrupts() {
    uint32_t user_cb_hits = 0U;
    auto user_cb = [](void* ctx) {
        auto* hits = static_cast<uint32_t*>(ctx);
        ++(*hits);
    };

    MockLoraSpiHal hal;
    hal.auto_tx_done = false;
    bhl::Sx127x<MockLoraSpiHal> lora(std::move(hal));
    assert(lora.Init());

    assert(lora.EnableDio0Irq(user_cb, &user_cb_hits));
    assert(lora.IsDio0IrqEnabled());
    assert(!lora.HasPendingDio0Irq());

    // Async TX completion via DIO0 rising-edge ISR.
    assert(lora.StartSendSosAsync(
        bhl::SosPacket{bhl::SignalType::kSosManual, 55}));
    lora.Hal().regs[0x12U] |= 0x08U;
    lora.Hal().SimulateDio0RisingEdge();
    assert(user_cb_hits == 1U);
    assert(lora.HasPendingDio0Irq());

    bool done = false;
    assert(lora.PollTxDone(&done));
    assert(done);
    assert(!lora.HasPendingDio0Irq());
    assert(lora.TxCount() == 1U);

    // Continuous RX completion via DIO0 rising-edge ISR (even if pin read
    // returns false later, latched pending flag still triggers read).
    assert(lora.StartReceive(true));
    const bhl::SosPacket kExpected{bhl::SignalType::kSosKinetic, -999};
    const auto kWire = kExpected.Encode();
    lora.Hal().InjectRxPacket(kWire.data(), 3U, 70U, 8, false);
    lora.Hal().dio0_state = false;
    lora.Hal().SimulateDio0RisingEdge();
    lora.Hal().dio0_state = false;
    assert(user_cb_hits == 2U);
    assert(lora.HasPendingDio0Irq());
    assert(lora.IsRxReady());

    bhl::SosPacket received{};
    assert(lora.ReceiveSos(received));
    assert(received == kExpected);
    assert(!lora.HasPendingDio0Irq());

    // Moving an IRQ-enabled driver rebinds ISR context to moved-to instance.
    bhl::Sx127x<MockLoraSpiHal> moved_lora(std::move(lora));
    assert(moved_lora.IsDio0IrqEnabled());
    moved_lora.Hal().SimulateDio0RisingEdge();
    assert(user_cb_hits == 3U);
    assert(moved_lora.HasPendingDio0Irq());
    moved_lora.ClearPendingDio0Irq();
    assert(!moved_lora.HasPendingDio0Irq());

    moved_lora.DisableDio0Irq();
    assert(!moved_lora.IsDio0IrqEnabled());
    moved_lora.Hal().SimulateDio0RisingEdge();
    assert(user_cb_hits == 3U);
}

}  // namespace

int main() {
    TestSosPacketCodec();
    TestInit868AndValidation();
    TestTxAndAsyncSos();
    TestRxSosAndMetadata();
    TestDio0Interrupts();
    std::printf("lora_driver_test: all tests passed!\n");
    return 0;
}
