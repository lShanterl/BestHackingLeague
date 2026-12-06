#include "../src/include/sx1278_driver.hpp"

#include <array>
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <vector>

namespace {

class MockLoRaSpiHal {
  public:
    bool fail_init = false;
    bool inited = false;
    bool cs_active = false;
    bool reset_active = false;
    bool refuse_lora_mode = false;
    uint32_t now_ms = 0U;
    uint32_t delay_ms_total = 0U;

    std::array<uint8_t, 128> regs{};
    std::vector<uint8_t> tx_fifo{};
    std::vector<uint8_t> rx_fifo{};

    MockLoRaSpiHal() { regs[0x42U] = 0x12U; }  // REG_VERSION = 0x12

    bool Init() {
        if (fail_init) {
            return false;
        }
        inited = true;
        return true;
    }

    void Deinit() { inited = false; }

    void SetCs(bool active) {
        cs_active = active;
        if (!active) {
            has_reg_addr_ = false;
        }
    }

    void SetReset(bool active) { reset_active = active; }

    void DelayMs(uint32_t ms) const {
        auto* self = const_cast<MockLoRaSpiHal*>(this);
        self->delay_ms_total += ms;
        self->now_ms += ms;
    }

    uint32_t NowMs() const { return now_ms; }

    bool WriteBytes(const uint8_t* data, size_t len) {
        assert(inited);
        assert(cs_active);
        if (data == nullptr || len == 0U) {
            return false;
        }
        size_t i = 0U;
        if (!has_reg_addr_) {
            current_reg_ = static_cast<uint8_t>(data[0] & 0x7FU);
            is_write_ = (data[0] & 0x80U) != 0U;
            has_reg_addr_ = true;
            if (is_write_ && current_reg_ == 0x00U) {
                tx_fifo.clear();
            }
            i = 1U;
        }
        while (i < len) {
            if (is_write_) {
                WriteRegByte(current_reg_, data[i]);
            }
            ++i;
        }
        return true;
    }

    bool ReadBytes(uint8_t* data, size_t len) {
        assert(inited);
        assert(cs_active);
        assert(has_reg_addr_);
        assert(!is_write_);
        if (data == nullptr || len == 0U) {
            return false;
        }
        for (size_t i = 0U; i < len; ++i) {
            if (current_reg_ == 0x00U) {
                const uint8_t kPtr = regs[0x0DU];
                data[i] = (kPtr < rx_fifo.size()) ? rx_fifo[kPtr] : 0U;
                regs[0x0DU] = static_cast<uint8_t>(kPtr + 1U);
            } else {
                data[i] = regs[current_reg_];
            }
        }
        return true;
    }

  private:
    uint8_t current_reg_ = 0U;
    bool is_write_ = false;
    bool has_reg_addr_ = false;

    void WriteRegByte(uint8_t reg, uint8_t val) {
        if (reg == 0x00U) {
            tx_fifo.push_back(val);
            return;
        }
        if (reg == 0x01U && refuse_lora_mode) {
            regs[reg] = static_cast<uint8_t>(val & 0x7FU);
            return;
        }
        if (reg == 0x12U) {
            // Writing 1 clears IRQ flag bits on SX1278.
            regs[reg] = static_cast<uint8_t>(regs[reg] & ~val);
            return;
        }
        if (reg < regs.size()) {
            regs[reg] = val;
        }
    }
};

void TestSosPacketWireFormat() {
    bhl::SosPacket pkt{bhl::SignalType::kManual, 0x0001};
    assert(pkt.IsValid());

    std::array<uint8_t, 3> buf{};
    assert(pkt.Encode(buf.data(), buf.size()));
    assert(buf[0] == 1U);
    assert(buf[1] == 0x00U);
    assert(buf[2] == 0x01U);

    bhl::SosPacket decoded{};
    assert(bhl::SosPacket::Decode(buf.data(), buf.size(), decoded));
    assert(decoded.signal_type == bhl::SignalType::kManual);
    assert(decoded.device_id == 0x0001);

    // Negative / high-bit 16-bit ID round-trip (matches struct.pack(">BH") / ">Bh")
    const bhl::SosPacket kGasPkt{bhl::SignalType::kGas, static_cast<int16_t>(-42)};
    assert(kGasPkt.Encode(buf.data(), buf.size()));
    assert(buf[0] == 3U);
    assert(bhl::SosPacket::Decode(buf.data(), buf.size(), decoded));
    assert(decoded.signal_type == bhl::SignalType::kGas);
    assert(decoded.device_id == -42);

    // Invalid inputs
    const bhl::SosPacket kInvalid{bhl::SignalType::kUnknown, 1};
    assert(!kInvalid.IsValid());
    assert(!kInvalid.Encode(buf.data(), buf.size()));
    assert(!pkt.Encode(buf.data(), 2U));
    assert(!bhl::SosPacket::Decode(buf.data(), 2U, decoded));
    buf[0] = 4U;
    assert(!bhl::SosPacket::Decode(buf.data(), 3U, decoded));
}

void TestInitFailures() {
    {
        MockLoRaSpiHal hal;
        hal.fail_init = true;
        bhl::Sx1278<MockLoRaSpiHal> radio(std::move(hal));
        assert(!radio.Init());
        assert(!radio.IsInitialized());
    }
    {
        MockLoRaSpiHal hal;
        hal.regs[0x42U] = 0x00U;  // Wrong chip version
        bhl::Sx1278<MockLoRaSpiHal> radio(std::move(hal));
        assert(!radio.Init());
        assert(!radio.IsInitialized());
    }
    {
        MockLoRaSpiHal hal;
        hal.refuse_lora_mode = true;
        bhl::Sx1278<MockLoRaSpiHal> radio(std::move(hal));
        assert(!radio.Init());
        assert(!radio.IsInitialized());
    }
}

void TestInitAndNonBlockingSendSos() {
    bhl::Sx1278<MockLoRaSpiHal> radio;
    assert(radio.Init(bhl::LoRaConfig::Default()));
    assert(radio.IsInitialized());
    assert(radio.Version() == 0x12U);

    const auto& kRegs = radio.GetHal().regs;
    assert(kRegs[0x1DU] == 0x72U);  // BW 125kHz, CR 4/5, explicit header
    assert(kRegs[0x1EU] == 0x74U);  // SF7, CRC on
    assert(kRegs[0x26U] == 0x04U);  // AGC auto on
    assert(kRegs[0x39U] == 0x12U);  // Sync word 0x12
    assert(kRegs[0x09U] == 0xF0U);  // PA_BOOST + 2 dBm (low power)
    assert(kRegs[0x4DU] == 0x84U);  // Default PA_DAC
    assert(kRegs[0x01U] == 0x88U);  // LoRa | LowFreq | Sleep (low-power idle)

    const bhl::SosPacket kSos{bhl::SignalType::kManual, 0x0001};
    assert(radio.StartSendSos(kSos, 1000U));
    assert(radio.GetHal().tx_fifo == (std::vector<uint8_t>{0x01U, 0x00U, 0x01U}));
    assert(radio.GetHal().regs[0x22U] == 3U);
    assert(radio.GetHal().regs[0x01U] == 0x8BU);  // LoRa | LowFreq | TX

    assert(radio.PollTxDone() == bhl::Sx1278<MockLoRaSpiHal>::TxStatus::kInProgress);
    radio.GetHal().now_ms += 50U;
    assert(radio.PollTxDone() == bhl::Sx1278<MockLoRaSpiHal>::TxStatus::kInProgress);

    // Simulate SX1278 setting TX_DONE IRQ flag
    radio.GetHal().regs[0x12U] = 0x08U;
    assert(radio.PollTxDone() == bhl::Sx1278<MockLoRaSpiHal>::TxStatus::kDone);
    assert((radio.GetHal().regs[0x12U] & 0x08U) == 0U);
    assert(radio.GetHal().regs[0x01U] == 0x88U);  // Returned to Sleep

    // Timeout check
    assert(radio.StartSendSos(kSos, 100U));
    radio.GetHal().now_ms += 150U;
    assert(radio.PollTxDone() == bhl::Sx1278<MockLoRaSpiHal>::TxStatus::kTimeout);
    assert(radio.GetHal().regs[0x01U] == 0x88U);  // Returned to Sleep
}

void TestReceiveAndCrcError() {
    bhl::Sx1278<MockLoRaSpiHal> radio;
    assert(radio.Init());
    assert(radio.StartReceive());
    assert(radio.GetHal().regs[0x01U] == 0x8DU);

    bhl::Sx1278<MockLoRaSpiHal>::RxPacket rx{};
    assert(!radio.PollReceive(rx));

    // CRC error should be discarded and flags cleared
    radio.GetHal().regs[0x12U] = 0x60U;  // RX_DONE | PAYLOAD_CRC_ERROR
    assert(!radio.PollReceive(rx));
    assert(radio.GetHal().regs[0x12U] == 0x00U);

    // Valid 3-byte SOS frame
    radio.GetHal().rx_fifo = {0x02U, 0x12U, 0x34U};
    radio.GetHal().regs[0x10U] = 0x00U;  // FIFO_RX_CURRENT_ADDR
    radio.GetHal().regs[0x13U] = 3U;     // RX_NB_BYTES
    radio.GetHal().regs[0x1AU] = 100U;   // PKT_RSSI_VALUE -> 100 - 164 = -64 dBm
    radio.GetHal().regs[0x19U] = static_cast<uint8_t>(static_cast<int8_t>(-8));
    radio.GetHal().regs[0x12U] = 0x50U;  // RX_DONE | VALID_HEADER

    assert(radio.PollReceive(rx));
    assert(rx.len == 3U);
    assert(rx.rssi_dbm == -64);
    assert(rx.snr_quarter_db == -8);

    bhl::SosPacket decoded{};
    assert(bhl::SosPacket::Decode(rx.data.data(), rx.len, decoded));
    assert(decoded.signal_type == bhl::SignalType::kKinetic);
    assert(decoded.device_id == 0x1234);
}

}  // namespace

int main() {
    TestSosPacketWireFormat();
    TestInitFailures();
    TestInitAndNonBlockingSendSos();
    TestReceiveAndCrcError();
    std::printf("sx1278_driver_test: all tests passed!\n");
    return 0;
}
