#include <array>
#include <cstdint>
#include <cstdio>

#include "../include/display_driver.hpp"
#include "../include/mpu6050_driver.hpp"
#include "pico/cyw43_arch.h"
#include "pico/stdio_usb.h"
#include "pico/stdlib.h"

namespace {

constexpr float kRadToDeg = 57.2957795F;

struct ImuProbeResult {
    bool ok = false;
    uint8_t address = 0x68U;
    uint8_t who_am_i = 0x00U;
    bool who_am_i_readable = false;
};

ImuProbeResult TryInitImu(bhl::ImuTracker& imu) {
    ImuProbeResult result{};
    const std::array<uint8_t, 2> kAddrs{0x68U, 0x69U};

    for (uint8_t addr : kAddrs) {
        bhl::Mpu6050Config cfg = bhl::Mpu6050Config::Default();
        cfg.address = addr;
        cfg.verify_who_am_i = false;

        if (!imu.Hal().Init()) {
            continue;
        }
        uint8_t who = 0U;
        const bool got_who = imu.Hal().ReadRegs(addr, 0x75U, &who, 1U);
        if (!got_who) {
            continue;
        }

        result.address = addr;
        result.who_am_i = who;
        result.who_am_i_readable = true;

        // Accept standard 0x68 as well as common MPU-6050 clones (e.g.
        // 0x70-0x73, 0x98).
        cfg.verify_who_am_i = (who == 0x68U);
        if (imu.InitAndCalibrate(bhl::TrackingMode::kChestPdr, cfg)) {
            result.ok = true;
            return result;
        }
    }
    return result;
}

void PrintStatusBanner(const ImuProbeResult& probe) {
    if (probe.ok) {
        std::printf(
            "[IMU] READY addr=0x%02X WHO_AM_I=0x%02X (GP4=SDA GP5=SCL)\n",
            probe.address, probe.who_am_i);
    } else if (probe.who_am_i_readable) {
        std::printf(
            "[IMU] INIT FAILED addr=0x%02X WHO_AM_I=0x%02X (GP4=SDA GP5=SCL)\n",
            probe.address, probe.who_am_i);
    } else {
        std::printf(
            "[IMU] NOT DETECTED on I2C0 GP4(SDA)/GP5(SCL) at 0x68/0x69; "
            "retrying...\n");
    }
    std::fflush(stdout);
}

}  // namespace

int main() {
    stdio_init_all();

    // Wait briefly for host to open /dev/ttyACM0 so boot logs are visible.
    for (int i = 0; i < 40 && !stdio_usb_connected(); ++i) {
        sleep_ms(50);
    }
    std::printf("\n=== BHL Pico W Boot (IMU + Display) ===\n");
    std::fflush(stdout);

    const bool kCyw43Ok = (cyw43_arch_init() == 0);
    if (!kCyw43Ok) {
        std::printf("Warning: cyw43_arch_init failed; LED heartbeat off\n");
        std::fflush(stdout);
    }

    bhl::Display tft;
    if (!tft.Init(bhl::Rotation::kLandscape90)) {
        std::printf("Error: Display initialization failed\n");
        std::fflush(stdout);
        return 1;
    }
    tft.Clear(bhl::color::kBlack);
    tft.DrawText(10, 10, "BHL NODE - IMU + TFT", bhl::color::kCyan,
                 bhl::color::kBlack, 2U);
    tft.DrawText(10, 36, "Calibrating MPU-6050...", bhl::color::kYellow,
                 bhl::color::kBlack, 2U);

    std::printf("Hold sensor still ~1s for gyro calibration...\n");
    std::fflush(stdout);
    bhl::ImuTracker imu;
    ImuProbeResult probe = TryInitImu(imu);
    PrintStatusBanner(probe);
    if (probe.ok) {
        tft.DrawText(10, 36, "IMU: READY             ", bhl::color::kGreen,
                     bhl::color::kBlack, 2U);
    } else {
        tft.DrawText(10, 36, "IMU: ERROR (GP4/GP5)   ", bhl::color::kRed,
                     bhl::color::kBlack, 2U);
    }

    bool led_on = false;
    bool was_usb_connected = stdio_usb_connected();
    uint32_t tick = 0U;
    while (true) {
        const bool usb_connected = stdio_usb_connected();
        if (usb_connected && !was_usb_connected) {
            PrintStatusBanner(probe);
        }
        was_usb_connected = usb_connected;

        if (probe.ok) {
            const auto est = imu.Step();
            if (imu.ConsecutiveFailures() >= 5U) {
                std::printf(
                    "[IMU] Read fault or sleep detected; re-initializing...\n");
                std::fflush(stdout);
                tft.DrawText(10, 36, "IMU: RECOVERING...     ",
                             bhl::color::kYellow, bhl::color::kBlack, 2U);
                probe = TryInitImu(imu);
                PrintStatusBanner(probe);
                tft.DrawText(10, 36,
                             probe.ok ? "IMU: READY             "
                                      : "IMU: ERROR (GP4/GP5)   ",
                             probe.ok ? bhl::color::kGreen : bhl::color::kRed,
                             bhl::color::kBlack, 2U);
            } else if ((tick % 20U) == 0U) {
                const auto& sample = imu.LastSample();
                const float roll_deg = est.attitude.roll_rad * kRadToDeg;
                const float pitch_deg = est.attitude.pitch_rad * kRadToDeg;
                const float yaw_deg = est.attitude.yaw_rad * kRadToDeg;

                tft.DrawTextf(10, 70, bhl::color::kWhite, bhl::color::kBlack,
                              2U, "Pos: %+5.2f %+5.2f %+5.2f m  ",
                              est.position_m.x, est.position_m.y,
                              est.position_m.z);
                tft.DrawTextf(10, 96, bhl::color::kWhite, bhl::color::kBlack,
                              2U, "Steps:%4lu Dist:%5.2fm  ",
                              static_cast<unsigned long>(est.step_count),
                              est.total_distance_m);
                tft.DrawTextf(10, 122, bhl::color::kCyan, bhl::color::kBlack,
                              2U, "R:%+5.1f P:%+5.1f Y:%+5.1f", roll_deg,
                              pitch_deg, yaw_deg);
                tft.DrawTextf(10, 148, bhl::color::kGray, bhl::color::kBlack,
                              2U, "Temp:%4.1fC %s     ", sample.temp_c,
                              est.stationary ? "STILL" : "MOVE ");

                std::printf(
                    "ax=%.2f ay=%.2f az=%.2f | pos=(%.2f,%.2f,%.2f) "
                    "rpy=(%.1f,%.1f,%.1f) steps=%lu dist=%.2f temp=%.1fC\n",
                    sample.accel_mps2.x, sample.accel_mps2.y,
                    sample.accel_mps2.z, est.position_m.x, est.position_m.y,
                    est.position_m.z, roll_deg, pitch_deg, yaw_deg,
                    static_cast<unsigned long>(est.step_count),
                    est.total_distance_m, sample.temp_c);
                std::fflush(stdout);
            }
        } else if ((tick % 200U) == 0U && tick > 0U) {
            probe = TryInitImu(imu);
            PrintStatusBanner(probe);
            if (probe.ok) {
                tft.DrawText(10, 36, "IMU: READY             ",
                             bhl::color::kGreen, bhl::color::kBlack, 2U);
            }
        }

        if ((tick % 50U) == 0U) {
            led_on = !led_on;
            if (kCyw43Ok) {
                cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, led_on);
            }
        }
        ++tick;
        sleep_ms(10);
    }
}
