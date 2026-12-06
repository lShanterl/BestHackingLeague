#include "mpu6050_driver.hpp"

#include <array>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <vector>

namespace {

class MockI2cHal {
  public:
    struct WriteOp {
        uint8_t addr = 0U;
        uint8_t reg = 0U;
        uint8_t val = 0U;
    };

    struct ReadOp {
        uint8_t addr = 0U;
        uint8_t reg = 0U;
        size_t len = 0U;
    };

    bool init_ok = true;
    uint8_t active_addr = 0x68U;
    bool fail_reads = false;
    bool corrupt_gyro_cfg_readback = false;
    std::array<uint8_t, 128> regs{};
    std::vector<WriteOp> writes{};
    std::vector<ReadOp> reads{};

    MockI2cHal() {
        regs[0x75U] = 0x68U;  // WHO_AM_I
        regs[0x6BU] = 0x40U;  // Sleep by default on power-up
    }

    bool Init() { return init_ok; }
    void Deinit() {}

    bool WriteReg(uint8_t addr, uint8_t reg, uint8_t val) {
        if (addr != active_addr) {
            return false;
        }
        writes.push_back({addr, reg, val});
        if (reg == 0x6BU && (val & 0x80U) != 0U) {
            // Simulate device reset clearing sleep bit on subsequent wake.
            regs[0x6BU] = 0x40U;
            return true;
        }
        if (reg < regs.size()) {
            regs[reg] = val;
        }
        return true;
    }

    bool ReadRegs(uint8_t addr, uint8_t start_reg, uint8_t* data, size_t len) {
        reads.push_back({addr, start_reg, len});
        if (fail_reads || addr != active_addr || data == nullptr || len == 0U) {
            return false;
        }
        for (size_t i = 0U; i < len; ++i) {
            const size_t kReg = static_cast<size_t>(start_reg) + i;
            uint8_t val = (kReg < regs.size()) ? regs[kReg] : 0U;
            if (corrupt_gyro_cfg_readback && kReg == 0x1BU) {
                val ^= 0x18U;
            }
            data[i] = val;
        }
        return true;
    }

    void DelayMs(uint32_t) const {}

    void SetGyroRaw(int16_t gx, int16_t gy, int16_t gz) {
        auto put_i16 = [this](size_t reg, int16_t v) {
            const uint16_t kU = static_cast<uint16_t>(v);
            regs[reg] = static_cast<uint8_t>(kU >> 8U);
            regs[reg + 1U] = static_cast<uint8_t>(kU & 0xFFU);
        };
        put_i16(0x43U, gx);
        put_i16(0x45U, gy);
        put_i16(0x47U, gz);
    }

    void SetAccelRaw(int16_t ax, int16_t ay, int16_t az) {
        auto put_i16 = [this](size_t reg, int16_t v) {
            const uint16_t kU = static_cast<uint16_t>(v);
            regs[reg] = static_cast<uint8_t>(kU >> 8U);
            regs[reg + 1U] = static_cast<uint8_t>(kU & 0xFFU);
        };
        put_i16(0x3BU, ax);
        put_i16(0x3DU, ay);
        put_i16(0x3FU, az);
    }
};

bool Near(float a, float b, float tol = 1e-3F) {
    return std::fabs(a - b) <= tol;
}

void TestInitAndGyroOnlyReads() {
    bhl::Mpu6050Gyro<MockI2cHal> imu;
    auto cfg = bhl::Mpu6050GyroConfig::Default();
    cfg.gyro_range = bhl::GyroRange::kDps500;
    cfg.verify_who_am_i = true;

    assert(imu.Init(cfg));
    assert(imu.IsInitialized());
    assert(imu.WhoAmI() == 0x68U);

    // Check clone WHO_AM_I handling
    imu.GetHal().regs[0x75U] = 0x70U;
    assert(!imu.Init(cfg));
    cfg.verify_who_am_i = false;
    assert(imu.Init(cfg));
    assert(imu.WhoAmI() == 0x70U);

    // Verify readback check catches corrupt register write
    imu.GetHal().corrupt_gyro_cfg_readback = true;
    assert(!imu.Init(cfg));
    imu.GetHal().corrupt_gyro_cfg_readback = false;
    assert(imu.Init(cfg));

    // Set known raw gyro values: 65.5 LSB/(deg/s) for +-500 dps
    // gx = +6550 (+100 deg/s), gy = -3275 (-50 deg/s), gz = +1310 (+20 deg/s)
    imu.GetHal().reads.clear();
    imu.GetHal().SetGyroRaw(6550, -3275, 1310);

    bhl::Vec3f dps{};
    assert(imu.ReadGyroDps(dps));
    assert(Near(dps.x, 100.0F, 0.05F));
    assert(Near(dps.y, -50.0F, 0.05F));
    assert(Near(dps.z, 20.0F, 0.05F));

    // Confirm ONLY the 6 gyro output bytes (0x43..0x48) were read
    assert(imu.GetHal().reads.size() == 1U);
    assert(imu.GetHal().reads[0].reg == 0x43U);
    assert(imu.GetHal().reads[0].len == 6U);
}

void TestZeroStreakSleepDetection() {
    bhl::Mpu6050Gyro<MockI2cHal> imu;
    assert(imu.Init());
    imu.GetHal().SetGyroRaw(0, 0, 0);

    // Awake chip legitimately reading 0 should continue succeeding
    bhl::GyroRaw raw{};
    for (int i = 0; i < 25; ++i) {
        assert(imu.ReadRawGyro(raw));
    }

    // If chip silently reset into sleep (PWR_MGMT_1 bit 6 = 1), ReadRawGyro fails
    imu.GetHal().regs[0x6BU] = 0x40U;
    assert(!imu.ReadRawGyro(raw));
}

void TestOrientationIntegrationAndCalibration() {
    bhl::GyroOrientationTracker<MockI2cHal> tracker;
    tracker.Sensor().GetHal().active_addr = 0x69U;
    assert(tracker.ProbeAndInit());
    assert(tracker.Sensor().Address() == 0x69U);
    tracker.SetMountRotation(bhl::MountRotation::kDeg0);

    // Constant bias of (+1.0, -2.0, +0.5) deg/s at +-500 dps (65.5 LSB/dps)
    tracker.Sensor().GetHal().SetGyroRaw(66, -131, 33);
    assert(tracker.CalibrateBias(100U, 0U));

    // Stationary noise should not accumulate orientation drift
    for (int i = 0; i < 100; ++i) {
        assert(tracker.Update(0.01F));
    }
    auto euler = tracker.OrientationEulerDeg();
    assert(Near(euler.roll, 0.0F, 0.05F));
    assert(Near(euler.pitch, 0.0F, 0.05F));
    assert(Near(euler.yaw, 0.0F, 0.05F));

    // Rotate +90 deg/s around Z (yaw) for 1.0 s -> yaw ~ +90 deg
    tracker.Sensor().GetHal().SetGyroRaw(66, -131, 33 + 5895);
    for (int i = 0; i < 100; ++i) {
        assert(tracker.Update(0.01F));
    }
    euler = tracker.OrientationEulerDeg();
    assert(Near(euler.roll, 0.0F, 0.5F));
    assert(Near(euler.pitch, 0.0F, 0.5F));
    assert(Near(euler.yaw, 90.0F, 0.5F));

    // Zero resets to identity
    tracker.ZeroOrientation();
    euler = tracker.OrientationEulerDeg();
    assert(Near(euler.roll, 0.0F, 1e-4F));
    assert(Near(euler.pitch, 0.0F, 1e-4F));
    assert(Near(euler.yaw, 0.0F, 1e-4F));

    // Rotate +45 deg around X (pitch), then check quaternion norm remains 1
    tracker.Sensor().GetHal().SetGyroRaw(66 + 2948, -131, 33);
    for (int i = 0; i < 100; ++i) {
        assert(tracker.Update(0.01F));
    }
    euler = tracker.OrientationEulerDeg();
    assert(Near(euler.pitch, 45.0F, 0.5F));
    assert(Near(euler.roll, 0.0F, 0.5F));

    // Rotate +30 deg around Y (roll)
    tracker.ZeroOrientation();
    tracker.Sensor().GetHal().SetGyroRaw(66, -131 + 1965, 33);
    for (int i = 0; i < 100; ++i) {
        assert(tracker.Update(0.01F));
    }
    euler = tracker.OrientationEulerDeg();
    assert(Near(euler.roll, 30.0F, 0.5F));
    assert(Near(euler.pitch, 0.0F, 0.5F));
    const bhl::Quatf kQ = tracker.OrientationQuat();
    const float kNorm =
        std::sqrt(kQ.w * kQ.w + kQ.x * kQ.x + kQ.y * kQ.y + kQ.z * kQ.z);
    assert(Near(kNorm, 1.0F, 1e-5F));
}

void TestTiltDrivePositionAndDeadPoints() {
    bhl::GyroOrientationTracker<MockI2cHal> tracker;
    assert(tracker.ProbeAndInit());
    tracker.SetBiasDps({0.0F, 0.0F, 0.0F});
    tracker.SetMountRotation(bhl::MountRotation::kDeg0);

    // Helper: rotate around axis by target_deg over 1s at 100 Hz (65.5 LSB/dps)
    auto rotate_axis = [&](float gx_dps, float gy_dps, float duration_s) {
        const auto kGxRaw = static_cast<int16_t>(std::lround(gx_dps * 65.5F));
        const auto kGyRaw = static_cast<int16_t>(std::lround(gy_dps * 65.5F));
        tracker.Sensor().GetHal().SetGyroRaw(kGxRaw, kGyRaw, 0);
        const int kSteps = static_cast<int>(std::lround(duration_s / 0.01F));
        for (int i = 0; i < kSteps; ++i) {
            assert(tracker.Update(0.01F));
        }
        tracker.Sensor().GetHal().SetGyroRaw(0, 0, 0);
    };

    // 1. Deadzone near 0 deg (8 deg tilt <= 12 deg -> zero velocity & no movement)
    rotate_axis(-8.0F, 0.0F, 1.0F);
    tracker.ResetPosition();
    for (int i = 0; i < 50; ++i) {
        assert(tracker.Update(0.01F));
    }
    assert(tracker.CurrentTiltZone() == bhl::TiltZone::kDeadzone);
    assert(Near(tracker.VelocityMps().x, 0.0F, 1e-4F));
    assert(Near(tracker.VelocityMps().y, 0.0F, 1e-4F));
    assert(Near(tracker.PositionM().x, 0.0F, 1e-4F));
    assert(Near(tracker.PositionM().y, 0.0F, 1e-4F));

    // 2. Tilt forward (-25 deg) -> +Y forward, then steeper (-50 deg) -> faster
    tracker.ZeroOrientation();
    tracker.ResetPosition();
    rotate_axis(-25.0F, 0.0F, 1.0F);
    assert(tracker.CurrentTiltZone() == bhl::TiltZone::kActive);
    const float kSlowSpeedY = tracker.VelocityMps().y;
    assert(kSlowSpeedY > 0.1F);
    assert(Near(tracker.VelocityMps().x, 0.0F, 0.05F));

    rotate_axis(-25.0F, 0.0F, 1.0F);  // total ~ -50 deg
    assert(tracker.CurrentTiltZone() == bhl::TiltZone::kActive);
    const float kFastSpeedY = tracker.VelocityMps().y;
    assert(kFastSpeedY > kSlowSpeedY * 2.0F);
    assert(tracker.PositionM().y > 0.5F);

    // 3. Steep tilt (~80 deg) remains active at max speed and clamps to room wall (1.5 m)
    rotate_axis(-30.0F, 0.0F, 1.0F);  // total ~ -80 deg
    assert(tracker.CurrentTiltZone() == bhl::TiltZone::kActive);
    assert(Near(tracker.VelocityMps().y, 2.0F, 0.05F));
    for (int i = 0; i < 150; ++i) {
        assert(tracker.Update(0.01F));
    }
    assert(Near(tracker.PositionM().y, 1.5F, 1e-4F));

    // 4. Tilt backward (+30 deg) -> -Y backward
    tracker.ZeroOrientation();
    tracker.ResetPosition();
    rotate_axis(30.0F, 0.0F, 1.0F);
    assert(tracker.VelocityMps().y < -0.2F);
    assert(tracker.PositionM().y < 0.0F);

    // 5. Tilt sideways right (+30 deg around Y) -> +X right
    tracker.ZeroOrientation();
    tracker.ResetPosition();
    rotate_axis(0.0F, 30.0F, 1.0F);
    assert(tracker.VelocityMps().x > 0.2F);
    assert(Near(tracker.VelocityMps().y, 0.0F, 0.05F));
    assert(tracker.PositionM().x > 0.0F);

    // 6. MountRotation::kDeg90 maps raw +Y rate to -X (forward tilt -> +Y)
    tracker.SetMountRotation(bhl::MountRotation::kDeg90);
    tracker.ResetPosition();
    rotate_axis(0.0F, 30.0F, 1.0F);
    assert(tracker.VelocityMps().y > 0.2F);
    assert(Near(tracker.VelocityMps().x, 0.0F, 0.05F));

    // 7. Bias stays fixed after calibration (no continuous recalibration)
    tracker.ZeroOrientation();
    tracker.ResetPosition();
    tracker.SetBiasDps({1.5F, -0.5F, 0.25F});
    tracker.Sensor().GetHal().SetGyroRaw(
        static_cast<int16_t>(std::lround(1.5F * 65.5F)),
        static_cast<int16_t>(std::lround(-0.5F * 65.5F)),
        static_cast<int16_t>(std::lround(0.25F * 65.5F)));
    for (int i = 0; i < 120; ++i) {
        assert(tracker.Update(0.01F));
    }
    assert(Near(tracker.LastGyroDps().x, 0.0F, 0.05F));
    assert(Near(tracker.LastGyroDps().y, 0.0F, 0.05F));
    assert(Near(tracker.BiasDps().x, 1.5F, 1e-4F));
    assert(Near(tracker.BiasDps().y, -0.5F, 1e-4F));
    assert(Near(tracker.BiasDps().z, 0.25F, 1e-4F));
}

void TestSmoothSlowTiltDrive() {
    bhl::GyroOrientationTracker<MockI2cHal> tracker;
    assert(tracker.ProbeAndInit());
    tracker.SetBiasDps({0.0F, 0.0F, 0.0F});
    tracker.SetMountRotation(bhl::MountRotation::kDeg0);

    bhl::TiltDriveConfig cfg = bhl::TiltDriveConfig::Default();
    cfg.deadzone_deg = 8.0F;
    cfg.max_speed_tilt_deg = 53.0F;
    cfg.max_speed_mps = 0.75F;
    cfg.room_half_extent_m = 25.0F;
    cfg.response_exponent = 2.0F;
    cfg.vel_smooth_tau_s = 0.09F;
    cfg.radial_deadzone_only = true;
    tracker.SetTiltDriveConfig(cfg);

    auto step_gyro = [&](float gx_dps, float gy_dps, int steps, float dt_s) {
        tracker.Sensor().GetHal().SetGyroRaw(
            static_cast<int16_t>(std::lround(gx_dps * 65.5F)),
            static_cast<int16_t>(std::lround(gy_dps * 65.5F)), 0);
        for (int i = 0; i < steps; ++i) {
            assert(tracker.Update(dt_s));
        }
    };

    // Diagonal tilt of ~10 deg (~7 deg roll, ~7 deg pitch) is active under radial deadzone.
    step_gyro(-7.0F, 7.0F, 100, 0.01F);
    assert(tracker.CurrentTiltZone() == bhl::TiltZone::kActive);
    step_gyro(0.0F, 0.0F, 100, 0.01F);
    // Gentle 10 deg tilt -> very slow, easy-to-control speed (< 0.02 m/s).
    const float kSpeed10 =
        std::hypot(tracker.VelocityMps().x, tracker.VelocityMps().y);
    assert(kSpeed10 > 0.001F && kSpeed10 < 0.02F);

    // Zero orientation -> smooth exponential coast down to 0 m/s.
    tracker.ZeroOrientation();
    step_gyro(-25.0F, 0.0F, 100, 0.01F);
    step_gyro(0.0F, 0.0F, 80, 0.01F);
    const float kSteady25 = tracker.VelocityMps().y;
    assert(kSteady25 > 0.08F && kSteady25 < 0.14F);

    // Return flat into deadzone quickly: velocity smoothly decays toward 0 instead of snapping.
    step_gyro(250.0F, 0.0F, 10, 0.01F);
    assert(tracker.CurrentTiltZone() == bhl::TiltZone::kDeadzone);
    assert(tracker.VelocityMps().y > 0.01F);  // Still smoothly decelerating
    step_gyro(0.0F, 0.0F, 150, 0.01F);
    assert(Near(tracker.VelocityMps().y, 0.0F, 1e-4F));
}

void TestStartupRelative2DTiltAndDecoupledSideways() {
    bhl::GyroOrientationTracker<MockI2cHal> tracker;
    assert(tracker.ProbeAndInit());
    tracker.SetMountRotation(bhl::MountRotation::kDeg90);

    // 1. Even if accelerometer reports a 45 deg starting tilt, CalibrateBias
    // starts at 0 deg relative to the startup pose and never pulls to gravity.
    tracker.Sensor().GetHal().SetAccelRaw(0, 11585, 11585);
    tracker.Sensor().GetHal().SetGyroRaw(66, -131, 33);
    assert(tracker.CalibrateBias(50U, 0U));
    assert(Near(tracker.TiltDeg(), 0.0F, 1e-4F));
    assert(tracker.CurrentTiltZone() == bhl::TiltZone::kDeadzone);
    for (int i = 0; i < 100; ++i) {
        assert(tracker.Update(0.01F));
    }
    assert(Near(tracker.TiltDeg(), 0.0F, 1e-4F));
    assert(Near(tracker.PositionM().x, 0.0F, 1e-4F));
    assert(Near(tracker.PositionM().y, 0.0F, 1e-4F));

    // 2. Yawing +90 deg does not move position or tilt sideways into up/down.
    tracker.Sensor().GetHal().SetGyroRaw(66, -131, 33 + 5895);
    for (int i = 0; i < 100; ++i) {
        assert(tracker.Update(0.01F));
    }
    assert(Near(tracker.OrientationEulerDeg().yaw, 90.0F, 0.5F));
    assert(Near(tracker.TiltDeg(), 0.0F, 1e-3F));
    assert(tracker.CurrentTiltZone() == bhl::TiltZone::kDeadzone);

    // 3. Sideways tilt (+25 deg around body Y -> raw +gx under kDeg90) moves
    // strictly sideways (+X) with zero up/down (Y) leakage, and bias stays fixed.
    // Rotate mock gravity along with the physical +25 deg sideways tilt.
    const bhl::Vec3f kRefAccel{0.0F, 11585.0F, 11585.0F};
    auto set_tilted_accel = [&](float roll_deg, float pitch_deg) {
        // Under kDeg90, mounted (roll, pitch) corresponds to rotating raw
        // sensor vector by (+pitch, +roll) -> Quatf::FromEulerDeg(roll, pitch, 0)
        // in mounted frame, then inverse MountRotation kDeg90: (y, -x, z).
        const bhl::Vec3f kRefMounted{-kRefAccel.y, kRefAccel.x, kRefAccel.z};
        const bhl::Vec3f kMounted =
            bhl::Quatf::FromEulerDeg(roll_deg, pitch_deg, 0.0F)
                .RotateInv(kRefMounted);
        const bhl::Vec3f kRaw{kMounted.y, -kMounted.x, kMounted.z};
        tracker.Sensor().GetHal().SetAccelRaw(
            static_cast<int16_t>(std::lround(kRaw.x)),
            static_cast<int16_t>(std::lround(kRaw.y)),
            static_cast<int16_t>(std::lround(kRaw.z)));
    };
    tracker.Sensor().GetHal().SetGyroRaw(
        66 + static_cast<int16_t>(std::lround(25.0F * 65.5F)), -131, 33);
    for (int i = 0; i < 100; ++i) {
        set_tilted_accel(0.25F * static_cast<float>(i + 1), 0.0F);
        assert(tracker.Update(0.01F));
    }
    tracker.Sensor().GetHal().SetGyroRaw(66, -131, 33);
    set_tilted_accel(25.0F, 0.0F);
    for (int i = 0; i < 100; ++i) {
        assert(tracker.Update(0.01F));
    }
    assert(tracker.VelocityMps().x > 0.2F);
    assert(Near(tracker.VelocityMps().y, 0.0F, 1e-4F));
    assert(tracker.PositionM().x > 0.1F);
    assert(Near(tracker.PositionM().y, 0.0F, 1e-4F));
    assert(Near(tracker.BiasDps().x, 66.0F / 65.5F, 0.02F));

    // 4. Return sideways tilt back to startup pose -> stops cleanly in deadzone.
    tracker.Sensor().GetHal().SetGyroRaw(
        66 - static_cast<int16_t>(std::lround(25.0F * 65.5F)), -131, 33);
    for (int i = 0; i < 100; ++i) {
        set_tilted_accel(25.0F - 0.25F * static_cast<float>(i + 1), 0.0F);
        assert(tracker.Update(0.01F));
    }
    assert(tracker.CurrentTiltZone() == bhl::TiltZone::kDeadzone);
    assert(Near(tracker.VelocityMps().x, 0.0F, 1e-4F));
    assert(Near(tracker.VelocityMps().y, 0.0F, 1e-4F));
}

void TestGravityRecoveryAfterClampAndDrift() {
    bhl::GyroOrientationTracker<MockI2cHal> tracker;
    assert(tracker.ProbeAndInit());
    tracker.SetMountRotation(bhl::MountRotation::kDeg90);

    // Calibrate flat (+1g on Z, zero gyro bias).
    tracker.Sensor().GetHal().SetAccelRaw(0, 0, 16384);
    tracker.Sensor().GetHal().SetGyroRaw(0, 0, 0);
    assert(tracker.CalibrateBias(50U, 0U));

    auto set_pitch_accel = [&](float pitch_deg) {
        const bhl::Vec3f kMounted =
            bhl::Quatf::FromEulerDeg(0.0F, pitch_deg, 0.0F)
                .RotateInv({0.0F, 0.0F, 16384.0F});
        const bhl::Vec3f kRaw{kMounted.y, -kMounted.x, kMounted.z};
        tracker.Sensor().GetHal().SetAccelRaw(
            static_cast<int16_t>(std::lround(kRaw.x)),
            static_cast<int16_t>(std::lround(kRaw.y)),
            static_cast<int16_t>(std::lround(kRaw.z)));
    };

    // Simulate tilting full up past -89 deg (-110 deg), then returning flat.
    // Under kDeg90, pitch rate = -raw_gy. So +110 deg/s raw gy -> -110 deg pitch.
    tracker.Sensor().GetHal().SetGyroRaw(0, static_cast<int16_t>(110.0F * 65.5F),
                                         0);
    for (int i = 0; i < 100; ++i) {
        set_pitch_accel(-1.1F * static_cast<float>(i + 1));
        assert(tracker.Update(0.01F));
    }
    tracker.Sensor().GetHal().SetGyroRaw(0, static_cast<int16_t>(-110.0F * 65.5F),
                                         0);
    for (int i = 0; i < 100; ++i) {
        set_pitch_accel(-110.0F + 1.1F * static_cast<float>(i + 1));
        assert(tracker.Update(0.01F));
    }
    // Hold flat in starting position for 1.5 s; gravity filter eliminates the
    // +21 deg clamp windup so it rests in deadzone instead of drifting down.
    tracker.Sensor().GetHal().SetGyroRaw(0, 0, 0);
    set_pitch_accel(0.0F);
    for (int i = 0; i < 150; ++i) {
        assert(tracker.Update(0.01F));
    }
    assert(tracker.CurrentTiltZone() == bhl::TiltZone::kDeadzone);
    assert(Near(tracker.OrientationEulerDeg().pitch, 0.0F, 1.5F));
    assert(Near(tracker.VelocityMps().y, 0.0F, 1e-3F));

    // Going up again immediately moves +Y without resistance.
    tracker.Sensor().GetHal().SetGyroRaw(0, static_cast<int16_t>(30.0F * 65.5F),
                                         0);
    for (int i = 0; i < 100; ++i) {
        set_pitch_accel(-0.3F * static_cast<float>(i + 1));
        assert(tracker.Update(0.01F));
    }
    assert(tracker.VelocityMps().y > 0.2F);

    // Even with a +3 deg/s uncompensated gyro drift while held flat, pitch
    // stays inside deadzone instead of drifting into downward motion.
    tracker.ZeroOrientation();
    set_pitch_accel(0.0F);
    tracker.Sensor().GetHal().SetGyroRaw(0, static_cast<int16_t>(-3.0F * 65.5F),
                                         0);
    for (int i = 0; i < 400; ++i) {
        assert(tracker.Update(0.01F));
    }
    assert(tracker.CurrentTiltZone() == bhl::TiltZone::kDeadzone);
    assert(Near(tracker.VelocityMps().y, 0.0F, 1e-4F));
}

void TestGyroFallDetector() {
    bhl::FallDetector detector;

    // Normal gentle tilt steering (<= 100 deg/s) should not trigger a fall.
    for (int i = 0; i < 100; ++i) {
        assert(!detector.Update({60.0F, -45.0F, 10.0F}, 0.01F));
    }

    // Rapid speed followed by slow deceleration (> 180 ms) must not trigger.
    assert(!detector.Update({200.0F, 0.0F, 0.0F}, 0.01F));
    for (int i = 0; i < 25; ++i) {
        assert(!detector.Update({50.0F, 0.0F, 0.0F}, 0.01F));
    }
    for (int i = 0; i < 10; ++i) {
        assert(!detector.Update({5.0F, 0.0F, 0.0F}, 0.01F));
    }

    // Continuous back-and-forth shake (single 10 ms zero-crossing) must not
    // trigger because stop is not held for min_stop_hold_s.
    assert(!detector.Update({220.0F, 0.0F, 0.0F}, 0.01F));
    assert(!detector.Update({0.0F, 0.0F, 0.0F}, 0.01F));
    assert(!detector.Update({-220.0F, 0.0F, 0.0F}, 0.01F));

    // Rapid speed increase followed by an almost instantaneous stop triggers.
    detector.Reset();
    assert(!detector.Update({20.0F, 0.0F, 0.0F}, 0.01F));
    assert(!detector.Update({190.0F, 50.0F, 0.0F}, 0.01F));
    assert(!detector.Update({10.0F, 0.0F, 0.0F}, 0.01F));
    assert(!detector.Update({8.0F, 0.0F, 0.0F}, 0.01F));
    assert(!detector.Update({5.0F, 0.0F, 0.0F}, 0.01F));
    assert(detector.Update({4.0F, 0.0F, 0.0F}, 0.01F));

    // Another rapid stop during cooldown must not re-trigger.
    assert(!detector.Update({250.0F, 0.0F, 0.0F}, 0.01F));
    for (int i = 0; i < 10; ++i) {
        assert(!detector.Update({0.0F, 0.0F, 0.0F}, 0.01F));
    }

    // After cooldown expires, another rapid movement + stop triggers again.
    for (int i = 0; i < 260; ++i) {
        assert(!detector.Update({0.0F, 0.0F, 0.0F}, 0.01F));
    }
    assert(!detector.Update({0.0F, 210.0F, 0.0F}, 0.01F));
    for (int i = 0; i < 3; ++i) {
        assert(!detector.Update({5.0F, 0.0F, 0.0F}, 0.01F));
    }
    assert(detector.Update({5.0F, 0.0F, 0.0F}, 0.01F));
}

}  // namespace

int main() {
    TestInitAndGyroOnlyReads();
    TestZeroStreakSleepDetection();
    TestOrientationIntegrationAndCalibration();
    TestTiltDrivePositionAndDeadPoints();
    TestSmoothSlowTiltDrive();
    TestStartupRelative2DTiltAndDecoupledSideways();
    TestGravityRecoveryAfterClampAndDrift();
    TestGyroFallDetector();
    std::printf("mpu6050_driver_test: all tests passed!\n");
    return 0;
}
