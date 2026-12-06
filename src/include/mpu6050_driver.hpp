#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <utility>

#if defined(PICO_BOARD) || defined(RASPBERRYPI_PICO_W) || \
    __has_include("pico/stdlib.h")
#define BHL_MPU6050_HAS_PICO_SDK 1
#include "hardware/gpio.h"
#include "hardware/i2c.h"
#include "pico/stdlib.h"
#else
#define BHL_MPU6050_HAS_PICO_SDK 0
#endif

namespace bhl {

// ============================================================================
// 1. 3D Orientation Math Primitives (Gyroscope-Only Quaternion Integration)
// ============================================================================

struct Vec3f {
    float x = 0.0F;
    float y = 0.0F;
    float z = 0.0F;

    constexpr Vec3f operator+(const Vec3f& rhs) const {
        return {x + rhs.x, y + rhs.y, z + rhs.z};
    }

    constexpr Vec3f operator-(const Vec3f& rhs) const {
        return {x - rhs.x, y - rhs.y, z - rhs.z};
    }

    constexpr Vec3f operator*(float s) const { return {x * s, y * s, z * s}; }

    Vec3f& operator+=(const Vec3f& rhs) {
        x += rhs.x;
        y += rhs.y;
        z += rhs.z;
        return *this;
    }

    Vec3f& operator-=(const Vec3f& rhs) {
        x -= rhs.x;
        y -= rhs.y;
        z -= rhs.z;
        return *this;
    }

    constexpr float NormSq() const { return x * x + y * y + z * z; }

    float Norm() const { return std::sqrt(NormSq()); }

    static constexpr float Dot(const Vec3f& a, const Vec3f& b) {
        return a.x * b.x + a.y * b.y + a.z * b.z;
    }

    static constexpr Vec3f Cross(const Vec3f& a, const Vec3f& b) {
        return {
            a.y * b.z - a.z * b.y,
            a.z * b.x - a.x * b.z,
            a.x * b.y - a.y * b.x,
        };
    }
};

struct Vec2f {
    float x = 0.0F;
    float y = 0.0F;
};

struct EulerAnglesDeg {
    float roll = 0.0F;
    float pitch = 0.0F;
    float yaw = 0.0F;
};

enum class TiltZone : uint8_t {
    kDeadzone = 0,
    kActive = 1,
};

enum class MountRotation : uint8_t {
    kDeg0 = 0,
    kDeg90 = 1,
    kDeg180 = 2,
    kDeg270 = 3,
};

struct TiltDriveConfig {
    float deadzone_deg = 12.0F;
    float max_speed_tilt_deg = 60.0F;
    float max_speed_mps = 2.0F;
    float room_half_extent_m = 1.5F;  // Clamps (x, y) to [-extent, +extent]
    float response_exponent = 1.35F;
    float vel_smooth_tau_s = 0.0F;
    bool radial_deadzone_only = false;

    static constexpr TiltDriveConfig Default() { return TiltDriveConfig{}; }
};

struct Quatf {
    float w = 1.0F;
    float x = 0.0F;
    float y = 0.0F;
    float z = 0.0F;

    static constexpr Quatf Identity() { return {1.0F, 0.0F, 0.0F, 0.0F}; }

    Quatf Normalized() const {
        const float kNorm = std::sqrt(w * w + x * x + y * y + z * z);
        if (kNorm < 1e-7F) {
            return Identity();
        }
        const float kInv = 1.0F / kNorm;
        return {w * kInv, x * kInv, y * kInv, z * kInv};
    }

    constexpr Quatf Conjugate() const { return {w, -x, -y, -z}; }

    constexpr Quatf operator*(const Quatf& q) const {
        return {
            w * q.w - x * q.x - y * q.y - z * q.z,
            w * q.x + x * q.w + y * q.z - z * q.y,
            w * q.y - x * q.z + y * q.w + z * q.x,
            w * q.z + x * q.y - y * q.x + z * q.w,
        };
    }

    // Rotates vector v from body frame to world frame: q * (0, v) * q*.
    Vec3f Rotate(const Vec3f& v) const {
        const Vec3f kQv{x, y, z};
        const Vec3f kT = Vec3f::Cross(kQv, v) * 2.0F;
        return v + (kT * w) + Vec3f::Cross(kQv, kT);
    }

    // Inverse rotation (world frame to body frame): q* * (0, v) * q.
    Vec3f RotateInv(const Vec3f& v) const { return Conjugate().Rotate(v); }

    // Shortest-arc quaternion rotating unit vector `from` onto unit vector
    // `to`.
    static Quatf FromUnitVectors(const Vec3f& from, const Vec3f& to) {
        const float kDot = std::clamp(Vec3f::Dot(from, to), -1.0F, 1.0F);
        if (kDot > 0.99999F) {
            return Identity();
        }
        if (kDot < -0.99999F) {
            const Vec3f kOrtho = (std::fabs(from.x) < 0.9F)
                                     ? Vec3f{1.0F, 0.0F, 0.0F}
                                     : Vec3f{0.0F, 1.0F, 0.0F};
            Vec3f axis = Vec3f::Cross(from, kOrtho);
            const float kNorm = axis.Norm();
            if (kNorm < 1e-6F) {
                return {0.0F, 1.0F, 0.0F, 0.0F};
            }
            axis = axis * (1.0F / kNorm);
            return {0.0F, axis.x, axis.y, axis.z};
        }
        const Vec3f kC = Vec3f::Cross(from, to);
        return Quatf{1.0F + kDot, kC.x, kC.y, kC.z}.Normalized();
    }

    // Exponential map exp(0.5 * dtheta_rad) for exact SO(3) integration.
    static Quatf FromRotVec(const Vec3f& dtheta_rad) {
        const float kAngle = dtheta_rad.Norm();
        const float kHalf = 0.5F * kAngle;
        float half_sinc = 0.5F;
        if (kAngle > 1e-4F) {
            half_sinc = std::sin(kHalf) / kAngle;
        } else {
            const float kA2 = kAngle * kAngle;
            half_sinc = 0.5F - (kA2 / 48.0F);
        }
        return {
            std::cos(kHalf),
            dtheta_rad.x * half_sinc,
            dtheta_rad.y * half_sinc,
            dtheta_rad.z * half_sinc,
        };
    }

    static Quatf FromEulerDeg(float roll_deg, float pitch_deg, float yaw_deg) {
        constexpr float kHalfDegToRad = 0.00872664626F;
        const float kHr = roll_deg * kHalfDegToRad;
        const float kHp = pitch_deg * kHalfDegToRad;
        const float kHy = yaw_deg * kHalfDegToRad;
        const Quatf kQz{std::cos(kHy), 0.0F, 0.0F, std::sin(kHy)};
        const Quatf kQx{std::cos(kHp), std::sin(kHp), 0.0F, 0.0F};
        const Quatf kQy{std::cos(kHr), 0.0F, std::sin(kHr), 0.0F};
        return (kQz * kQx * kQy).Normalized();
    }

    // Intrinsic ZXY Tait-Bryan angles (yaw around Z, pitch around X, roll
    // around Y) in degrees for +X=Right, +Y=Forward, +Z=Up.
    EulerAnglesDeg ToEulerDeg() const {
        constexpr float kRadToDeg = 57.295779513F;
        const Quatf kQ = Normalized();

        const float kSinp =
            std::clamp(2.0F * (kQ.y * kQ.z + kQ.w * kQ.x), -1.0F, 1.0F);
        const float kPitch = std::asin(kSinp) * kRadToDeg;

        const float kRoll =
            std::atan2(2.0F * (kQ.w * kQ.y - kQ.x * kQ.z),
                       1.0F - 2.0F * (kQ.x * kQ.x + kQ.y * kQ.y)) *
            kRadToDeg;

        const float kYaw =
            std::atan2(2.0F * (kQ.w * kQ.z - kQ.x * kQ.y),
                       1.0F - 2.0F * (kQ.x * kQ.x + kQ.z * kQ.z)) *
            kRadToDeg;

        return {kRoll, kPitch, kYaw};
    }
};

// ============================================================================
// 2. MPU-6050 Configuration & Gyroscope Types
// ============================================================================

enum class GyroRange : uint8_t {
    kDps250 = 0,
    kDps500 = 1,
    kDps1000 = 2,
    kDps2000 = 3,
};

enum class AccelRange : uint8_t {
    kG2 = 0,
    kG4 = 1,
    kG8 = 2,
    kG16 = 3,
};

enum class DlpfBandwidth : uint8_t {
    kBw260Hz = 0,
    kBw184Hz = 1,
    kBw94Hz = 2,
    kBw44Hz = 3,
    kBw21Hz = 4,
    kBw10Hz = 5,
    kBw5Hz = 6,
};

struct Mpu6050GyroConfig {
    uint8_t address = 0x68U;  // 0x68 (AD0=GND) or 0x69 (AD0=VCC)
    GyroRange gyro_range = GyroRange::kDps500;
    AccelRange accel_range = AccelRange::kG2;
    DlpfBandwidth dlpf = DlpfBandwidth::kBw44Hz;
    uint8_t sample_rate_div = 9U;  // 1000 / (1 + 9) = 100 Hz
    bool verify_who_am_i = false;  // Set true to reject clone WHO_AM_I values

    static constexpr Mpu6050GyroConfig Default() { return Mpu6050GyroConfig{}; }
};

struct AccelRaw {
    int16_t ax = 0;
    int16_t ay = 0;
    int16_t az = 0;
};

struct GyroRaw {
    int16_t gx = 0;
    int16_t gy = 0;
    int16_t gz = 0;
};

// ============================================================================
// 3. I2C Hardware Abstraction Layer (Raspberry Pi Pico W + Custom Host HAL)
// ============================================================================
// MPU-6050 <-> Raspberry Pi Pico W (3.3V I2C):
//   - VCC -> Pin 36 (3V3 OUT)
//   - GND -> Pin 23 (GND)
//   - SDA -> GP4 (Pin 6, I2C0 SDA)
//   - SCL -> GP5 (Pin 7, I2C0 SCL)
//   - AD0 -> GND (0x68) or 3V3 (0x69)
//
// Any custom HAL for another MCU or host unit test must provide:
//   bool Init();
//   void Deinit();
//   bool WriteReg(uint8_t addr, uint8_t reg, uint8_t value);
//   bool ReadRegs(uint8_t addr, uint8_t start_reg, uint8_t* data, size_t len);
//   void DelayMs(uint32_t ms) const;

#if BHL_MPU6050_HAS_PICO_SDK

struct PicoI2cConfig {
    i2c_inst_t* i2c = i2c0;
    uint8_t sda_pin = PICO_DEFAULT_I2C_SDA_PIN;
    uint8_t scl_pin = PICO_DEFAULT_I2C_SCL_PIN;
    uint32_t baudrate_hz = 100'000U;
    uint32_t timeout_us = 15'000U;
    bool enable_pullups = true;

    static PicoI2cConfig Default() { return PicoI2cConfig{}; }
};

class PicoI2cHal {
  public:
    explicit PicoI2cHal(const PicoI2cConfig& config = PicoI2cConfig::Default())
        : config_(config) {}

    ~PicoI2cHal() { Deinit(); }

    PicoI2cHal(const PicoI2cHal&) = delete;
    PicoI2cHal& operator=(const PicoI2cHal&) = delete;

    PicoI2cHal(PicoI2cHal&& other) noexcept
        : config_(other.config_), initialized_(other.initialized_) {
        other.initialized_ = false;
    }

    PicoI2cHal& operator=(PicoI2cHal&& other) noexcept {
        if (this != &other) {
            Deinit();
            config_ = other.config_;
            initialized_ = other.initialized_;
            other.initialized_ = false;
        }
        return *this;
    }

    static bool IsValidI2cSdaPin(const i2c_inst_t* i2c, uint8_t pin) {
        if (i2c == i2c0) {
            return pin == 0U || pin == 4U || pin == 8U || pin == 12U ||
                   pin == 16U || pin == 20U;
        }
        if (i2c == i2c1) {
            return pin == 2U || pin == 6U || pin == 10U || pin == 14U ||
                   pin == 18U || pin == 26U;
        }
        return false;
    }

    static bool IsValidI2cSclPin(const i2c_inst_t* i2c, uint8_t pin) {
        if (i2c == i2c0) {
            return pin == 1U || pin == 5U || pin == 9U || pin == 13U ||
                   pin == 17U || pin == 21U;
        }
        if (i2c == i2c1) {
            return pin == 3U || pin == 7U || pin == 11U || pin == 15U ||
                   pin == 19U || pin == 27U;
        }
        return false;
    }

    bool Init() {
        if (initialized_) {
            return true;
        }
        if ((config_.i2c != i2c0 && config_.i2c != i2c1) ||
            config_.baudrate_hz == 0U || config_.timeout_us == 0U ||
            config_.sda_pin == config_.scl_pin ||
            !IsValidI2cSdaPin(config_.i2c, config_.sda_pin) ||
            !IsValidI2cSclPin(config_.i2c, config_.scl_pin)) {
            return false;
        }

        RecoverBus();
        i2c_init(config_.i2c, config_.baudrate_hz);
        gpio_set_function(config_.sda_pin, GPIO_FUNC_I2C);
        gpio_set_function(config_.scl_pin, GPIO_FUNC_I2C);
        if (config_.enable_pullups) {
            gpio_pull_up(config_.sda_pin);
            gpio_pull_up(config_.scl_pin);
        }

        initialized_ = true;
        return true;
    }

    void Deinit() {
        if (!initialized_) {
            return;
        }
        i2c_deinit(config_.i2c);
        gpio_deinit(config_.sda_pin);
        gpio_deinit(config_.scl_pin);
        initialized_ = false;
    }

    bool WriteReg(uint8_t addr, uint8_t reg, uint8_t value) const {
        if (!initialized_) {
            return false;
        }
        const std::array<uint8_t, 2> kBuf = {reg, value};
        return i2c_write_timeout_us(config_.i2c, addr, kBuf.data(), kBuf.size(),
                                    false, config_.timeout_us) == 2;
    }

    bool ReadRegs(uint8_t addr, uint8_t start_reg, uint8_t* data,
                  size_t len) const {
        if (!initialized_ || data == nullptr || len == 0U) {
            return false;
        }
        if (i2c_write_timeout_us(config_.i2c, addr, &start_reg, 1U, true,
                                 config_.timeout_us) != 1) {
            return false;
        }
        return i2c_read_timeout_us(config_.i2c, addr, data, len, false,
                                   config_.timeout_us) == static_cast<int>(len);
    }

    void DelayMs(uint32_t ms) const { sleep_ms(ms); }

  private:
    PicoI2cConfig config_{};
    bool initialized_ = false;

    // Release a slave holding SDA low after an interrupted transaction.
    void RecoverBus() const {
        gpio_init(config_.sda_pin);
        gpio_init(config_.scl_pin);
        gpio_set_dir(config_.sda_pin, GPIO_IN);
        gpio_put(config_.scl_pin, true);
        gpio_set_dir(config_.scl_pin, GPIO_OUT);
        if (config_.enable_pullups) {
            gpio_pull_up(config_.sda_pin);
            gpio_pull_up(config_.scl_pin);
        }
        sleep_us(10U);
        for (int i = 0; i < 9 && !gpio_get(config_.sda_pin); ++i) {
            gpio_put(config_.scl_pin, false);
            sleep_us(10U);
            gpio_put(config_.scl_pin, true);
            sleep_us(10U);
        }
    }
};

#endif  // BHL_MPU6050_HAS_PICO_SDK

// ============================================================================
// 4. MPU-6050 Gyroscope-Only Driver (Zero-Heap, HAL-Backed)
// ============================================================================

template <typename I2cHal>
class Mpu6050Gyro {
  public:
    enum class InitStatus : uint8_t {
        kOk = 0,
        kHalInitFailed,
        kResetFailed,
        kWakeFailed,
        kWhoAmIReadFailed,
        kWhoAmIMismatch,
        kConfigWriteFailed,
        kVerifyFailed,
    };

    static constexpr uint8_t kDefaultAddr = 0x68U;
    static constexpr uint8_t kAltAddr = 0x69U;
    static constexpr uint8_t kExpectedWhoAmI = 0x68U;

    Mpu6050Gyro() = default;

    explicit Mpu6050Gyro(I2cHal hal) : hal_(std::move(hal)) {}

    template <typename HalConfig>
    explicit Mpu6050Gyro(const HalConfig& hal_config) : hal_(hal_config) {}

    bool Init(const Mpu6050GyroConfig& config = Mpu6050GyroConfig::Default()) {
        if (!hal_.Init()) {
            last_init_status_ = InitStatus::kHalInitFailed;
            return false;
        }
        config_ = config;
        initialized_ = false;
        zero_streak_ = 0U;

        // Device reset (datasheet requires 100 ms), then wake on X-gyro PLL.
        if (!hal_.WriteReg(config_.address, kRegPwrMgmt1, 0x80U)) {
            last_init_status_ = InitStatus::kResetFailed;
            return false;
        }
        hal_.DelayMs(100U);
        if (!hal_.WriteReg(config_.address, kRegPwrMgmt1, 0x01U)) {
            last_init_status_ = InitStatus::kWakeFailed;
            return false;
        }
        hal_.DelayMs(30U);

        uint8_t who = 0U;
        if (!hal_.ReadRegs(config_.address, kRegWhoAmI, &who, 1U)) {
            last_init_status_ = InitStatus::kWhoAmIReadFailed;
            return false;
        }
        who_am_i_ = who;
        if (config_.verify_who_am_i && who != kExpectedWhoAmI) {
            last_init_status_ = InitStatus::kWhoAmIMismatch;
            return false;
        }

        if (!hal_.WriteReg(config_.address, kRegSmplrtDiv,
                           config_.sample_rate_div)) {
            last_init_status_ = InitStatus::kConfigWriteFailed;
            return false;
        }
        if (!hal_.WriteReg(config_.address, kRegConfig,
                           static_cast<uint8_t>(config_.dlpf) & 0x07U)) {
            last_init_status_ = InitStatus::kConfigWriteFailed;
            return false;
        }
        const uint8_t kGyroCfg = static_cast<uint8_t>(
            (static_cast<uint8_t>(config_.gyro_range) & 0x03U) << 3U);
        if (!hal_.WriteReg(config_.address, kRegGyroConfig, kGyroCfg)) {
            last_init_status_ = InitStatus::kConfigWriteFailed;
            return false;
        }
        const uint8_t kAccelCfg = static_cast<uint8_t>(
            (static_cast<uint8_t>(config_.accel_range) & 0x03U) << 3U);
        if (!hal_.WriteReg(config_.address, kRegAccelConfig, kAccelCfg)) {
            last_init_status_ = InitStatus::kConfigWriteFailed;
            return false;
        }
        hal_.DelayMs(20U);

        // Read back PWR_MGMT_1, GYRO_CONFIG, and ACCEL_CONFIG to catch silent
        // bus/brownout issues.
        uint8_t pwr_rb = 0x40U;
        uint8_t gyro_rb = 0xFFU;
        uint8_t accel_rb = 0xFFU;
        if (!hal_.ReadRegs(config_.address, kRegPwrMgmt1, &pwr_rb, 1U) ||
            (pwr_rb & 0x40U) != 0U) {
            last_init_status_ = InitStatus::kVerifyFailed;
            return false;
        }
        if (!hal_.ReadRegs(config_.address, kRegGyroConfig, &gyro_rb, 1U) ||
            (gyro_rb & 0x18U) != kGyroCfg) {
            last_init_status_ = InitStatus::kVerifyFailed;
            return false;
        }
        if (!hal_.ReadRegs(config_.address, kRegAccelConfig, &accel_rb, 1U) ||
            (accel_rb & 0x18U) != kAccelCfg) {
            last_init_status_ = InitStatus::kVerifyFailed;
            return false;
        }

        last_init_status_ = InitStatus::kOk;
        initialized_ = true;
        return true;
    }

    void Deinit() {
        hal_.Deinit();
        initialized_ = false;
    }

    bool ProbeWhoAmI(uint8_t address, uint8_t* who_am_i_out = nullptr) {
        if (!hal_.Init()) {
            return false;
        }
        uint8_t who = 0U;
        if (!hal_.ReadRegs(address, kRegWhoAmI, &who, 1U)) {
            return false;
        }
        if (who_am_i_out != nullptr) {
            *who_am_i_out = who;
        }
        return true;
    }

    // Reads ONLY the 6 gyroscope output bytes (0x43..0x48).
    bool ReadRawGyro(GyroRaw& out) {
        if (!initialized_) {
            return false;
        }
        std::array<uint8_t, 6> buf{};
        if (!hal_.ReadRegs(config_.address, kRegGyroXoutH, buf.data(),
                           buf.size())) {
            return false;
        }

        bool all_zero = true;
        for (uint8_t byte : buf) {
            if (byte != 0U) {
                all_zero = false;
                break;
            }
        }
        if (all_zero) {
            if (zero_streak_ < 255U) {
                ++zero_streak_;
            }
            if (zero_streak_ >= 20U) {
                uint8_t pwr = 0x40U;
                if (!hal_.ReadRegs(config_.address, kRegPwrMgmt1, &pwr, 1U) ||
                    (pwr & 0x40U) != 0U) {
                    return false;
                }
            }
        } else {
            zero_streak_ = 0U;
        }

        auto to_i16 = [](uint8_t hi, uint8_t lo) -> int16_t {
            return static_cast<int16_t>((static_cast<uint16_t>(hi) << 8U) |
                                        static_cast<uint16_t>(lo));
        };
        out.gx = to_i16(buf[0], buf[1]);
        out.gy = to_i16(buf[2], buf[3]);
        out.gz = to_i16(buf[4], buf[5]);
        return true;
    }

    // Burst-reads accelerometer (0x3B..0x40), temperature (0x41..0x42), and
    // gyroscope (0x43..0x48) in one 14-byte I2C transaction.
    bool ReadRawAccelGyro(AccelRaw& accel_out, GyroRaw& gyro_out) {
        if (!initialized_) {
            return false;
        }
        std::array<uint8_t, 14> buf{};
        if (!hal_.ReadRegs(config_.address, kRegAccelXoutH, buf.data(),
                           buf.size())) {
            return false;
        }

        bool gyro_all_zero = true;
        for (size_t i = 8U; i < buf.size(); ++i) {
            if (buf[i] != 0U) {
                gyro_all_zero = false;
                break;
            }
        }
        if (gyro_all_zero) {
            if (zero_streak_ < 255U) {
                ++zero_streak_;
            }
            if (zero_streak_ >= 20U) {
                uint8_t pwr = 0x40U;
                if (!hal_.ReadRegs(config_.address, kRegPwrMgmt1, &pwr, 1U) ||
                    (pwr & 0x40U) != 0U) {
                    return false;
                }
            }
        } else {
            zero_streak_ = 0U;
        }

        auto to_i16 = [](uint8_t hi, uint8_t lo) -> int16_t {
            return static_cast<int16_t>((static_cast<uint16_t>(hi) << 8U) |
                                        static_cast<uint16_t>(lo));
        };
        accel_out.ax = to_i16(buf[0], buf[1]);
        accel_out.ay = to_i16(buf[2], buf[3]);
        accel_out.az = to_i16(buf[4], buf[5]);
        gyro_out.gx = to_i16(buf[8], buf[9]);
        gyro_out.gy = to_i16(buf[10], buf[11]);
        gyro_out.gz = to_i16(buf[12], buf[13]);
        return true;
    }

    bool ReadAccelGAndGyroDps(Vec3f& accel_g, Vec3f& gyro_dps) {
        AccelRaw accel_raw{};
        GyroRaw gyro_raw{};
        if (!ReadRawAccelGyro(accel_raw, gyro_raw)) {
            return false;
        }
        const float kInvAccelLsb = 1.0F / LsbPerG(config_.accel_range);
        accel_g.x = static_cast<float>(accel_raw.ax) * kInvAccelLsb;
        accel_g.y = static_cast<float>(accel_raw.ay) * kInvAccelLsb;
        accel_g.z = static_cast<float>(accel_raw.az) * kInvAccelLsb;

        const float kInvGyroLsb = 1.0F / LsbPerDps(config_.gyro_range);
        gyro_dps.x = static_cast<float>(gyro_raw.gx) * kInvGyroLsb;
        gyro_dps.y = static_cast<float>(gyro_raw.gy) * kInvGyroLsb;
        gyro_dps.z = static_cast<float>(gyro_raw.gz) * kInvGyroLsb;
        return true;
    }

    static constexpr float LsbPerG(AccelRange range) {
        switch (range) {
            case AccelRange::kG2:
                return 16384.0F;
            case AccelRange::kG4:
                return 8192.0F;
            case AccelRange::kG8:
                return 4096.0F;
            case AccelRange::kG16:
                return 2048.0F;
        }
        return 16384.0F;
    }

    bool ReadGyroDps(Vec3f& gyro_dps) {
        GyroRaw raw{};
        if (!ReadRawGyro(raw)) {
            return false;
        }
        const float kInvLsb = 1.0F / LsbPerDps(config_.gyro_range);
        gyro_dps.x = static_cast<float>(raw.gx) * kInvLsb;
        gyro_dps.y = static_cast<float>(raw.gy) * kInvLsb;
        gyro_dps.z = static_cast<float>(raw.gz) * kInvLsb;
        return true;
    }

    bool ReadGyroRadps(Vec3f& gyro_radps) {
        constexpr float kDegToRad = 0.01745329252F;
        Vec3f dps{};
        if (!ReadGyroDps(dps)) {
            return false;
        }
        gyro_radps = dps * kDegToRad;
        return true;
    }

    static constexpr float LsbPerDps(GyroRange range) {
        switch (range) {
            case GyroRange::kDps250:
                return 131.0F;
            case GyroRange::kDps500:
                return 65.5F;
            case GyroRange::kDps1000:
                return 32.8F;
            case GyroRange::kDps2000:
                return 16.4F;
        }
        return 65.5F;
    }

    bool IsInitialized() const { return initialized_; }
    InitStatus LastInitStatus() const { return last_init_status_; }
    const char* LastInitStatusStr() const {
        switch (last_init_status_) {
            case InitStatus::kOk:
                return "ok";
            case InitStatus::kHalInitFailed:
                return "hal_init_failed";
            case InitStatus::kResetFailed:
                return "no_ack_reset";
            case InitStatus::kWakeFailed:
                return "no_ack_wake";
            case InitStatus::kWhoAmIReadFailed:
                return "who_am_i_read_failed";
            case InitStatus::kWhoAmIMismatch:
                return "who_am_i_mismatch";
            case InitStatus::kConfigWriteFailed:
                return "config_write_failed";
            case InitStatus::kVerifyFailed:
                return "verify_readback_failed";
        }
        return "unknown";
    }
    uint8_t Address() const { return config_.address; }
    uint8_t WhoAmI() const { return who_am_i_; }
    const Mpu6050GyroConfig& Config() const { return config_; }
    I2cHal& GetHal() { return hal_; }
    const I2cHal& GetHal() const { return hal_; }

    void SetHal(I2cHal hal) {
        Deinit();
        hal_ = std::move(hal);
    }
    void SetLastInitStatus(InitStatus status) { last_init_status_ = status; }

  private:
    static constexpr uint8_t kRegSmplrtDiv = 0x19U;
    static constexpr uint8_t kRegConfig = 0x1AU;
    static constexpr uint8_t kRegGyroConfig = 0x1BU;
    static constexpr uint8_t kRegAccelConfig = 0x1CU;
    static constexpr uint8_t kRegAccelXoutH = 0x3BU;
    static constexpr uint8_t kRegGyroXoutH = 0x43U;
    static constexpr uint8_t kRegPwrMgmt1 = 0x6BU;
    static constexpr uint8_t kRegWhoAmI = 0x75U;

    I2cHal hal_{};
    Mpu6050GyroConfig config_{};
    InitStatus last_init_status_ = InitStatus::kOk;
    uint8_t who_am_i_ = 0U;
    uint8_t zero_streak_ = 0U;
    bool initialized_ = false;
};

// ============================================================================
// 5. Gyroscope Orientation Tracker (Bias Calibration + Quaternion Integration)
// ============================================================================

template <typename I2cHal>
class GyroOrientationTracker {
  public:
    GyroOrientationTracker() = default;

    explicit GyroOrientationTracker(I2cHal hal) : sensor_(std::move(hal)) {}

    template <typename HalConfig>
    explicit GyroOrientationTracker(const HalConfig& hal_config)
        : sensor_(hal_config) {}

    bool Init(const Mpu6050GyroConfig& config = Mpu6050GyroConfig::Default()) {
        ready_ = sensor_.Init(config);
        consecutive_failures_ = 0U;
        last_rate_dps_ = {};
        has_gravity_ref_ = false;
        ref_gravity_sensor_ = {0.0F, 0.0F, 1.0F};
        ZeroOrientation();
        ResetPosition();
        return ready_;
    }

    bool ProbeAndInit(
        const Mpu6050GyroConfig& base_config = Mpu6050GyroConfig::Default()) {
        Mpu6050GyroConfig cfg = base_config;
        cfg.address = Mpu6050Gyro<I2cHal>::kDefaultAddr;
        if (Init(cfg)) {
            return true;
        }
        const auto kPrimaryStatus = sensor_.LastInitStatus();
        cfg.address = Mpu6050Gyro<I2cHal>::kAltAddr;
        if (Init(cfg)) {
            return true;
        }
        if (kPrimaryStatus != Mpu6050Gyro<I2cHal>::InitStatus::kResetFailed &&
            sensor_.LastInitStatus() ==
                Mpu6050Gyro<I2cHal>::InitStatus::kResetFailed) {
            sensor_.SetLastInitStatus(kPrimaryStatus);
        }
        ready_ = false;
        return false;
    }

    bool CalibrateBias(uint16_t samples = 200U, uint16_t delay_ms = 5U) {
        if (!ready_ || samples == 0U) {
            return false;
        }
        Vec3f all_gyro_sum{};
        Vec3f calm_gyro_sum{};
        Vec3f all_accel_sum{};
        Vec3f calm_accel_sum{};
        Vec3f ema_gyro{};
        uint16_t ok_count = 0U;
        uint16_t calm_count = 0U;
        constexpr float kCalmDeltaDps = 2.5F;
        constexpr float kMaxCalmGyroDps = 25.0F;
        for (uint16_t i = 0U; i < samples; ++i) {
            Vec3f accel_g{};
            Vec3f gyro_dps{};
            if (sensor_.ReadAccelGAndGyroDps(accel_g, gyro_dps)) {
                if (ok_count == 0U) {
                    ema_gyro = gyro_dps;
                } else {
                    ema_gyro += (gyro_dps - ema_gyro) * 0.25F;
                }
                all_gyro_sum += gyro_dps;
                all_accel_sum += accel_g;
                ++ok_count;

                const bool kIsCalm =
                    (ok_count > 4U || samples <= 8U) &&
                    std::fabs(gyro_dps.x - ema_gyro.x) < kCalmDeltaDps &&
                    std::fabs(gyro_dps.y - ema_gyro.y) < kCalmDeltaDps &&
                    std::fabs(gyro_dps.z - ema_gyro.z) < kCalmDeltaDps &&
                    std::fabs(gyro_dps.x) < kMaxCalmGyroDps &&
                    std::fabs(gyro_dps.y) < kMaxCalmGyroDps &&
                    std::fabs(gyro_dps.z) < kMaxCalmGyroDps;
                if (kIsCalm) {
                    calm_gyro_sum += gyro_dps;
                    calm_accel_sum += accel_g;
                    ++calm_count;
                }
            }
            if (delay_ms > 0U) {
                sensor_.GetHal().DelayMs(delay_ms);
            }
        }
        if (ok_count == 0U) {
            return false;
        }
        const bool kUseCalm =
            (calm_count >= std::max<uint16_t>(1U, ok_count / 4U));
        if (kUseCalm) {
            bias_dps_ = calm_gyro_sum * (1.0F / static_cast<float>(calm_count));
        } else {
            bias_dps_ = all_gyro_sum * (1.0F / static_cast<float>(ok_count));
        }
        const Vec3f kAvgAccel =
            kUseCalm
                ? (calm_accel_sum * (1.0F / static_cast<float>(calm_count)))
                : (all_accel_sum * (1.0F / static_cast<float>(ok_count)));
        const float kAccelNorm = kAvgAccel.Norm();
        if (kAccelNorm > 0.5F && kAccelNorm < 2.0F) {
            ref_gravity_sensor_ = kAvgAccel * (1.0F / kAccelNorm);
            has_gravity_ref_ = true;
        } else {
            ref_gravity_sensor_ = {0.0F, 0.0F, 1.0F};
            has_gravity_ref_ = false;
        }
        // Keep starting pose as 0 deg reference (relative rotation from start).
        ZeroOrientation();
        reanchor_gravity_ref_ = false;
        ResetPosition();
        consecutive_failures_ = 0U;
        return true;
    }

    bool Update(float dt_s) {
        if (!ready_) {
            return false;
        }
        const float kClampedDt = std::clamp(dt_s, 0.0005F, 0.1F);

        Vec3f raw_accel_g{};
        Vec3f raw_dps{};
        if (!sensor_.ReadAccelGAndGyroDps(raw_accel_g, raw_dps)) {
            if (consecutive_failures_ < 255U) {
                ++consecutive_failures_;
            }
            return false;
        }
        consecutive_failures_ = 0U;

        // Subtract fixed startup bias only; do not continuously recalibrate.
        Vec3f rate_dps = raw_dps - bias_dps_;
        constexpr float kAxisDeadbandDps = 0.35F;
        if (std::fabs(rate_dps.x) < kAxisDeadbandDps) {
            rate_dps.x = 0.0F;
        }
        if (std::fabs(rate_dps.y) < kAxisDeadbandDps) {
            rate_dps.y = 0.0F;
        }
        if (std::fabs(rate_dps.z) < kAxisDeadbandDps) {
            rate_dps.z = 0.0F;
        }
        last_rate_dps_ = ApplyMountRotation(rate_dps);

        // Gravity-referenced complementary filter relative to startup pose:
        // eliminates gyro drift, clamp windup, and 3D cross-axis tilt offset.
        Vec3f corr_dps{};
        const float kAccelNorm = raw_accel_g.Norm();
        if (has_gravity_ref_ && kAccelNorm > 0.75F && kAccelNorm < 1.25F) {
            const Vec3f kAccelDirSensor = raw_accel_g * (1.0F / kAccelNorm);
            if (reanchor_gravity_ref_) {
                ref_gravity_sensor_ = kAccelDirSensor;
                reanchor_gravity_ref_ = false;
            } else {
                const Vec3f kAccelMounted = ApplyMountRotation(kAccelDirSensor);
                const Vec3f kRefMounted =
                    ApplyMountRotation(ref_gravity_sensor_);
                const Vec3f kEstGravity =
                    Quatf::FromEulerDeg(roll_deg_, pitch_deg_, 0.0F)
                        .RotateInv(kRefMounted);
                const Vec3f kErr = Vec3f::Cross(kAccelMounted, kEstGravity);
                constexpr float kRadToDeg = 57.295779513F;
                constexpr float kAccelKp = 2.5F;
                constexpr float kAccelKi = 0.20F;
                gyro_integral_dps_.x =
                    std::clamp(gyro_integral_dps_.x +
                                   kErr.x * kAccelKi * kRadToDeg * kClampedDt,
                               -8.0F, 8.0F);
                gyro_integral_dps_.y =
                    std::clamp(gyro_integral_dps_.y +
                                   kErr.y * kAccelKi * kRadToDeg * kClampedDt,
                               -8.0F, 8.0F);
                corr_dps.x =
                    kErr.x * kAccelKp * kRadToDeg + gyro_integral_dps_.x;
                corr_dps.y =
                    kErr.y * kAccelKp * kRadToDeg + gyro_integral_dps_.y;
            }
        }

        // Decoupled 2D tilt integration relative to startup orientation:
        // pitch_deg_ drives up/down (Y) and roll_deg_ drives left/right (X).
        pitch_deg_ = std::clamp(
            pitch_deg_ + (last_rate_dps_.x + corr_dps.x) * kClampedDt, -89.0F,
            89.0F);
        roll_deg_ =
            std::clamp(roll_deg_ + (last_rate_dps_.y + corr_dps.y) * kClampedDt,
                       -89.0F, 89.0F);
        yaw_deg_ += last_rate_dps_.z * kClampedDt;
        if (yaw_deg_ > 180.0F) {
            yaw_deg_ -= 360.0F;
        } else if (yaw_deg_ < -180.0F) {
            yaw_deg_ += 360.0F;
        }
        orientation_ = Quatf::FromEulerDeg(roll_deg_, pitch_deg_, yaw_deg_);

        UpdateTiltDrive(kClampedDt);
        return true;
    }

    void ZeroOrientation() {
        roll_deg_ = 0.0F;
        pitch_deg_ = 0.0F;
        yaw_deg_ = 0.0F;
        orientation_ = Quatf::Identity();
        gyro_integral_dps_ = {};
        reanchor_gravity_ref_ = has_gravity_ref_;
        velocity_mps_ = {};
        tilt_deg_ = 0.0F;
        tilt_zone_ = TiltZone::kDeadzone;
    }

    void ResetPosition() {
        position_m_ = {};
        velocity_mps_ = {};
        tilt_deg_ = 0.0F;
        tilt_zone_ = TiltZone::kDeadzone;
    }

    void SetBiasDps(const Vec3f& bias_dps) { bias_dps_ = bias_dps; }
    void SetTiltDriveConfig(const TiltDriveConfig& cfg) { drive_cfg_ = cfg; }
    void SetMountRotation(MountRotation rot) {
        mount_rotation_ = rot;
        ZeroOrientation();
    }
    MountRotation GetMountRotation() const { return mount_rotation_; }

    bool IsReady() const { return ready_; }
    uint8_t ConsecutiveFailures() const { return consecutive_failures_; }
    Quatf OrientationQuat() const { return orientation_; }
    EulerAnglesDeg OrientationEulerDeg() const {
        return {roll_deg_, pitch_deg_, yaw_deg_};
    }
    Vec3f LastGyroDps() const { return last_rate_dps_; }
    Vec3f BiasDps() const { return bias_dps_; }
    Vec2f PositionM() const { return position_m_; }
    Vec2f VelocityMps() const { return velocity_mps_; }
    float TiltDeg() const { return tilt_deg_; }
    TiltZone CurrentTiltZone() const { return tilt_zone_; }
    const TiltDriveConfig& GetTiltDriveConfig() const { return drive_cfg_; }
    Mpu6050Gyro<I2cHal>& Sensor() { return sensor_; }
    const Mpu6050Gyro<I2cHal>& Sensor() const { return sensor_; }

  private:
    Mpu6050Gyro<I2cHal> sensor_{};
    Quatf orientation_ = Quatf::Identity();
    float roll_deg_ = 0.0F;
    float pitch_deg_ = 0.0F;
    float yaw_deg_ = 0.0F;
    Vec3f bias_dps_{};
    Vec3f last_rate_dps_{};
    Vec3f ref_gravity_sensor_{0.0F, 0.0F, 1.0F};
    Vec3f gyro_integral_dps_{};
    Vec2f position_m_{};
    Vec2f velocity_mps_{};
    float tilt_deg_ = 0.0F;
    TiltZone tilt_zone_ = TiltZone::kDeadzone;
    MountRotation mount_rotation_ = MountRotation::kDeg90;
    TiltDriveConfig drive_cfg_ = TiltDriveConfig::Default();
    uint8_t consecutive_failures_ = 0U;
    bool has_gravity_ref_ = false;
    bool reanchor_gravity_ref_ = false;
    bool ready_ = false;

    Vec3f ApplyMountRotation(const Vec3f& v) const {
        switch (mount_rotation_) {
            case MountRotation::kDeg0:
                return v;
            case MountRotation::kDeg90:
                return {-v.y, v.x, v.z};
            case MountRotation::kDeg180:
                return {-v.x, -v.y, v.z};
            case MountRotation::kDeg270:
                return {v.y, -v.x, v.z};
        }
        return v;
    }

    void UpdateTiltDrive(float dt_s) {
        const float kTiltX = roll_deg_;
        const float kTiltY = -pitch_deg_;
        tilt_deg_ = std::hypot(kTiltX, kTiltY);

        bool in_deadzone =
            (tilt_deg_ <= drive_cfg_.deadzone_deg) || (tilt_deg_ < 1e-5F);
        if (!in_deadzone && !drive_cfg_.radial_deadzone_only) {
            if (std::fabs(kTiltX) <= drive_cfg_.deadzone_deg &&
                std::fabs(kTiltY) <= drive_cfg_.deadzone_deg) {
                in_deadzone = true;
            }
        }

        Vec2f target_vel{};
        if (in_deadzone) {
            tilt_zone_ = TiltZone::kDeadzone;
        } else {
            tilt_zone_ = TiltZone::kActive;
            const float kSpan = std::max(
                1.0F, drive_cfg_.max_speed_tilt_deg - drive_cfg_.deadzone_deg);
            const float kU = std::clamp(
                (tilt_deg_ - drive_cfg_.deadzone_deg) / kSpan, 0.0F, 1.0F);
            float gain = kU;
            if (drive_cfg_.response_exponent == 2.0F) {
                gain = kU * kU;
            } else if (drive_cfg_.response_exponent != 1.0F) {
                gain = std::pow(kU, drive_cfg_.response_exponent);
            }

            const float kSpeed = drive_cfg_.max_speed_mps * gain;
            const float kInvH = 1.0F / tilt_deg_;
            target_vel.x = kTiltX * kInvH * kSpeed;
            target_vel.y = kTiltY * kInvH * kSpeed;
        }

        if (drive_cfg_.vel_smooth_tau_s > 0.0F) {
            const float kAlpha = dt_s / (drive_cfg_.vel_smooth_tau_s + dt_s);
            velocity_mps_.x += (target_vel.x - velocity_mps_.x) * kAlpha;
            velocity_mps_.y += (target_vel.y - velocity_mps_.y) * kAlpha;
            if (in_deadzone && (velocity_mps_.x * velocity_mps_.x +
                                velocity_mps_.y * velocity_mps_.y) < 1e-6F) {
                velocity_mps_ = {};
            }
        } else {
            velocity_mps_ = target_vel;
        }

        position_m_.x += velocity_mps_.x * dt_s;
        position_m_.y += velocity_mps_.y * dt_s;
        if (drive_cfg_.room_half_extent_m > 0.0F) {
            position_m_.x =
                std::clamp(position_m_.x, -drive_cfg_.room_half_extent_m,
                           drive_cfg_.room_half_extent_m);
            position_m_.y =
                std::clamp(position_m_.y, -drive_cfg_.room_half_extent_m,
                           drive_cfg_.room_half_extent_m);
        }
    }
};

struct FallConfig {
    float peak_speed_dps = 160.0F;  // Rapid gyro movement threshold (deg/s)
    float fast_decay_dps = 80.0F;   // Speed still considered fast (deg/s)
    float stop_speed_dps = 30.0F;   // Speed considered stopped (deg/s)
    float max_stop_transition_s = 0.18F;  // Max time from fast to stopped
    float min_stop_hold_s = 0.04F;        // Must remain stopped briefly
    float cooldown_s = 2.50F;

    static constexpr FallConfig Default() { return FallConfig{}; }
};

// Rotation-invariant fall detector using gyroscope angular speed: triggers on
// a rapid increase in movement speed followed by an almost instantaneous stop.
class FallDetector {
  public:
    explicit FallDetector(const FallConfig& config = FallConfig::Default())
        : config_(config) {}

    void Reset() {
        saw_peak_ = false;
        time_since_fast_s_ = 0.0F;
        stop_hold_s_ = 0.0F;
        cooldown_s_ = 0.0F;
    }

    bool Update(const Vec3f& gyro_dps, float dt_s) {
        const float kDt = std::clamp(dt_s, 0.0005F, 0.1F);
        if (cooldown_s_ > 0.0F) {
            cooldown_s_ = std::max(0.0F, cooldown_s_ - kDt);
            saw_peak_ = false;
            time_since_fast_s_ = 0.0F;
            stop_hold_s_ = 0.0F;
            return false;
        }

        const float kSpeedDps = gyro_dps.Norm();
        if (kSpeedDps >= config_.peak_speed_dps) {
            saw_peak_ = true;
            time_since_fast_s_ = 0.0F;
            stop_hold_s_ = 0.0F;
            return false;
        }

        if (!saw_peak_) {
            return false;
        }

        if (kSpeedDps >= config_.fast_decay_dps) {
            time_since_fast_s_ = 0.0F;
            stop_hold_s_ = 0.0F;
            return false;
        }

        if (kSpeedDps <= config_.stop_speed_dps) {
            stop_hold_s_ += kDt;
            if (stop_hold_s_ >= config_.min_stop_hold_s) {
                saw_peak_ = false;
                time_since_fast_s_ = 0.0F;
                stop_hold_s_ = 0.0F;
                cooldown_s_ = config_.cooldown_s;
                return true;
            }
            return false;
        }

        stop_hold_s_ = 0.0F;
        time_since_fast_s_ += kDt;
        if (time_since_fast_s_ > config_.max_stop_transition_s) {
            saw_peak_ = false;
            time_since_fast_s_ = 0.0F;
        }
        return false;
    }

    const FallConfig& Config() const { return config_; }

  private:
    FallConfig config_{};
    bool saw_peak_ = false;
    float time_since_fast_s_ = 0.0F;
    float stop_hold_s_ = 0.0F;
    float cooldown_s_ = 0.0F;
};

#if BHL_MPU6050_HAS_PICO_SDK
using Mpu6050GyroDriver = Mpu6050Gyro<PicoI2cHal>;
using Mpu6050GyroOrientation = GyroOrientationTracker<PicoI2cHal>;
#endif

}  // namespace bhl
