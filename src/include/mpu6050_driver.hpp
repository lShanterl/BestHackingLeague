#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

#if defined(PICO_BOARD) || defined(RASPBERRYPI_PICO_W) || \
    __has_include("pico/stdlib.h")
#define BHL_MPU6050_HAS_PICO_SDK 1
#include "hardware/gpio.h"
#include "hardware/i2c.h"
#include "pico/stdlib.h"
#include "pico/time.h"
#else
#define BHL_MPU6050_HAS_PICO_SDK 0
#endif

namespace bhl {

// ============================================================================
// 1. Math Primitives (3D Vectors, Quaternions, Fixed Matrices)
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

    float NormSq() const { return x * x + y * y + z * z; }

    float Norm() const { return std::sqrt(NormSq()); }

    Vec3f Normalized() const {
        const float n = Norm();
        if (n < 1e-7F) {
            return {0.0F, 0.0F, 1.0F};
        }
        return *this * (1.0F / n);
    }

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

struct Quatf {
    float w = 1.0F;
    float x = 0.0F;
    float y = 0.0F;
    float z = 0.0F;

    static constexpr Quatf Identity() { return {1.0F, 0.0F, 0.0F, 0.0F}; }

    Quatf Normalized() const {
        const float n = std::sqrt(w * w + x * x + y * y + z * z);
        if (n < 1e-7F) {
            return Identity();
        }
        const float inv = 1.0F / n;
        return {w * inv, x * inv, y * inv, z * inv};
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
        const Vec3f qv{x, y, z};
        const Vec3f t = Vec3f::Cross(qv, v) * 2.0F;
        return v + (t * w) + Vec3f::Cross(qv, t);
    }

    // Inverse rotation (world frame to body frame): q* * (0, v) * q.
    Vec3f RotateInv(const Vec3f& v) const { return Conjugate().Rotate(v); }

    // 3x3 rotation matrix R (row-major, R * v_body = v_world).
    std::array<float, 9> ToRotMat() const {
        const float xx = x * x;
        const float yy = y * y;
        const float zz = z * z;
        const float xy = x * y;
        const float xz = x * z;
        const float yz = y * z;
        const float wx = w * x;
        const float wy = w * y;
        const float wz = w * z;
        return {
            1.0F - 2.0F * (yy + zz), 2.0F * (xy - wz),
            2.0F * (xz + wy),        2.0F * (xy + wz),
            1.0F - 2.0F * (xx + zz), 2.0F * (yz - wx),
            2.0F * (xz - wy),        2.0F * (yz + wx),
            1.0F - 2.0F * (xx + yy),
        };
    }

    // Small-angle exponential map exp(0.5 * dtheta).
    static Quatf FromRotVec(const Vec3f& dtheta) {
        const float angle = dtheta.Norm();
        if (angle < 1e-6F) {
            return Quatf{1.0F, 0.5F * dtheta.x, 0.5F * dtheta.y,
                         0.5F * dtheta.z}
                .Normalized();
        }
        const float half = 0.5F * angle;
        const float s = std::sin(half) / angle;
        return {std::cos(half), dtheta.x * s, dtheta.y * s, dtheta.z * s};
    }

    // ZYX Euler angles (roll around X, pitch around Y, yaw around Z) in rad.
    static Quatf FromEuler(float roll_rad, float pitch_rad, float yaw_rad) {
        const float cr = std::cos(0.5F * roll_rad);
        const float sr = std::sin(0.5F * roll_rad);
        const float cp = std::cos(0.5F * pitch_rad);
        const float sp = std::sin(0.5F * pitch_rad);
        const float cy = std::cos(0.5F * yaw_rad);
        const float sy = std::sin(0.5F * yaw_rad);
        return {
            cr * cp * cy + sr * sp * sy,
            sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy,
        };
    }

    void ToEuler(float* roll_rad, float* pitch_rad, float* yaw_rad) const {
        const float sinr_cosp = 2.0F * (w * x + y * z);
        const float cosr_cosp = 1.0F - 2.0F * (x * x + y * y);
        *roll_rad = std::atan2(sinr_cosp, cosr_cosp);

        const float sinp = 2.0F * (w * y - z * x);
        if (std::fabs(sinp) >= 1.0F) {
            *pitch_rad = std::copysign(1.57079632679F, sinp);
        } else {
            *pitch_rad = std::asin(sinp);
        }

        const float siny_cosp = 2.0F * (w * z + x * y);
        const float cosy_cosp = 1.0F - 2.0F * (y * y + z * z);
        *yaw_rad = std::atan2(siny_cosp, cosy_cosp);
    }
};

namespace detail {

inline constexpr float kGravity = 9.80665F;
inline constexpr float kDegToRad = 0.01745329252F;
inline constexpr float kRadToDeg = 57.2957795131F;
inline constexpr float kPi = 3.14159265359F;

inline float WrapAngleRad(float angle) {
    while (angle > kPi) {
        angle -= 2.0F * kPi;
    }
    while (angle < -kPi) {
        angle += 2.0F * kPi;
    }
    return angle;
}

// Inverts a symmetric positive-definite 3x3 matrix using cofactors.
inline bool Invert3x3(const float m[9], float inv_out[9]) {
    const float c00 = m[4] * m[8] - m[5] * m[7];
    const float c01 = m[5] * m[6] - m[3] * m[8];
    const float c02 = m[3] * m[7] - m[4] * m[6];
    const float det = m[0] * c00 + m[1] * c01 + m[2] * c02;
    if (std::fabs(det) < 1e-12F) {
        return false;
    }
    const float inv_det = 1.0F / det;
    inv_out[0] = c00 * inv_det;
    inv_out[1] = (m[2] * m[7] - m[1] * m[8]) * inv_det;
    inv_out[2] = (m[1] * m[5] - m[2] * m[4]) * inv_det;
    inv_out[3] = c01 * inv_det;
    inv_out[4] = (m[0] * m[8] - m[2] * m[6]) * inv_det;
    inv_out[5] = (m[2] * m[3] - m[0] * m[5]) * inv_det;
    inv_out[6] = c02 * inv_det;
    inv_out[7] = (m[1] * m[6] - m[0] * m[7]) * inv_det;
    inv_out[8] = (m[0] * m[4] - m[1] * m[3]) * inv_det;
    return true;
}

}  // namespace detail

// ============================================================================
// 2. MPU-6050 Register Map, Config & I2C HAL (RP2040 Pico W + Generic Host)
// ============================================================================

enum class MpuAccelRange : uint8_t {
    kG2 = 0,
    kG4 = 1,
    kG8 = 2,
    kG16 = 3,
};

enum class MpuGyroRange : uint8_t {
    kDps250 = 0,
    kDps500 = 1,
    kDps1000 = 2,
    kDps2000 = 3,
};

enum class MpuDlpfBandwidth : uint8_t {
    kBw260Hz = 0,
    kBw184Hz = 1,
    kBw94Hz = 2,
    kBw44Hz = 3,
    kBw21Hz = 4,
    kBw10Hz = 5,
    kBw5Hz = 6,
};

struct Mpu6050Config {
    uint8_t address = 0x68U;  // 0x68 (AD0=GND) or 0x69 (AD0=VCC)
    MpuAccelRange accel_range = MpuAccelRange::kG4;
    MpuGyroRange gyro_range = MpuGyroRange::kDps500;
    MpuDlpfBandwidth dlpf = MpuDlpfBandwidth::kBw44Hz;
    uint8_t sample_rate_div = 9U;  // 1000 / (1 + 9) = 100 Hz
    bool verify_who_am_i = true;

    static constexpr Mpu6050Config Default() { return Mpu6050Config{}; }
};

struct Mpu6050RawSample {
    int16_t ax = 0;
    int16_t ay = 0;
    int16_t az = 0;
    int16_t temp_raw = 0;
    int16_t gx = 0;
    int16_t gy = 0;
    int16_t gz = 0;
};

struct ImuSample {
    Vec3f accel_mps2{};  // Specific force in body frame (m/s^2)
    Vec3f gyro_radps{};  // Angular velocity in body frame (rad/s)
    float temp_c = 0.0F;
    float dt_s = 0.01F;
};

struct Mpu6050Calibration {
    Vec3f gyro_bias_radps{};
    Vec3f accel_bias_mps2{};
    float accel_scale = 1.0F;
    float initial_roll_rad = 0.0F;
    float initial_pitch_rad = 0.0F;
    bool valid = false;
};

#if BHL_MPU6050_HAS_PICO_SDK

// MPU-6050 <-> Raspberry Pi Pico W (3.3V I2C):
//   - VCC -> Pin 36 (3V3 OUT)
//   - GND -> Pin 23 (GND)
//   - SDA -> GP4 (Pin 6, I2C0 SDA)
//   - SCL -> GP5 (Pin 7, I2C0 SCL)
//   - AD0 -> GND (0x68) or 3V3 (0x69)
struct PicoI2cConfig {
    i2c_inst_t* i2c = i2c0;
    uint8_t sda_pin = PICO_DEFAULT_I2C_SDA_PIN;
    uint8_t scl_pin = PICO_DEFAULT_I2C_SCL_PIN;
    uint32_t baudrate_hz = 100'000U;
    uint32_t timeout_us = 10'000U;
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
        if (config_.i2c == nullptr || config_.baudrate_hz == 0U ||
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
        } else {
            gpio_disable_pulls(config_.sda_pin);
            gpio_disable_pulls(config_.scl_pin);
        }
        initialized_ = true;
        return true;
    }

    // Release a slave holding SDA low after an interrupted transaction.
    void RecoverBus() const {
        gpio_init(config_.sda_pin);
        gpio_init(config_.scl_pin);
        gpio_set_dir(config_.sda_pin, GPIO_IN);
        gpio_set_dir(config_.scl_pin, GPIO_OUT);
        if (config_.enable_pullups) {
            gpio_pull_up(config_.sda_pin);
            gpio_pull_up(config_.scl_pin);
        }
        gpio_put(config_.scl_pin, true);
        sleep_us(10U);
        for (int i = 0; i < 9 && !gpio_get(config_.sda_pin); ++i) {
            gpio_put(config_.scl_pin, false);
            sleep_us(10U);
            gpio_put(config_.scl_pin, true);
            sleep_us(10U);
        }
    }

    void Deinit() {
        if (!initialized_) {
            return;
        }
        i2c_deinit(config_.i2c);
        gpio_set_function(config_.sda_pin, GPIO_FUNC_NULL);
        gpio_set_function(config_.scl_pin, GPIO_FUNC_NULL);
        initialized_ = false;
    }

    void DelayMs(uint32_t ms) const { sleep_ms(ms); }

    bool WriteReg(uint8_t addr, uint8_t reg, uint8_t val) {
        if (!initialized_) {
            return false;
        }
        const std::array<uint8_t, 2> buf{reg, val};
        const int written = i2c_write_timeout_us(config_.i2c, addr, buf.data(),
                                                 2U, false, config_.timeout_us);
        return written == 2;
    }

    bool ReadRegs(uint8_t addr, uint8_t start_reg, uint8_t* out, size_t len) {
        if (!initialized_ || out == nullptr || len == 0U) {
            return false;
        }
        const int w = i2c_write_timeout_us(config_.i2c, addr, &start_reg, 1U,
                                           true, config_.timeout_us);
        if (w != 1) {
            return false;
        }
        const int r = i2c_read_timeout_us(config_.i2c, addr, out, len, false,
                                          config_.timeout_us);
        return r == static_cast<int>(len);
    }

  private:
    PicoI2cConfig config_;
    bool initialized_ = false;
};

#endif  // BHL_MPU6050_HAS_PICO_SDK

// Custom I2C HAL must implement:
//   bool Init();
//   void Deinit();
//   void DelayMs(uint32_t ms) const;
//   bool WriteReg(uint8_t addr, uint8_t reg, uint8_t val);
//   bool ReadRegs(uint8_t addr, uint8_t start_reg, uint8_t* out, size_t len);
template <typename I2cHal>
class Mpu6050 {
  public:
    static constexpr uint8_t kRegSmplrtDiv = 0x19U;
    static constexpr uint8_t kRegConfig = 0x1AU;
    static constexpr uint8_t kRegGyroConfig = 0x1BU;
    static constexpr uint8_t kRegAccelConfig = 0x1CU;
    static constexpr uint8_t kRegIntPinCfg = 0x37U;
    static constexpr uint8_t kRegIntEnable = 0x38U;
    static constexpr uint8_t kRegAccelXoutH = 0x3BU;
    static constexpr uint8_t kRegPwrMgmt1 = 0x6BU;
    static constexpr uint8_t kRegWhoAmI = 0x75U;
    static constexpr uint8_t kExpectedWhoAmI = 0x68U;

    explicit Mpu6050(I2cHal& hal) : hal_(hal) {}

    bool Init(const Mpu6050Config& config = Mpu6050Config::Default()) {
        config_ = config;
        if (!hal_.Init()) {
            return false;
        }

        if (config_.verify_who_am_i) {
            uint8_t id = 0;
            if (!ReadWhoAmI(&id) || id != kExpectedWhoAmI) {
                return false;
            }
        }

        // Reset device (datasheet requires 100 ms), then wake up using X-gyro
        // PLL.
        if (!hal_.WriteReg(config_.address, kRegPwrMgmt1, 0x80U)) {
            return false;
        }
        hal_.DelayMs(100U);
        if (!hal_.WriteReg(config_.address, kRegPwrMgmt1, 0x01U)) {
            return false;
        }
        hal_.DelayMs(20U);

        if (!hal_.WriteReg(config_.address, kRegConfig,
                           static_cast<uint8_t>(config_.dlpf) & 0x07U)) {
            return false;
        }
        if (!hal_.WriteReg(config_.address, kRegSmplrtDiv,
                           config_.sample_rate_div)) {
            return false;
        }
        const uint8_t gyro_cfg = static_cast<uint8_t>(
            (static_cast<uint8_t>(config_.gyro_range) & 0x03U) << 3U);
        if (!hal_.WriteReg(config_.address, kRegGyroConfig, gyro_cfg)) {
            return false;
        }
        const uint8_t accel_cfg = static_cast<uint8_t>(
            (static_cast<uint8_t>(config_.accel_range) & 0x03U) << 3U);
        if (!hal_.WriteReg(config_.address, kRegAccelConfig, accel_cfg)) {
            return false;
        }

        // Verify registers stuck (catches brownout/reset-timing/bus glitches).
        uint8_t pwr_rb = 0x40U;
        uint8_t gyro_rb = 0xFFU;
        uint8_t accel_rb = 0xFFU;
        if (!hal_.ReadRegs(config_.address, kRegPwrMgmt1, &pwr_rb, 1U) ||
            (pwr_rb & 0x40U) != 0U) {
            return false;
        }
        if (!hal_.ReadRegs(config_.address, kRegGyroConfig, &gyro_rb, 1U) ||
            (gyro_rb & 0x18U) != gyro_cfg) {
            return false;
        }
        if (!hal_.ReadRegs(config_.address, kRegAccelConfig, &accel_rb, 1U) ||
            (accel_rb & 0x18U) != accel_cfg) {
            return false;
        }

        zero_streak_ = 0U;
        initialized_ = true;
        return true;
    }

    bool EnableDataReadyInterrupt(bool active_low = false) {
        if (!initialized_) {
            return false;
        }
        const uint8_t pin_cfg = active_low ? 0x90U : 0x10U;  // LATCH/RD_CLEAR
        return hal_.WriteReg(config_.address, kRegIntPinCfg, pin_cfg) &&
               hal_.WriteReg(config_.address, kRegIntEnable, 0x01U);
    }

    bool ReadWhoAmI(uint8_t* id_out) {
        if (id_out == nullptr) {
            return false;
        }
        return hal_.ReadRegs(config_.address, kRegWhoAmI, id_out, 1U);
    }

    bool ReadRaw(Mpu6050RawSample* raw) {
        if (!initialized_ || raw == nullptr) {
            return false;
        }
        std::array<uint8_t, 14> buf{};
        if (!hal_.ReadRegs(config_.address, kRegAccelXoutH, buf.data(),
                           buf.size())) {
            return false;
        }
        bool all_zero = true;
        for (uint8_t b : buf) {
            if (b != 0U) {
                all_zero = false;
                break;
            }
        }
        if (all_zero) {
            if (zero_streak_ < 255U) {
                ++zero_streak_;
            }
            if (zero_streak_ >= 3U) {
                return false;
            }
        } else {
            zero_streak_ = 0U;
        }
        auto to_i16 = [](uint8_t hi, uint8_t lo) -> int16_t {
            return static_cast<int16_t>((static_cast<uint16_t>(hi) << 8U) |
                                        static_cast<uint16_t>(lo));
        };
        raw->ax = to_i16(buf[0], buf[1]);
        raw->ay = to_i16(buf[2], buf[3]);
        raw->az = to_i16(buf[4], buf[5]);
        raw->temp_raw = to_i16(buf[6], buf[7]);
        raw->gx = to_i16(buf[8], buf[9]);
        raw->gy = to_i16(buf[10], buf[11]);
        raw->gz = to_i16(buf[12], buf[13]);
        return true;
    }

    bool ReadScaled(ImuSample* out, float dt_s = 0.01F,
                    bool apply_calibration = true) {
        if (out == nullptr) {
            return false;
        }
        Mpu6050RawSample raw{};
        if (!ReadRaw(&raw)) {
            return false;
        }
        const float a_lsb = AccelLsbPerG(config_.accel_range);
        const float g_lsb = GyroLsbPerDps(config_.gyro_range);

        Vec3f accel{
            (static_cast<float>(raw.ax) / a_lsb) * detail::kGravity,
            (static_cast<float>(raw.ay) / a_lsb) * detail::kGravity,
            (static_cast<float>(raw.az) / a_lsb) * detail::kGravity,
        };
        Vec3f gyro{
            (static_cast<float>(raw.gx) / g_lsb) * detail::kDegToRad,
            (static_cast<float>(raw.gy) / g_lsb) * detail::kDegToRad,
            (static_cast<float>(raw.gz) / g_lsb) * detail::kDegToRad,
        };

        if (apply_calibration && calibration_.valid) {
            gyro -= calibration_.gyro_bias_radps;
            accel = (accel * calibration_.accel_scale) -
                    calibration_.accel_bias_mps2;
        }

        out->accel_mps2 = accel;
        out->gyro_radps = gyro;
        out->temp_c = (static_cast<float>(raw.temp_raw) / 340.0F) + 36.53F;
        out->dt_s = dt_s;
        return true;
    }

    // Keep the person/sensor still during calibration. Computes gyro bias
    // and estimates initial gravity scale/tilt.
    bool CalibrateStationary(uint16_t sample_count = 200U,
                             uint32_t sample_delay_ms = 5U) {
        if (!initialized_ || sample_count == 0U) {
            return false;
        }
        Vec3f accel_sum{};
        Vec3f gyro_sum{};
        uint16_t ok_count = 0U;
        for (uint16_t i = 0U; i < sample_count; ++i) {
            ImuSample s{};
            if (ReadScaled(&s, 0.01F, false)) {
                accel_sum += s.accel_mps2;
                gyro_sum += s.gyro_radps;
                ++ok_count;
            }
            if (sample_delay_ms > 0U) {
                hal_.DelayMs(sample_delay_ms);
            }
        }
        if (ok_count == 0U) {
            return false;
        }
        const float inv = 1.0F / static_cast<float>(ok_count);
        const Vec3f accel_avg = accel_sum * inv;
        const Vec3f gyro_avg = gyro_sum * inv;

        const float mag = accel_avg.Norm();
        if (mag < 1.0F) {
            return false;
        }
        calibration_.gyro_bias_radps = gyro_avg;
        calibration_.accel_bias_mps2 = {};
        calibration_.accel_scale = detail::kGravity / mag;
        calibration_.initial_roll_rad = std::atan2(accel_avg.y, accel_avg.z);
        calibration_.initial_pitch_rad = std::atan2(
            -accel_avg.x,
            std::sqrt(accel_avg.y * accel_avg.y + accel_avg.z * accel_avg.z));
        calibration_.valid = true;
        return true;
    }

    const Mpu6050Calibration& Calibration() const { return calibration_; }
    void SetCalibration(const Mpu6050Calibration& cal) { calibration_ = cal; }

    static constexpr float AccelLsbPerG(MpuAccelRange r) {
        switch (r) {
            case MpuAccelRange::kG2:
                return 16384.0F;
            case MpuAccelRange::kG4:
                return 8192.0F;
            case MpuAccelRange::kG8:
                return 4096.0F;
            case MpuAccelRange::kG16:
                return 2048.0F;
        }
        return 8192.0F;
    }

    static constexpr float GyroLsbPerDps(MpuGyroRange r) {
        switch (r) {
            case MpuGyroRange::kDps250:
                return 131.0F;
            case MpuGyroRange::kDps500:
                return 65.5F;
            case MpuGyroRange::kDps1000:
                return 32.8F;
            case MpuGyroRange::kDps2000:
                return 16.4F;
        }
        return 65.5F;
    }

  private:
    I2cHal& hal_;
    Mpu6050Config config_{};
    Mpu6050Calibration calibration_{};
    uint8_t zero_streak_ = 0U;
    bool initialized_ = false;
};

#if BHL_MPU6050_HAS_PICO_SDK
using PicoMpu6050 = Mpu6050<PicoI2cHal>;
#endif

// ============================================================================
// 3. Attitude Estimators (6-DOF, Magnetometer-Free)
// ============================================================================

struct AttitudeState {
    float roll_rad = 0.0F;
    float pitch_rad = 0.0F;
    float yaw_rad = 0.0F;
    Quatf quat = Quatf::Identity();
};

// Method A1: Classic 2-state Linear Kalman Filter per tilt axis (angle + gyro
// bias), with adaptive accelerometer measurement gating during footsteps and
// world-Z gyro integration for yaw.
class AttitudeKalmanFilter {
  public:
    struct Config {
        float q_angle = 0.001F;        // Angle process noise variance
        float q_bias = 0.003F;         // Gyro bias random walk variance
        float r_measure = 0.03F;       // Nominal accel tilt variance (rad^2)
        float dynamic_r_gain = 40.0F;  // Extra R scaling when |a| != g
        float gyro_deadband_radps = 0.015F;

        static constexpr Config Default() { return Config{}; }
    };

    explicit AttitudeKalmanFilter(const Config& cfg = Config::Default())
        : cfg_(cfg) {
        Reset();
    }

    void Reset(float roll_rad = 0.0F, float pitch_rad = 0.0F,
               float yaw_rad = 0.0F) {
        roll_ = AxisState{roll_rad, 0.0F, {1.0F, 0.0F, 0.0F, 1.0F}};
        pitch_ = AxisState{pitch_rad, 0.0F, {1.0F, 0.0F, 0.0F, 1.0F}};
        yaw_ = yaw_rad;
        yaw_bias_ = 0.0F;
    }

    void InitializeFromAccel(const Vec3f& accel_mps2, float yaw_rad = 0.0F) {
        const float roll = std::atan2(accel_mps2.y, accel_mps2.z);
        const float pitch =
            std::atan2(-accel_mps2.x, std::sqrt(accel_mps2.y * accel_mps2.y +
                                                accel_mps2.z * accel_mps2.z));
        Reset(roll, pitch, yaw_rad);
        roll_.p[0] = 0.02F;
        pitch_.p[0] = 0.02F;
    }

    AttitudeState Update(const Vec3f& accel_mps2, const Vec3f& gyro_radps,
                         float dt_s) {
        if (dt_s <= 0.0F) {
            return State();
        }
        const float sr = std::sin(roll_.angle);
        const float cr = std::cos(roll_.angle);
        const float tp = std::tan(std::clamp(pitch_.angle, -1.35F, 1.35F));
        const float cp = std::max(0.2F, std::cos(pitch_.angle));

        // Project body angular velocity into Euler angle rates.
        const float roll_rate =
            gyro_radps.x + (gyro_radps.y * sr + gyro_radps.z * cr) * tp;
        const float pitch_rate = gyro_radps.y * cr - gyro_radps.z * sr;
        const float yaw_rate = (gyro_radps.y * sr + gyro_radps.z * cr) / cp;

        const float acc_norm = accel_mps2.Norm();
        const float acc_err = std::fabs(acc_norm - detail::kGravity);
        // Gate/inflate measurement variance during dynamic footstep impacts.
        const float r_adapt =
            cfg_.r_measure + cfg_.dynamic_r_gain * acc_err * acc_err;

        if (acc_norm > 2.0F) {
            const float meas_roll = std::atan2(accel_mps2.y, accel_mps2.z);
            const float meas_pitch = std::atan2(
                -accel_mps2.x, std::sqrt(accel_mps2.y * accel_mps2.y +
                                         accel_mps2.z * accel_mps2.z));
            UpdateAxis(&roll_, roll_rate, meas_roll, dt_s, r_adapt, true);
            UpdateAxis(&pitch_, pitch_rate, meas_pitch, dt_s, r_adapt, true);
        } else {
            UpdateAxis(&roll_, roll_rate, 0.0F, dt_s, r_adapt, false);
            UpdateAxis(&pitch_, pitch_rate, 0.0F, dt_s, r_adapt, false);
        }

        // Without magnetometer, suppress stationary yaw drift via ZARU.
        const bool is_still =
            (acc_err < 0.35F) && (gyro_radps.Norm() < cfg_.gyro_deadband_radps);
        if (is_still) {
            yaw_bias_ += 0.02F * (yaw_rate - yaw_bias_);
        } else {
            yaw_ = detail::WrapAngleRad(yaw_ + (yaw_rate - yaw_bias_) * dt_s);
        }

        return State();
    }

    AttitudeState State() const {
        return {
            roll_.angle,
            pitch_.angle,
            yaw_,
            Quatf::FromEuler(roll_.angle, pitch_.angle, yaw_),
        };
    }

  private:
    struct AxisState {
        float angle = 0.0F;
        float bias = 0.0F;
        float p[4] = {1.0F, 0.0F, 0.0F, 1.0F};
    };

    void UpdateAxis(AxisState* st, float rate, float meas_angle, float dt,
                    float r_val, bool has_meas) const {
        // Predict
        const float unb_rate = rate - st->bias;
        st->angle = detail::WrapAngleRad(st->angle + unb_rate * dt);

        st->p[0] += dt * (dt * st->p[3] - st->p[1] - st->p[2] + cfg_.q_angle);
        st->p[1] -= dt * st->p[3];
        st->p[2] -= dt * st->p[3];
        st->p[3] += cfg_.q_bias * dt;

        if (!has_meas) {
            return;
        }
        // Update
        const float y = detail::WrapAngleRad(meas_angle - st->angle);
        const float s = st->p[0] + r_val;
        if (s < 1e-9F) {
            return;
        }
        const float k0 = st->p[0] / s;
        const float k1 = st->p[2] / s;

        st->angle = detail::WrapAngleRad(st->angle + k0 * y);
        st->bias += k1 * y;

        const float p00 = st->p[0];
        const float p01 = st->p[1];
        st->p[0] -= k0 * p00;
        st->p[1] -= k0 * p01;
        st->p[2] -= k1 * p00;
        st->p[3] -= k1 * p01;
    }

    Config cfg_;
    AxisState roll_{};
    AxisState pitch_{};
    float yaw_ = 0.0F;
    float yaw_bias_ = 0.0F;
};

// Method A2: Lightweight Complementary Filter with dynamic accel gating.
class ComplementaryAttitudeFilter {
  public:
    struct Config {
        float alpha = 0.98F;
        float accel_gate_mps2 = 2.0F;
        float gyro_deadband_radps = 0.015F;

        static constexpr Config Default() { return Config{}; }
    };

    explicit ComplementaryAttitudeFilter(const Config& cfg = Config::Default())
        : cfg_(cfg) {}

    void Reset(float roll_rad = 0.0F, float pitch_rad = 0.0F,
               float yaw_rad = 0.0F) {
        roll_ = roll_rad;
        pitch_ = pitch_rad;
        yaw_ = yaw_rad;
    }

    AttitudeState Update(const Vec3f& accel_mps2, const Vec3f& gyro_radps,
                         float dt_s) {
        if (dt_s <= 0.0F) {
            return State();
        }
        const float sr = std::sin(roll_);
        const float cr = std::cos(roll_);
        const float tp = std::tan(std::clamp(pitch_, -1.35F, 1.35F));
        const float cp = std::max(0.2F, std::cos(pitch_));

        const float roll_pred = detail::WrapAngleRad(
            roll_ +
            (gyro_radps.x + (gyro_radps.y * sr + gyro_radps.z * cr) * tp) *
                dt_s);
        const float pitch_pred = detail::WrapAngleRad(
            pitch_ + (gyro_radps.y * cr - gyro_radps.z * sr) * dt_s);
        const float yaw_rate = (gyro_radps.y * sr + gyro_radps.z * cr) / cp;

        const float acc_norm = accel_mps2.Norm();
        const float acc_err = std::fabs(acc_norm - detail::kGravity);

        if (acc_norm > 2.0F && acc_err < cfg_.accel_gate_mps2) {
            const float meas_roll = std::atan2(accel_mps2.y, accel_mps2.z);
            const float meas_pitch = std::atan2(
                -accel_mps2.x, std::sqrt(accel_mps2.y * accel_mps2.y +
                                         accel_mps2.z * accel_mps2.z));
            roll_ = detail::WrapAngleRad(
                roll_pred + (1.0F - cfg_.alpha) *
                                detail::WrapAngleRad(meas_roll - roll_pred));
            pitch_ = detail::WrapAngleRad(
                pitch_pred + (1.0F - cfg_.alpha) *
                                 detail::WrapAngleRad(meas_pitch - pitch_pred));
        } else {
            roll_ = roll_pred;
            pitch_ = pitch_pred;
        }

        if (acc_err >= 0.35F || gyro_radps.Norm() >= cfg_.gyro_deadband_radps) {
            yaw_ = detail::WrapAngleRad(yaw_ + yaw_rate * dt_s);
        }
        return State();
    }

    AttitudeState State() const {
        return {roll_, pitch_, yaw_, Quatf::FromEuler(roll_, pitch_, yaw_)};
    }

  private:
    Config cfg_;
    float roll_ = 0.0F;
    float pitch_ = 0.0F;
    float yaw_ = 0.0F;
};

// Method A3: Mahony 6-DOF Quaternion PI Filter (gimbal-lock free for any
// mounting angle on shoe, belt, or chest).
class Mahony6DofFilter {
  public:
    struct Config {
        float kp = 1.5F;
        float ki = 0.05F;
        float accel_gate_mps2 = 2.5F;

        static constexpr Config Default() { return Config{}; }
    };

    explicit Mahony6DofFilter(const Config& cfg = Config::Default())
        : cfg_(cfg) {}

    void Reset(const Quatf& q = Quatf::Identity()) {
        q_ = q.Normalized();
        integral_fb_ = {};
    }

    void InitializeFromAccel(const Vec3f& accel_mps2, float yaw_rad = 0.0F) {
        const float roll = std::atan2(accel_mps2.y, accel_mps2.z);
        const float pitch =
            std::atan2(-accel_mps2.x, std::sqrt(accel_mps2.y * accel_mps2.y +
                                                accel_mps2.z * accel_mps2.z));
        Reset(Quatf::FromEuler(roll, pitch, yaw_rad));
    }

    AttitudeState Update(const Vec3f& accel_mps2, const Vec3f& gyro_radps,
                         float dt_s) {
        if (dt_s <= 0.0F) {
            return State();
        }
        Vec3f omega = gyro_radps;
        const float acc_norm = accel_mps2.Norm();
        if (acc_norm > 2.0F &&
            std::fabs(acc_norm - detail::kGravity) < cfg_.accel_gate_mps2) {
            const Vec3f f_unit = accel_mps2 * (1.0F / acc_norm);
            // Estimated gravity direction (+Z world) rotated into body frame.
            const Vec3f v_est = q_.RotateInv({0.0F, 0.0F, 1.0F});
            const Vec3f err = Vec3f::Cross(f_unit, v_est);
            integral_fb_ += err * (cfg_.ki * dt_s);
            omega += (err * cfg_.kp) + integral_fb_;
        }
        q_ = (q_ * Quatf::FromRotVec(omega * dt_s)).Normalized();
        return State();
    }

    AttitudeState State() const {
        float r = 0.0F;
        float p = 0.0F;
        float y = 0.0F;
        q_.ToEuler(&r, &p, &y);
        return {r, p, y, q_};
    }

  private:
    Config cfg_;
    Quatf q_ = Quatf::Identity();
    Vec3f integral_fb_{};
};

// ============================================================================
// 4. Position Estimators from Starting Point (Magnetometer-Free)
// ============================================================================

struct PositionEstimate {
    Vec3f position_m{};    // (x, y, z) displacement from start (meters)
    Vec3f velocity_mps{};  // World-frame velocity (m/s)
    AttitudeState attitude{};
    Vec3f gyro_bias_radps{};
    uint32_t step_count = 0U;
    float total_distance_m = 0.0F;
    bool stationary = false;
};

// Method 1 (Best for foot / shoe / ankle mounting):
// 12-state Error-State Extended Kalman Filter (ES-EKF) with Zero-Velocity
// Update (ZUPT) and Zero Angular Rate Update (ZARU).
// Error state: [dp(3), dv(3), dtheta_world(3), dbg(3)].
class ZuptEkfTracker {
  public:
    struct Config {
        float accel_noise = 0.35F;      // m/s^2 / sqrt(Hz)
        float gyro_noise = 0.015F;      // rad/s / sqrt(Hz)
        float gyro_bias_rw = 0.0005F;   // rad/s^2 / sqrt(Hz)
        float zupt_vel_sigma = 0.04F;   // m/s
        float zaru_gyro_sigma = 0.01F;  // rad/s
        float gravity_tilt_sigma = 0.15F;
        // Stance detector thresholds (foot flat on ground):
        float stance_accel_tol_mps2 = 0.9F;
        float stance_gyro_thresh_radps = 0.35F;
        uint8_t stance_min_samples = 4U;

        static constexpr Config Default() { return Config{}; }
    };

    explicit ZuptEkfTracker(const Config& cfg = Config::Default()) : cfg_(cfg) {
        Reset();
    }

    void Reset(const Quatf& initial_q = Quatf::Identity()) {
        p_ = {};
        v_ = {};
        q_ = initial_q.Normalized();
        bg_ = {};
        steps_ = 0U;
        total_dist_ = 0.0F;
        stance_counter_ = 0U;
        in_stance_ = false;
        was_in_stance_ = false;
        InitCovariance();
    }

    void InitializeFromAccel(const Vec3f& accel_mps2, float yaw_rad = 0.0F) {
        const float roll = std::atan2(accel_mps2.y, accel_mps2.z);
        const float pitch =
            std::atan2(-accel_mps2.x, std::sqrt(accel_mps2.y * accel_mps2.y +
                                                accel_mps2.z * accel_mps2.z));
        Reset(Quatf::FromEuler(roll, pitch, yaw_rad));
    }

    // Set external_stance_valid=true when using a hardware heel switch or
    // FSR-402 pressure sensor in the shoe to trigger ZUPT directly.
    PositionEstimate Update(const Vec3f& accel_mps2, const Vec3f& gyro_radps,
                            float dt_s, bool use_external_stance = false,
                            bool external_stance = false) {
        if (dt_s <= 0.0F) {
            return Estimate();
        }

        // 1. Nominal strapdown mechanization (midpoint quaternion).
        const Vec3f omega = gyro_radps - bg_;
        const Quatf q_prev = q_;
        q_ = (q_ * Quatf::FromRotVec(omega * dt_s)).Normalized();

        const std::array<float, 9> r_prev = q_prev.ToRotMat();
        const std::array<float, 9> r_curr = q_.ToRotMat();
        Vec3f f_w_prev = MulMat3(r_prev, accel_mps2);
        Vec3f f_w_curr = MulMat3(r_curr, accel_mps2);
        Vec3f a_w = ((f_w_prev + f_w_curr) * 0.5F);
        a_w.z -= detail::kGravity;

        const Vec3f p_prev = p_;
        const Vec3f v_prev = v_;
        v_ += a_w * dt_s;
        p_ += (v_prev + v_) * (0.5F * dt_s);
        total_dist_ += Vec3f{p_.x - p_prev.x, p_.y - p_prev.y, 0.0F}.Norm();

        // 2. Propagate 12x12 error-state covariance: P = F * P * F^T + Q.
        PropagateCovariance(r_curr, f_w_curr, dt_s);

        // 3. Stance detection (world kinematic accel ||a_w|| + gyro rate,
        // or external FSR/heel switch). Using ||a_w|| catches horizontal
        // accelerations that barely change scalar ||accel||.
        const bool imu_still = (a_w.Norm() < cfg_.stance_accel_tol_mps2) &&
                               (omega.Norm() < cfg_.stance_gyro_thresh_radps);
        const bool raw_still =
            use_external_stance ? external_stance : imu_still;

        if (raw_still) {
            if (stance_counter_ < 255U) {
                ++stance_counter_;
            }
        } else {
            stance_counter_ = 0U;
        }
        was_in_stance_ = in_stance_;
        in_stance_ = use_external_stance
                         ? external_stance
                         : (stance_counter_ >= cfg_.stance_min_samples);
        if (was_in_stance_ && !in_stance_) {
            ++steps_;  // Toe-off marks completion of a stance/stride cycle.
        }

        // 4. ZUPT + ZARU + stationary gravity tilt updates.
        if (in_stance_) {
            ApplyZuptUpdate();
            ApplyZaruUpdate(gyro_radps);
            if (imu_still) {
                ApplyGravityTiltUpdate(accel_mps2);
            }
        }

        return Estimate();
    }

    // Fuse relative barometric altitude (e.g. from BME280) into Z position.
    void UpdateBaroAltitude(float altitude_m, float noise_sigma_m = 0.4F) {
        const float r = noise_sigma_m * noise_sigma_m;
        const float s = P(2, 2) + r;
        if (s < 1e-9F) {
            return;
        }
        const float innov = altitude_m - p_.z;
        std::array<float, 12> k{};
        for (size_t i = 0U; i < 12U; ++i) {
            k[i] = P(i, 2) / s;
        }
        std::array<float, 12> dx{};
        for (size_t i = 0U; i < 12U; ++i) {
            dx[i] = k[i] * innov;
        }
        // P <- (I - K H) P, where H = e_2^T
        std::array<float, 12> row2{};
        for (size_t j = 0U; j < 12U; ++j) {
            row2[j] = P(2, j);
        }
        for (size_t i = 0U; i < 12U; ++i) {
            for (size_t j = 0U; j < 12U; ++j) {
                P(i, j) -= k[i] * row2[j];
            }
        }
        SymmetrizeP();
        InjectError(dx);
    }

    void SetPosition(const Vec3f& pos_m) { p_ = pos_m; }

    PositionEstimate Estimate() const {
        float r = 0.0F;
        float p = 0.0F;
        float y = 0.0F;
        q_.ToEuler(&r, &p, &y);
        return {p_, v_, {r, p, y, q_}, bg_, steps_, total_dist_, in_stance_};
    }

  private:
    static constexpr size_t kDim = 12U;

    float& P(size_t r, size_t c) { return p_mat_[r * kDim + c]; }
    float P(size_t r, size_t c) const { return p_mat_[r * kDim + c]; }

    static Vec3f MulMat3(const std::array<float, 9>& m, const Vec3f& v) {
        return {
            m[0] * v.x + m[1] * v.y + m[2] * v.z,
            m[3] * v.x + m[4] * v.y + m[5] * v.z,
            m[6] * v.x + m[7] * v.y + m[8] * v.z,
        };
    }

    void InitCovariance() {
        p_mat_.fill(0.0F);
        for (size_t i = 0U; i < 3U; ++i) {
            P(i, i) = 1e-4F;
            P(3U + i, 3U + i) = 1e-3F;
            P(6U + i, 6U + i) = 0.02F;
            P(9U + i, 9U + i) = 0.002F;
        }
    }

    void SymmetrizeP() {
        for (size_t i = 0U; i < kDim; ++i) {
            for (size_t j = i + 1U; j < kDim; ++j) {
                const float avg = 0.5F * (P(i, j) + P(j, i));
                P(i, j) = avg;
                P(j, i) = avg;
            }
        }
    }

    void PropagateCovariance(const std::array<float, 9>& r_wb, const Vec3f& f_w,
                             float dt) {
        // F = I + Fc * dt
        std::array<float, kDim * kDim> f{};
        for (size_t i = 0U; i < kDim; ++i) {
            f[i * kDim + i] = 1.0F;
        }
        // dp/dv = I * dt
        f[0U * kDim + 3U] = dt;
        f[1U * kDim + 4U] = dt;
        f[2U * kDim + 5U] = dt;

        // dv/dtheta = -[f_w]_x * dt
        const float fx_dt[9] = {
            0.0F,        -f_w.z * dt, f_w.y * dt, f_w.z * dt, 0.0F,
            -f_w.x * dt, -f_w.y * dt, f_w.x * dt, 0.0F,
        };
        for (size_t r = 0U; r < 3U; ++r) {
            for (size_t c = 0U; c < 3U; ++c) {
                f[(3U + r) * kDim + (6U + c)] = -fx_dt[r * 3U + c];
            }
        }
        // dtheta/dbg = -R_wb * dt
        for (size_t r = 0U; r < 3U; ++r) {
            for (size_t c = 0U; c < 3U; ++c) {
                f[(6U + r) * kDim + (9U + c)] = -r_wb[r * 3U + c] * dt;
            }
        }

        // FP = F * P
        std::array<float, kDim * kDim> fp{};
        for (size_t i = 0U; i < kDim; ++i) {
            for (size_t k = 0U; k < kDim; ++k) {
                const float fik = f[i * kDim + k];
                if (fik == 0.0F) {
                    continue;
                }
                for (size_t j = 0U; j < kDim; ++j) {
                    fp[i * kDim + j] += fik * P(k, j);
                }
            }
        }
        // P = FP * F^T
        p_mat_.fill(0.0F);
        for (size_t i = 0U; i < kDim; ++i) {
            for (size_t j = 0U; j < kDim; ++j) {
                float sum = 0.0F;
                for (size_t k = 0U; k < kDim; ++k) {
                    sum += fp[i * kDim + k] * f[j * kDim + k];
                }
                P(i, j) = sum;
            }
        }

        const float qv = cfg_.accel_noise * cfg_.accel_noise * dt;
        const float qt = cfg_.gyro_noise * cfg_.gyro_noise * dt;
        const float qb = cfg_.gyro_bias_rw * cfg_.gyro_bias_rw * dt;
        for (size_t i = 0U; i < 3U; ++i) {
            P(3U + i, 3U + i) += qv;
            P(6U + i, 6U + i) += qt;
            P(9U + i, 9U + i) += qb;
        }
        SymmetrizeP();
    }

    // 3-channel Kalman update for state[obs_offset..obs_offset+2].
    void ApplyBlock3Update(size_t obs_offset, const Vec3f& innov, float sigma) {
        const float r_var = sigma * sigma;
        float s[9]{};
        for (size_t i = 0U; i < 3U; ++i) {
            for (size_t j = 0U; j < 3U; ++j) {
                s[i * 3U + j] =
                    P(obs_offset + i, obs_offset + j) + (i == j ? r_var : 0.0F);
            }
        }
        float s_inv[9]{};
        if (!detail::Invert3x3(s, s_inv)) {
            return;
        }

        // K = P[:, obs:obs+3] * S^-1 (12x3)
        std::array<float, kDim * 3U> k_gain{};
        for (size_t i = 0U; i < kDim; ++i) {
            for (size_t j = 0U; j < 3U; ++j) {
                k_gain[i * 3U + j] =
                    P(i, obs_offset + 0U) * s_inv[0U * 3U + j] +
                    P(i, obs_offset + 1U) * s_inv[1U * 3U + j] +
                    P(i, obs_offset + 2U) * s_inv[2U * 3U + j];
            }
        }

        const float y[3] = {innov.x, innov.y, innov.z};
        std::array<float, kDim> dx{};
        for (size_t i = 0U; i < kDim; ++i) {
            dx[i] = k_gain[i * 3U + 0U] * y[0] + k_gain[i * 3U + 1U] * y[1] +
                    k_gain[i * 3U + 2U] * y[2];
        }

        // P = P - K * P[obs:obs+3, :]
        std::array<float, 3U * kDim> hp{};
        for (size_t r = 0U; r < 3U; ++r) {
            for (size_t c = 0U; c < kDim; ++c) {
                hp[r * kDim + c] = P(obs_offset + r, c);
            }
        }
        for (size_t i = 0U; i < kDim; ++i) {
            for (size_t j = 0U; j < kDim; ++j) {
                P(i, j) -= k_gain[i * 3U + 0U] * hp[0U * kDim + j] +
                           k_gain[i * 3U + 1U] * hp[1U * kDim + j] +
                           k_gain[i * 3U + 2U] * hp[2U * kDim + j];
            }
        }
        SymmetrizeP();
        InjectError(dx);
    }

    void ApplyZuptUpdate() {
        ApplyBlock3Update(3U, v_ * -1.0F, cfg_.zupt_vel_sigma);
    }

    void ApplyZaruUpdate(const Vec3f& gyro_radps) {
        // When stationary, gyro_meas = bg_true -> innovation = gyro - bg_nom.
        ApplyBlock3Update(9U, gyro_radps - bg_, cfg_.zaru_gyro_sigma);
    }

    void ApplyGravityTiltUpdate(const Vec3f& accel_mps2) {
        const Vec3f f_w = MulMat3(q_.ToRotMat(), accel_mps2);
        const float mag = f_w.Norm();
        if (mag < 2.0F) {
            return;
        }
        // Small-angle horizontal tilt error in world frame:
        // dtheta_x ~ -f_w.y / g, dtheta_y ~ +f_w.x / g.
        const Vec3f dtheta_obs{
            -f_w.y / mag,
            f_w.x / mag,
            0.0F,
        };
        // Only update roll/pitch (leave yaw variance untouched via huge Rz).
        const float r_xy = cfg_.gravity_tilt_sigma * cfg_.gravity_tilt_sigma;
        float s[9]{};
        for (size_t i = 0U; i < 3U; ++i) {
            for (size_t j = 0U; j < 3U; ++j) {
                s[i * 3U + j] = P(6U + i, 6U + j);
            }
        }
        s[0] += r_xy;
        s[4] += r_xy;
        s[8] += 1e6F;  // Magnetometer-free: yaw has no gravity observability.

        float s_inv[9]{};
        if (!detail::Invert3x3(s, s_inv)) {
            return;
        }
        std::array<float, kDim * 3U> k_gain{};
        for (size_t i = 0U; i < kDim; ++i) {
            for (size_t j = 0U; j < 3U; ++j) {
                k_gain[i * 3U + j] = P(i, 6U) * s_inv[0U * 3U + j] +
                                     P(i, 7U) * s_inv[1U * 3U + j] +
                                     P(i, 8U) * s_inv[2U * 3U + j];
            }
        }
        std::array<float, kDim> dx{};
        for (size_t i = 0U; i < kDim; ++i) {
            dx[i] = k_gain[i * 3U + 0U] * dtheta_obs.x +
                    k_gain[i * 3U + 1U] * dtheta_obs.y;
        }
        std::array<float, 3U * kDim> hp{};
        for (size_t r = 0U; r < 3U; ++r) {
            for (size_t c = 0U; c < kDim; ++c) {
                hp[r * kDim + c] = P(6U + r, c);
            }
        }
        for (size_t i = 0U; i < kDim; ++i) {
            for (size_t j = 0U; j < kDim; ++j) {
                P(i, j) -= k_gain[i * 3U + 0U] * hp[0U * kDim + j] +
                           k_gain[i * 3U + 1U] * hp[1U * kDim + j] +
                           k_gain[i * 3U + 2U] * hp[2U * kDim + j];
            }
        }
        SymmetrizeP();
        InjectError(dx);
    }

    void InjectError(const std::array<float, kDim>& dx) {
        p_.x += dx[0];
        p_.y += dx[1];
        p_.z += dx[2];
        v_.x += dx[3];
        v_.y += dx[4];
        v_.z += dx[5];
        const Vec3f dtheta{dx[6], dx[7], dx[8]};
        q_ = (Quatf::FromRotVec(dtheta) * q_).Normalized();
        bg_.x += dx[9];
        bg_.y += dx[10];
        bg_.z += dx[11];
    }

    Config cfg_;
    Vec3f p_{};
    Vec3f v_{};
    Quatf q_ = Quatf::Identity();
    Vec3f bg_{};
    std::array<float, kDim * kDim> p_mat_{};
    uint32_t steps_ = 0U;
    float total_dist_ = 0.0F;
    uint8_t stance_counter_ = 0U;
    bool in_stance_ = false;
    bool was_in_stance_ = false;
};

// Method 2 (Best for torso / belt / chest / backpack / pocket mounting):
// Pedestrian Dead Reckoning (PDR): fuses AttitudeKalmanFilter heading with
// gait step detection and Weinberg empirical step-length estimation.
enum class StepLengthModel : uint8_t {
    kWeinberg = 0,  // L = k_weinberg * (a_max - a_min)^(1/4)
    kFixed = 1,     // L = fixed_step_length_m
};

class PdrStepTracker {
  public:
    struct Config {
        StepLengthModel length_model = StepLengthModel::kWeinberg;
        float k_weinberg = 0.48F;  // Typical adult ~0.42 - 0.55
        float fixed_step_length_m = 0.72F;
        float min_step_length_m = 0.30F;
        float max_step_length_m = 1.25F;
        float min_step_interval_s = 0.28F;
        float step_peak_threshold_mps2 = 1.1F;
        float step_valley_threshold_mps2 = -0.7F;
        float lpf_cutoff_hz = 3.5F;
        float heading_offset_rad = 0.0F;  // Mounting yaw offset

        static constexpr Config Default() { return Config{}; }
    };

    explicit PdrStepTracker(const Config& cfg = Config::Default()) : cfg_(cfg) {
        Reset();
    }

    void Reset(float yaw_rad = 0.0F) {
        attitude_kf_.Reset(0.0F, 0.0F, yaw_rad);
        pos_ = {};
        vel_ = {};
        steps_ = 0U;
        total_dist_ = 0.0F;
        elapsed_s_ = 0.0F;
        last_step_time_s_ = -1.0F;
        dyn_filt_ = 0.0F;
        prev_dyn_ = 0.0F;
        prev_prev_dyn_ = 0.0F;
        seen_peak_ = false;
        cycle_max_ = 0.0F;
        cycle_min_ = 0.0F;
    }

    void InitializeFromAccel(const Vec3f& accel_mps2, float yaw_rad = 0.0F) {
        Reset(yaw_rad);
        attitude_kf_.InitializeFromAccel(accel_mps2, yaw_rad);
    }

    PositionEstimate Update(const Vec3f& accel_mps2, const Vec3f& gyro_radps,
                            float dt_s) {
        if (dt_s <= 0.0F) {
            return Estimate();
        }
        elapsed_s_ += dt_s;
        const AttitudeState att =
            attitude_kf_.Update(accel_mps2, gyro_radps, dt_s);

        // Dynamic acceleration magnitude around gravity is mounting-invariant
        // for step detection on waist, chest, or pocket.
        const float raw_dyn = accel_mps2.Norm() - detail::kGravity;
        const float rc = 1.0F / (2.0F * detail::kPi * cfg_.lpf_cutoff_hz);
        const float alpha = dt_s / (rc + dt_s);
        dyn_filt_ += alpha * (raw_dyn - dyn_filt_);

        // Track min/max over active stride cycle.
        cycle_max_ = std::max(cycle_max_, dyn_filt_);
        cycle_min_ = std::min(cycle_min_, dyn_filt_);

        // Local maximum detection: prev_prev < prev > curr
        if (prev_dyn_ > prev_prev_dyn_ && prev_dyn_ > dyn_filt_ &&
            prev_dyn_ >= cfg_.step_peak_threshold_mps2) {
            seen_peak_ = true;
            cycle_max_ = prev_dyn_;
            cycle_min_ = dyn_filt_;
        }

        // Local minimum (valley) completes the step cycle.
        if (seen_peak_ && prev_dyn_ < prev_prev_dyn_ && prev_dyn_ < dyn_filt_ &&
            prev_dyn_ <= cfg_.step_valley_threshold_mps2) {
            if ((last_step_time_s_ < 0.0F) ||
                ((elapsed_s_ - last_step_time_s_) >=
                 cfg_.min_step_interval_s)) {
                const float amp = std::max(0.1F, cycle_max_ - cycle_min_);
                float step_len = cfg_.fixed_step_length_m;
                if (cfg_.length_model == StepLengthModel::kWeinberg) {
                    step_len = cfg_.k_weinberg * std::pow(amp, 0.25F);
                }
                step_len = std::clamp(step_len, cfg_.min_step_length_m,
                                      cfg_.max_step_length_m);

                const float heading = att.yaw_rad + cfg_.heading_offset_rad;
                const float dx = step_len * std::cos(heading);
                const float dy = step_len * std::sin(heading);
                pos_.x += dx;
                pos_.y += dy;
                total_dist_ += step_len;
                ++steps_;

                const float stride_dt =
                    (last_step_time_s_ >= 0.0F)
                        ? std::max(0.25F, elapsed_s_ - last_step_time_s_)
                        : 0.55F;
                vel_ = {dx / stride_dt, dy / stride_dt, 0.0F};
                last_step_time_s_ = elapsed_s_;
            }
            seen_peak_ = false;
            cycle_max_ = 0.0F;
            cycle_min_ = 0.0F;
        }

        // If no step for > 1.3 s, person stopped walking.
        const bool stopped = (last_step_time_s_ < 0.0F) ||
                             ((elapsed_s_ - last_step_time_s_) > 1.3F);
        if (stopped) {
            vel_ = {};
        }

        prev_prev_dyn_ = prev_dyn_;
        prev_dyn_ = dyn_filt_;
        return Estimate();
    }

    void UpdateBaroAltitude(float altitude_m, float blend = 0.25F) {
        pos_.z += blend * (altitude_m - pos_.z);
    }

    void SetPosition(const Vec3f& pos_m) { pos_ = pos_m; }

    PositionEstimate Estimate() const {
        const bool stopped = (last_step_time_s_ < 0.0F) ||
                             ((elapsed_s_ - last_step_time_s_) > 1.3F);
        return {pos_,        vel_,   attitude_kf_.State(), {}, steps_,
                total_dist_, stopped};
    }

  private:
    Config cfg_;
    AttitudeKalmanFilter attitude_kf_{};
    Vec3f pos_{};
    Vec3f vel_{};
    uint32_t steps_ = 0U;
    float total_dist_ = 0.0F;
    float elapsed_s_ = 0.0F;
    float last_step_time_s_ = -1.0F;
    float dyn_filt_ = 0.0F;
    float prev_dyn_ = 0.0F;
    float prev_prev_dyn_ = 0.0F;
    bool seen_peak_ = false;
    float cycle_max_ = 0.0F;
    float cycle_min_ = 0.0F;
};

// Method 3 (Baseline / short-burst 3D motion):
// Attitude Kalman Filter + Strapdown Integration with exponential velocity
// leak (high-pass damping) and stationary ZUPT clamp. Useful as a non-gait
// baseline and to illustrate drift vs ZUPT-EKF / PDR.
class LeakyStrapdownTracker {
  public:
    struct Config {
        float velocity_tau_s = 1.2F;  // Exponential velocity decay constant
        float accel_deadband_mps2 = 0.25F;
        float stationary_accel_tol_mps2 = 0.45F;
        float stationary_gyro_thresh_radps = 0.15F;

        static constexpr Config Default() { return Config{}; }
    };

    explicit LeakyStrapdownTracker(const Config& cfg = Config::Default())
        : cfg_(cfg) {}

    void Reset(float yaw_rad = 0.0F) {
        attitude_kf_.Reset(0.0F, 0.0F, yaw_rad);
        pos_ = {};
        vel_ = {};
        total_dist_ = 0.0F;
        stationary_ = false;
    }

    void InitializeFromAccel(const Vec3f& accel_mps2, float yaw_rad = 0.0F) {
        Reset(yaw_rad);
        attitude_kf_.InitializeFromAccel(accel_mps2, yaw_rad);
    }

    PositionEstimate Update(const Vec3f& accel_mps2, const Vec3f& gyro_radps,
                            float dt_s) {
        if (dt_s <= 0.0F) {
            return Estimate();
        }
        const AttitudeState att =
            attitude_kf_.Update(accel_mps2, gyro_radps, dt_s);
        Vec3f a_w = att.quat.Rotate(accel_mps2);
        a_w.z -= detail::kGravity;

        auto deadband = [this](float v) {
            return (std::fabs(v) < cfg_.accel_deadband_mps2) ? 0.0F : v;
        };
        a_w.x = deadband(a_w.x);
        a_w.y = deadband(a_w.y);
        a_w.z = deadband(a_w.z);

        stationary_ = (std::fabs(accel_mps2.Norm() - detail::kGravity) <
                       cfg_.stationary_accel_tol_mps2) &&
                      (gyro_radps.Norm() < cfg_.stationary_gyro_thresh_radps);

        if (stationary_) {
            vel_ = {};
        } else {
            const float decay = std::exp(-dt_s / cfg_.velocity_tau_s);
            vel_ = (vel_ * decay) + (a_w * dt_s);
            const Vec3f dp = vel_ * dt_s;
            pos_ += dp;
            total_dist_ += Vec3f{dp.x, dp.y, 0.0F}.Norm();
        }
        return Estimate();
    }

    PositionEstimate Estimate() const {
        return {pos_, vel_,        attitude_kf_.State(), {},
                0U,   total_dist_, stationary_};
    }

  private:
    Config cfg_;
    AttitudeKalmanFilter attitude_kf_{};
    Vec3f pos_{};
    Vec3f vel_{};
    float total_dist_ = 0.0F;
    bool stationary_ = false;
};

// Method 4 (Walkie-Talkie Ergonomics: Hand <-> Chest Clip, Software-Only):
// Combines a 3D quaternion filter (Mahony6DofFilter, gimbal-lock free across
// 0..90 deg chest-to-hand tilt), gravity-vector pose classification
// (DockedOnChest vs InHand), gyro-spike transient step blanking (prevents arm
// pull-out / put-back motions from generating fake steps), and Weinberg PDR.
enum class WalkiePoseMode : uint8_t {
    kDockedOnChest = 0,
    kTransition = 1,
    kInHand = 2,
};

class WalkieTalkiePdrTracker {
  public:
    struct Config {
        float k_weinberg = 0.48F;
        float min_step_length_m = 0.30F;
        float max_step_length_m = 1.25F;
        float min_step_interval_s = 0.28F;
        float step_peak_threshold_mps2 = 1.15F;
        float step_valley_threshold_mps2 = -0.75F;
        float lpf_cutoff_hz = 3.5F;
        float heading_offset_rad = 0.0F;

        // Software chest-vs-hand classifier & transition blanking:
        float dock_max_angle_rad = 0.38F;  // ~22 deg from chest dock pose
        float hand_min_angle_rad = 0.52F;  // ~30 deg (hysteresis band)
        float dock_dwell_s = 0.45F;
        float hand_dwell_s = 0.20F;
        float lift_gyro_thresh_radps = 2.0F;
        float transition_blank_s = 0.85F;
        bool freeze_yaw_during_lift = true;

        static constexpr Config Default() { return Config{}; }
    };

    explicit WalkieTalkiePdrTracker(const Config& cfg = Config::Default())
        : cfg_(cfg) {
        Reset();
    }

    void Reset(float yaw_rad = 0.0F) {
        mahony_.Reset(Quatf::FromEuler(0.0F, 0.0F, yaw_rad));
        g_dock_unit_ = {0.0F, 0.0F, 1.0F};
        g_filt_unit_ = {0.0F, 0.0F, 1.0F};
        pose_ = WalkiePoseMode::kDockedOnChest;
        stable_pose_ = WalkiePoseMode::kDockedOnChest;
        pos_ = {};
        vel_ = {};
        steps_ = 0U;
        total_dist_ = 0.0F;
        elapsed_s_ = 0.0F;
        last_step_time_s_ = -1.0F;
        blank_timer_s_ = 0.0F;
        dock_dwell_timer_s_ = 0.0F;
        hand_dwell_timer_s_ = 0.0F;
        dyn_filt_ = 0.0F;
        prev_dyn_ = 0.0F;
        prev_prev_dyn_ = 0.0F;
        seen_peak_ = false;
        cycle_max_ = 0.0F;
        cycle_min_ = 0.0F;
        frozen_yaw_rad_ = yaw_rad;
        yaw_offset_rad_ = 0.0F;
    }

    // Call once while the walkie-talkie is clipped onto the chest at rest.
    void CalibrateChestDock(const Vec3f& accel_mps2, float yaw_rad = 0.0F) {
        Reset(yaw_rad);
        const float n = accel_mps2.Norm();
        if (n > 2.0F) {
            g_dock_unit_ = accel_mps2 * (1.0F / n);
            g_filt_unit_ = g_dock_unit_;
        }
        mahony_.InitializeFromAccel(accel_mps2, yaw_rad);
        frozen_yaw_rad_ = mahony_.State().yaw_rad;
    }

    // Optional soft hint when the user presses PTT / UI button (in hand).
    void NotifyUserInteraction() {
        if (stable_pose_ == WalkiePoseMode::kDockedOnChest) {
            blank_timer_s_ = std::max(blank_timer_s_, 0.35F);
            seen_peak_ = false;
        }
    }

    PositionEstimate Update(const Vec3f& accel_mps2, const Vec3f& gyro_radps,
                            float dt_s, bool use_external_dock = false,
                            bool external_docked = true) {
        if (dt_s <= 0.0F) {
            return Estimate();
        }
        elapsed_s_ += dt_s;

        // 1. Update 3D quaternion (gimbal-lock free across 0..90 deg tilt).
        const float gyro_norm = gyro_radps.Norm();
        const float acc_norm = accel_mps2.Norm();
        const float acc_err = std::fabs(acc_norm - detail::kGravity);

        // ZARU deadband: suppress gyro drift when completely stationary.
        const bool is_still = (acc_err < 0.30F) && (gyro_norm < 0.03F);
        const Vec3f gyro_eff = is_still ? Vec3f{} : gyro_radps;

        const float prev_raw_yaw = mahony_.State().yaw_rad;
        const AttitudeState att_raw =
            mahony_.Update(accel_mps2, gyro_eff, dt_s);

        // 2. Smooth gravity direction in body frame to classify chest vs hand.
        if (acc_norm > 2.0F) {
            const Vec3f g_meas = accel_mps2 * (1.0F / acc_norm);
            const float g_alpha = dt_s / (0.22F + dt_s);
            g_filt_unit_ =
                (g_filt_unit_ + (g_meas - g_filt_unit_) * g_alpha).Normalized();
        }

        const float cos_tilt =
            std::clamp(Vec3f::Dot(g_filt_unit_, g_dock_unit_), -1.0F, 1.0F);
        const float tilt_angle = std::acos(cos_tilt);

        const WalkiePoseMode prev_stable = stable_pose_;
        if (use_external_dock) {
            stable_pose_ = external_docked ? WalkiePoseMode::kDockedOnChest
                                           : WalkiePoseMode::kInHand;
        } else {
            if (tilt_angle <= cfg_.dock_max_angle_rad && gyro_norm < 1.0F) {
                dock_dwell_timer_s_ += dt_s;
                hand_dwell_timer_s_ = 0.0F;
                if (dock_dwell_timer_s_ >= cfg_.dock_dwell_s) {
                    stable_pose_ = WalkiePoseMode::kDockedOnChest;
                }
            } else if (tilt_angle >= cfg_.hand_min_angle_rad) {
                hand_dwell_timer_s_ += dt_s;
                dock_dwell_timer_s_ = 0.0F;
                if (hand_dwell_timer_s_ >= cfg_.hand_dwell_s) {
                    stable_pose_ = WalkiePoseMode::kInHand;
                }
            } else {
                dock_dwell_timer_s_ = 0.0F;
                hand_dwell_timer_s_ = 0.0F;
            }
        }

        // 3. Detect arm lift / dock / violent wrist swing and blank steps.
        const bool gyro_spike = (gyro_norm >= cfg_.lift_gyro_thresh_radps);
        const bool pose_changed = (stable_pose_ != prev_stable);
        if (gyro_spike) {
            blank_timer_s_ = cfg_.transition_blank_s;
            seen_peak_ = false;
            cycle_max_ = 0.0F;
            cycle_min_ = 0.0F;
        } else if (pose_changed) {
            // Dwell already elapsed calmly; keep remaining spike blank or min.
            blank_timer_s_ = std::max(blank_timer_s_, 0.25F);
            seen_peak_ = false;
            cycle_max_ = 0.0F;
            cycle_min_ = 0.0F;
        } else if (blank_timer_s_ > 0.0F) {
            blank_timer_s_ = std::max(0.0F, blank_timer_s_ - dt_s);
        }

        pose_ = (blank_timer_s_ > 0.0F) ? WalkiePoseMode::kTransition
                                        : stable_pose_;

        if (cfg_.freeze_yaw_during_lift && gyro_spike) {
            const float dyaw =
                detail::WrapAngleRad(att_raw.yaw_rad - prev_raw_yaw);
            yaw_offset_rad_ = detail::WrapAngleRad(yaw_offset_rad_ - dyaw);
        }
        frozen_yaw_rad_ =
            detail::WrapAngleRad(att_raw.yaw_rad + yaw_offset_rad_);

        // 4. Band-limited step detection (gated off during transition blank).
        const float raw_dyn = acc_norm - detail::kGravity;
        const float rc = 1.0F / (2.0F * detail::kPi * cfg_.lpf_cutoff_hz);
        const float alpha = dt_s / (rc + dt_s);
        dyn_filt_ += alpha * (raw_dyn - dyn_filt_);

        if (blank_timer_s_ <= 0.0F) {
            cycle_max_ = std::max(cycle_max_, dyn_filt_);
            cycle_min_ = std::min(cycle_min_, dyn_filt_);

            if (prev_dyn_ > prev_prev_dyn_ && prev_dyn_ > dyn_filt_ &&
                prev_dyn_ >= cfg_.step_peak_threshold_mps2) {
                seen_peak_ = true;
                cycle_max_ = prev_dyn_;
                cycle_min_ = dyn_filt_;
            }

            if (seen_peak_ && prev_dyn_ < prev_prev_dyn_ &&
                prev_dyn_ < dyn_filt_ &&
                prev_dyn_ <= cfg_.step_valley_threshold_mps2) {
                if ((last_step_time_s_ < 0.0F) ||
                    ((elapsed_s_ - last_step_time_s_) >=
                     cfg_.min_step_interval_s)) {
                    const float amp = std::max(0.1F, cycle_max_ - cycle_min_);
                    float step_len = cfg_.k_weinberg * std::pow(amp, 0.25F);
                    step_len = std::clamp(step_len, cfg_.min_step_length_m,
                                          cfg_.max_step_length_m);

                    const float heading =
                        frozen_yaw_rad_ + cfg_.heading_offset_rad;
                    const float dx = step_len * std::cos(heading);
                    const float dy = step_len * std::sin(heading);
                    pos_.x += dx;
                    pos_.y += dy;
                    total_dist_ += step_len;
                    ++steps_;

                    const float stride_dt =
                        (last_step_time_s_ >= 0.0F)
                            ? std::max(0.25F, elapsed_s_ - last_step_time_s_)
                            : 0.55F;
                    vel_ = {dx / stride_dt, dy / stride_dt, 0.0F};
                    last_step_time_s_ = elapsed_s_;
                }
                seen_peak_ = false;
                cycle_max_ = 0.0F;
                cycle_min_ = 0.0F;
            }
        }

        if ((last_step_time_s_ < 0.0F) ||
            ((elapsed_s_ - last_step_time_s_) > 1.3F)) {
            vel_ = {};
        }

        prev_prev_dyn_ = prev_dyn_;
        prev_dyn_ = dyn_filt_;
        return Estimate();
    }

    void UpdateBaroAltitude(float altitude_m, float blend = 0.25F) {
        pos_.z += blend * (altitude_m - pos_.z);
    }

    void SetPosition(const Vec3f& pos_m) { pos_ = pos_m; }

    WalkiePoseMode PoseMode() const { return pose_; }

    PositionEstimate Estimate() const {
        AttitudeState att = mahony_.State();
        att.yaw_rad = frozen_yaw_rad_;
        const bool stopped = (last_step_time_s_ < 0.0F) ||
                             ((elapsed_s_ - last_step_time_s_) > 1.3F);
        return {pos_, vel_, att, {}, steps_, total_dist_, stopped};
    }

  private:
    Config cfg_;
    Mahony6DofFilter mahony_{};
    Vec3f g_dock_unit_{0.0F, 0.0F, 1.0F};
    Vec3f g_filt_unit_{0.0F, 0.0F, 1.0F};
    WalkiePoseMode pose_ = WalkiePoseMode::kDockedOnChest;
    WalkiePoseMode stable_pose_ = WalkiePoseMode::kDockedOnChest;
    Vec3f pos_{};
    Vec3f vel_{};
    uint32_t steps_ = 0U;
    float total_dist_ = 0.0F;
    float elapsed_s_ = 0.0F;
    float last_step_time_s_ = -1.0F;
    float blank_timer_s_ = 0.0F;
    float dock_dwell_timer_s_ = 0.0F;
    float hand_dwell_timer_s_ = 0.0F;
    float dyn_filt_ = 0.0F;
    float prev_dyn_ = 0.0F;
    float prev_prev_dyn_ = 0.0F;
    bool seen_peak_ = false;
    float cycle_max_ = 0.0F;
    float cycle_min_ = 0.0F;
    float frozen_yaw_rad_ = 0.0F;
    float yaw_offset_rad_ = 0.0F;
};

// ============================================================================
// 5. High-Level Plug-and-Play Tracker for Teammates (Pico W & Host)
// ============================================================================
//
// Example (Raspberry Pi Pico W, GP4=SDA, GP5=SCL):
//   bhl::ImuTracker tracker;
//   if (!tracker.InitAndCalibrate()) { /* handle I2C error */ }
//   while (true) {
//       const auto pos = tracker.Step();
//       // pos.position_m.x, pos.position_m.y, pos.position_m.z
//       // pos.step_count, pos.total_distance_m, tracker.PoseMode()
//       sleep_ms(10);
//   }

enum class TrackingMode : uint8_t {
    kWalkieTalkie = 0,  // Chest <-> hand software pose + PDR (default)
    kFootZuptEkf = 1,   // 12-state ES-EKF + ZUPT/ZARU (shoe/ankle mount)
    kChestPdr = 2,      // Chest/waist PDR with AttitudeKalmanFilter
    kLeakyStrapdown = 3,
};

template <typename I2cHal>
class Mpu6050PositionTracker {
  public:
    Mpu6050PositionTracker() = default;

    explicit Mpu6050PositionTracker(const I2cHal& hal_template)
        : hal_(hal_template) {}

#if BHL_MPU6050_HAS_PICO_SDK
    explicit Mpu6050PositionTracker(const PicoI2cConfig& i2c_cfg)
        : hal_(i2c_cfg) {}
#endif

    // Initializes I2C + MPU-6050 and calibrates gyro bias while stationary.
    // Keep the device still for ~1 second (ideally clipped to chest).
    bool InitAndCalibrate(
        TrackingMode mode = TrackingMode::kWalkieTalkie,
        const Mpu6050Config& mpu_cfg = Mpu6050Config::Default(),
        uint16_t cal_samples = 200U, uint32_t cal_delay_ms = 5U) {
        mode_ = mode;
        if (!imu_.Init(mpu_cfg)) {
            return false;
        }
        if (!imu_.CalibrateStationary(cal_samples, cal_delay_ms)) {
            return false;
        }
        ImuSample first{};
        if (!imu_.ReadScaled(&first, 0.01F, true)) {
            return false;
        }
        walkie_.CalibrateChestDock(first.accel_mps2, 0.0F);
        ekf_.InitializeFromAccel(first.accel_mps2, 0.0F);
        pdr_.InitializeFromAccel(first.accel_mps2, 0.0F);
        leaky_.InitializeFromAccel(first.accel_mps2, 0.0F);
        last_sample_ = first;
        last_estimate_ = CurrentEstimateFromActive();
#if BHL_MPU6050_HAS_PICO_SDK
        last_tick_ = get_absolute_time();
        has_last_tick_ = true;
#endif
        ready_ = true;
        consecutive_failures_ = 0U;
        return true;
    }

    // Call periodically (e.g. every 10 ms = 100 Hz) with explicit dt_s.
    PositionEstimate Step(float dt_s, bool use_external_flag = false,
                          bool external_flag = false) {
        if (!ready_ || dt_s <= 0.0F) {
            return last_estimate_;
        }
        ImuSample s{};
        if (!imu_.ReadScaled(&s, dt_s, true)) {
            if (consecutive_failures_ < 255U) {
                ++consecutive_failures_;
            }
            return last_estimate_;
        }
        consecutive_failures_ = 0U;
        last_sample_ = s;
        switch (mode_) {
            case TrackingMode::kWalkieTalkie:
                last_estimate_ =
                    walkie_.Update(s.accel_mps2, s.gyro_radps, dt_s,
                                   use_external_flag, external_flag);
                break;
            case TrackingMode::kFootZuptEkf:
                last_estimate_ = ekf_.Update(s.accel_mps2, s.gyro_radps, dt_s,
                                             use_external_flag, external_flag);
                break;
            case TrackingMode::kChestPdr:
                last_estimate_ = pdr_.Update(s.accel_mps2, s.gyro_radps, dt_s);
                break;
            case TrackingMode::kLeakyStrapdown:
                last_estimate_ =
                    leaky_.Update(s.accel_mps2, s.gyro_radps, dt_s);
                break;
        }
        return last_estimate_;
    }

#if BHL_MPU6050_HAS_PICO_SDK
    // Convenience overload on Pico W: measures dt automatically via SDK timer.
    PositionEstimate Step() {
        const absolute_time_t now = get_absolute_time();
        float dt_s = 0.01F;
        if (has_last_tick_) {
            const int64_t us = absolute_time_diff_us(last_tick_, now);
            dt_s = std::clamp(static_cast<float>(us) * 1e-6F, 0.001F, 0.1F);
        }
        last_tick_ = now;
        has_last_tick_ = true;
        return Step(dt_s);
    }
#endif

    // Optional helpers for UI / external sensors (BME280, GPS, buttons):
    void NotifyButtonPress() { walkie_.NotifyUserInteraction(); }

    void UpdateBaroAltitude(float altitude_m) {
        walkie_.UpdateBaroAltitude(altitude_m);
        ekf_.UpdateBaroAltitude(altitude_m);
        pdr_.UpdateBaroAltitude(altitude_m);
        last_estimate_ = CurrentEstimateFromActive();
    }

    void SetPosition(const Vec3f& pos_m) {
        walkie_.SetPosition(pos_m);
        ekf_.SetPosition(pos_m);
        pdr_.SetPosition(pos_m);
        last_estimate_ = CurrentEstimateFromActive();
    }

    void ResetPosition() { SetPosition({}); }

    bool IsReady() const { return ready_; }
    uint8_t ConsecutiveFailures() const { return consecutive_failures_; }
    TrackingMode Mode() const { return mode_; }
    WalkiePoseMode PoseMode() const { return walkie_.PoseMode(); }
    const ImuSample& LastSample() const { return last_sample_; }
    const PositionEstimate& LastEstimate() const { return last_estimate_; }
    Mpu6050<I2cHal>& RawImu() { return imu_; }
    I2cHal& Hal() { return hal_; }

  private:
    PositionEstimate CurrentEstimateFromActive() const {
        switch (mode_) {
            case TrackingMode::kWalkieTalkie:
                return walkie_.Estimate();
            case TrackingMode::kFootZuptEkf:
                return ekf_.Estimate();
            case TrackingMode::kChestPdr:
                return pdr_.Estimate();
            case TrackingMode::kLeakyStrapdown:
                return leaky_.Estimate();
        }
        return walkie_.Estimate();
    }

    I2cHal hal_{};
    Mpu6050<I2cHal> imu_{hal_};
    TrackingMode mode_ = TrackingMode::kWalkieTalkie;
    WalkieTalkiePdrTracker walkie_{};
    ZuptEkfTracker ekf_{};
    PdrStepTracker pdr_{};
    LeakyStrapdownTracker leaky_{};
    ImuSample last_sample_{};
    PositionEstimate last_estimate_{};
    uint8_t consecutive_failures_ = 0U;
    bool ready_ = false;
#if BHL_MPU6050_HAS_PICO_SDK
    absolute_time_t last_tick_{};
    bool has_last_tick_ = false;
#endif
};

#if BHL_MPU6050_HAS_PICO_SDK
using ImuTracker = Mpu6050PositionTracker<PicoI2cHal>;
#endif

}  // namespace bhl
