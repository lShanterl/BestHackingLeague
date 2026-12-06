#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>

#include "display_driver.hpp"
#include "hardware/adc.h"
#include "hardware/gpio.h"
#include "lora.hpp"
#include "mpu6050_driver.hpp"
#include "pico/cyw43_arch.h"
#include "pico/stdio_usb.h"
#include "pico/stdlib.h"
#include "pico/unique_id.h"
#include "tusb.h"

namespace {

constexpr bool kEnableLora = true;

constexpr uint8_t kSosButtonPin = 0U;  // GP0 (SW1 to GND, active-low)
constexpr uint32_t kButtonDebounceUs = 30'000U;
constexpr uint8_t kGasAdcPin = 27U;   // GP27 (ADC1, MQ-2 AO)
constexpr uint8_t kGasAdcInput = 1U;  // RP2040 ADC1
// Set false to restore real hazard threshold (1000 ppm enter / 850 ppm exit).
constexpr bool kGasTestTriggerOnNormal = true;
constexpr int kGasDangerEnterPpm = kGasTestTriggerOnNormal ? 0 : 1000;
constexpr int kGasDangerExitPpm = kGasTestTriggerOnNormal ? -1 : 850;
constexpr uint32_t kGasSamplePeriodUs = 50'000U;
constexpr uint32_t kGasRepeatPeriodUs = 5'000'000U;
constexpr uint8_t kGasConfirmSamples = 3U;

struct I2cCandidate {
    i2c_inst_t* bus;
    uint8_t sda;
    uint8_t scl;
    uint32_t baudrate_hz;
};

// MPU-6050 is wired to I2C0 on GP4 (SDA) / GP5 (SCL); avoid touching SPI1
// display pins (GP8..GP14). Try 400 kHz Fast Mode first, then 100 kHz fallback.
constexpr std::array<I2cCandidate, 2> kI2cCandidates = {{
    {i2c0, PICO_DEFAULT_I2C_SDA_PIN, PICO_DEFAULT_I2C_SCL_PIN, 400'000U},
    {i2c0, PICO_DEFAULT_I2C_SDA_PIN, PICO_DEFAULT_I2C_SCL_PIN, 100'000U},
}};

struct EnvMetrics {
    float temp_c = 22.5F;
    int humidity_pct = 46;
    int pressure_hpa = 1013;
    int co2_ppm = 480;
    int gas_ppm = 120;
};

// Fast overflow-free RGB565 alpha blend (alpha 0..255).
constexpr uint16_t BlendRgb565(uint16_t bg, uint16_t fg, uint8_t alpha) {
    const uint32_t kA = (static_cast<uint32_t>(alpha) + 4U) >> 3U;
    if (kA == 0U) {
        return bg;
    }
    if (kA >= 32U) {
        return fg;
    }
    const uint32_t kBg =
        (static_cast<uint32_t>(bg) | (static_cast<uint32_t>(bg) << 16U)) &
        0x07E0F81FU;
    const uint32_t kFg =
        (static_cast<uint32_t>(fg) | (static_cast<uint32_t>(fg) << 16U)) &
        0x07E0F81FU;
    const uint32_t kRes =
        (((kFg * kA) + (kBg * (32U - kA))) >> 5U) & 0x07E0F81FU;
    return static_cast<uint16_t>(kRes | (kRes >> 16U));
}

constexpr uint32_t IntSqrt(uint32_t n) {
    uint32_t res = 0U;
    uint32_t bit = 1U << 30U;
    while (bit > n) {
        bit >>= 2U;
    }
    while (bit != 0U) {
        if (n >= res + bit) {
            n -= res + bit;
            res = (res >> 1U) + bit;
        } else {
            res >>= 1U;
        }
        bit >>= 2U;
    }
    return res;
}

class Map2DHud {
  public:
    static constexpr int16_t kScreenW = 320;
    static constexpr int16_t kScreenH = 240;
    static constexpr int16_t kStripH = 16;
    static constexpr size_t kBufPixels =
        static_cast<size_t>(kScreenW) * kStripH;

    // 2D top-down orthographic camera centered on the origin circles.
    static constexpr int16_t kCenterXi = 160;
    static constexpr int16_t kCenterYi = 134;
    static constexpr float kMapCenterX = 160.0F;
    static constexpr float kMapCenterY = 134.0F;

    static constexpr float kOriginRadiusM = 0.60F;
    static constexpr float kInnerRingM = 0.30F;
    static constexpr float kMaxZoomPxPerM = 72.0F;
    static constexpr float kMinZoomPxPerM = 4.5F;
    static constexpr float kWorldExtentM = 25.0F;

    // Transparent top HUD & bottom-right zoom/distance pill layout.
    static constexpr int16_t kBarY = 4;
    static constexpr int16_t kBarH = 30;
    static constexpr int16_t kStatusX = 4;
    static constexpr int16_t kStatusW = 56;
    static constexpr int16_t kEnvStartX = 64;
    static constexpr int16_t kEnvColW = 49;
    static constexpr int16_t kEnvColGap = 2;

    static constexpr int16_t kLoraX = 4;
    static constexpr int16_t kLoraY = 221;
    static constexpr int16_t kLoraW = 192;
    static constexpr int16_t kLoraH = 15;

    static constexpr int16_t kInfoX = 200;
    static constexpr int16_t kInfoY = 221;
    static constexpr int16_t kInfoW = 116;
    static constexpr int16_t kInfoH = 15;

    static constexpr int16_t kAlertX = 40;
    static constexpr int16_t kAlertY = 38;
    static constexpr int16_t kAlertW = 240;
    static constexpr int16_t kAlertH = 30;
    static constexpr uint64_t kDangerAlertDurationUs = 10'000'000ULL;

    static constexpr size_t kMaxTrailPoints = 4096U;
    static constexpr size_t kTrailWordsPerRow =
        static_cast<size_t>(kScreenW) / 32U;
    static constexpr size_t kMaxVLines = 40U;

    void Init(bhl::Display& tft, const EnvMetrics& env) {
        static constexpr uint16_t kBgTop = bhl::color::Rgb565(4, 8, 16);
        static constexpr uint16_t kBgBot = bhl::color::Rgb565(8, 18, 34);
        for (int16_t y = 0; y < kScreenH; ++y) {
            const uint8_t kGradT = static_cast<uint8_t>(
                (static_cast<int32_t>(y) * 255) / (kScreenH - 1));
            bg_row_col_[static_cast<size_t>(y)] =
                BlendRgb565(kBgTop, kBgBot, kGradT);
        }

        ClearTrail();
        SetStatusText("BOOT", bhl::color::kYellow);
        if constexpr (kEnableLora) {
            SetLoraStatusText("LORA:INIT", bhl::color::kYellow);
        } else {
            SetLoraStatusText("LORA:OFF", bhl::color::Rgb565(140, 155, 170));
        }
        RenderAll(tft, env, {}, bhl::TiltZone::kDeadzone, kWorldExtentM,
                  []() {});
    }

    void ClearTrail() {
        trail_count_ = 0U;
        trail_bits_.fill(0U);
        current_scale_ = kMaxZoomPxPerM;
        cached_scale_ = -1.0F;
        rendered_scale_ = -1.0F;
    }

    void SetStatus(bhl::Display& tft, const char* status, uint16_t color) {
        SetStatusText(status, color);
        RenderRectRegion(tft, kStatusX, kBarY, kStatusW, kBarH, last_env_,
                         last_pos_, last_zone_, last_extent_);
        tft.Flush();
    }

    void SetLoraStatus(bhl::Display& tft, const char* text, uint16_t color) {
        SetLoraStatusText(text, color);
        RenderRectRegion(tft, kLoraX, kLoraY, kLoraW, kLoraH, last_env_,
                         last_pos_, last_zone_, last_extent_);
        tft.Flush();
    }

    void ShowDangerAlert(bhl::Display& tft, const char* text, uint64_t now_us) {
        std::snprintf(danger_text_.data(), danger_text_.size(), "%s",
                      (text != nullptr) ? text : "");
        danger_active_ = (danger_text_[0] != '\0');
        danger_expires_us_ = now_us + kDangerAlertDurationUs;
        danger_dirty_ = false;
        rendered_danger_active_ = danger_active_;
        RenderRectRegion(tft, kAlertX, kAlertY, kAlertW, kAlertH, last_env_,
                         last_pos_, last_zone_, last_extent_);
        tft.Flush();
    }

    template <typename ImuStepFn>
    void Render(bhl::Display& tft, const EnvMetrics& env,
                const bhl::Vec2f& pos_m, bhl::TiltZone zone, float extent_m,
                float /*dt_s*/, uint64_t now_us, ImuStepFn&& imu_step) {
        last_env_ = env;
        last_pos_ = pos_m;
        last_zone_ = zone;
        last_extent_ = extent_m;

        if (danger_active_ && now_us >= danger_expires_us_) {
            danger_active_ = false;
            danger_text_[0] = '\0';
            danger_dirty_ = true;
        }

        // Hysteresis step-out zoom: stays locked at constant scale for 60 FPS
        // dirty-rect rendering and only zooms out when approaching screen
        // edges, keeping the entire trace visible on screen.
        const float kNextScale = ComputeStepOutScale(pos_m, current_scale_);
        if (kNextScale < current_scale_) {
            current_scale_ = kNextScale;
        }

        const bool kAddedTrail = RecordTrailPoint(pos_m);

        float dot_sx_f = 0.0F;
        float dot_sy_f = 0.0F;
        WorldToScreen(pos_m.x, pos_m.y, current_scale_, dot_sx_f, dot_sy_f);
        const int32_t kDotSxFp =
            static_cast<int32_t>(std::lround(dot_sx_f * 16.0F));
        const int32_t kDotSyFp =
            static_cast<int32_t>(std::lround(dot_sy_f * 16.0F));
        const int16_t kDotR = (current_scale_ > 24.0F) ? 5 : 4;
        const uint16_t kDotColor = ComputeDotColor();

        const bool kZoomChanged =
            (rendered_scale_ <= 0.0F) ||
            (std::fabs(current_scale_ - rendered_scale_) > 1e-4F);
        if (kZoomChanged) {
            RenderAll(tft, env, pos_m, zone, extent_m,
                      std::forward<ImuStepFn>(imu_step));
            return;
        }

        const int32_t kDistDm = static_cast<int32_t>(
            std::lround(std::hypot(pos_m.x, pos_m.y) * 10.0F));
        const bool kPosMoved =
            ((kDotSxFp >> 2) != (rendered_dot_sx_fp_ >> 2)) ||
            ((kDotSyFp >> 2) != (rendered_dot_sy_fp_ >> 2)) ||
            (kDotR != rendered_dot_r_) || (kDotColor != rendered_dot_color_);
        const bool kGasChanged = (env.gas_ppm != rendered_gas_ppm_);
        const bool kDangerChanged =
            (danger_active_ != rendered_danger_active_) || danger_dirty_;
        if (!kPosMoved && !kAddedTrail && kDistDm == rendered_dist_dm_ &&
            !kGasChanged && !kDangerChanged) {
            return;
        }

        const int16_t kNewSx = static_cast<int16_t>((kDotSxFp + 8) >> 4);
        const int16_t kNewSy = static_cast<int16_t>((kDotSyFp + 8) >> 4);
        const int16_t kOldSx =
            static_cast<int16_t>((rendered_dot_sx_fp_ + 8) >> 4);
        const int16_t kOldSy =
            static_cast<int16_t>((rendered_dot_sy_fp_ + 8) >> 4);
        const int16_t kPad =
            static_cast<int16_t>(std::max(kDotR, rendered_dot_r_) + 4);

        // Merge old & new dot + live trail end into a single atomic DMA write
        // so the dot never flickers between erase and redraw.
        if (kPosMoved || kAddedTrail) {
            Rect old_r = MakeBox(kOldSx - kPad, kOldSy - kPad, kOldSx + kPad,
                                 kOldSy + kPad);
            Rect new_r = MakeBox(kNewSx - kPad, kNewSy - kPad, kNewSx + kPad,
                                 kNewSy + kPad);
            if (trail_count_ >= 1U) {
                const ScreenPt& kLast = trail_screen_[trail_count_ - 1U];
                ExpandBox(new_r, kLast.x - 2, kLast.y - 2, kLast.x + 3,
                          kLast.y + 3);
                ExpandBox(old_r, kLast.x - 2, kLast.y - 2, kLast.x + 3,
                          kLast.y + 3);
            }
            if (kAddedTrail && trail_count_ >= 2U) {
                const ScreenPt& kPrev = trail_screen_[trail_count_ - 2U];
                ExpandBox(new_r, kPrev.x - 2, kPrev.y - 2, kPrev.x + 3,
                          kPrev.y + 3);
            }

            Rect merged = old_r;
            ExpandBox(merged, new_r.x0, new_r.y0, new_r.x1, new_r.y1);
            const int32_t kMergedArea =
                static_cast<int32_t>(merged.x1 - merged.x0) *
                static_cast<int32_t>(merged.y1 - merged.y0);
            if (static_cast<size_t>(kMergedArea) <= kBufPixels) {
                RenderRectRegion(tft, merged.x0, merged.y0,
                                 static_cast<int16_t>(merged.x1 - merged.x0),
                                 static_cast<int16_t>(merged.y1 - merged.y0),
                                 env, pos_m, zone, extent_m);
            } else {
                RenderRectRegion(tft, old_r.x0, old_r.y0,
                                 static_cast<int16_t>(old_r.x1 - old_r.x0),
                                 static_cast<int16_t>(old_r.y1 - old_r.y0), env,
                                 pos_m, zone, extent_m);
                RenderRectRegion(tft, new_r.x0, new_r.y0,
                                 static_cast<int16_t>(new_r.x1 - new_r.x0),
                                 static_cast<int16_t>(new_r.y1 - new_r.y0), env,
                                 pos_m, zone, extent_m);
            }
        }

        // Update top HUD widgets whose fade state toggled when dot
        // entered/exited.
        const uint8_t kOverlapMask =
            ComputeTopHudOverlapMask(dot_sx_f, dot_sy_f, kDotR);
        const uint8_t kToggledMask = kOverlapMask ^ rendered_hud_overlap_mask_;
        if (kToggledMask != 0U || kGasChanged) {
            if ((kToggledMask & 0x01U) != 0U) {
                RenderRectRegion(tft, kStatusX, kBarY, kStatusW, kBarH, env,
                                 pos_m, zone, extent_m);
            }
            for (size_t i = 0U; i < 5U; ++i) {
                const bool kForceGas = (i == 4U) && kGasChanged;
                if (kForceGas || (kToggledMask &
                                  static_cast<uint8_t>(1U << (i + 1U))) != 0U) {
                    const int16_t kX = static_cast<int16_t>(
                        kEnvStartX +
                        static_cast<int16_t>(i) * (kEnvColW + kEnvColGap));
                    RenderRectRegion(tft, kX, kBarY, kEnvColW, kBarH, env,
                                     pos_m, zone, extent_m);
                }
            }
        }
        rendered_hud_overlap_mask_ = kOverlapMask;

        const bool kLoraOverlap =
            RectOverlapsCircle(kLoraX, kLoraY, kLoraW, kLoraH, dot_sx_f,
                               dot_sy_f, static_cast<float>(kDotR + 7));
        if (kLoraOverlap != rendered_lora_overlap_) {
            RenderRectRegion(tft, kLoraX, kLoraY, kLoraW, kLoraH, env, pos_m,
                             zone, extent_m);
        }
        rendered_lora_overlap_ = kLoraOverlap;

        const bool kInfoOverlap =
            RectOverlapsCircle(kInfoX, kInfoY, kInfoW, kInfoH, dot_sx_f,
                               dot_sy_f, static_cast<float>(kDotR + 7));
        if (kDistDm != rendered_dist_dm_ ||
            kInfoOverlap != rendered_info_overlap_) {
            RenderRectRegion(tft, kInfoX, kInfoY, kInfoW, kInfoH, env, pos_m,
                             zone, extent_m);
        }
        rendered_info_overlap_ = kInfoOverlap;

        if (kDangerChanged) {
            RenderRectRegion(tft, kAlertX, kAlertY, kAlertW, kAlertH, env,
                             pos_m, zone, extent_m);
            rendered_danger_active_ = danger_active_;
            danger_dirty_ = false;
        }

        rendered_dot_sx_fp_ = kDotSxFp;
        rendered_dot_sy_fp_ = kDotSyFp;
        rendered_dot_r_ = kDotR;
        rendered_dot_color_ = kDotColor;
        rendered_dist_dm_ = kDistDm;
        rendered_gas_ppm_ = env.gas_ppm;
        tft.Flush();
    }

  private:
    struct ScreenPt {
        int16_t x = 0;
        int16_t y = 0;
    };

    struct VLine {
        int16_t x = 0;
        uint8_t type = 0U;
    };

    struct Rect {
        int16_t x0 = 0;
        int16_t y0 = 0;
        int16_t x1 = 0;
        int16_t y1 = 0;
    };

    // Ping-pong strip/tile DMA buffers (20 KB total).
    std::array<std::array<uint16_t, kBufPixels>, 2U> strip_buf_{};
    uint8_t active_buf_ = 0U;

    std::array<bhl::Vec2f, kMaxTrailPoints> trail_{};
    std::array<ScreenPt, kMaxTrailPoints> trail_screen_{};
    std::array<uint32_t, static_cast<size_t>(kScreenH) * kTrailWordsPerRow>
        trail_bits_{};
    size_t trail_count_ = 0U;

    // Precomputed per-scale 2D grid/circle cache (zero float inside pixel
    // loops).
    std::array<uint16_t, kScreenH> bg_row_col_{};
    std::array<uint16_t, kScreenH> row_base_col_{};
    std::array<uint8_t, kScreenH> h_line_type_{};
    std::array<VLine, kMaxVLines> vlines_{};
    size_t vline_count_ = 0U;
    uint8_t minor_alpha_ = 0U;
    int32_t outer_r_px_ = 43;
    int32_t inner_r_px_ = 22;
    bool show_inner_ring_ = true;
    float cached_scale_ = -1.0F;

    std::array<char, 8> status_text_{};
    uint16_t status_color_ = bhl::color::kYellow;
    std::array<char, 32> lora_text_{};
    uint16_t lora_color_ = bhl::color::kYellow;
    std::array<char, 32> danger_text_{};
    bool danger_active_ = false;
    bool rendered_danger_active_ = false;
    bool danger_dirty_ = false;
    uint64_t danger_expires_us_ = 0ULL;

    EnvMetrics last_env_{};
    bhl::Vec2f last_pos_{};
    bhl::TiltZone last_zone_ = bhl::TiltZone::kDeadzone;
    float last_extent_ = kWorldExtentM;

    float current_scale_ = kMaxZoomPxPerM;
    float rendered_scale_ = -1.0F;
    int32_t rendered_dot_sx_fp_ = kCenterXi * 16;
    int32_t rendered_dot_sy_fp_ = kCenterYi * 16;
    int16_t rendered_dot_r_ = 5;
    uint16_t rendered_dot_color_ = bhl::color::kCyan;
    int32_t rendered_dist_dm_ = 0;
    int rendered_gas_ppm_ = -1;
    uint8_t rendered_hud_overlap_mask_ = 0U;
    bool rendered_lora_overlap_ = false;
    bool rendered_info_overlap_ = false;

    static constexpr uint16_t kMinorCol = bhl::color::Rgb565(22, 52, 84);
    static constexpr uint16_t kMajorCol = bhl::color::Rgb565(34, 84, 128);
    static constexpr uint16_t kAxisCol = bhl::color::Rgb565(48, 122, 165);
    static constexpr uint16_t kOriginRingCol =
        bhl::color::Rgb565(135, 225, 255);
    static constexpr uint16_t kInnerRingCol = bhl::color::Rgb565(64, 155, 215);

    static Rect MakeBox(int16_t x0, int16_t y0, int16_t x1, int16_t y1) {
        return {
            std::clamp<int16_t>(x0, 0, kScreenW),
            std::clamp<int16_t>(y0, 0, kScreenH),
            std::clamp<int16_t>(x1, 0, kScreenW),
            std::clamp<int16_t>(y1, 0, kScreenH),
        };
    }

    static void ExpandBox(Rect& r, int16_t x0, int16_t y0, int16_t x1,
                          int16_t y1) {
        r.x0 = std::max<int16_t>(0, std::min(r.x0, x0));
        r.y0 = std::max<int16_t>(0, std::min(r.y0, y0));
        r.x1 = std::min<int16_t>(kScreenW, std::max(r.x1, x1));
        r.y1 = std::min<int16_t>(kScreenH, std::max(r.y1, y1));
    }

    void SetStatusText(const char* status, uint16_t color) {
        std::snprintf(status_text_.data(), status_text_.size(), "%s",
                      (status != nullptr) ? status : "");
        status_color_ = color;
    }

    void SetLoraStatusText(const char* text, uint16_t color) {
        std::snprintf(lora_text_.data(), lora_text_.size(), "%s",
                      (text != nullptr) ? text : "");
        lora_color_ = color;
    }

    void EnsureScaleCache(float scale) {
        if (scale == cached_scale_) {
            return;
        }
        cached_scale_ = scale;

        const float kMajorStep = ChooseMajorGridStep(scale);
        const float kMinorStep = 0.5F * kMajorStep;
        const float kMinorPx = kMinorStep * scale;
        const float kMinorVis =
            std::clamp((kMinorPx - 14.0F) / 22.0F, 0.0F, 1.0F);
        minor_alpha_ = static_cast<uint8_t>(std::lround(kMinorVis * 145.0F));

        h_line_type_.fill(0U);
        const int32_t kVMin = static_cast<int32_t>(std::ceil(
            (kMapCenterY - static_cast<float>(kScreenH - 1)) / kMinorPx));
        const int32_t kVMax =
            static_cast<int32_t>(std::floor(kMapCenterY / kMinorPx));
        for (int32_t v = kVMin; v <= kVMax; ++v) {
            const int16_t kY = static_cast<int16_t>(
                std::lround(kMapCenterY - static_cast<float>(v) * kMinorPx));
            if (kY < 0 || kY >= kScreenH) {
                continue;
            }
            uint8_t t = 1U;
            if (v == 0) {
                t = 3U;
            } else if ((v & 1) == 0) {
                t = 2U;
            } else if (minor_alpha_ <= 12U) {
                continue;
            }
            const size_t kIdx = static_cast<size_t>(kY);
            if (t > h_line_type_[kIdx]) {
                h_line_type_[kIdx] = t;
            }
        }

        for (int16_t y = 0; y < kScreenH; ++y) {
            const size_t kIdx = static_cast<size_t>(y);
            const uint16_t kBg = bg_row_col_[kIdx];
            switch (h_line_type_[kIdx]) {
                case 3U:
                    row_base_col_[kIdx] = kAxisCol;
                    break;
                case 2U:
                    row_base_col_[kIdx] = kMajorCol;
                    break;
                case 1U:
                    row_base_col_[kIdx] =
                        BlendRgb565(kBg, kMinorCol, minor_alpha_);
                    break;
                default:
                    row_base_col_[kIdx] = kBg;
                    break;
            }
        }

        vline_count_ = 0U;
        const int32_t kUMin =
            static_cast<int32_t>(std::ceil((-kMapCenterX) / kMinorPx));
        const int32_t kUMax = static_cast<int32_t>(std::floor(
            (static_cast<float>(kScreenW - 1) - kMapCenterX) / kMinorPx));
        for (int32_t u = kUMin; u <= kUMax && vline_count_ < kMaxVLines; ++u) {
            const int16_t kX = static_cast<int16_t>(
                std::lround(kMapCenterX + static_cast<float>(u) * kMinorPx));
            if (kX < 0 || kX >= kScreenW) {
                continue;
            }
            uint8_t t = 1U;
            if (u == 0) {
                t = 3U;
            } else if ((u & 1) == 0) {
                t = 2U;
            } else if (minor_alpha_ <= 12U) {
                continue;
            }
            vlines_[vline_count_++] = {kX, t};
        }

        outer_r_px_ = static_cast<int32_t>(std::lround(kOriginRadiusM * scale));
        inner_r_px_ = static_cast<int32_t>(std::lround(kInnerRingM * scale));
        show_inner_ring_ = (kInnerRingM * scale >= 6.0F);

        for (size_t i = 0U; i < trail_count_; ++i) {
            float sx = 0.0F;
            float sy = 0.0F;
            WorldToScreen(trail_[i].x, trail_[i].y, scale, sx, sy);
            trail_screen_[i] = {
                static_cast<int16_t>(std::lround(sx)),
                static_cast<int16_t>(std::lround(sy)),
            };
        }
        RebuildTrailMask();
    }

    template <typename ImuStepFn>
    void RenderAll(bhl::Display& tft, const EnvMetrics& env,
                   const bhl::Vec2f& pos_m, bhl::TiltZone zone, float extent_m,
                   ImuStepFn&& imu_step) {
        last_env_ = env;
        last_pos_ = pos_m;
        last_zone_ = zone;
        last_extent_ = extent_m;

        EnsureScaleCache(current_scale_);

        for (int16_t y = 0; y < kScreenH;
             y = static_cast<int16_t>(y + kStripH)) {
            RenderRectRegion(tft, 0, y, kScreenW, kStripH, env, pos_m, zone,
                             extent_m);
            imu_step();
        }
        tft.Flush();

        float dot_sx_f = 0.0F;
        float dot_sy_f = 0.0F;
        WorldToScreen(pos_m.x, pos_m.y, current_scale_, dot_sx_f, dot_sy_f);
        rendered_scale_ = current_scale_;
        rendered_dot_sx_fp_ =
            static_cast<int32_t>(std::lround(dot_sx_f * 16.0F));
        rendered_dot_sy_fp_ =
            static_cast<int32_t>(std::lround(dot_sy_f * 16.0F));
        rendered_dot_r_ = (current_scale_ > 24.0F) ? 5 : 4;
        rendered_dot_color_ = ComputeDotColor();
        rendered_dist_dm_ = static_cast<int32_t>(
            std::lround(std::hypot(pos_m.x, pos_m.y) * 10.0F));
        rendered_gas_ppm_ = env.gas_ppm;
        rendered_hud_overlap_mask_ =
            ComputeTopHudOverlapMask(dot_sx_f, dot_sy_f, rendered_dot_r_);
        rendered_lora_overlap_ = RectOverlapsCircle(
            kLoraX, kLoraY, kLoraW, kLoraH, dot_sx_f, dot_sy_f,
            static_cast<float>(rendered_dot_r_ + 7));
        rendered_info_overlap_ = RectOverlapsCircle(
            kInfoX, kInfoY, kInfoW, kInfoH, dot_sx_f, dot_sy_f,
            static_cast<float>(rendered_dot_r_ + 7));
        rendered_danger_active_ = danger_active_;
        danger_dirty_ = false;
    }

    static uint16_t ComputeDotColor() { return bhl::color::kCyan; }

    static void WorldToScreen(float wx, float wy, float scale, float& sx,
                              float& sy) {
        sx = kMapCenterX + wx * scale;
        sy = kMapCenterY - wy * scale;
    }

    static float ComputeStepOutScale(const bhl::Vec2f& pos_m,
                                     float current_scale) {
        const float kAbsX = std::fabs(pos_m.x);
        const bool kNearEdge = (kAbsX * current_scale > 136.0F) ||
                               (pos_m.y * current_scale > 84.0F) ||
                               (-pos_m.y * current_scale > 88.0F);
        if (!kNearEdge) {
            return current_scale;
        }
        float fit = current_scale * 0.72F;
        if (kAbsX > 0.05F) {
            fit = std::min(fit, 110.0F / kAbsX);
        }
        if (pos_m.y > 0.05F) {
            fit = std::min(fit, 68.0F / pos_m.y);
        } else if (pos_m.y < -0.05F) {
            fit = std::min(fit, 70.0F / (-pos_m.y));
        }
        return std::clamp(fit, kMinZoomPxPerM, current_scale);
    }

    static float ChooseMajorGridStep(float scale) {
        static constexpr std::array<float, 6> kSteps = {
            0.5F, 1.0F, 2.0F, 5.0F, 10.0F, 20.0F,
        };
        for (const float kStep : kSteps) {
            if (kStep * scale >= 36.0F) {
                return kStep;
            }
        }
        return kSteps.back();
    }

    void SetTrailBit(int16_t x, int16_t y) {
        if (x < 0 || x >= kScreenW || y < 0 || y >= kScreenH) {
            return;
        }
        trail_bits_[static_cast<size_t>(y) * kTrailWordsPerRow +
                    static_cast<size_t>(x >> 5)] |=
            (uint32_t{1U} << (static_cast<uint32_t>(x) & 31U));
    }

    void RasterizeTrailSegmentToMask(const ScreenPt& p0, const ScreenPt& p1) {
        int16_t x0 = p0.x;
        int16_t y0 = p0.y;
        const int16_t kX1 = p1.x;
        const int16_t kY1 = p1.y;
        const int32_t kDx = std::abs(kX1 - x0);
        const int32_t kSx = (x0 < kX1) ? 1 : -1;
        const int32_t kDy = -std::abs(kY1 - y0);
        const int32_t kSy = (y0 < kY1) ? 1 : -1;
        int32_t err = kDx + kDy;

        while (true) {
            SetTrailBit(x0, y0);
            SetTrailBit(static_cast<int16_t>(x0 + 1), y0);
            SetTrailBit(x0, static_cast<int16_t>(y0 + 1));
            SetTrailBit(static_cast<int16_t>(x0 + 1),
                        static_cast<int16_t>(y0 + 1));
            if (x0 == kX1 && y0 == kY1) {
                break;
            }
            const int32_t kE2 = 2 * err;
            if (kE2 >= kDy) {
                err += kDy;
                x0 = static_cast<int16_t>(x0 + kSx);
            }
            if (kE2 <= kDx) {
                err += kDx;
                y0 = static_cast<int16_t>(y0 + kSy);
            }
        }
    }

    void RebuildTrailMask() {
        trail_bits_.fill(0U);
        if (trail_count_ == 0U) {
            return;
        }
        if (trail_count_ == 1U) {
            RasterizeTrailSegmentToMask(trail_screen_[0], trail_screen_[0]);
            return;
        }
        for (size_t i = 0U; i + 1U < trail_count_; ++i) {
            RasterizeTrailSegmentToMask(trail_screen_[i],
                                        trail_screen_[i + 1U]);
        }
    }

    void CompactTrailInPlace() {
        // Keep origin (0) and every second point so the full trace from start
        // to present stays visible forever without dropping history.
        size_t dst = 0U;
        for (size_t src = 0U; src < trail_count_; src += 2U) {
            trail_[dst] = trail_[src];
            trail_screen_[dst] = trail_screen_[src];
            ++dst;
        }
        if (((trail_count_ - 1U) & 1U) != 0U && dst < kMaxTrailPoints) {
            trail_[dst] = trail_[trail_count_ - 1U];
            trail_screen_[dst] = trail_screen_[trail_count_ - 1U];
            ++dst;
        }
        trail_count_ = dst;
        RebuildTrailMask();
    }

    bool RecordTrailPoint(const bhl::Vec2f& pos_m) {
        const float kMinStepM = std::max(0.025F, 2.0F / current_scale_);
        if (trail_count_ > 0U) {
            const bhl::Vec2f& kLast = trail_[trail_count_ - 1U];
            const float kDx = pos_m.x - kLast.x;
            const float kDy = pos_m.y - kLast.y;
            if ((kDx * kDx + kDy * kDy) < (kMinStepM * kMinStepM)) {
                return false;
            }
        }
        if (trail_count_ >= kMaxTrailPoints) {
            CompactTrailInPlace();
        }
        float sx = 0.0F;
        float sy = 0.0F;
        WorldToScreen(pos_m.x, pos_m.y, current_scale_, sx, sy);
        const ScreenPt kSpt{
            static_cast<int16_t>(std::lround(sx)),
            static_cast<int16_t>(std::lround(sy)),
        };
        trail_[trail_count_] = pos_m;
        trail_screen_[trail_count_] = kSpt;
        ++trail_count_;
        if (trail_count_ == 1U) {
            RasterizeTrailSegmentToMask(kSpt, kSpt);
        } else {
            RasterizeTrailSegmentToMask(trail_screen_[trail_count_ - 2U], kSpt);
        }
        return true;
    }

    uint8_t ComputeTopHudOverlapMask(float dot_sx, float dot_sy,
                                     int16_t dot_r) const {
        const float kR = static_cast<float>(dot_r + 7);
        uint8_t mask = 0U;
        if (RectOverlapsCircle(kStatusX, kBarY, kStatusW, kBarH, dot_sx, dot_sy,
                               kR)) {
            mask |= 0x01U;
        }
        for (size_t i = 0U; i < 5U; ++i) {
            const int16_t kX = static_cast<int16_t>(
                kEnvStartX + static_cast<int16_t>(i) * (kEnvColW + kEnvColGap));
            if (RectOverlapsCircle(kX, kBarY, kEnvColW, kBarH, dot_sx, dot_sy,
                                   kR)) {
                mask |= static_cast<uint8_t>(1U << (i + 1U));
            }
        }
        return mask;
    }

    void RenderRectRegion(bhl::Display& tft, int16_t rx, int16_t ry, int16_t rw,
                          int16_t rh, const EnvMetrics& env,
                          const bhl::Vec2f& pos_m, bhl::TiltZone zone,
                          float extent_m) {
        (void)zone;
        (void)extent_m;
        const int16_t kX0 = std::max<int16_t>(0, rx);
        const int16_t kY0 = std::max<int16_t>(0, ry);
        const int16_t kX1 =
            std::min<int16_t>(kScreenW, static_cast<int16_t>(rx + rw));
        const int16_t kY1 =
            std::min<int16_t>(kScreenH, static_cast<int16_t>(ry + rh));
        if (kX0 >= kX1 || kY0 >= kY1) {
            return;
        }
        const int16_t kW = static_cast<int16_t>(kX1 - kX0);
        const int16_t kH = static_cast<int16_t>(kY1 - kY0);
        const size_t kTotal = static_cast<size_t>(kW) * static_cast<size_t>(kH);
        if (kTotal > kBufPixels) {
            const int16_t kMaxChunkH =
                std::max<int16_t>(1, static_cast<int16_t>(kBufPixels / kW));
            for (int16_t y = kY0; y < kY1;
                 y = static_cast<int16_t>(y + kMaxChunkH)) {
                const int16_t kChunkH = std::min<int16_t>(
                    kMaxChunkH, static_cast<int16_t>(kY1 - y));
                RenderRectRegion(tft, kX0, y, kW, kChunkH, env, pos_m, zone,
                                 extent_m);
            }
            return;
        }

        EnsureScaleCache(current_scale_);

        float dot_sx_f = 0.0F;
        float dot_sy_f = 0.0F;
        WorldToScreen(pos_m.x, pos_m.y, current_scale_, dot_sx_f, dot_sy_f);
        const int32_t kDotSxFp =
            static_cast<int32_t>(std::lround(dot_sx_f * 16.0F));
        const int32_t kDotSyFp =
            static_cast<int32_t>(std::lround(dot_sy_f * 16.0F));
        const int16_t kDotR = (current_scale_ > 24.0F) ? 5 : 4;
        const uint16_t kDotColor = ComputeDotColor();

        uint16_t* buf = strip_buf_[active_buf_].data();
        DrawGridRect(kX0, kY0, kW, kH, buf);
        DrawTrailRect(kX0, kY0, kW, kH, buf,
                      static_cast<int16_t>((kDotSxFp + 8) >> 4),
                      static_cast<int16_t>((kDotSyFp + 8) >> 4));
        DrawDotRect(kX0, kY0, kW, kH, buf, kDotSxFp, kDotSyFp, kDotR,
                    kDotColor);
        DrawRingsRect(kX0, kY0, kW, kH, buf);
        DrawHudRect(kX0, kY0, kW, kH, buf, env, pos_m, dot_sx_f, dot_sy_f,
                    kDotR);

        tft.DrawBitmapAsync(kX0, kY0, kW, kH, buf);
        active_buf_ ^= 1U;
    }

    void DrawGridRect(int16_t rx, int16_t ry, int16_t rw, int16_t rh,
                      uint16_t* buf) const {
        const int16_t kRx1 = static_cast<int16_t>(rx + rw);
        for (int16_t ly = 0; ly < rh; ++ly) {
            const int16_t kY = static_cast<int16_t>(ry + ly);
            const size_t kYIdx = static_cast<size_t>(kY);
            const uint16_t kRowCol = row_base_col_[kYIdx];
            const uint8_t kHType = h_line_type_[kYIdx];
            uint16_t* row = buf + static_cast<size_t>(ly) * rw;

            std::fill_n(row, rw, kRowCol);

            const uint16_t kVMinorCol =
                (minor_alpha_ > 12U)
                    ? BlendRgb565(bg_row_col_[kYIdx], kMinorCol, minor_alpha_)
                    : bg_row_col_[kYIdx];
            for (size_t i = 0U; i < vline_count_; ++i) {
                const VLine& kV = vlines_[i];
                if (kV.x < rx) {
                    continue;
                }
                if (kV.x >= kRx1) {
                    break;
                }
                if (kV.type > kHType) {
                    uint16_t col = kVMinorCol;
                    if (kV.type == 3U) {
                        col = kAxisCol;
                    } else if (kV.type == 2U) {
                        col = kMajorCol;
                    }
                    row[kV.x - rx] = col;
                }
            }
        }
    }

    void DrawSingleRingRect(int16_t rx, int16_t ry, int16_t rw, int16_t rh,
                            uint16_t* buf, int32_t radius_px, uint16_t color,
                            uint8_t alpha, bool thick) const {
        if (radius_px <= 1) {
            return;
        }
        const int16_t kRx1 = static_cast<int16_t>(rx + rw - 1);
        const int32_t kROut = radius_px + 1;
        const int32_t kRIn = std::max<int32_t>(0, radius_px - 1);
        const int32_t kROut2 = kROut * kROut;
        const int32_t kRIn2 = kRIn * kRIn;

        const int32_t kQ2Lo = std::max<int32_t>(0, 2 * radius_px - 1);
        const int32_t kQ2Hi = 2 * radius_px + (thick ? 2 : 1);
        const int32_t kMin4D2 = kQ2Lo * kQ2Lo;
        const int32_t kMax4D2 = kQ2Hi * kQ2Hi;

        const int16_t kYStart =
            std::max<int16_t>(ry, static_cast<int16_t>(kCenterYi - kROut));
        const int16_t kYEnd =
            std::min<int16_t>(static_cast<int16_t>(ry + rh - 1),
                              static_cast<int16_t>(kCenterYi + kROut));

        for (int16_t y = kYStart; y <= kYEnd; ++y) {
            const int32_t kDy = y - kCenterYi;
            const int32_t kDy2 = kDy * kDy;
            const int32_t kXOut = static_cast<int32_t>(
                IntSqrt(static_cast<uint32_t>(kROut2 - kDy2)));
            const int32_t kXIn = (std::abs(kDy) < kRIn)
                                     ? static_cast<int32_t>(IntSqrt(
                                           static_cast<uint32_t>(kRIn2 - kDy2)))
                                     : 0;

            uint16_t* row = buf + static_cast<size_t>(y - ry) * rw;
            auto draw_span = [&](int32_t sx0, int32_t sx1) {
                const int16_t kLo =
                    std::max<int16_t>(rx, static_cast<int16_t>(sx0));
                const int16_t kHi =
                    std::min<int16_t>(kRx1, static_cast<int16_t>(sx1));
                for (int16_t x = kLo; x <= kHi; ++x) {
                    const int32_t kDx = x - kCenterXi;
                    const int32_t k4D2 = 4 * (kDx * kDx + kDy2);
                    if (k4D2 >= kMin4D2 && k4D2 <= kMax4D2) {
                        row[x - rx] =
                            (alpha == 255U)
                                ? color
                                : BlendRgb565(row[x - rx], color, alpha);
                    }
                }
            };

            draw_span(kCenterXi - kXOut, kCenterXi - kXIn);
            draw_span(kCenterXi + std::max<int32_t>(1, kXIn),
                      kCenterXi + kXOut);
        }
    }

    void DrawRingsRect(int16_t rx, int16_t ry, int16_t rw, int16_t rh,
                       uint16_t* buf) const {
        if (show_inner_ring_) {
            DrawSingleRingRect(rx, ry, rw, rh, buf, inner_r_px_, kInnerRingCol,
                               165U, false);
        }
        DrawSingleRingRect(rx, ry, rw, rh, buf,
                           std::max<int32_t>(6, outer_r_px_), kOriginRingCol,
                           225U, true);
    }

    static void PlotRectPixelAlpha(int16_t rx, int16_t ry, int16_t rw,
                                   int16_t rh, uint16_t* buf, int16_t x,
                                   int16_t y, uint16_t color, uint8_t alpha) {
        if (x < rx || x >= rx + rw || y < ry || y >= ry + rh) {
            return;
        }
        const size_t kIdx =
            static_cast<size_t>(y - ry) * rw + static_cast<size_t>(x - rx);
        buf[kIdx] = BlendRgb565(buf[kIdx], color, alpha);
    }

    static void PlotRectPixel(int16_t rx, int16_t ry, int16_t rw, int16_t rh,
                              uint16_t* buf, int16_t x, int16_t y,
                              uint16_t color) {
        if (x < rx || x >= rx + rw || y < ry || y >= ry + rh) {
            return;
        }
        const size_t kIdx =
            static_cast<size_t>(y - ry) * rw + static_cast<size_t>(x - rx);
        buf[kIdx] = color;
    }

    void DrawTrailRect(int16_t rx, int16_t ry, int16_t rw, int16_t rh,
                       uint16_t* buf, int16_t dot_sx, int16_t dot_sy) const {
        if (trail_count_ == 0U) {
            return;
        }
        static constexpr uint16_t kTrailCol = bhl::color::Rgb565(64, 245, 150);

        const int16_t kWordStart = static_cast<int16_t>(rx >> 5);
        const int16_t kWordEnd = static_cast<int16_t>((rx + rw - 1) >> 5);
        for (int16_t ly = 0; ly < rh; ++ly) {
            const int16_t kY = static_cast<int16_t>(ry + ly);
            const size_t kRowOff = static_cast<size_t>(kY) * kTrailWordsPerRow;
            uint16_t* row = buf + static_cast<size_t>(ly) * rw;

            for (int16_t w = kWordStart; w <= kWordEnd; ++w) {
                uint32_t bits = trail_bits_[kRowOff + static_cast<size_t>(w)];
                if (bits == 0U) {
                    continue;
                }
                const int16_t kBaseX = static_cast<int16_t>(w << 5);
                if (kBaseX < rx) {
                    bits &= (~uint32_t{0U})
                            << static_cast<unsigned>(rx - kBaseX);
                }
                if (kBaseX + 32 > rx + rw) {
                    const unsigned kKeep =
                        static_cast<unsigned>(rx + rw - kBaseX);
                    if (kKeep < 32U) {
                        bits &= (uint32_t{1U} << kKeep) - 1U;
                    }
                }
                while (bits != 0U) {
                    const int16_t kBit =
                        static_cast<int16_t>(__builtin_ctz(bits));
                    row[kBaseX + kBit - rx] = kTrailCol;
                    bits &= (bits - 1U);
                }
            }
        }

        // Draw the live segment from the last recorded trail point to the dot.
        const ScreenPt& kP0 = trail_screen_[trail_count_ - 1U];
        int16_t x0 = kP0.x;
        int16_t y0 = kP0.y;
        const int16_t kX1 = dot_sx;
        const int16_t kY1 = dot_sy;
        const int16_t kMinX = std::min(x0, kX1);
        const int16_t kMaxX = static_cast<int16_t>(std::max(x0, kX1) + 1);
        const int16_t kMinY = std::min(y0, kY1);
        const int16_t kMaxY = static_cast<int16_t>(std::max(y0, kY1) + 1);
        if (kMaxX < rx || kMinX >= rx + rw || kMaxY < ry || kMinY >= ry + rh) {
            return;
        }

        const int32_t kDx = std::abs(kX1 - x0);
        const int32_t kSx = (x0 < kX1) ? 1 : -1;
        const int32_t kDy = -std::abs(kY1 - y0);
        const int32_t kSy = (y0 < kY1) ? 1 : -1;
        int32_t err = kDx + kDy;
        while (true) {
            PlotRectPixel(rx, ry, rw, rh, buf, x0, y0, kTrailCol);
            PlotRectPixel(rx, ry, rw, rh, buf, static_cast<int16_t>(x0 + 1), y0,
                          kTrailCol);
            PlotRectPixel(rx, ry, rw, rh, buf, x0, static_cast<int16_t>(y0 + 1),
                          kTrailCol);
            PlotRectPixel(rx, ry, rw, rh, buf, static_cast<int16_t>(x0 + 1),
                          static_cast<int16_t>(y0 + 1), kTrailCol);
            if (x0 == kX1 && y0 == kY1) {
                break;
            }
            const int32_t kE2 = 2 * err;
            if (kE2 >= kDy) {
                err += kDy;
                x0 = static_cast<int16_t>(x0 + kSx);
            }
            if (kE2 <= kDx) {
                err += kDx;
                y0 = static_cast<int16_t>(y0 + kSy);
            }
        }
    }

    void DrawDotRect(int16_t rx, int16_t ry, int16_t rw, int16_t rh,
                     uint16_t* buf, int32_t dot_sx_fp, int32_t dot_sy_fp,
                     int16_t dot_r, uint16_t dot_color) const {
        const int16_t kCx = static_cast<int16_t>((dot_sx_fp + 8) >> 4);
        const int16_t kCy = static_cast<int16_t>((dot_sy_fp + 8) >> 4);
        const int16_t kRimR = static_cast<int16_t>(dot_r + 1);

        const int16_t kX0 =
            std::max<int16_t>(rx, static_cast<int16_t>(kCx - kRimR - 1));
        const int16_t kX1 =
            std::min<int16_t>(static_cast<int16_t>(rx + rw),
                              static_cast<int16_t>(kCx + kRimR + 2));
        const int16_t kY0 =
            std::max<int16_t>(ry, static_cast<int16_t>(kCy - kRimR - 1));
        const int16_t kY1 =
            std::min<int16_t>(static_cast<int16_t>(ry + rh),
                              static_cast<int16_t>(kCy + kRimR + 2));
        if (kX0 >= kX1 || kY0 >= kY1) {
            return;
        }

        // Crisp translucent position puck so underlying trail and origin rings
        // remain visible as the dot passes over them.
        const int32_t kInnerR = std::max<int32_t>(1, dot_r - 2) * 16;
        const int32_t kBodyR = static_cast<int32_t>(dot_r) * 16 - 4;
        const int32_t kRimRfp = static_cast<int32_t>(kRimR) * 16 + 4;
        const int32_t kInnerR2 = kInnerR * kInnerR;
        const int32_t kBodyR2 = kBodyR * kBodyR;
        const int32_t kRimR2 = kRimRfp * kRimRfp;
        const int32_t kRimSpan = std::max<int32_t>(1, kRimR2 - kBodyR2);
        static constexpr uint16_t kRimColor = bhl::color::Rgb565(6, 18, 32);

        for (int16_t y = kY0; y < kY1; ++y) {
            const int32_t kDy = (static_cast<int32_t>(y) << 4) - dot_sy_fp;
            const int32_t kDy2 = kDy * kDy;
            uint16_t* row = buf + static_cast<size_t>(y - ry) * rw;

            for (int16_t x = kX0; x < kX1; ++x) {
                const int32_t kDx = (static_cast<int32_t>(x) << 4) - dot_sx_fp;
                const int32_t kD2 = kDx * kDx + kDy2;
                if (kD2 <= kInnerR2) {
                    row[x - rx] = BlendRgb565(row[x - rx], dot_color, 115U);
                } else if (kD2 <= kBodyR2) {
                    row[x - rx] = dot_color;
                } else if (kD2 < kRimR2) {
                    const uint8_t kA =
                        static_cast<uint8_t>(((kRimR2 - kD2) * 220) / kRimSpan);
                    row[x - rx] = BlendRgb565(row[x - rx], kRimColor, kA);
                }
            }
        }
    }

    static bool RectOverlapsCircle(int16_t rx, int16_t ry, int16_t rw,
                                   int16_t rh, float cx, float cy,
                                   float radius) {
        const float kNearX =
            std::clamp(cx, static_cast<float>(rx), static_cast<float>(rx + rw));
        const float kNearY =
            std::clamp(cy, static_cast<float>(ry), static_cast<float>(ry + rh));
        const float kDx = cx - kNearX;
        const float kDy = cy - kNearY;
        return (kDx * kDx + kDy * kDy) <= (radius * radius);
    }

    static void DrawGlassBoxRect(int16_t rx, int16_t ry, int16_t rw, int16_t rh,
                                 uint16_t* buf, int16_t x, int16_t y, int16_t w,
                                 int16_t h, uint8_t fill_alpha,
                                 uint16_t border_color, uint8_t border_alpha,
                                 uint16_t fill_color = bhl::color::kBlack) {
        const int16_t kY0 = std::max<int16_t>(ry, y);
        const int16_t kY1 = std::min<int16_t>(static_cast<int16_t>(ry + rh),
                                              static_cast<int16_t>(y + h));
        const int16_t kX0 = std::max<int16_t>(rx, x);
        const int16_t kX1 = std::min<int16_t>(static_cast<int16_t>(rx + rw),
                                              static_cast<int16_t>(x + w));
        if (kY0 >= kY1 || kX0 >= kX1) {
            return;
        }
        for (int16_t py = kY0; py < kY1; ++py) {
            uint16_t* row = buf + static_cast<size_t>(py - ry) * rw;
            const bool kTopOrBot = (py == y) || (py == y + h - 1);
            for (int16_t px = kX0; px < kX1; ++px) {
                const bool kEdge = kTopOrBot || (px == x) || (px == x + w - 1);
                if (kEdge) {
                    row[px - rx] =
                        BlendRgb565(row[px - rx], border_color, border_alpha);
                } else if (fill_alpha > 0U) {
                    row[px - rx] =
                        BlendRgb565(row[px - rx], fill_color, fill_alpha);
                }
            }
        }
    }

    static void DrawAlphaCharRect(int16_t rx, int16_t ry, int16_t rw,
                                  int16_t rh, uint16_t* buf, int16_t x,
                                  int16_t y, char ch, uint16_t fg,
                                  uint8_t text_alpha, uint8_t shadow_alpha,
                                  uint8_t scale = 1U) {
        if (scale == 0U) {
            return;
        }
        const int16_t kCharW = static_cast<int16_t>(6 * scale);
        const int16_t kCharH = static_cast<int16_t>(7 * scale);
        if (y + kCharH + 1 <= ry || y >= ry + rh || x + kCharW + 1 <= rx ||
            x >= rx + rw) {
            return;
        }
        const uint8_t kCode = static_cast<uint8_t>(ch);
        const uint8_t kIdx = (kCode >= 0x20U && kCode <= 0x7EU)
                                 ? static_cast<uint8_t>(kCode - 0x20U)
                                 : static_cast<uint8_t>('?' - 0x20U);
        const auto& kGlyph = bhl::detail::kFont5x7[kIdx];

        if (shadow_alpha > 0U) {
            for (uint8_t col = 0U; col < 5U; ++col) {
                const uint8_t kBits = kGlyph[col];
                const int16_t kBaseX = static_cast<int16_t>(x + col * scale);
                for (uint8_t row = 0U; row < 7U; ++row) {
                    if (((kBits >> row) & 0x01U) == 0U) {
                        continue;
                    }
                    const int16_t kBaseY =
                        static_cast<int16_t>(y + row * scale);
                    for (uint8_t sy = 0U; sy < scale; ++sy) {
                        for (uint8_t sx = 0U; sx < scale; ++sx) {
                            PlotRectPixelAlpha(
                                rx, ry, rw, rh, buf,
                                static_cast<int16_t>(kBaseX + sx + 1),
                                static_cast<int16_t>(kBaseY + sy + 1),
                                bhl::color::kBlack, shadow_alpha);
                        }
                    }
                }
            }
        }

        for (uint8_t col = 0U; col < 5U; ++col) {
            const uint8_t kBits = kGlyph[col];
            const int16_t kBaseX = static_cast<int16_t>(x + col * scale);
            for (uint8_t row = 0U; row < 7U; ++row) {
                if (((kBits >> row) & 0x01U) == 0U) {
                    continue;
                }
                const int16_t kBaseY = static_cast<int16_t>(y + row * scale);
                for (uint8_t sy = 0U; sy < scale; ++sy) {
                    for (uint8_t sx = 0U; sx < scale; ++sx) {
                        PlotRectPixelAlpha(rx, ry, rw, rh, buf,
                                           static_cast<int16_t>(kBaseX + sx),
                                           static_cast<int16_t>(kBaseY + sy),
                                           fg, text_alpha);
                    }
                }
            }
        }
    }

    static void DrawAlphaTextRect(int16_t rx, int16_t ry, int16_t rw,
                                  int16_t rh, uint16_t* buf, int16_t x,
                                  int16_t y, const char* text, uint16_t fg,
                                  uint8_t text_alpha, uint8_t shadow_alpha,
                                  uint8_t scale = 1U) {
        if (text == nullptr || scale == 0U ||
            y + static_cast<int16_t>(7 * scale) + 1 <= ry || y >= ry + rh) {
            return;
        }
        const int16_t kStepX = static_cast<int16_t>(6 * scale);
        int16_t cx = x;
        while (*text != '\0') {
            DrawAlphaCharRect(rx, ry, rw, rh, buf, cx, y, *text, fg, text_alpha,
                              shadow_alpha, scale);
            cx = static_cast<int16_t>(cx + kStepX);
            ++text;
        }
    }

    static void DrawCenteredAlphaTextRect(
        int16_t rx, int16_t ry, int16_t rw, int16_t rh, uint16_t* buf,
        int16_t box_x, int16_t box_w, int16_t y, const char* text, uint16_t fg,
        uint8_t text_alpha, uint8_t shadow_alpha, uint8_t scale = 1U) {
        const int16_t kTw =
            static_cast<int16_t>(bhl::Display::TextWidth(text, scale));
        const int16_t kX = static_cast<int16_t>(box_x + ((box_w - kTw) / 2));
        DrawAlphaTextRect(rx, ry, rw, rh, buf, kX, y, text, fg, text_alpha,
                          shadow_alpha, scale);
    }

    static void DrawHudWidgetRect(int16_t rx, int16_t ry, int16_t rw,
                                  int16_t rh, uint16_t* buf, int16_t x,
                                  int16_t y, int16_t w, int16_t h,
                                  const char* label, const char* value,
                                  uint16_t value_col, float dot_sx,
                                  float dot_sy, int16_t dot_r) {
        if (y + h <= ry || y >= ry + rh || x + w <= rx || x >= rx + rw) {
            return;
        }
        const bool kDotOverlap = RectOverlapsCircle(
            x, y, w, h, dot_sx, dot_sy, static_cast<float>(dot_r + 7));
        const uint8_t kFillAlpha = kDotOverlap ? 18U : 72U;
        const uint8_t kBorderAlpha = kDotOverlap ? 42U : 100U;
        const uint8_t kLabelAlpha = kDotOverlap ? 74U : 185U;
        const uint8_t kValueAlpha = kDotOverlap ? 92U : 225U;
        const uint8_t kShadowAlpha = kDotOverlap ? 0U : 115U;

        static constexpr uint16_t kHudBorder = bhl::color::Rgb565(64, 128, 168);
        DrawGlassBoxRect(rx, ry, rw, rh, buf, x, y, w, h, kFillAlpha,
                         kHudBorder, kBorderAlpha);
        DrawCenteredAlphaTextRect(rx, ry, rw, rh, buf, x, w,
                                  static_cast<int16_t>(y + 4), label,
                                  bhl::color::kGray, kLabelAlpha, kShadowAlpha);
        DrawCenteredAlphaTextRect(rx, ry, rw, rh, buf, x, w,
                                  static_cast<int16_t>(y + 16), value,
                                  value_col, kValueAlpha, kShadowAlpha);
    }

    void DrawHudRect(int16_t rx, int16_t ry, int16_t rw, int16_t rh,
                     uint16_t* buf, const EnvMetrics& env,
                     const bhl::Vec2f& pos_m, float dot_sx, float dot_sy,
                     int16_t dot_r) const {
        if (ry < kBarY + kBarH && ry + rh > kBarY) {
            DrawHudWidgetRect(rx, ry, rw, rh, buf, kStatusX, kBarY, kStatusW,
                              kBarH, "IMU", status_text_.data(), status_color_,
                              dot_sx, dot_sy, dot_r);

            static constexpr std::array<const char*, 5> kLabels = {
                "TEMP", "HUM", "PRES", "CO2", "GAS",
            };
            static constexpr std::array<uint16_t, 5> kColors = {
                bhl::color::kWhite, bhl::color::kCyan,  bhl::color::kYellow,
                bhl::color::kGreen, bhl::color::kGreen,
            };

            std::array<char, 10> text_buf{};
            for (size_t i = 0U; i < kLabels.size(); ++i) {
                switch (i) {
                    case 0U:
                        std::snprintf(text_buf.data(), text_buf.size(), "%.1fC",
                                      static_cast<double>(env.temp_c));
                        break;
                    case 1U:
                        std::snprintf(text_buf.data(), text_buf.size(), "%d%%",
                                      env.humidity_pct);
                        break;
                    case 2U:
                        std::snprintf(text_buf.data(), text_buf.size(), "%d",
                                      env.pressure_hpa);
                        break;
                    case 3U:
                        std::snprintf(text_buf.data(), text_buf.size(), "%d",
                                      env.co2_ppm);
                        break;
                    default:
                        std::snprintf(text_buf.data(), text_buf.size(), "%d",
                                      env.gas_ppm);
                        break;
                }
                const int16_t kX = static_cast<int16_t>(
                    kEnvStartX +
                    static_cast<int16_t>(i) * (kEnvColW + kEnvColGap));
                uint16_t col = kColors[i];
                if (i == 4U) {
                    if (env.gas_ppm >= kGasDangerEnterPpm) {
                        col = bhl::color::kRed;
                    } else if (env.gas_ppm >= 600) {
                        col = bhl::color::kYellow;
                    }
                }
                DrawHudWidgetRect(rx, ry, rw, rh, buf, kX, kBarY, kEnvColW,
                                  kBarH, kLabels[i], text_buf.data(), col,
                                  dot_sx, dot_sy, dot_r);
            }
        }

        if (ry + rh > kLoraY && ry < kLoraY + kLoraH && rx + rw > kLoraX &&
            rx < kLoraX + kLoraW) {
            const bool kDotOverlap =
                RectOverlapsCircle(kLoraX, kLoraY, kLoraW, kLoraH, dot_sx,
                                   dot_sy, static_cast<float>(dot_r + 7));
            const uint8_t kFillAlpha = kDotOverlap ? 18U : 68U;
            const uint8_t kBorderAlpha = kDotOverlap ? 42U : 96U;
            const uint8_t kTextAlpha = kDotOverlap ? 90U : 220U;
            const uint8_t kShadowAlpha = kDotOverlap ? 0U : 110U;

            static constexpr uint16_t kHudBorder =
                bhl::color::Rgb565(64, 128, 168);
            DrawGlassBoxRect(rx, ry, rw, rh, buf, kLoraX, kLoraY, kLoraW,
                             kLoraH, kFillAlpha, kHudBorder, kBorderAlpha);
            DrawCenteredAlphaTextRect(rx, ry, rw, rh, buf, kLoraX, kLoraW,
                                      static_cast<int16_t>(kLoraY + 4),
                                      lora_text_.data(), lora_color_,
                                      kTextAlpha, kShadowAlpha);
        }

        if (ry + rh > kInfoY && ry < kInfoY + kInfoH && rx + rw > kInfoX &&
            rx < kInfoX + kInfoW) {
            const bool kDotOverlap =
                RectOverlapsCircle(kInfoX, kInfoY, kInfoW, kInfoH, dot_sx,
                                   dot_sy, static_cast<float>(dot_r + 7));
            const uint8_t kFillAlpha = kDotOverlap ? 18U : 68U;
            const uint8_t kBorderAlpha = kDotOverlap ? 42U : 96U;
            const uint8_t kTextAlpha = kDotOverlap ? 90U : 215U;
            const uint8_t kShadowAlpha = kDotOverlap ? 0U : 110U;

            static constexpr uint16_t kHudBorder =
                bhl::color::Rgb565(64, 128, 168);
            DrawGlassBoxRect(rx, ry, rw, rh, buf, kInfoX, kInfoY, kInfoW,
                             kInfoH, kFillAlpha, kHudBorder, kBorderAlpha);

            const float kDist = std::hypot(pos_m.x, pos_m.y);
            const float kZoom = current_scale_ / kMaxZoomPxPerM;
            std::array<char, 24> info_buf{};
            std::snprintf(info_buf.data(), info_buf.size(), "Z:%.2fx D:%.1fm",
                          static_cast<double>(kZoom),
                          static_cast<double>(kDist));
            DrawCenteredAlphaTextRect(rx, ry, rw, rh, buf, kInfoX, kInfoW,
                                      static_cast<int16_t>(kInfoY + 4),
                                      info_buf.data(), bhl::color::kCyan,
                                      kTextAlpha, kShadowAlpha);
        }

        if (danger_active_ && ry + rh > kAlertY && ry < kAlertY + kAlertH &&
            rx + rw > kAlertX && rx < kAlertX + kAlertW) {
            DrawGlassBoxRect(rx, ry, rw, rh, buf, kAlertX, kAlertY, kAlertW,
                             kAlertH, 205U, bhl::color::kRed, 245U,
                             bhl::color::Rgb565(100, 0, 0));
            DrawGlassBoxRect(
                rx, ry, rw, rh, buf, static_cast<int16_t>(kAlertX + 1),
                static_cast<int16_t>(kAlertY + 1),
                static_cast<int16_t>(kAlertW - 2),
                static_cast<int16_t>(kAlertH - 2), 0U, bhl::color::kRed, 210U);
            DrawCenteredAlphaTextRect(rx, ry, rw, rh, buf, kAlertX, kAlertW,
                                      static_cast<int16_t>(kAlertY + 8),
                                      danger_text_.data(), bhl::color::kWhite,
                                      255U, 200U, 2U);
        }
    }
};

Map2DHud g_hud;

void ScanDefaultBusDiag(int& sda_idle, int& scl_idle, int& found_addr) {
    gpio_init(PICO_DEFAULT_I2C_SDA_PIN);
    gpio_init(PICO_DEFAULT_I2C_SCL_PIN);
    gpio_set_dir(PICO_DEFAULT_I2C_SDA_PIN, GPIO_IN);
    gpio_set_dir(PICO_DEFAULT_I2C_SCL_PIN, GPIO_IN);
    gpio_pull_up(PICO_DEFAULT_I2C_SDA_PIN);
    gpio_pull_up(PICO_DEFAULT_I2C_SCL_PIN);
    sleep_us(20U);
    sda_idle = gpio_get(PICO_DEFAULT_I2C_SDA_PIN) ? 1 : 0;
    scl_idle = gpio_get(PICO_DEFAULT_I2C_SCL_PIN) ? 1 : 0;

    found_addr = -1;
    if (sda_idle != 0 && scl_idle != 0) {
        i2c_init(i2c0, 100000U);
        gpio_set_function(PICO_DEFAULT_I2C_SDA_PIN, GPIO_FUNC_I2C);
        gpio_set_function(PICO_DEFAULT_I2C_SCL_PIN, GPIO_FUNC_I2C);
        gpio_pull_up(PICO_DEFAULT_I2C_SDA_PIN);
        gpio_pull_up(PICO_DEFAULT_I2C_SCL_PIN);

        for (uint8_t addr = 0x08U; addr <= 0x77U; ++addr) {
            uint8_t rx = 0U;
            if (i2c_read_timeout_us(i2c0, addr, &rx, 1U, false, 400U) == 1) {
                found_addr = static_cast<int>(addr);
                break;
            }
        }
        i2c_deinit(i2c0);
    }
    gpio_deinit(PICO_DEFAULT_I2C_SDA_PIN);
    gpio_deinit(PICO_DEFAULT_I2C_SCL_PIN);
}

void EmitStatus(const char* status) {
    if (stdio_usb_connected()) {
        std::printf("#STATUS,%s\n", status);
    }
}

void SetBoardLed(bool cyw43_ok, bool on) {
    if (cyw43_ok) {
        cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, on ? 1 : 0);
    }
}

bhl::Mpu6050GyroConfig MakeHighRateGyroConfig() {
    bhl::Mpu6050GyroConfig cfg = bhl::Mpu6050GyroConfig::Default();
    // 1000 / (1 + 1) = 500 Hz gyro ODR with 44 Hz DLPF for ultra-low latency.
    cfg.sample_rate_div = 1U;
    return cfg;
}

bool TryProbeAndInitSensor(bhl::Mpu6050GyroOrientation& tracker,
                           I2cCandidate& active_bus, const char*& default_err) {
    const bhl::Mpu6050GyroConfig kCfg = MakeHighRateGyroConfig();
    default_err = "unknown";
    for (size_t i = 0U; i < kI2cCandidates.size(); ++i) {
        const I2cCandidate kCand = kI2cCandidates[i];
        bhl::PicoI2cConfig bus_cfg = bhl::PicoI2cConfig::Default();
        bus_cfg.i2c = kCand.bus;
        bus_cfg.sda_pin = kCand.sda;
        bus_cfg.scl_pin = kCand.scl;
        bus_cfg.baudrate_hz = kCand.baudrate_hz;
        bus_cfg.timeout_us = 3'000U;
        tracker.Sensor().SetHal(bhl::PicoI2cHal(bus_cfg));

        if (tracker.ProbeAndInit(kCfg)) {
            active_bus = kCand;
            return true;
        }
        if (i == 0U) {
            default_err = tracker.Sensor().LastInitStatusStr();
        }
        tracker.Sensor().Deinit();
    }
    return false;
}

void EmitSearchingDiag(const char* default_err) {
    if (!stdio_usb_connected()) {
        return;
    }
    int sda_idle = -1;
    int scl_idle = -1;
    int found_addr = -1;
    ScanDefaultBusDiag(sda_idle, scl_idle, found_addr);
    if (found_addr >= 0) {
        std::printf(
            "#STATUS,SEARCHING (GP4/GP5: %s sda=%d scl=%d scan=0x%02X)\n",
            default_err, sda_idle, scl_idle, found_addr);
    } else {
        std::printf("#STATUS,SEARCHING (GP4/GP5: %s sda=%d scl=%d scan=none)\n",
                    default_err, sda_idle, scl_idle);
    }
    std::fflush(stdout);
}

const char* SignalTypeShortName(bhl::SignalType type) {
    switch (type) {
        case bhl::SignalType::kSosManual:
            return "MANUAL";
        case bhl::SignalType::kSosKinetic:
            return "KINETIC";
        case bhl::SignalType::kSosGas:
            return "GAS";
        case bhl::SignalType::kUnknown:
        default:
            return "UNKNOWN";
    }
}

const char* LoraInitStatusToString(bhl::LoRa::InitStatus status) {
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

int16_t ComputeBoardDeviceId() {
    pico_unique_board_id_t uid{};
    pico_get_unique_board_id(&uid);
    uint32_t hash = 2166136261UL;
    for (const uint8_t kByte : uid.id) {
        hash ^= kByte;
        hash *= 16777619UL;
    }
    return static_cast<int16_t>(1000U + (hash % 9000U));
}

class LoraLink {
  public:
    static constexpr uint32_t kAutoTxPeriodMs = 3000U;
    static constexpr uint32_t kInitRetryMinMs = 2000U;
    static constexpr uint32_t kInitRetryMaxMs = 10000U;
    static constexpr uint32_t kTxTimeoutMs = 2000U;

    bool IsReady() const { return ready_; }
    bool IsTxInFlight() const { return tx_in_flight_; }

    bool InitOrRetry(absolute_time_t now, bhl::Display& tft, bool tft_ok,
                     bool force = false) {
        if (ready_) {
            return true;
        }
        if (!force && absolute_time_diff_us(last_init_attempt_, now) <
                          static_cast<int64_t>(init_retry_delay_ms_) * 1000) {
            return false;
        }
        last_init_attempt_ = now;
        device_id_ = ComputeBoardDeviceId();

        const bhl::LoRaConfig kRfCfg = bhl::LoRaConfig::Default();
        if (!lora_.Init(kRfCfg)) {
            const auto kErrStatus = lora_.LastInitStatus();
            const uint8_t kChipVer = lora_.ChipVersion();
            if (!init_err_logged_ || kErrStatus != last_err_status_ ||
                kChipVer != last_err_chip_ver_) {
                init_err_logged_ = true;
                last_err_status_ = kErrStatus;
                last_err_chip_ver_ = kChipVer;
                if (stdio_usb_connected()) {
                    std::printf(
                        "[LORA INIT ERR] status=%s chip_ver=0x%02X "
                        "(expected 0x12). Check SPI0 GP16..GP21.\n",
                        LoraInitStatusToString(kErrStatus), kChipVer);
                }
            }
            init_retry_delay_ms_ =
                std::min(init_retry_delay_ms_ * 2U, kInitRetryMaxMs);
            if (tft_ok) {
                std::array<char, 32> msg{};
                std::snprintf(msg.data(), msg.size(), "LORA:ERR 0x%02X",
                              kChipVer);
                g_hud.SetLoraStatus(tft, msg.data(), bhl::color::kRed);
            }
            return false;
        }

        (void)lora_.EnableDio0Irq();
        (void)lora_.StartReceive(true);
        ready_ = true;
        init_err_logged_ = false;
        init_retry_delay_ms_ = kInitRetryMinMs;
        tx_in_flight_ = false;
        prev_crc_errors_ = lora_.CrcErrorCount();
        last_auto_tx_ = now;

        if (tft_ok) {
            UpdateIdleHud(tft);
        }
        if (stdio_usb_connected()) {
            PrintBanner();
        }
        return true;
    }

    bool StartRxMode(absolute_time_t now, bhl::Display& tft, bool tft_ok) {
        if (!ready_ && !InitOrRetry(now, tft, tft_ok, true)) {
            return false;
        }
        auto_tx_ = false;
        if (tx_in_flight_) {
            if (stdio_usb_connected()) {
                std::printf(
                    "[LORA RX] Active TX finishing, will enter RX...\n");
                std::fflush(stdout);
            }
            return true;
        }
        if (!lora_.StartReceive(true)) {
            if (stdio_usb_connected()) {
                std::printf("[LORA RX ERR] failed starting continuous RX\n");
                std::fflush(stdout);
            }
            if (tft_ok) {
                g_hud.SetLoraStatus(tft, "LORA:RX_ERR", bhl::color::kRed);
            }
            return false;
        }
        if (tft_ok) {
            UpdateIdleHud(tft);
        }
        if (stdio_usb_connected()) {
            int16_t rssi = 0;
            const bool kRssiOk = lora_.ReadCurrentRssiDbm(rssi);
            std::printf(
                "[LORA RX] Listening on %lu Hz (node_id=%d, tx=%lu, rx=%lu, "
                "crc_err=%lu, rssi=",
                static_cast<unsigned long>(lora_.Config().frequency_hz),
                static_cast<int>(device_id_),
                static_cast<unsigned long>(lora_.TxCount()),
                static_cast<unsigned long>(lora_.RxCount()),
                static_cast<unsigned long>(lora_.CrcErrorCount()));
            if (kRssiOk) {
                std::printf("%d dBm) - waiting for packets...\n",
                            static_cast<int>(rssi));
            } else {
                std::printf("ERR) - waiting for packets...\n");
            }
            std::fflush(stdout);
        }
        return true;
    }

    bool SendTestPacket(absolute_time_t now, bhl::Display& tft, bool tft_ok) {
        if (!ready_ && !InitOrRetry(now, tft, tft_ok, true)) {
            return false;
        }
        return SendSos(bhl::SignalType::kSosManual, now, tft, tft_ok);
    }

    bool SendSos(bhl::SignalType type, absolute_time_t now, bhl::Display& tft,
                 bool tft_ok) {
        if (!ready_ && !InitOrRetry(now, tft, tft_ok, true)) {
            return false;
        }
        if (tx_in_flight_) {
            if (stdio_usb_connected()) {
                std::printf("[LORA TX SKIP] tx_busy\n");
                std::fflush(stdout);
            }
            return false;
        }
        const bhl::SosPacket kPkt{type, device_id_};
        if (!lora_.StartSendSosAsync(kPkt)) {
            if (stdio_usb_connected()) {
                std::printf("[LORA TX ERR] failed starting %s\n",
                            bhl::SignalTypeToString(type));
                std::fflush(stdout);
            }
            (void)lora_.StartReceive(true);
            return false;
        }

        tx_in_flight_ = true;
        pending_tx_pkt_ = kPkt;
        tx_started_at_ = now;
        last_auto_tx_ = now;
        if (tft_ok) {
            std::array<char, 32> msg{};
            std::snprintf(msg.data(), msg.size(), "TX:%s",
                          bhl::SignalTypeToString(type));
            g_hud.SetLoraStatus(tft, msg.data(), bhl::color::kYellow);
        }
        return true;
    }

    void ToggleAutoTx(absolute_time_t now) {
        auto_tx_ = !auto_tx_;
        last_auto_tx_ = now;
        if (stdio_usb_connected()) {
            std::printf("[LORA CFG] auto_tx=%s\n", auto_tx_ ? "ON" : "OFF");
            std::fflush(stdout);
        }
    }

    void Poll(absolute_time_t now, bhl::Display& tft, bool tft_ok,
              bool cyw43_ok) {
        if (!ready_) {
            (void)InitOrRetry(now, tft, tft_ok, false);
            return;
        }

        if (tx_in_flight_) {
            bool done = false;
            const bool kPollOk = lora_.PollTxDone(&done);
            if (kPollOk && done) {
                tx_in_flight_ = false;
                (void)lora_.StartReceive(true);
                const auto kBytes = pending_tx_pkt_.Encode();
                if (stdio_usb_connected()) {
                    std::printf(
                        "[LORA TX #%lu] %s id=%d bytes=[%02X %02X %02X]\n",
                        static_cast<unsigned long>(lora_.TxCount()),
                        bhl::SignalTypeToString(pending_tx_pkt_.signal_type),
                        static_cast<int>(pending_tx_pkt_.device_id), kBytes[0],
                        kBytes[1], kBytes[2]);
                    std::fflush(stdout);
                }
                if (tft_ok) {
                    UpdateIdleHud(tft);
                }
                return;
            }
            if (!kPollOk || absolute_time_diff_us(tx_started_at_, now) >=
                                static_cast<int64_t>(kTxTimeoutMs) * 1000) {
                tx_in_flight_ = false;
                (void)lora_.Standby();
                (void)lora_.StartReceive(true);
                if (stdio_usb_connected()) {
                    std::printf(
                        "[LORA TX TIMEOUT] %s\n",
                        bhl::SignalTypeToString(pending_tx_pkt_.signal_type));
                    std::fflush(stdout);
                }
                if (tft_ok) {
                    g_hud.SetLoraStatus(tft, "LORA:TX_TO", bhl::color::kRed);
                }
            }
            return;
        }

        if (lora_.HasPendingDio0Irq() || lora_.IsRxReady()) {
            std::array<uint8_t, bhl::LoRa::kMaxPayloadBytes> rx_buf{};
            size_t rx_len = 0U;
            bhl::RxMetadata meta{};
            if (lora_.ReadPacket(rx_buf.data(), rx_buf.size(), rx_len, &meta)) {
                SetBoardLed(cyw43_ok, true);
                HandleRxPacket(now, rx_buf.data(), rx_len, meta, tft, tft_ok);
                SetBoardLed(cyw43_ok, false);
            } else if (lora_.CrcErrorCount() != prev_crc_errors_) {
                prev_crc_errors_ = lora_.CrcErrorCount();
                if (stdio_usb_connected()) {
                    std::printf("[LORA RX CRC_ERR] count=%lu\n",
                                static_cast<unsigned long>(prev_crc_errors_));
                    std::fflush(stdout);
                }
                if (tft_ok) {
                    std::array<char, 32> msg{};
                    std::snprintf(msg.data(), msg.size(), "LORA:CRC_ERR %lu",
                                  static_cast<unsigned long>(prev_crc_errors_));
                    g_hud.SetLoraStatus(tft, msg.data(), bhl::color::kRed);
                }
            }
        }

        if (auto_tx_ && absolute_time_diff_us(last_auto_tx_, now) >=
                            static_cast<int64_t>(kAutoTxPeriodMs) * 1000) {
            static constexpr std::array<bhl::SignalType, 3> kCycleTypes = {
                bhl::SignalType::kSosManual,
                bhl::SignalType::kSosKinetic,
                bhl::SignalType::kSosGas,
            };
            (void)SendSos(kCycleTypes[auto_tx_idx_], now, tft, tft_ok);
            auto_tx_idx_ =
                static_cast<uint8_t>((auto_tx_idx_ + 1U) % kCycleTypes.size());
        }
    }

    void PrintBanner() {
        if (!stdio_usb_connected()) {
            return;
        }
        const bhl::LoRaConfig& kCfg = lora_.Config();
        std::printf("\n====================================================\n");
        std::printf(" BHL Unified Firmware (IMU + TFT + LoRa SX127x)\n");
        std::printf("====================================================\n");
        if (ready_) {
            std::printf(
                " LoRa : READY (ver=0x%02X) | node_id=%d | %lu Hz | SF%u | "
                "BW=125kHz | CR=4/%u | Sync=0x%02X | IRQ=%s\n",
                lora_.ChipVersion(), static_cast<int>(device_id_),
                static_cast<unsigned long>(kCfg.frequency_hz),
                static_cast<unsigned>(kCfg.spreading_factor),
                static_cast<unsigned>(kCfg.coding_rate) + 4U, kCfg.sync_word,
                lora_.IsDio0IrqEnabled() ? "ON" : "OFF");
        } else {
            std::printf(" LoRa : NOT READY (%s, ver=0x%02X) | node_id=%d\n",
                        LoraInitStatusToString(lora_.LastInitStatus()),
                        lora_.ChipVersion(), static_cast<int>(device_id_));
        }
        std::printf(
            " Pins : MISO=GP16 NSS=GP17 SCK=GP18 MOSI=GP19 "
            "RST=GP20 DIO0=GP21\n");
        std::printf(
            " LoRa Keys: [r]=RX listen [t]=TX test packet [a]=auto-TX "
            "(%s)\n",
            auto_tx_ ? "ON" : "OFF");
        std::printf(
            "            [m]=SOS_MANUAL [k]=SOS_KINETIC [g]=SOS_GAS "
            "[l]=stats+RSSI\n");
        std::printf(
            " IMU Keys : [z]=zero [p]=pos_reset [c]=cal [0..3]=rot "
            "[v]=toggle CSV [h]=help\n");
        std::printf("====================================================\n");
        std::fflush(stdout);
        last_banner_time_ = get_absolute_time();
        banner_printed_ = true;
    }

    void MaybePrintBannerOnUsbConnect(absolute_time_t now) {
        if (!stdio_usb_connected()) {
            return;
        }
        if (banner_printed_ &&
            absolute_time_diff_us(last_banner_time_, now) < 1'000'000) {
            return;
        }
        PrintBanner();
    }

    void PrintStats() {
        if (!stdio_usb_connected()) {
            return;
        }
        if (!ready_) {
            std::printf("[LORA STATS] not initialized (%s, ver=0x%02X)\n",
                        LoraInitStatusToString(lora_.LastInitStatus()),
                        lora_.ChipVersion());
            std::fflush(stdout);
            return;
        }
        int16_t rssi = 0;
        const bool kRssiOk = lora_.ReadCurrentRssiDbm(rssi);
        std::printf(
            "[LORA STATS] tx=%lu rx=%lu crc_err=%lu tx_to=%lu bad_sos=%lu",
            static_cast<unsigned long>(lora_.TxCount()),
            static_cast<unsigned long>(lora_.RxCount()),
            static_cast<unsigned long>(lora_.CrcErrorCount()),
            static_cast<unsigned long>(lora_.TxTimeoutCount()),
            static_cast<unsigned long>(lora_.InvalidPacketCount()));
        if (kRssiOk) {
            std::printf(" | noise_rssi=%d dBm\n", static_cast<int>(rssi));
        } else {
            std::printf(" | noise_rssi=ERR\n");
        }
        std::fflush(stdout);
    }

  private:
    void UpdateIdleHud(bhl::Display& tft) const {
        std::array<char, 32> msg{};
        std::snprintf(msg.data(), msg.size(), "LORA:RX T%lu R%lu",
                      static_cast<unsigned long>(lora_.TxCount()),
                      static_cast<unsigned long>(lora_.RxCount()));
        g_hud.SetLoraStatus(tft, msg.data(), bhl::color::kGreen);
    }

    void HandleRxPacket(absolute_time_t now, const uint8_t* buf, size_t len,
                        const bhl::RxMetadata& meta, bhl::Display& tft,
                        bool tft_ok) {
        bhl::SosPacket sos{};
        const bool kIsSos = bhl::SosPacket::Decode(buf, len, sos, true);
        if (stdio_usb_connected()) {
            if (kIsSos) {
                std::printf(
                    "[LORA RX #%lu] SOS type=%s id=%d | RSSI=%d dBm "
                    "SNR=%.2f dB | bytes=[%02X %02X %02X]\n",
                    static_cast<unsigned long>(lora_.RxCount()),
                    bhl::SignalTypeToString(sos.signal_type),
                    static_cast<int>(sos.device_id),
                    static_cast<int>(meta.rssi_dbm),
                    static_cast<double>(meta.snr_db), buf[0], buf[1], buf[2]);
            } else {
                std::printf(
                    "[LORA RX #%lu] RAW len=%u | RSSI=%d dBm SNR=%.2f dB | "
                    "ascii=\"",
                    static_cast<unsigned long>(lora_.RxCount()),
                    static_cast<unsigned>(len), static_cast<int>(meta.rssi_dbm),
                    static_cast<double>(meta.snr_db));
                for (size_t i = 0; i < len; ++i) {
                    const unsigned char kCh =
                        static_cast<unsigned char>(buf[i]);
                    std::putchar(std::isprint(kCh) ? static_cast<int>(kCh)
                                                   : '.');
                }
                std::printf("\" hex=[");
                for (size_t i = 0; i < len; ++i) {
                    std::printf("%s%02X", (i == 0U) ? "" : " ", buf[i]);
                }
                std::printf("]\n");
            }
            std::fflush(stdout);
        }

        if (tft_ok) {
            std::array<char, 32> msg{};
            if (kIsSos) {
                std::snprintf(msg.data(), msg.size(), "RX:%s #%d %ddBm",
                              bhl::SignalTypeToString(sos.signal_type),
                              static_cast<int>(sos.device_id),
                              static_cast<int>(meta.rssi_dbm));
                g_hud.SetLoraStatus(tft, msg.data(), bhl::color::kRed);

                std::array<char, 32> alert_msg{};
                std::snprintf(alert_msg.data(), alert_msg.size(), "DANGER: %s",
                              SignalTypeShortName(sos.signal_type));
                g_hud.ShowDangerAlert(tft, alert_msg.data(),
                                      to_us_since_boot(now));
            } else {
                std::snprintf(msg.data(), msg.size(), "RX:RAW %uB %ddBm",
                              static_cast<unsigned>(len),
                              static_cast<int>(meta.rssi_dbm));
                g_hud.SetLoraStatus(tft, msg.data(), bhl::color::kCyan);
            }
        }
    }

    bhl::LoRa lora_{};
    int16_t device_id_ = ComputeBoardDeviceId();
    bool ready_ = false;
    bool tx_in_flight_ = false;
    bool auto_tx_ = false;
    bool banner_printed_ = false;
    bool init_err_logged_ = false;
    uint8_t auto_tx_idx_ = 0U;
    uint8_t last_err_chip_ver_ = 0U;
    uint32_t init_retry_delay_ms_ = kInitRetryMinMs;
    bhl::LoRa::InitStatus last_err_status_ = bhl::LoRa::InitStatus::kOk;
    uint32_t prev_crc_errors_ = 0U;
    bhl::SosPacket pending_tx_pkt_{};
    absolute_time_t last_init_attempt_{};
    absolute_time_t tx_started_at_{};
    absolute_time_t last_auto_tx_{};
    absolute_time_t last_banner_time_{};
};

void RunCalibration(bhl::Mpu6050GyroOrientation& tracker,
                    const I2cCandidate& active_bus, bool cyw43_ok,
                    bhl::Display& tft, bool tft_ok) {
    SetBoardLed(cyw43_ok, true);
    if (tft_ok) {
        g_hud.ClearTrail();
        g_hud.SetStatus(tft, "CAL", bhl::color::kYellow);
    }
    EmitStatus("CALIBRATING");
    if (tracker.CalibrateBias(250U, 2U)) {
        if (tft_ok) {
            g_hud.SetStatus(tft, "READY", bhl::color::kGreen);
        }
        if (stdio_usb_connected()) {
            std::printf(
                "#STATUS,READY,sda=GP%u,scl=GP%u,addr=0x%02X,who=0x%02X\n",
                active_bus.sda, active_bus.scl, tracker.Sensor().Address(),
                tracker.Sensor().WhoAmI());
        }
    } else {
        if (tft_ok) {
            g_hud.SetStatus(tft, "ERR", bhl::color::kRed);
        }
        EmitStatus("CALIBRATION_FAILED");
    }
}

class DebouncedButton {
  public:
    explicit DebouncedButton(uint8_t pin, uint32_t debounce_us)
        : pin_(pin), debounce_us_(debounce_us) {}

    void Init(absolute_time_t now) {
        gpio_init(pin_);
        gpio_set_dir(pin_, GPIO_IN);
        gpio_pull_up(pin_);
        const bool kPressed = !gpio_get(pin_);
        raw_pressed_ = kPressed;
        stable_pressed_ = kPressed;
        last_change_ = now;
    }

    bool PollPressedEdge(absolute_time_t now) {
        const bool kPressed = !gpio_get(pin_);
        if (kPressed != raw_pressed_) {
            raw_pressed_ = kPressed;
            last_change_ = now;
        }
        if (raw_pressed_ != stable_pressed_ &&
            absolute_time_diff_us(last_change_, now) >=
                static_cast<int64_t>(debounce_us_)) {
            stable_pressed_ = raw_pressed_;
            if (stable_pressed_) {
                return true;
            }
        }
        return false;
    }

  private:
    uint8_t pin_ = 0U;
    uint32_t debounce_us_ = 30'000U;
    bool raw_pressed_ = false;
    bool stable_pressed_ = false;
    absolute_time_t last_change_{};
};

class Mq2GasMonitor {
  public:
    void Init(absolute_time_t now, int& out_gas_ppm) {
        adc_init();
        adc_gpio_init(kGasAdcPin);
        ema_raw_ = ReadAveragedAdc();
        last_sample_ = now;
        last_trigger_ = now;
        dangerous_ = false;
        enter_confirm_ = 0U;
        exit_confirm_ = 0U;
        out_gas_ppm = RawToPpm(ema_raw_);
    }

    void Poll(absolute_time_t now, int& out_gas_ppm, bool& out_triggered) {
        out_triggered = false;
        if (absolute_time_diff_us(last_sample_, now) <
            static_cast<int64_t>(kGasSamplePeriodUs)) {
            return;
        }
        last_sample_ = now;

        const uint32_t kSample = ReadAveragedAdc();
        ema_raw_ = (ema_raw_ * 3U + kSample) / 4U;
        out_gas_ppm = RawToPpm(ema_raw_);

        if (!dangerous_) {
            if (out_gas_ppm >= kGasDangerEnterPpm) {
                if (enter_confirm_ < kGasConfirmSamples) {
                    ++enter_confirm_;
                }
                if (enter_confirm_ >= kGasConfirmSamples) {
                    dangerous_ = true;
                    exit_confirm_ = 0U;
                    last_trigger_ = now;
                    out_triggered = true;
                }
            } else {
                enter_confirm_ = 0U;
            }
        } else {
            if (out_gas_ppm <= kGasDangerExitPpm) {
                if (exit_confirm_ < kGasConfirmSamples) {
                    ++exit_confirm_;
                }
                if (exit_confirm_ >= kGasConfirmSamples) {
                    dangerous_ = false;
                    enter_confirm_ = 0U;
                }
            } else {
                exit_confirm_ = 0U;
                if (absolute_time_diff_us(last_trigger_, now) >=
                    static_cast<int64_t>(kGasRepeatPeriodUs)) {
                    last_trigger_ = now;
                    out_triggered = true;
                }
            }
        }
    }

    uint32_t LastRawAdc() const { return ema_raw_; }

  private:
    static uint32_t ReadAveragedAdc() {
        adc_select_input(kGasAdcInput);
        uint32_t sum = 0U;
        for (uint8_t i = 0U; i < 8U; ++i) {
            sum += adc_read();
        }
        return sum / 8U;
    }

    static int RawToPpm(uint32_t raw_adc) {
        const uint32_t kClamped = std::min<uint32_t>(raw_adc, 4095U);
        return static_cast<int>((kClamped * 2500U) / 4095U);
    }

    uint32_t ema_raw_ = 0U;
    uint8_t enter_confirm_ = 0U;
    uint8_t exit_confirm_ = 0U;
    bool dangerous_ = false;
    absolute_time_t last_sample_{};
    absolute_time_t last_trigger_{};
};

struct PendingSosFlags {
    bool manual = false;
    bool kinetic = false;
    bool gas = false;

    void DispatchNext(LoraLink& lora_link, absolute_time_t now,
                      bhl::Display& tft, bool tft_ok) {
        if (!lora_link.IsReady() || lora_link.IsTxInFlight()) {
            return;
        }
        if (manual) {
            if (lora_link.SendSos(bhl::SignalType::kSosManual, now, tft,
                                  tft_ok)) {
                manual = false;
            }
        } else if (kinetic) {
            if (lora_link.SendSos(bhl::SignalType::kSosKinetic, now, tft,
                                  tft_ok)) {
                kinetic = false;
            }
        } else if (gas) {
            if (lora_link.SendSos(bhl::SignalType::kSosGas, now, tft, tft_ok)) {
                gas = false;
            }
        }
    }
};

}  // namespace

int main() {
    stdio_init_all();
    const bool kCyw43Ok = (cyw43_arch_init() == 0);
    SetBoardLed(kCyw43Ok, true);

    EnvMetrics env{};
    const absolute_time_t kInitTime = get_absolute_time();
    DebouncedButton sos_button(kSosButtonPin, kButtonDebounceUs);
    sos_button.Init(kInitTime);
    Mq2GasMonitor gas_monitor;
    gas_monitor.Init(kInitTime, env.gas_ppm);

    bhl::PicoSpiConfig spi_cfg = bhl::PicoSpiConfig::Default();
    // Keep SPI1 close to the ILI9341 10 MHz datasheet spec for reliable
    // breadboard/jumper transfers without display lockups.
    spi_cfg.baudrate_hz = 12'500'000U;
    bhl::Display tft(spi_cfg);
    const bool kTftOk = tft.Init(bhl::Rotation::kLandscape270);
    if (kTftOk) {
        g_hud.Init(tft, env);
    }

    [[maybe_unused]] LoraLink lora_link;
    if constexpr (kEnableLora) {
        const absolute_time_t kBootTime = get_absolute_time();
        (void)lora_link.InitOrRetry(kBootTime, tft, kTftOk, true);
    }

    bhl::PicoI2cConfig i2c_cfg = bhl::PicoI2cConfig::Default();
    i2c_cfg.baudrate_hz = 400'000U;
    i2c_cfg.timeout_us = 3'000U;
    bhl::Mpu6050GyroOrientation tracker(i2c_cfg);

    bhl::TiltDriveConfig drive_cfg = bhl::TiltDriveConfig::Default();
    drive_cfg.deadzone_deg = 8.0F;
    drive_cfg.max_speed_tilt_deg = 50.0F;
    drive_cfg.max_speed_mps = 0.28F;  // Much slower for easy, precise steering
    drive_cfg.room_half_extent_m = Map2DHud::kWorldExtentM;
    drive_cfg.response_exponent = 1.5F;  // Smooth ramp right outside deadzone
    drive_cfg.vel_smooth_tau_s = 0.10F;  // Silky exponential accel/decel
    drive_cfg.radial_deadzone_only = true;
    tracker.SetTiltDriveConfig(drive_cfg);

    I2cCandidate active_bus = kI2cCandidates[0];
    const char* probe_err = "unknown";
    bool imu_ready = TryProbeAndInitSensor(tracker, active_bus, probe_err);
    if (imu_ready) {
        RunCalibration(tracker, active_bus, kCyw43Ok, tft, kTftOk);
    } else {
        if (kTftOk) {
            g_hud.SetStatus(tft, "WAIT", bhl::color::kRed);
        }
        EmitSearchingDiag(probe_err);
    }

    absolute_time_t last_imu_time = get_absolute_time();
    absolute_time_t last_imu_probe_time = last_imu_time;
    absolute_time_t last_imu_diag_time = last_imu_time;
    absolute_time_t last_render_time = last_imu_time;
    absolute_time_t last_serial_time = last_imu_time;
    absolute_time_t last_led_time = last_imu_time;

    bhl::FallDetector fall_detector;
    bool pending_fall_sos = false;
    PendingSosFlags pending_sos{};

    auto step_imu = [&]() -> bool {
        if (!imu_ready) {
            return true;
        }
        const absolute_time_t kNow = get_absolute_time();
        const int64_t kPeriodUs =
            (active_bus.baudrate_hz <= 100'000U) ? 4000 : 2000;
        const int64_t kDtUs = absolute_time_diff_us(last_imu_time, kNow);
        if (kDtUs < kPeriodUs) {
            return true;
        }
        last_imu_time = kNow;
        const float kDtS = static_cast<float>(kDtUs) * 1e-6F;
        if (!tracker.Update(kDtS)) {
            return false;
        }
        if (fall_detector.Update(tracker.LastGyroDps(), kDtS)) {
            pending_fall_sos = true;
        }
        return true;
    };

    if (kTftOk) {
        g_hud.Render(tft, env, tracker.PositionM(), tracker.CurrentTiltZone(),
                     tracker.GetTiltDriveConfig().room_half_extent_m, 0.01F,
                     to_us_since_boot(get_absolute_time()),
                     [&]() { (void)step_imu(); });
        tft.Flush();
    }

    bool led_on = true;
    bool imu_csv_enabled = true;
    bool usb_was_connected = stdio_usb_connected();

    auto pause_imu_csv_for_lora = [&]() {
        if (imu_csv_enabled) {
            imu_csv_enabled = false;
            if (stdio_usb_connected()) {
                std::printf(
                    "[IMU] CSV paused for LoRa console (press 'v' to "
                    "resume)\n");
                std::fflush(stdout);
            }
        }
    };

    while (true) {
        const absolute_time_t kNow = get_absolute_time();
        const bool kUsbConnected = stdio_usb_connected();
        if constexpr (kEnableLora) {
            if (kUsbConnected && !usb_was_connected) {
                lora_link.MaybePrintBannerOnUsbConnect(kNow);
            }
        }
        usb_was_connected = kUsbConnected;

        if constexpr (kEnableLora) {
            lora_link.Poll(kNow, tft, kTftOk, kCyw43Ok);
        }

        if (sos_button.PollPressedEdge(kNow)) {
            pending_sos.manual = true;
            if (stdio_usb_connected()) {
                std::printf("[BTN] GP0 pressed -> SOS_MANUAL\n");
                std::fflush(stdout);
            }
        }

        bool gas_triggered = false;
        gas_monitor.Poll(kNow, env.gas_ppm, gas_triggered);
        if (gas_triggered) {
            pending_sos.gas = true;
            if (stdio_usb_connected()) {
                std::printf(
                    "[GAS] Dangerous level (%d ppm, raw=%lu) -> SOS_GAS\n",
                    env.gas_ppm,
                    static_cast<unsigned long>(gas_monitor.LastRawAdc()));
                std::fflush(stdout);
            }
        }

        const int kCmd = getchar_timeout_us(0);
        if (kCmd == 'z' || kCmd == 'Z') {
            if (imu_ready) {
                tracker.ZeroOrientation();
                EmitStatus("ZEROED");
            }
        } else if (kCmd == 'p' || kCmd == 'P') {
            if (imu_ready) {
                tracker.ResetPosition();
                if (kTftOk) {
                    g_hud.ClearTrail();
                    g_hud.Render(
                        tft, env, tracker.PositionM(),
                        tracker.CurrentTiltZone(),
                        tracker.GetTiltDriveConfig().room_half_extent_m, 0.01F,
                        to_us_since_boot(kNow), [&]() { (void)step_imu(); });
                }
                EmitStatus("POS_RESET");
            }
        } else if (kCmd == '0') {
            tracker.SetMountRotation(bhl::MountRotation::kDeg0);
            EmitStatus("MOUNT_0");
        } else if (kCmd == '1') {
            tracker.SetMountRotation(bhl::MountRotation::kDeg90);
            EmitStatus("MOUNT_90");
        } else if (kCmd == '2') {
            tracker.SetMountRotation(bhl::MountRotation::kDeg180);
            EmitStatus("MOUNT_180");
        } else if (kCmd == '3') {
            tracker.SetMountRotation(bhl::MountRotation::kDeg270);
            EmitStatus("MOUNT_270");
        } else if (kCmd == 'c' || kCmd == 'C') {
            if (!imu_ready) {
                imu_ready =
                    TryProbeAndInitSensor(tracker, active_bus, probe_err);
            }
            if (imu_ready) {
                RunCalibration(tracker, active_bus, kCyw43Ok, tft, kTftOk);
                fall_detector.Reset();
                pending_fall_sos = false;
                last_imu_time = get_absolute_time();
                last_render_time = last_imu_time;
            } else {
                EmitSearchingDiag(probe_err);
            }
        } else if (kCmd == 'r' || kCmd == 'R') {
            if constexpr (kEnableLora) {
                pause_imu_csv_for_lora();
                (void)lora_link.StartRxMode(kNow, tft, kTftOk);
            }
        } else if (kCmd == 't' || kCmd == 'T') {
            if constexpr (kEnableLora) {
                pause_imu_csv_for_lora();
                (void)lora_link.SendTestPacket(kNow, tft, kTftOk);
            }
        } else if (kCmd == 'm' || kCmd == 'M') {
            if constexpr (kEnableLora) {
                pause_imu_csv_for_lora();
                (void)lora_link.SendSos(bhl::SignalType::kSosManual, kNow, tft,
                                        kTftOk);
            }
        } else if (kCmd == 'k' || kCmd == 'K') {
            if constexpr (kEnableLora) {
                pause_imu_csv_for_lora();
                (void)lora_link.SendSos(bhl::SignalType::kSosKinetic, kNow, tft,
                                        kTftOk);
            }
        } else if (kCmd == 'g' || kCmd == 'G') {
            if constexpr (kEnableLora) {
                pause_imu_csv_for_lora();
                (void)lora_link.SendSos(bhl::SignalType::kSosGas, kNow, tft,
                                        kTftOk);
            }
        } else if (kCmd == 'a' || kCmd == 'A') {
            if constexpr (kEnableLora) {
                pause_imu_csv_for_lora();
                lora_link.ToggleAutoTx(kNow);
            }
        } else if (kCmd == 'l' || kCmd == 'L') {
            if constexpr (kEnableLora) {
                pause_imu_csv_for_lora();
                lora_link.PrintStats();
            }
        } else if (kCmd == 'v' || kCmd == 'V') {
            imu_csv_enabled = !imu_csv_enabled;
            if (stdio_usb_connected()) {
                std::printf("[IMU CFG] csv=%s\n",
                            imu_csv_enabled ? "ON" : "OFF");
                std::fflush(stdout);
            }
        } else if (kCmd == 'h' || kCmd == 'H' || kCmd == '?') {
            if constexpr (kEnableLora) {
                lora_link.PrintBanner();
            }
        }

        if (!imu_ready) {
            if (absolute_time_diff_us(last_imu_probe_time, kNow) >= 500'000) {
                last_imu_probe_time = kNow;
                if (TryProbeAndInitSensor(tracker, active_bus, probe_err)) {
                    imu_ready = true;
                    RunCalibration(tracker, active_bus, kCyw43Ok, tft, kTftOk);
                    fall_detector.Reset();
                    pending_fall_sos = false;
                    last_imu_time = get_absolute_time();
                    last_render_time = last_imu_time;
                } else if (absolute_time_diff_us(last_imu_diag_time, kNow) >=
                           2'000'000) {
                    last_imu_diag_time = kNow;
                    EmitSearchingDiag(probe_err);
                }
            }
        } else if (!step_imu() && tracker.ConsecutiveFailures() >= 10U) {
            EmitStatus("RECOVERING");
            if (kTftOk) {
                g_hud.SetStatus(tft, "REC", bhl::color::kYellow);
            }
            tracker.Sensor().Deinit();
            if (!tracker.Sensor().Init(tracker.Sensor().Config())) {
                imu_ready = false;
                if (kTftOk) {
                    g_hud.SetStatus(tft, "WAIT", bhl::color::kRed);
                }
                last_imu_probe_time = get_absolute_time();
                last_imu_diag_time = last_imu_probe_time;
            } else {
                fall_detector.Reset();
                pending_fall_sos = false;
                last_imu_time = get_absolute_time();
                if (kTftOk) {
                    g_hud.SetStatus(tft, "READY", bhl::color::kGreen);
                }
                EmitStatus("RECOVERED");
            }
        }

        if (pending_fall_sos) {
            pending_fall_sos = false;
            pending_sos.kinetic = true;
            if (stdio_usb_connected()) {
                std::printf("[IMU FALL] Fall detected -> SOS_KINETIC\n");
                std::fflush(stdout);
            }
        }

        if constexpr (kEnableLora) {
            pending_sos.DispatchNext(lora_link, kNow, tft, kTftOk);
        }

        const int64_t kRenderPeriodUs = imu_ready ? 16'667 : 100'000;
        if (kTftOk &&
            absolute_time_diff_us(last_render_time, kNow) >= kRenderPeriodUs) {
            const float kRenderDtS =
                std::clamp(static_cast<float>(
                               absolute_time_diff_us(last_render_time, kNow)) *
                               1e-6F,
                           0.0005F, 0.1F);
            last_render_time = kNow;
            g_hud.Render(
                tft, env, tracker.PositionM(), tracker.CurrentTiltZone(),
                tracker.GetTiltDriveConfig().room_half_extent_m, kRenderDtS,
                to_us_since_boot(kNow), [&]() { (void)step_imu(); });
        }

        const int64_t kLedPeriodUs = imu_ready ? 500'000 : 350'000;
        if (absolute_time_diff_us(last_led_time, kNow) >= kLedPeriodUs) {
            last_led_time = kNow;
            led_on = !led_on;
            SetBoardLed(kCyw43Ok, led_on);
        }

        if (imu_ready && imu_csv_enabled &&
            absolute_time_diff_us(last_serial_time, kNow) >= 16'667 &&
            stdio_usb_connected()) {
            last_serial_time = kNow;
            const bhl::Quatf kQ = tracker.OrientationQuat();
            const bhl::EulerAnglesDeg kEuler = tracker.OrientationEulerDeg();
            const bhl::Vec3f kRate = tracker.LastGyroDps();
            const bhl::Vec2f kPos = tracker.PositionM();
            const bhl::Vec2f kVel = tracker.VelocityMps();
            std::array<char, 160> csv_buf{};
            const int kLen = std::snprintf(
                csv_buf.data(), csv_buf.size(),
                "%.5f,%.5f,%.5f,%.5f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,"
                "%.3f,%.3f,%.3f,%.3f,%.1f,%u\n",
                static_cast<double>(kQ.w), static_cast<double>(kQ.x),
                static_cast<double>(kQ.y), static_cast<double>(kQ.z),
                static_cast<double>(kEuler.roll),
                static_cast<double>(kEuler.pitch),
                static_cast<double>(kEuler.yaw), static_cast<double>(kRate.x),
                static_cast<double>(kRate.y), static_cast<double>(kRate.z),
                static_cast<double>(kPos.x), static_cast<double>(kPos.y),
                static_cast<double>(kVel.x), static_cast<double>(kVel.y),
                static_cast<double>(tracker.TiltDeg()),
                static_cast<unsigned>(tracker.CurrentTiltZone()));
            if (kLen > 0 && static_cast<size_t>(kLen) < csv_buf.size() &&
                tud_cdc_write_available() >= static_cast<uint32_t>(kLen)) {
                (void)std::fwrite(csv_buf.data(), 1U, static_cast<size_t>(kLen),
                                  stdout);
            }
        }
    }
}
