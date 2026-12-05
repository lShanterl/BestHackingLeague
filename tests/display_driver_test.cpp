#include "../src/include/display_driver.hpp"

#include <array>
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <utility>
#include <vector>

namespace {

class MockHal {
  public:
    bool fail_init = false;
    bool inited = false;
    bool cs = false;
    bool dc = false;
    bool reset = false;
    bool backlight = false;

    uint32_t delay_ms_total = 0;
    uint32_t delay_us_total = 0;
    uint32_t repeat_calls = 0;
    uint32_t pixels_calls = 0;
    uint32_t pixels_written = 0;

    std::vector<uint8_t> cmds;
    std::vector<std::vector<uint8_t>> cmd_args;
    std::vector<std::pair<uint8_t, uint32_t>> events;  // ('C'/'D'/'M'/'U', val)

    uint16_t caset_x0 = 0;
    uint16_t caset_x1 = 0;
    uint16_t paset_y0 = 0;
    uint16_t paset_y1 = 0;
    uint16_t cur_x = 0;
    uint16_t cur_y = 0;
    bool expecting_gram = false;

    uint16_t fb_width = 320U;
    uint16_t fb_height = 240U;
    std::array<uint16_t, 320U * 240U> gram{};

    bool Init() {
        if (fail_init) {
            return false;
        }
        inited = true;
        return true;
    }

    void Deinit() { inited = false; }

    void SetCs(bool active) { cs = active; }

    void SetDc(bool is_data) { dc = is_data; }

    void SetReset(bool active) { reset = active; }

    void SetBacklight(bool on) { backlight = on; }

    void DelayMs(uint32_t ms) const {
        auto* self = const_cast<MockHal*>(this);
        self->delay_ms_total += ms;
        self->events.emplace_back('M', ms);
    }

    void DelayUs(uint32_t us) const {
        auto* self = const_cast<MockHal*>(this);
        self->delay_us_total += us;
        self->events.emplace_back('U', us);
    }

    void WriteByte(uint8_t byte) {
        assert(inited);
        assert(cs);
        if (!dc) {
            cmds.push_back(byte);
            cmd_args.emplace_back();
            events.emplace_back('C', byte);
            expecting_gram = (byte == 0x2CU);
            if (expecting_gram) {
                cur_x = caset_x0;
                cur_y = paset_y0;
            }
        } else {
            assert(!cmd_args.empty());
            cmd_args.back().push_back(byte);
            events.emplace_back('D', byte);
        }
    }

    void WriteBytes(const uint8_t* data, size_t len) {
        assert(inited);
        assert(cs);
        assert(dc);
        assert(!cmds.empty());
        for (size_t i = 0; i < len; ++i) {
            cmd_args.back().push_back(data[i]);
            events.emplace_back('D', data[i]);
        }
        if (cmds.back() == 0x2AU && len == 4U) {
            caset_x0 = static_cast<uint16_t>((data[0] << 8U) | data[1]);
            caset_x1 = static_cast<uint16_t>((data[2] << 8U) | data[3]);
        } else if (cmds.back() == 0x2BU && len == 4U) {
            paset_y0 = static_cast<uint16_t>((data[0] << 8U) | data[1]);
            paset_y1 = static_cast<uint16_t>((data[2] << 8U) | data[3]);
        }
    }

    void WriteRepeat16(uint16_t word, uint32_t count) {
        assert(inited);
        assert(cs && dc && expecting_gram);
        ++repeat_calls;
        for (uint32_t i = 0; i < count; ++i) {
            WriteGramPixel(word);
        }
    }

    void WritePixels16(const uint16_t* pixels, uint32_t count) {
        assert(inited);
        assert(cs && dc && expecting_gram);
        ++pixels_calls;
        for (uint32_t i = 0; i < count; ++i) {
            WriteGramPixel(pixels[i]);
        }
    }

    uint16_t At(uint16_t x, uint16_t y) const {
        assert(x < fb_width && y < fb_height);
        return gram[static_cast<size_t>(y) * fb_width + x];
    }

    std::vector<uint8_t> FindLastArgs(uint8_t cmd) const {
        for (size_t i = cmds.size(); i > 0U; --i) {
            if (cmds[i - 1U] == cmd) {
                return cmd_args[i - 1U];
            }
        }
        return {};
    }

  private:
    void WriteGramPixel(uint16_t px) {
        assert(caset_x0 <= caset_x1);
        assert(paset_y0 <= paset_y1);
        assert(cur_x <= caset_x1);
        assert(cur_y <= paset_y1);
        assert(cur_x < fb_width);
        assert(cur_y < fb_height);
        gram[static_cast<size_t>(cur_y) * fb_width + cur_x] = px;
        ++cur_x;
        if (cur_x > caset_x1) {
            cur_x = caset_x0;
            ++cur_y;
        }
        ++pixels_written;
    }
};

void TestColorHelpers() {
    assert(bhl::color::Rgb565(255U, 0U, 0U) == bhl::color::kRed);
    assert(bhl::color::Rgb565(0U, 255U, 0U) == bhl::color::kGreen);
    assert(bhl::color::Rgb565(0U, 0U, 255U) == bhl::color::kBlue);
    assert(bhl::color::Rgb565(255U, 255U, 255U) == bhl::color::kWhite);
    assert(bhl::color::Rgb565(0U, 0U, 0U) == bhl::color::kBlack);
}

void TestInitAndLifecycle() {
    {
        MockHal bad_hal;
        bad_hal.fail_init = true;
        bhl::Dng16724<MockHal> fail_tft(bad_hal);
        assert(!fail_tft.Init());
        assert(!fail_tft.GetHal().inited);
    }

    bhl::Dng16724<MockHal> tft;
    assert(tft.Init(bhl::Rotation::kLandscape90));
    const auto& hal = tft.GetHal();
    assert(hal.inited);
    assert(hal.backlight);
    assert(!hal.reset);
    assert(!hal.cs);
    assert(hal.delay_us_total >= 10U);
    assert(hal.delay_ms_total >= 360U);

    // Check ILI9341 init sequence commands & COLMOD=0x55.
    assert(!hal.cmds.empty());
    assert(hal.cmds.front() == 0x01U);  // SWRESET first
    assert(hal.FindLastArgs(0x3AU) == std::vector<uint8_t>{0x55U});
    assert(hal.FindLastArgs(0x36U) == std::vector<uint8_t>{0x28U});

    // Verify SLPOUT (0x11) appears before DISPON (0x29) with >= 120 ms wait.
    size_t slpout_idx = hal.events.size();
    size_t dispon_idx = hal.events.size();
    for (size_t i = 0; i < hal.events.size(); ++i) {
        if (hal.events[i].first == 'C' && hal.events[i].second == 0x11U) {
            slpout_idx = i;
        }
        if (hal.events[i].first == 'C' && hal.events[i].second == 0x29U) {
            dispon_idx = i;
        }
    }
    assert(slpout_idx < dispon_idx);
    uint32_t wait_between = 0U;
    for (size_t i = slpout_idx + 1U; i < dispon_idx; ++i) {
        if (hal.events[i].first == 'M') {
            wait_between += hal.events[i].second;
        }
    }
    assert(wait_between >= 120U);

    // Rotations
    tft.SetRotation(bhl::Rotation::kPortrait0);
    assert(tft.Width() == 240U && tft.Height() == 320U);
    assert(hal.FindLastArgs(0x36U) == std::vector<uint8_t>{0x48U});

    tft.SetRotation(bhl::Rotation::kPortrait180);
    assert(tft.Width() == 240U && tft.Height() == 320U);
    assert(hal.FindLastArgs(0x36U) == std::vector<uint8_t>{0x88U});

    tft.SetRotation(bhl::Rotation::kLandscape270);
    assert(tft.Width() == 320U && tft.Height() == 240U);
    assert(hal.FindLastArgs(0x36U) == std::vector<uint8_t>{0xE8U});

    tft.SetRotation(bhl::Rotation::kLandscape90);
    assert(tft.GetRotation() == bhl::Rotation::kLandscape90);

    // Power & display mode controls
    tft.SetInverted(true);
    assert(hal.cmds.back() == 0x21U);
    tft.SetInverted(false);
    assert(hal.cmds.back() == 0x20U);

    tft.SetIdleMode(true);
    assert(hal.cmds.back() == 0x39U);
    tft.SetIdleMode(false);
    assert(hal.cmds.back() == 0x38U);

    tft.SetDisplayOn(false);
    assert(!hal.backlight);
    assert(hal.cmds.back() == 0x28U);
    tft.SetDisplayOn(true);
    assert(hal.backlight);
    assert(hal.cmds.back() == 0x29U);

    tft.SetSleep(true);
    assert(!hal.backlight);
    assert(hal.cmds.back() == 0x10U);
    tft.SetSleep(false);
    assert(hal.backlight);
    assert(hal.cmds.back() == 0x29U);

    tft.Deinit();
    assert(!hal.inited);
}

void TestClippingAndPrimitives() {
    bhl::Dng16724<MockHal> tft;
    assert(tft.Init());

    tft.Clear(bhl::color::kDarkBg);
    assert(tft.GetHal().pixels_written == 320U * 240U);
    assert(tft.GetHal().At(0U, 0U) == bhl::color::kDarkBg);
    assert(tft.GetHal().At(319U, 239U) == bhl::color::kDarkBg);

    // Out-of-bounds pixels should be no-ops.
    const uint32_t before = tft.GetHal().pixels_written;
    tft.DrawPixel(-1, 0, bhl::color::kRed);
    tft.DrawPixel(0, -1, bhl::color::kRed);
    tft.DrawPixel(320, 0, bhl::color::kRed);
    tft.DrawPixel(0, 240, bhl::color::kRed);
    assert(tft.GetHal().pixels_written == before);

    tft.DrawPixel(10, 20, bhl::color::kYellow);
    assert(tft.GetHal().At(10U, 20U) == bhl::color::kYellow);

    // Partially clipped FillRect on top-left and bottom-right.
    tft.FillRect(-5, -5, 10, 10, bhl::color::kRed);
    for (uint16_t y = 0U; y < 5U; ++y) {
        for (uint16_t x = 0U; x < 5U; ++x) {
            assert(tft.GetHal().At(x, y) == bhl::color::kRed);
        }
        assert(tft.GetHal().At(5U, y) == bhl::color::kDarkBg);
    }

    tft.FillRect(315, 235, 20, 20, bhl::color::kCyan);
    for (uint16_t y = 235U; y < 240U; ++y) {
        for (uint16_t x = 315U; x < 320U; ++x) {
            assert(tft.GetHal().At(x, y) == bhl::color::kCyan);
        }
    }

    // Completely off-screen / empty FillRects should not emit pixel writes.
    const uint32_t before_clip = tft.GetHal().pixels_written;
    tft.FillRect(-20, -20, 10, 10, bhl::color::kWhite);
    tft.FillRect(320, 240, 10, 10, bhl::color::kWhite);
    tft.FillRect(10, 10, 0, 10, bhl::color::kWhite);
    tft.FillRect(10, 10, 10, -5, bhl::color::kWhite);
    assert(tft.GetHal().pixels_written == before_clip);

    // DrawRect with normal thickness and clamped thickness (2*t >= w).
    tft.Clear(bhl::color::kBlack);
    tft.DrawRect(50, 50, 10, 10, bhl::color::kWhite, 2U);
    assert(tft.GetHal().At(50U, 50U) == bhl::color::kWhite);
    assert(tft.GetHal().At(51U, 51U) == bhl::color::kWhite);
    assert(tft.GetHal().At(52U, 52U) == bhl::color::kBlack);
    assert(tft.GetHal().At(59U, 59U) == bhl::color::kWhite);

    tft.DrawRect(70, 70, 6, 6, bhl::color::kGreen, 5U);
    for (uint16_t y = 70U; y < 76U; ++y) {
        for (uint16_t x = 70U; x < 76U; ++x) {
            assert(tft.GetHal().At(x, y) == bhl::color::kGreen);
        }
    }

    // Axis-aligned lines fast-path vs diagonal Bresenham + extreme coords.
    tft.Clear(bhl::color::kBlack);
    const uint32_t rep_before = tft.GetHal().repeat_calls;
    tft.DrawLine(100, 30, 10, 30, bhl::color::kRed, 1U);
    assert(tft.GetHal().repeat_calls == rep_before + 1U);
    assert(tft.GetHal().At(10U, 30U) == bhl::color::kRed);
    assert(tft.GetHal().At(100U, 30U) == bhl::color::kRed);

    tft.DrawLine(-1000, 40, 1000, 40, bhl::color::kBlue, 1U);
    assert(tft.GetHal().At(0U, 40U) == bhl::color::kBlue);
    assert(tft.GetHal().At(319U, 40U) == bhl::color::kBlue);

    tft.DrawLine(10, 10, 20, 20, bhl::color::kYellow, 1U);
    for (uint16_t i = 10U; i <= 20U; ++i) {
        assert(tft.GetHal().At(i, i) == bhl::color::kYellow);
    }
}

void TestCircles() {
    bhl::Dng16724<MockHal> tft;
    assert(tft.Init());

    const std::array<int16_t, 6> kRadii = {0, 1, 2, 3, 7, 15};
    for (int16_t r : kRadii) {
        tft.Clear(bhl::color::kBlack);
        tft.FillCircle(160, 120, r, bhl::color::kBlue);
        // Every pixel inside FillCircle must be blue; outline on top must fit.
        assert(tft.GetHal().At(160U, 120U) == bhl::color::kBlue);
        assert(tft.GetHal().At(static_cast<uint16_t>(160 - r), 120U) ==
               bhl::color::kBlue);
        assert(tft.GetHal().At(static_cast<uint16_t>(160 + r), 120U) ==
               bhl::color::kBlue);
        assert(tft.GetHal().At(160U, static_cast<uint16_t>(120 - r)) ==
               bhl::color::kBlue);
        assert(tft.GetHal().At(160U, static_cast<uint16_t>(120 + r)) ==
               bhl::color::kBlue);

        tft.DrawCircle(160, 120, r, bhl::color::kWhite);
        // No pixel outside (r + 1) bounding box should be touched.
        assert(tft.GetHal().At(static_cast<uint16_t>(160 - r - 1), 120U) ==
               bhl::color::kBlack);
        assert(tft.GetHal().At(static_cast<uint16_t>(160 + r + 1), 120U) ==
               bhl::color::kBlack);
    }
}

void TestBitmapAndText() {
    bhl::Dng16724<MockHal> tft;
    assert(tft.Init());
    tft.Clear(bhl::color::kBlack);

    // Unclipped 2x2 bitmap should stream in a single WritePixels16 call.
    const std::array<uint16_t, 4> kBmp = {
        bhl::color::kRed,
        bhl::color::kGreen,
        bhl::color::kBlue,
        bhl::color::kWhite,
    };
    const uint32_t px_calls_before = tft.GetHal().pixels_calls;
    tft.DrawBitmap(10, 10, 2, 2, kBmp.data());
    assert(tft.GetHal().pixels_calls == px_calls_before + 1U);
    assert(tft.GetHal().At(10U, 10U) == bhl::color::kRed);
    assert(tft.GetHal().At(11U, 10U) == bhl::color::kGreen);
    assert(tft.GetHal().At(10U, 11U) == bhl::color::kBlue);
    assert(tft.GetHal().At(11U, 11U) == bhl::color::kWhite);

    // Partially clipped bitmap on left/top edge.
    tft.DrawBitmap(-1, -1, 2, 2, kBmp.data());
    assert(tft.GetHal().At(0U, 0U) == bhl::color::kWhite);

    // Text rendering: single-transaction fast path (scale 2) vs scale 5 fallback.
    tft.Clear(bhl::color::kBlack);
    const uint32_t text_calls_before = tft.GetHal().pixels_calls;
    tft.DrawChar(20, 20, 'A', bhl::color::kYellow, bhl::color::kNavy, 2U);
    // 7 glyph rows * scale 2 = 14 scanline bursts inside one transaction.
    assert(tft.GetHal().pixels_calls == text_calls_before + 14U);
    // 'A' top row has col 0 = 0, col 1..3 = 1, col 4 = 0, spacer = 0.
    assert(tft.GetHal().At(20U, 20U) == bhl::color::kNavy);
    assert(tft.GetHal().At(22U, 20U) == bhl::color::kYellow);
    assert(tft.GetHal().At(30U, 20U) == bhl::color::kNavy);

    // Multi-line DrawText + partial right-edge clipping + DrawTextf.
    tft.DrawText(312, 10, "AB", bhl::color::kWhite, bhl::color::kBlack, 2U);
    tft.DrawText(10, 60, "Hi!\nOK", bhl::color::kCyan, bhl::color::kBlack, 1U);
    tft.DrawTextf(10, 90, bhl::color::kGreen, bhl::color::kBlack, 2U,
                  "TEMP:%dC", 23);
    assert(bhl::Dng16724<MockHal>::TextWidth("TEST", 2U) == 48U);
    assert(bhl::Dng16724<MockHal>::TextWidth("AB\nCDEF", 1U) == 12U);
    assert(bhl::Dng16724<MockHal>::TextWidth(nullptr, 2U) == 0U);

    // Scale 5 fallback and non-printable fallback '?'.
    tft.DrawChar(200, 100, '\x01', bhl::color::kRed, bhl::color::kBlack, 5U);
    tft.DrawText(0, 0, nullptr, bhl::color::kWhite);
    tft.DrawChar(0, 0, 'X', bhl::color::kWhite, bhl::color::kBlack, 0U);

    // ProgressBar (0%, 50%, 150% clamped)
    tft.Clear(bhl::color::kBlack);
    tft.DrawProgressBar(10, 200, 102, 12, 50U, bhl::color::kGreen,
                        bhl::color::kDarkGray, bhl::color::kWhite);
    assert(tft.GetHal().At(10U, 200U) == bhl::color::kWhite);
    assert(tft.GetHal().At(11U, 201U) == bhl::color::kGreen);
    assert(tft.GetHal().At(60U, 201U) == bhl::color::kGreen);
    assert(tft.GetHal().At(61U, 201U) == bhl::color::kDarkGray);
    assert(tft.GetHal().At(110U, 201U) == bhl::color::kDarkGray);
    assert(tft.GetHal().At(111U, 211U) == bhl::color::kWhite);

    tft.DrawProgressBar(10, 220, 22, 10, 150U, bhl::color::kRed,
                        bhl::color::kDarkGray, bhl::color::kWhite);
    assert(tft.GetHal().At(30U, 225U) == bhl::color::kRed);
}

void TestMainSceneSimulation() {
    bhl::Dng16724<MockHal> tft;
    assert(tft.Init(bhl::Rotation::kLandscape90));

    constexpr int16_t kMapSize = 160;
    constexpr int16_t kMapX = 80;
    constexpr int16_t kMapY = 40;
    constexpr int16_t kEnvX = 248;
    constexpr int16_t kUnitX = 298;

    tft.Clear(bhl::color::kDarkBg);
    tft.DrawRect(kMapX, kMapY, kMapSize, kMapSize, bhl::color::kWhite, 2U);
    tft.DrawText(kEnvX, 6, "TEMP", bhl::color::kGray, bhl::color::kDarkBg, 1U);
    tft.DrawText(kUnitX, 15, "C", bhl::color::kGray, bhl::color::kDarkBg, 2U);
    tft.DrawText(kEnvX, 33, "HUM", bhl::color::kGray, bhl::color::kDarkBg, 1U);
    tft.DrawText(kUnitX, 42, "%", bhl::color::kGray, bhl::color::kDarkBg, 2U);
    tft.DrawText(kEnvX, 60, "PRESS", bhl::color::kGray, bhl::color::kDarkBg,
                 1U);
    tft.DrawText(kUnitX, 75, "hPa", bhl::color::kGray, bhl::color::kDarkBg,
                 1U);
    tft.DrawText(kEnvX, 87, "CO2", bhl::color::kGray, bhl::color::kDarkBg, 1U);
    tft.DrawText(kUnitX, 102, "ppm", bhl::color::kGray, bhl::color::kDarkBg,
                 1U);
    tft.DrawText(kEnvX, 114, "GAS", bhl::color::kGray, bhl::color::kDarkBg, 1U);
    tft.DrawText(kUnitX, 129, "ppm", bhl::color::kGray, bhl::color::kDarkBg,
                 1U);

    for (uint32_t cycle = 0U; cycle < 3U; ++cycle) {
        tft.FillRect(kMapX + 4, kMapY + 4, kMapSize - 8, kMapSize - 8,
                     bhl::color::kBlack);
        tft.FillRect(160, 44, 2, 31, bhl::color::kGray);
        tft.DrawLine(98, 60, 128, 66, bhl::color::kGreen, 2U);
        tft.DrawLine(128, 66, 118, 96, bhl::color::kGreen, 2U);
        tft.FillCircle(98, 60, 3, bhl::color::kCyan);
        tft.FillCircle(118, 96, 4, bhl::color::kYellow);

        const int kStep = static_cast<int>(cycle % 5U);
        const float kTempC = 22.5F + (static_cast<float>(kStep) * 0.5F);
        const int kHumidityPct = 45 + (kStep * 3);
        const int kPressureHpa = 1013 - kStep;
        const int kCo2Ppm = 480 + (kStep * 250);
        const int kGasPpm = 120 + (kStep * 140);

        tft.DrawTextf(kEnvX, 15, bhl::color::kWhite, bhl::color::kDarkBg, 2U,
                      "%4.1f", static_cast<double>(kTempC));
        tft.DrawTextf(kEnvX, 42, bhl::color::kCyan, bhl::color::kDarkBg, 2U,
                      "%4d", kHumidityPct);
        tft.DrawTextf(kEnvX, 69, bhl::color::kYellow, bhl::color::kDarkBg, 2U,
                      "%4d", kPressureHpa);
        tft.DrawTextf(kEnvX, 96, bhl::color::kGreen, bhl::color::kDarkBg, 2U,
                      "%4d", kCo2Ppm);
        tft.DrawTextf(kEnvX, 123, bhl::color::kGreen, bhl::color::kDarkBg, 2U,
                      "%4d", kGasPpm);
    }

    // Verify centered map and clean background margins.
    assert(tft.GetHal().At(0U, 0U) == bhl::color::kDarkBg);
    assert(tft.GetHal().At(80U, 40U) == bhl::color::kWhite);
    assert(tft.GetHal().At(239U, 199U) == bhl::color::kWhite);
    assert(tft.GetHal().At(160U, 44U) == bhl::color::kGray);
    assert(tft.GetHal().At(98U, 60U) == bhl::color::kCyan);
    assert(tft.GetHal().At(118U, 96U) == bhl::color::kYellow);
    assert(tft.GetHal().At(84U, 44U) == bhl::color::kBlack);
}

class AsyncMockHal : public MockHal {
  public:
    uint32_t async_calls = 0;
    uint32_t wait_calls = 0;

    void WritePixels16Async(const uint16_t* pixels, uint32_t count) {
        ++async_calls;
        WritePixels16(pixels, count);
    }

    void WaitAsync() { ++wait_calls; }
};

void TestAsyncBitmapAndFlush() {
    // Non-async HAL falls back transparently.
    bhl::Dng16724<MockHal> sync_tft;
    assert(sync_tft.Init(bhl::Rotation::kLandscape90));
    std::array<uint16_t, 4> patch = {
        bhl::color::kRed, bhl::color::kGreen, bhl::color::kBlue,
        bhl::color::kWhite,
    };
    sync_tft.DrawBitmapAsync(10, 20, 2, 2, patch.data());
    sync_tft.Flush();
    assert(sync_tft.GetHal().At(10U, 20U) == bhl::color::kRed);
    assert(sync_tft.GetHal().At(11U, 21U) == bhl::color::kWhite);

    // Async HAL uses WritePixels16Async and flushes CS cleanly on Flush().
    bhl::Dng16724<AsyncMockHal> async_tft;
    assert(async_tft.Init(bhl::Rotation::kLandscape90));
    async_tft.DrawBitmapAsync(10, 20, 2, 2, patch.data());
    assert(async_tft.GetHal().async_calls == 1U);
    assert(async_tft.GetHal().cs);
    async_tft.Flush();
    assert(async_tft.GetHal().wait_calls == 1U);
    assert(!async_tft.GetHal().cs);
    assert(async_tft.GetHal().At(10U, 20U) == bhl::color::kRed);
    assert(async_tft.GetHal().At(11U, 21U) == bhl::color::kWhite);
}

}  // namespace

int main() {
    TestColorHelpers();
    TestInitAndLifecycle();
    TestClippingAndPrimitives();
    TestCircles();
    TestBitmapAndText();
    TestMainSceneSimulation();
    TestAsyncBitmapAndFlush();
    std::printf("All display_driver tests passed!\n");
    return 0;
}
