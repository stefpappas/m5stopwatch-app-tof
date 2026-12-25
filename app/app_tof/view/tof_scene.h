/*
 * SPDX-FileCopyrightText: 2026 M5Stack Technology CO LTD
 *
 * SPDX-License-Identifier: MIT
 */
#pragma once
#include <array>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <UiMontserrat24.h>
#include <UiMontserrat28.h>
#include <UiMontserrat36.h>
#include <mooncake_ui/render/canvas.h>

namespace view {

inline constexpr int TofSceneCommands = 20;
inline constexpr int TofMaxMm         = 2000;

struct TofScene {
    int mm         = 0;
    int min_mm     = 0;
    int max_mm     = 0;
    bool valid     = false;
    bool hold      = false;
    bool sensor_ok = true;
};

inline void draw_tof_scene(mcui::render::Canvas& canvas, const mcui::render::Rect& screen,
                           const TofScene& scene)
{
    using namespace mcui::render;

    constexpr auto Bg      = Color::FromHex(0x05070c);
    constexpr auto TextCol = Color::FromHex(0xe6edf5);
    constexpr auto DimCol  = Color::FromHex(0x8ea0b5);
    constexpr auto Accent  = Color::FromHex(0x38bdf8);
    constexpr auto Amber   = Color::FromHex(0xfbbf24);
    constexpr auto Red     = Color::FromHex(0xfb7185);
    constexpr auto RingBg  = Color::FromHex(0x162334);
    constexpr auto InnerBg = Color::FromHex(0x0a101c);

    const int cx = screen.x + screen.width / 2;
    const int cy = screen.y + screen.height / 2;

    canvas.FillRect(1, screen, Bg);

    const auto centered_text = [&](uint32_t id, int center_x, int top_y, const char* str,
                                   const BitmapFont& font, Color color) {
        const auto size = font.MeasureText(str, std::strlen(str));
        canvas.Text(id, {int16_t(center_x - size.width / 2), int16_t(top_y)}, str, font, color);
    };

    centered_text(2, cx, 28, "ToF 90", UiMontserrat28, TextCol);

    const int gauge_cy = cy - 10;
    const int outer_r  = 150;
    const int inner_r  = 136;

    canvas.RoundRect(4, {int16_t(cx - outer_r), int16_t(gauge_cy - outer_r), int16_t(outer_r * 2),
                         int16_t(outer_r * 2)},
                     outer_r, RingBg);
    canvas.RoundRect(5, {int16_t(cx - inner_r), int16_t(gauge_cy - inner_r), int16_t(inner_r * 2),
                         int16_t(inner_r * 2)},
                     inner_r, InnerBg);

    const bool ranging = scene.sensor_ok && scene.valid;
    if (scene.sensor_ok && scene.valid) {
        int portion = scene.mm;
        if (portion < 0) portion = 0;
        if (portion > TofMaxMm) portion = TofMaxMm;
        if (portion > 0) {
            const int16_t end_deg10 = int16_t(-900 + (portion * 3600) / TofMaxMm);
            canvas.Arc(6, {int16_t(cx), int16_t(gauge_cy)}, int16_t((outer_r + inner_r) / 2),
                       int16_t(outer_r - inner_r), -900, end_deg10,
                       scene.hold ? Amber : Accent);
        }
    }

    // Status line.
    char status[32] = "tap to hold";
    Color status_col = DimCol;
    if (!scene.sensor_ok) {
        std::snprintf(status, sizeof(status), "no ToF sensor");
        status_col = Red;
    } else if (scene.hold) {
        std::snprintf(status, sizeof(status), "HOLD");
        status_col = Amber;
    } else if (!scene.valid) {
        std::snprintf(status, sizeof(status), "out of range");
        status_col = DimCol;
    }
    centered_text(3, cx, 98, status, UiMontserrat24, status_col);

    if (scene.sensor_ok && scene.valid) {
        char value[12];
        std::snprintf(value, sizeof(value), "%d", scene.mm);
        centered_text(7, cx, 158, value, UiMontserrat36, TextCol);
        centered_text(8, cx, 204, "mm", UiMontserrat24, DimCol);
        char cm[16];
        std::snprintf(cm, sizeof(cm), "%.1f cm", float(scene.mm) / 10.0f);
        centered_text(9, cx, 232, cm, UiMontserrat24, ranging ? Accent : DimCol);
    } else {
        centered_text(7, cx, 162, "---", UiMontserrat28, DimCol);
    }

    char minmax[40];
    if (scene.min_mm > 0) {
        std::snprintf(minmax, sizeof(minmax), "min %d  max %d", scene.min_mm, scene.max_mm);
    } else {
        std::snprintf(minmax, sizeof(minmax), "min --  max --");
    }
    centered_text(10, cx, 382, minmax, UiMontserrat24, DimCol);
}

}  // namespace view
