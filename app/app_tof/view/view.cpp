/*
 * SPDX-FileCopyrightText: 2026 M5Stack Technology CO LTD
 *
 * SPDX-License-Identifier: MIT
 */
#include "view.h"
#include <hal/hal.h>

namespace {

constexpr auto BackgroundColor = mcui::render::Color::FromHex(0x05070c);

bool same_scene(const view::TofScene& a, const view::TofScene& b)
{
    return a.mm == b.mm && a.min_mm == b.min_mm && a.max_mm == b.max_mm && a.valid == b.valid &&
           a.hold == b.hold && a.sensor_ok == b.sensor_ok;
}

}  // namespace

namespace view {

TofView::TofView()
    : _caps(GetHAL().getMooncakeDisplay().Caps()),
      _strip(_caps.width * StripRows),
      _list(_commands.data(), _commands.size()),
      _compositor(GetHAL().getMooncakeDisplay(), _rasterizer,
                  {.mode              = mcui::render::RenderMode::kPartialStrip,
                   .primary_surface   = {_strip.data(), _caps.width, StripRows, _caps.width, _caps.format},
                   .prev_cmd_storage  = _previous.data(),
                   .prev_cmd_capacity = _previous.size(),
                   .clear_color       = BackgroundColor})
{
}

int TofView::update(const TofScene& scene)
{
    if (GetHAL().refreshMooncakeFrameIfNeeded(_compositor)) {
        _touch_down  = false;
        _drawn_valid = false;
    }

    const mcui::render::Rect screen{0, 0, _caps.width, _caps.height};
    const auto touch = GetHAL().getTouchPoint();
    const bool down =
        touch.num > 0 && screen.Contains({int16_t(touch.x), int16_t(touch.y), 1, 1});
    if (down && !_touch_down) {
        _pending_action = kTofTap;
    }
    _touch_down = down;

    if (!_drawn_valid || !same_scene(scene, _drawn)) {
        render(scene);
        _drawn       = scene;
        _drawn_valid = true;
    }

    const int action = _pending_action;
    _pending_action  = kTofNone;
    return action;
}

void TofView::render(const TofScene& scene)
{
    const mcui::render::Rect screen{0, 0, _caps.width, _caps.height};
    _list.Clear();
    mcui::render::Canvas canvas(_list, screen);
    draw_tof_scene(canvas, screen, scene);
    _compositor.RenderFrame(_list);
}

}  // namespace view
