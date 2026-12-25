/*
 * SPDX-FileCopyrightText: 2026 M5Stack Technology CO LTD
 *
 * SPDX-License-Identifier: MIT
 */
#pragma once

#include "tof_scene.h"
#include <array>
#include <cstdint>
#include <mooncake_ui/render/compositor.h>
#include <mooncake_ui/render/software_rasterizer.h>
#include <vector>

namespace view {

enum TofAction : int {
    kTofNone = -1,
    kTofTap  = 1,
};

class TofView {
public:
    TofView();

    int update(const TofScene& scene);

private:
    static constexpr int16_t StripRows = 16;

    void render(const TofScene& scene);

    bool _touch_down    = false;
    int _pending_action = kTofNone;
    bool _drawn_valid   = false;
    TofScene _drawn{};

    const mcui::render::DisplayCaps _caps;
    std::vector<uint16_t> _strip;
    std::array<mcui::render::DrawCmd, TofSceneCommands> _commands{};
    std::array<mcui::render::DrawCmd, TofSceneCommands> _previous{};
    mcui::render::DisplayList _list;
    mcui::render::SoftwareRasterizer _rasterizer;
    mcui::render::Compositor _compositor;
};

}  // namespace view
