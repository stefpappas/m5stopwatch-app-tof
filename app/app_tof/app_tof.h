/*
 * SPDX-FileCopyrightText: 2026 M5Stack Technology CO LTD
 *
 * SPDX-License-Identifier: MIT
 */
#pragma once
#include "view/view.h"
#include "../common/tof/vl53l0x.h"
#include <apps/common/key_manager/key_manager.h>
#include <mooncake.h>
#include <memory>

/**
 * Distance meter for the M5Stack Unit Mini ToF-90 (VL53L0X) on Grove PORT.A.
 * Tap the screen to hold/resume the reading; side buttons reset min/max.
 */
class AppTof : public mooncake::AppAbility {
public:
    AppTof();

    void onCreate() override;
    void onOpen() override;
    void onRunning() override;
    void onClose() override;

private:
    std::unique_ptr<input::KeyManager> _key_manager;
    std::unique_ptr<view::TofView> _view;
    std::unique_ptr<VL53L0X> _sensor;
    i2c_master_bus_handle_t _bus  = nullptr;
    i2c_master_dev_handle_t _dev  = nullptr;

    bool _sensor_ok = false;
    bool _hold      = false;
    int _live_mm    = 0;
    bool _live_valid = false;
    int _held_mm    = 0;
    bool _held_valid = false;
    int _min_mm     = 0;
    int _max_mm     = 0;
};
