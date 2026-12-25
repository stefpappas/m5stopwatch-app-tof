/*
 * SPDX-FileCopyrightText: 2026 M5Stack Technology CO LTD
 *
 * SPDX-License-Identifier: MIT
 */
#pragma once
#include "vl53l0x.h"
#include <driver/i2c_master.h>
#include <memory>

/**
 * Shared access to the M5Stack Unit Mini ToF-90 (VL53L0X) on Grove PORT.A.
 * begin() powers Grove 5V, releases the UART if needed, probes both Grove pin
 * orders and starts continuous long-range measurement.
 */
class TofSensor {
public:
    ~TofSensor() { end(); }

    bool begin();
    void end();
    bool ready() const { return _ready; }

    /** Poll the sensor; returns true when at least one new sample arrived. */
    bool poll(int& mm);
    int last_mm() const { return _last_mm; }

private:
    i2c_master_bus_handle_t _bus = nullptr;
    i2c_master_dev_handle_t _dev = nullptr;
    std::unique_ptr<VL53L0X> _sensor;
    bool _ready   = false;
    bool _powered = false;
    int _last_mm  = 8190;
};
