/*
 * SPDX-FileCopyrightText: 2026 M5Stack Technology CO LTD
 *
 * SPDX-License-Identifier: MIT
 */
#include "tof_sensor.h"
#include <hal/hal.h>
#include <mooncake_log.h>
#include <driver/uart.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

namespace {
constexpr const char* kTag = "TofSensor";
constexpr int kSdaPin     = 10;
constexpr int kSclPin     = 11;
constexpr int kTofAddress = 0x29;
}

bool TofSensor::begin()
{
    if (_ready) {
        return true;
    }
    end();

    // Grove PORT.A may still be owned by the AudioPlayer UART.
    if (uart_is_driver_installed(UART_NUM_1)) {
        uart_driver_delete(UART_NUM_1);
    }
    GetHAL().setGrovePower(true);
    _powered = true;
    vTaskDelay(pdMS_TO_TICKS(100));

    const auto make_bus = [&](int sda, int scl) -> bool {
        i2c_master_bus_config_t bus_conf = {};
        bus_conf.i2c_port                 = I2C_NUM_1;
        bus_conf.sda_io_num               = gpio_num_t(sda);
        bus_conf.scl_io_num               = gpio_num_t(scl);
        bus_conf.clk_source               = I2C_CLK_SRC_DEFAULT;
        bus_conf.glitch_ignore_cnt        = 7;
        bus_conf.flags.enable_internal_pullup = true;
        if (i2c_new_master_bus(&bus_conf, &_bus) != ESP_OK || _bus == nullptr) {
            _bus = nullptr;
            return false;
        }
        if (i2c_master_probe(_bus, kTofAddress, 100) != ESP_OK) {
            i2c_del_master_bus(_bus);
            _bus = nullptr;
            return false;
        }
        return true;
    };

    if (!make_bus(kSdaPin, kSclPin) && !make_bus(kSclPin, kSdaPin)) {
        mclog::tagError(kTag, "ToF not found on Grove PORT.A");
        end();
        return false;
    }

    i2c_device_config_t dev_conf = {};
    dev_conf.dev_addr_length     = I2C_ADDR_BIT_LEN_7;
    dev_conf.device_address      = kTofAddress;
    dev_conf.scl_speed_hz        = 100000;
    if (i2c_master_bus_add_device(_bus, &dev_conf, &_dev) != ESP_OK) {
        _dev = nullptr;
        end();
        return false;
    }

    _sensor = std::make_unique<VL53L0X>();
    _sensor->setDevice(_dev);
    _sensor->setTimeout(1500);
    if (!_sensor->init_m5()) {
        mclog::tagError(kTag, "VL53L0X init failed stage {}", int(_sensor->init_stage));
        end();
        return false;
    }
    _sensor->startPeriodicM5();
    _ready   = true;
    _last_mm = 8190;
    mclog::tagInfo(kTag, "ToF ready (stage {})", int(_sensor->init_stage));
    return true;
}

bool TofSensor::poll(int& mm)
{
    if (!_ready || !_sensor) {
        return false;
    }
    bool got = false;
    uint16_t sample = 0;
    while (_sensor->tryReadRange(sample)) {
        _last_mm = int(sample);
        got      = true;
    }
    if (got) {
        mm = _last_mm;
    }
    return got;
}

void TofSensor::end()
{
    if (_sensor) {
        if (_ready) {
            _sensor->stopContinuous();
        }
        _sensor.reset();
    }
    if (_dev != nullptr) {
        i2c_master_bus_rm_device(_dev);
        _dev = nullptr;
    }
    if (_bus != nullptr) {
        i2c_del_master_bus(_bus);
        _bus = nullptr;
    }
    if (_powered) {
        GetHAL().setGrovePower(false);
        _powered = false;
    }
    _ready = false;
}
