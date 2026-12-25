/*
 * SPDX-FileCopyrightText: 2026 M5Stack Technology CO LTD
 *
 * SPDX-License-Identifier: MIT
 */
#include "app_tof.h"
#include <icon_tof.h>
#include <hal/hal.h>
#include <mooncake_log.h>
#include <driver/uart.h>
#include <algorithm>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

using namespace mooncake;

namespace {
constexpr int kSdaPin      = 10;  // Grove PORT.A white
constexpr int kSclPin      = 11;  // Grove PORT.A yellow
constexpr int kTofAddress  = 0x29;
}

AppTof::AppTof()
{
    setAppInfo().name = "ToF 90";
    setAppInfo().icon = const_cast<mcui::render::SurfaceView*>(&stopwatch_assets::icon_tof);
}

void AppTof::onCreate()
{
    mclog::tagInfo(getAppInfo().name, "on create");
}

void AppTof::onOpen()
{
    mclog::tagInfo(getAppInfo().name, "on open");

    _key_manager = std::make_unique<input::KeyManager>();
    _view        = std::make_unique<view::TofView>();

    // Grove PORT.A was used as UART by the AudioPlayer app; release it for I2C.
    if (uart_is_driver_installed(UART_NUM_1)) {
        uart_driver_delete(UART_NUM_1);
    }
    GetHAL().setGrovePower(true);
    vTaskDelay(pdMS_TO_TICKS(100));  // let the VL53L0X boot after power-up

    _sensor_ok = false;
    _hold      = false;
    _live_mm   = 0;
    _live_valid = false;
    _held_mm   = 0;
    _held_valid = false;
    _min_mm    = 0;
    _max_mm    = 0;

    const auto make_bus = [&](int sda, int scl) -> bool {
        i2c_master_bus_config_t bus_conf = {};
        bus_conf.i2c_port = I2C_NUM_1;
        bus_conf.sda_io_num = gpio_num_t(sda);
        bus_conf.scl_io_num = gpio_num_t(scl);
        bus_conf.clk_source = I2C_CLK_SRC_DEFAULT;
        bus_conf.glitch_ignore_cnt = 7;
        bus_conf.flags.enable_internal_pullup = true;
        esp_err_t err = i2c_new_master_bus(&bus_conf, &_bus);
        if (err != ESP_OK || _bus == nullptr) {
            mclog::tagError(getAppInfo().name, "i2c_new_master_bus failed {} (sda {} scl {})",
                            int(err), sda, scl);
            _bus = nullptr;
            return false;
        }
        err = i2c_master_probe(_bus, kTofAddress, 100);
        mclog::tagInfo(getAppInfo().name, "i2c probe sda {} scl {}: {}", sda, scl,
                       err == ESP_OK ? "found 0x29" : "no device");
        if (err != ESP_OK) {
            i2c_del_master_bus(_bus);
            _bus = nullptr;
            return false;
        }
        return true;
    };

    // Try SDA=10/SCL=11 first, then swapped (Grove pin order can be either way).
    bool bus_ok = make_bus(kSdaPin, kSclPin);
    if (!bus_ok) {
        bus_ok = make_bus(kSclPin, kSdaPin);
    }
    if (bus_ok && _bus != nullptr) {
        i2c_device_config_t dev_conf = {};
        dev_conf.dev_addr_length = I2C_ADDR_BIT_LEN_7;
        dev_conf.device_address  = kTofAddress;
        dev_conf.scl_speed_hz    = 100000;
        if (i2c_master_bus_add_device(_bus, &dev_conf, &_dev) != ESP_OK) {
            _dev = nullptr;
        }
    }
    if (_dev != nullptr) {
        _sensor = std::make_unique<VL53L0X>();
        _sensor->setDevice(_dev);
        // Must be set before init(): the calibration waits spin on interrupt flags and
        // would otherwise hang forever if the sensor does not answer properly.
        _sensor->setTimeout(1500);  // calibration on real hardware takes >100 ms
        mclog::tagInfo(getAppInfo().name, "VL53L0X init (M5 seq)...");
        const int64_t t0 = esp_timer_get_time();
        if (_sensor->init_m5()) {
            _sensor->startPeriodicM5();
            _sensor_ok = true;
            mclog::tagInfo(getAppInfo().name, "VL53L0X ready");
            mclog::tagInfo(getAppInfo().name, "VL53L0X ready in {} ms (stage {} dbg start={:#04x} irq={:#04x})",
                           int((esp_timer_get_time() - t0) / 1000), int(_sensor->init_stage),
                           int(_sensor->dbg_start), int(_sensor->dbg_irq));
        } else {
            mclog::tagError(getAppInfo().name, "VL53L0X init failed status {} stage {} after {} ms",
                            int(_sensor->last_status), int(_sensor->init_stage),
                            int((esp_timer_get_time() - t0) / 1000));
            mclog::tagError(getAppInfo().name, "regs ID={:#04x} REV={:#04x} 0x83={:#04x} 0x44={:#04x} 0x01={:#04x} 0x89={:#04x} 0xFF={:#04x}",
                            int(_sensor->readReg(0xC0)), int(_sensor->readReg(0xC2)),
                            int(_sensor->readReg(0x83)), int(_sensor->readReg(0x44)),
                            int(_sensor->readReg(0x01)), int(_sensor->readReg(0x89)),
                            int(_sensor->readReg(0xFF)));
        }
    } else {
        mclog::tagError(getAppInfo().name, "ToF not found on I2C 0x{:02X}", kTofAddress);
    }
}

void AppTof::onRunning()
{
    if (_key_manager) {
        const auto ev = _key_manager->update();
        if (ev == input::KeyEvent::GoHome) {
            close();
            return;
        }
        if (ev == input::KeyEvent::GoPrevious || ev == input::KeyEvent::GoNext) {
            _min_mm = 0;
            _max_mm = 0;
            mclog::tagInfo(getAppInfo().name, "min/max reset");
        }
    }

    if (_sensor_ok && _sensor) {
        uint16_t mm = 0;
        while (_sensor->tryReadRange(mm)) {
            _live_mm    = int(mm);
            _live_valid = (mm >= 3 && mm <= view::TofMaxMm);
            if (_live_valid) {
                if (_min_mm == 0 || _live_mm < _min_mm) _min_mm = _live_mm;
                if (_max_mm == 0 || _live_mm > _max_mm) _max_mm = _live_mm;
            }
        }
    }

    if (!_view) {
        return;
    }

    view::TofScene scene;
    scene.sensor_ok = _sensor_ok;
    scene.hold      = _hold;
    scene.mm        = _hold ? _held_mm : _live_mm;
    scene.valid     = _hold ? _held_valid : _live_valid;
    scene.min_mm    = _min_mm;
    scene.max_mm    = _max_mm;

    const int action = _view->update(scene);
    if (action == view::kTofTap && _sensor_ok) {
        if (_hold) {
            _hold = false;
        } else {
            _hold       = true;
            _held_mm    = _live_mm;
            _held_valid = _live_valid;
        }
        mclog::tagInfo(getAppInfo().name, "hold {}", _hold ? "on" : "off");
    }
}

void AppTof::onClose()
{
    mclog::tagInfo(getAppInfo().name, "on close");

    if (_sensor) {
        if (_sensor_ok) {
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
    GetHAL().setGrovePower(false);
    _key_manager.reset();
    _view.reset();
}
