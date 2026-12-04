// servo_mcp.h
// Letakkan di: main/boards/bread-compact-wifi-s3cam/servo_mcp.h
//
// Driver PCA9685 minimal + MCP tools untuk animatronic.
// Header-only, jadi tidak perlu ubah CMakeLists.
//
// Tool yang didaftarkan (sengaja sedikit, karena server membatasi jumlah tool):
//   self.servo.set_angle   -> gerakkan 1 servo ke sudut tertentu (0-180)
//   self.servo.release     -> matikan PWM (1 channel atau semua), servo lemas
//   self.animatronic.gesture -> gerakan siap pakai (nod, shake_head, dst.)

#pragma once

#include <driver/i2c_master.h>
#include <esp_log.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include <algorithm>
#include <atomic>
#include <cstdint>
#include <string>

#include "mcp_server.h"

#define SERVO_TAG "ServoMcp"

// ---------------------------------------------------------------------------
// PCA9685
// ---------------------------------------------------------------------------
class Pca9685 {
public:
    bool Init(i2c_master_bus_handle_t bus, uint8_t addr = 0x40, float freq_hz = 50.0f) {
        if (i2c_master_probe(bus, addr, 100) != ESP_OK) {
            ESP_LOGE(SERVO_TAG, "PCA9685 tidak ditemukan di alamat 0x%02X", addr);
            return false;
        }
        i2c_device_config_t cfg = {};
        cfg.dev_addr_length = I2C_ADDR_BIT_LEN_7;
        cfg.device_address = addr;
        cfg.scl_speed_hz = 400000;
        if (i2c_master_bus_add_device(bus, &cfg, &dev_) != ESP_OK) {
            ESP_LOGE(SERVO_TAG, "Gagal menambah device PCA9685");
            return false;
        }

        // prescale = round(25MHz / (4096 * freq)) - 1  (50Hz -> 121)
        uint8_t prescale = (uint8_t)(25000000.0f / (4096.0f * freq_hz) + 0.5f) - 1;
        WriteReg(kMode1, 0x10);        // sleep (wajib sebelum ubah prescale)
        WriteReg(kPrescale, prescale);
        WriteReg(kMode1, 0x20);        // wake + auto-increment
        vTaskDelay(pdMS_TO_TICKS(5));
        WriteReg(kMode1, 0xA0);        // restart
        ok_ = true;
        return true;
    }

    bool ok() const { return ok_; }

    // on=0, off=ticks (0..4095)
    void SetPwm(uint8_t ch, uint16_t ticks) {
        if (!ok_ || ch > 15) return;
        ticks = std::min<uint16_t>(ticks, 4095);
        uint8_t buf[5] = {(uint8_t)(kLed0OnL + 4 * ch), 0x00, 0x00,
                          (uint8_t)(ticks & 0xFF), (uint8_t)(ticks >> 8)};
        i2c_master_transmit(dev_, buf, sizeof(buf), 100);
    }

    // Full-off bit: output mati total, servo tidak menahan posisi
    void Off(uint8_t ch) {
        if (!ok_ || ch > 15) return;
        uint8_t buf[5] = {(uint8_t)(kLed0OnL + 4 * ch), 0x00, 0x00, 0x00, 0x10};
        i2c_master_transmit(dev_, buf, sizeof(buf), 100);
    }

private:
    static constexpr uint8_t kMode1 = 0x00;
    static constexpr uint8_t kLed0OnL = 0x06;
    static constexpr uint8_t kPrescale = 0xFE;

    void WriteReg(uint8_t reg, uint8_t val) {
        uint8_t buf[2] = {reg, val};
        i2c_master_transmit(dev_, buf, sizeof(buf), 100);
    }

    i2c_master_dev_handle_t dev_ = nullptr;
    bool ok_ = false;
};

// ---------------------------------------------------------------------------
// Konfigurasi servo. SESUAIKAN channel, batas sudut, dan center dengan
// rakitan fisikmu. Mulai dengan batas sempit dulu supaya mekanik tidak
// terbentur, lalu lebarkan pelan-pelan.
// ---------------------------------------------------------------------------
struct ServoDef {
    const char* name;
    uint8_t channel;   // channel PCA9685 (0-15)
    int min_angle;     // batas aman bawah
    int max_angle;     // batas aman atas
    int center;        // posisi netral
    bool invert;       // true kalau arah putarnya terbalik
};

static const ServoDef kServos[] = {
    {"jaw",       0, 70, 120,  80, false},  // rahang: kecil = tutup
    {"neck_pan",  1, 55, 125,  90, false},  // geleng kiri-kanan
    {"neck_tilt", 2, 65, 115,  90, false},  // angguk atas-bawah
};

// ---------------------------------------------------------------------------
// Servo + MCP tools
// ---------------------------------------------------------------------------
class ServoMcp {
public:
    // addr: ubah ke 0x41 dst. kalau bentrok dengan device lain di bus I2C
    ServoMcp(i2c_master_bus_handle_t bus, uint8_t addr = 0x40) {
        for (auto& a : angle_) a = -1;
        if (!pwm_.Init(bus, addr)) {
            return;  // tool tidak didaftarkan kalau PCA9685 tidak ada
        }
        CenterAll();
        RegisterTools();
    }

    // 500us = 0 derajat, 2400us = 180 derajat (aman untuk SG90)
    void SetAngle(uint8_t ch, int angle) {
        angle = std::clamp(angle, 0, 180);
        const float us = 500.0f + (angle / 180.0f) * (2400.0f - 500.0f);
        const uint16_t ticks = (uint16_t)(us * 4096.0f / 20000.0f + 0.5f);
        pwm_.SetPwm(ch, ticks);
        angle_[ch & 15] = angle;
    }

    // Gerak halus ke sudut target (blocking, panggil dari task, bukan dari ISR)
    void MoveTo(const ServoDef& s, int target, int duration_ms) {
        target = std::clamp(target, s.min_angle, s.max_angle);
        int physical_target = s.invert ? 180 - target : target;
        int from = angle_[s.channel];
        if (from < 0 || duration_ms <= 0) {
            SetAngle(s.channel, physical_target);
            vTaskDelay(pdMS_TO_TICKS(std::max(duration_ms, 20)));
            return;
        }
        const int steps = std::max(1, duration_ms / 20);
        for (int i = 1; i <= steps; i++) {
            SetAngle(s.channel, from + (physical_target - from) * i / steps);
            vTaskDelay(pdMS_TO_TICKS(20));
        }
    }

    void CenterAll() {
        for (const auto& s : kServos) {
            SetAngle(s.channel, s.invert ? 180 - s.center : s.center);
        }
    }

private:
    const ServoDef* Find(const char* name) const {
        for (const auto& s : kServos) {
            if (std::string(s.name) == name) return &s;
        }
        return nullptr;
    }

    void Move(const char* name, int target, int ms) {
        if (auto s = Find(name)) MoveTo(*s, target, ms);
    }
    int Center(const char* name) const {
        auto s = Find(name);
        return s ? s->center : 90;
    }

    void RunGesture(const std::string& g) {
        const int pan = Center("neck_pan");
        const int tilt = Center("neck_tilt");
        const int jaw = Center("jaw");

        if (g == "nod") {
            for (int i = 0; i < 2; i++) {
                Move("neck_tilt", tilt + 20, 250);
                Move("neck_tilt", tilt - 8, 250);
            }
            Move("neck_tilt", tilt, 250);
        } else if (g == "shake_head") {
            for (int i = 0; i < 2; i++) {
                Move("neck_pan", pan - 25, 250);
                Move("neck_pan", pan + 25, 350);
            }
            Move("neck_pan", pan, 250);
        } else if (g == "look_left") {
            Move("neck_pan", pan - 35, 400);
        } else if (g == "look_right") {
            Move("neck_pan", pan + 35, 400);
        } else if (g == "open_jaw") {
            Move("jaw", jaw + 30, 200);
        } else if (g == "talk") {
            for (int i = 0; i < 4; i++) {
                Move("jaw", jaw + 25, 120);
                Move("jaw", jaw, 120);
            }
        } else if (g == "center") {
            Move("neck_pan", pan, 300);
            Move("neck_tilt", tilt, 300);
            Move("jaw", jaw, 300);
        }
    }

    void RegisterTools() {
        auto& mcp = McpServer::GetInstance();

        mcp.AddTool(
            "self.servo.set_angle",
            "Gerakkan satu servo animatronic ke sudut tertentu (0-180 derajat). "
            "Channel 0=rahang, 1=leher kiri-kanan, 2=leher atas-bawah. "
            "Pakai untuk kontrol presisi; untuk gerakan umum lebih baik pakai self.animatronic.gesture.",
            PropertyList({Property("channel", kPropertyTypeInteger, 0, 15),
                          Property("angle", kPropertyTypeInteger, 0, 180)}),
            [this](const PropertyList& properties) -> ReturnValue {
                int ch = properties["channel"].value<int>();
                int angle = properties["angle"].value<int>();
                // Hormati batas aman kalau channel ini terdaftar
                for (const auto& s : kServos) {
                    if (s.channel == ch) {
                        angle = std::clamp(angle, s.min_angle, s.max_angle);
                        if (s.invert) angle = 180 - angle;
                        break;
                    }
                }
                SetAngle((uint8_t)ch, angle);
                return true;
            });

        mcp.AddTool(
            "self.servo.release",
            "Matikan sinyal servo sehingga servo lemas dan berhenti berdengung. "
            "channel -1 = semua servo, 0-15 = satu servo.",
            PropertyList({Property("channel", kPropertyTypeInteger, -1, -1, 15)}),
            [this](const PropertyList& properties) -> ReturnValue {
                int ch = properties["channel"].value<int>();
                if (ch < 0) {
                    for (uint8_t i = 0; i < 16; i++) pwm_.Off(i);
                } else {
                    pwm_.Off((uint8_t)ch);
                }
                return true;
            });

        mcp.AddTool(
            "self.animatronic.gesture",
            "Jalankan gerakan siap pakai pada animatronic. Nilai name: "
            "nod (mengangguk, setuju), shake_head (menggeleng, tidak setuju), "
            "look_left, look_right, open_jaw, talk (rahang membuka-menutup), center (kembali netral).",
            PropertyList({Property("name", kPropertyTypeString)}),
            [this](const PropertyList& properties) -> ReturnValue {
                std::string name = properties["name"].value<std::string>();
                if (busy_.exchange(true)) {
                    return false;  // masih menjalankan gerakan sebelumnya
                }
                auto* arg = new GestureArg{this, name};
                if (xTaskCreate(
                        [](void* p) {
                            auto* a = static_cast<GestureArg*>(p);
                            a->self->RunGesture(a->name);
                            a->self->busy_ = false;
                            delete a;
                            vTaskDelete(nullptr);
                        },
                        "gesture", 4096, arg, 3, nullptr) != pdPASS) {
                    busy_ = false;
                    delete arg;
                    return false;
                }
                return true;
            });
    }

    struct GestureArg {
        ServoMcp* self;
        std::string name;
    };

    Pca9685 pwm_;
    int angle_[16];
    std::atomic<bool> busy_{false};
};