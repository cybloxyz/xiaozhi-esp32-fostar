// servo_mcp.h
// Letakkan di: main/boards/bread-compact-wifi-s3cam/servo_mcp.h
//
// Animatronic 8 servo lewat PCA9685. Sebagian besar gerakan OTOMATIS:
//   servo1 telinga      : bolak-balik tiap 5 detik (total 30 derajat)
//   servo2 leher angguk : angguk-angguk (emosi "setuju" atau tool gesture)
//   servo3 leher geleng : geleng-geleng (emosi "marah" atau tool gesture)
//   servo4 kelopak atas : berkedip acak tiap beberapa detik
//   servo5 mulut        : buka-tutup selama device berbicara
//   servo6 mata kiri-kanan : melirik acak, atau melihat ke arah tertentu saat disuruh
//   servo7 mata atas-bawah : melihat atas/bawah pada emosi tertentu
//   servo8 kelopak bawah: berkedip bersamaan dengan kelopak atas
//
// Servo N dipasang di channel PCA9685 nomor (N-1), kecuali kamu ubah tabel kServos.
//
// KALIBRASI: nilai di tabel kServos hanya nilai bawaan. Nilai hasil kalibrasi
// disimpan di NVS (namespace "servo_cal") dan dimuat saat boot, jadi menyetel
// servo tidak perlu build/flash ulang. Lihat tool self.servo.calibrate.
//
// Tool MCP (sengaja cuma 3):
//   self.animatronic.gesture  -> nod / shake_head
//   self.animatronic.look_at  -> lihat kiri / kanan / depan (ke arah manusia)
//   self.servo.calibrate      -> kalibrasi (move, set_center, set_min, set_max,
//                                set_invert, show, save, reset)
//
// WAJIB: hook emosi di application.cc (g_emotion_hook), kalau tidak build gagal
// dengan "undefined reference to g_emotion_hook".

#pragma once

#include <driver/i2c_master.h>
#include <esp_log.h>
#include <esp_random.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <nvs.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <mutex>
#include <string>

#include "application.h"
#include "mcp_server.h"

#define SERVO_TAG "ServoMcp"

// Didefinisikan di application.cc, dipanggil setiap server mengirim emosi
extern void (*g_emotion_hook)(const char* emotion);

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
        cfg.scl_speed_hz = 100000;  // bus dibagi dengan SCCB kamera
        if (i2c_master_bus_add_device(bus, &cfg, &dev_) != ESP_OK) {
            ESP_LOGE(SERVO_TAG, "Gagal menambah device PCA9685");
            return false;
        }

        // prescale = round(25MHz / (4096 * freq)) - 1  (50Hz -> 121)
        uint8_t prescale = (uint8_t)(25000000.0f / (4096.0f * freq_hz) + 0.5f) - 1;
        WriteReg(kMode1, 0x10);  // sleep (wajib sebelum ubah prescale)
        WriteReg(kPrescale, prescale);
        WriteReg(kMode1, 0x20);  // wake + auto-increment
        vTaskDelay(pdMS_TO_TICKS(5));
        WriteReg(kMode1, 0xA0);  // restart
        ok_ = true;
        return true;
    }

    // on=0, off=ticks (0..4095)
    void SetPwm(uint8_t ch, uint16_t ticks) {
        if (!ok_ || ch > 15) return;
        ticks = std::min<uint16_t>(ticks, 4095);
        uint8_t buf[5] = {(uint8_t)(kLed0OnL + 4 * ch), 0x00, 0x00,
                          (uint8_t)(ticks & 0xFF), (uint8_t)(ticks >> 8)};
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
// NILAI BAWAAN. Nilai ini dipakai kalau belum ada kalibrasi tersimpan di NVS.
// Kalibrasi tiap servo lewat tool self.servo.calibrate, lalu "save".
// ---------------------------------------------------------------------------
enum ServoRole {
    SV_EAR = 0,   // servo1
    SV_NOD,       // servo2
    SV_SHAKE,     // servo3
    SV_LID_UP,    // servo4
    SV_MOUTH,     // servo5
    SV_EYE_X,     // servo6
    SV_EYE_Y,     // servo7
    SV_LID_LOW,   // servo8
    SV_COUNT
};

struct ServoDef {
    const char* name;
    uint8_t channel;   // channel PCA9685 (0-15)
    int min_angle;     // batas aman bawah
    int max_angle;     // batas aman atas
    int center;        // posisi netral (telinga: tengah, kelopak: terbuka, mulut: tertutup)
    bool invert;       // true kalau arah putarnya terbalik
};

// Urutan baris HARUS sama dengan enum ServoRole di atas
static const ServoDef kServos[SV_COUNT] = {
    {"ear",         0,  60, 120, 90, false},  // servo1 telinga0
    {"neck_nod",    1,  70, 110, 90, false},  // servo2 angguk1
    {"neck_shake",  2,  60, 120, 90, false},  // servo3 geleng2
    {"eyelid_up",   3,  40, 100, 90, false},  // servo4 kelopak atas (center = terbuka)3
    {"mouth",       4,  75, 115, 80, false},  // servo5 mulut (center = tertutup, + = membuka)4
    {"eye_x",       5,  65, 115, 90, false},  // servo6 mata kiri-kanan (+ = kanan)5
    {"eye_y",       6,  75, 105, 90, false},  // servo7 mata atas-bawah (+ = atas)6
    {"eyelid_low",  7,  70, 120, 90, false},  // servo8 kelopak bawah (center = terbuka)7
};

// Besar gerakan relatif terhadap center (derajat)
constexpr int kEarSwing = 15;            // +-15 = total 30 derajat
constexpr uint32_t kEarPeriodMs = 5000;  // telinga bergerak tiap 5 detik
constexpr int kUpperLidClose = -25;      // kelopak atas menutup (balik tandanya kalau terbalik)
constexpr int kLowerLidClose = 15;       // kelopak bawah menutup (balik tandanya kalau terbalik)
constexpr int kEyeSideOffset = 25;       // melihat kiri/kanan saat disuruh
constexpr int kEyeUpOffset = 15;         // melihat atas
constexpr int kEyeDownOffset = -15;      // melihat bawah
constexpr uint32_t kNeckCooldownMs = 6000;   // jeda minimal angguk/geleng otomatis
constexpr int kCalibrationMargin = 60;       // saat kalibrasi, boleh melewati batas sejauh ini
constexpr uint32_t kManualHoldMs = 15000;    // lama servo yang sedang dikalibrasi "dikunci"

// Emosi dari server -> reaksi otomatis. Ubah sesuai selera.
static const char* const kNodEmotions[] = {"happy", "laughing", "loving", "delicious", "confident"};
static const char* const kShakeEmotions[] = {"angry"};
static const char* const kLookUpEmotions[] = {"thinking", "confused"};
static const char* const kLookDownEmotions[] = {"sad", "crying", "embarrassed", "sleepy"};

template <size_t N>
static bool EmotionIn(const char* const (&list)[N], const std::string& e) {
    for (size_t i = 0; i < N; i++) {
        if (e == list[i]) return true;
    }
    return false;
}

// ---------------------------------------------------------------------------
// Mesin gerak + perilaku + kalibrasi NVS + tool MCP
// ---------------------------------------------------------------------------
class ServoMcp {
public:
    ServoMcp(i2c_master_bus_handle_t bus, uint8_t addr = 0x40) {
        if (!pwm_.Init(bus, addr)) {
            return;  // tanpa PCA9685: tidak ada tool, tidak ada task
        }
        const uint32_t now = NowMs();
        for (int i = 0; i < SV_COUNT; i++) {
            ch_[i].def = kServos[i];
        }
        const bool from_nvs = LoadNvs();
        ESP_LOGI(SERVO_TAG, "Kalibrasi servo dimuat dari %s", from_nvs ? "NVS" : "tabel bawaan");
        for (int i = 0; i < SV_COUNT; i++) {
            ch_[i].cur = ch_[i].from = ch_[i].to = (float)ch_[i].def.center;
            Write(i, true);
        }
        next_blink_ = now + 3000;
        next_eye_x_ = now + 2000;
        next_ear_ = now + 2000;

        Self() = this;
        g_emotion_hook = &ServoMcp::EmotionHook;
        RegisterTools();
        xTaskCreate(&ServoMcp::TaskEntry, "servo_behavior", 6144, this, 3, nullptr);
    }

    static void EmotionHook(const char* emotion) {
        if (Self() != nullptr) Self()->OnEmotion(emotion);
    }

private:
    struct Step {
        int16_t offset;     // relatif terhadap center
        uint16_t move_ms;   // lama bergerak ke offset ini
        uint16_t hold_ms;   // lama menahan sebelum langkah berikutnya
    };
    static constexpr int kMaxSteps = 8;

    struct Chan {
        ServoDef def{};     // salinan yang bisa diubah oleh kalibrasi
        float cur = 0, from = 0, to = 0;
        uint32_t t0 = 0, dur = 0;
        Step seq[kMaxSteps] = {};
        int seq_n = 0, seq_i = 0;
        uint32_t seq_next = 0;
        uint32_t manual_until = 0;
        bool manual_flag = false;
        int last_written = -1;
    };

    // Format penyimpanan NVS
    struct CalEntry {
        int16_t min_angle;
        int16_t max_angle;
        int16_t center;
        uint8_t invert;
        uint8_t reserved;
    };
    struct CalBlob {
        uint32_t magic;
        uint8_t version;
        uint8_t count;
        uint8_t pad[2];
        CalEntry e[SV_COUNT];
    };
    static constexpr uint32_t kCalMagic = 0x53564F43;  // "SVOC"
    static constexpr uint8_t kCalVersion = 1;

    static ServoMcp*& Self() {
        static ServoMcp* p = nullptr;
        return p;
    }
    static void TaskEntry(void* arg) { static_cast<ServoMcp*>(arg)->Loop(); }

    static uint32_t NowMs() { return (uint32_t)(esp_timer_get_time() / 1000); }
    static bool Due(uint32_t now, uint32_t t) { return (int32_t)(now - t) >= 0; }
    static Step S(int offset, int move_ms, int hold_ms) {
        return Step{(int16_t)offset, (uint16_t)move_ms, (uint16_t)hold_ms};
    }

    int CenterOf(int role) const { return ch_[role].def.center; }

    // 500us = 0 derajat, 2400us = 180 derajat (aman untuk SG90)
    void SetAngle(uint8_t channel, int angle) {
        angle = std::clamp(angle, 0, 180);
        const float us = 500.0f + (angle / 180.0f) * (2400.0f - 500.0f);
        const uint16_t ticks = (uint16_t)(us * 4096.0f / 20000.0f + 0.5f);
        pwm_.SetPwm(channel, ticks);
    }

    void Write(int i, bool force = false) {
        Chan& c = ch_[i];
        int logical = std::clamp((int)lroundf(c.cur), 0, 180);
        int physical = c.def.invert ? 180 - logical : logical;
        if (!force && physical == c.last_written) return;
        c.last_written = physical;
        SetAngle(c.def.channel, physical);
    }

    // Gerak tanpa batas/kunci (dipakai kalibrasi)
    void GoRaw(int i, float logical, uint32_t ms, uint32_t now) {
        Chan& c = ch_[i];
        c.from = c.cur;
        c.to = logical;
        c.t0 = now;
        c.dur = ms;
    }

    // Gerak halus dalam batas aman. Diabaikan kalau channel sedang dikalibrasi.
    void Go(int i, float logical, uint32_t ms, uint32_t now) {
        Chan& c = ch_[i];
        if (!Due(now, c.manual_until)) return;
        logical = std::clamp(logical, (float)c.def.min_angle, (float)c.def.max_angle);
        GoRaw(i, logical, ms, now);
    }

    bool Busy(int i, uint32_t now) const {
        const Chan& c = ch_[i];
        return c.seq_n > 0 || !Due(now, c.t0 + c.dur);
    }

    void Play(int i, const Step* steps, int n, uint32_t now) {
        Chan& c = ch_[i];
        if (!Due(now, c.manual_until)) return;
        n = std::min(n, kMaxSteps);
        for (int k = 0; k < n; k++) c.seq[k] = steps[k];
        c.seq_n = n;
        c.seq_i = 0;
        c.seq_next = now;
    }

    // Jalankan urutan langkah + interpolasi + tulis ke PCA9685 (dipanggil tiap 20 ms)
    void Tick(uint32_t now) {
        for (int i = 0; i < SV_COUNT; i++) {
            Chan& c = ch_[i];

            // Kalibrasi selesai (kunci habis): kembali ke posisi netral
            if (c.manual_flag && Due(now, c.manual_until)) {
                c.manual_flag = false;
                Go(i, (float)c.def.center, 300, now);
            }

            if (c.seq_n > 0 && Due(now, c.seq_next)) {
                const Step s = c.seq[c.seq_i];
                Go(i, (float)(c.def.center + s.offset), s.move_ms, now);
                c.seq_next = now + s.move_ms + s.hold_ms;
                if (++c.seq_i >= c.seq_n) c.seq_n = 0;
            }

            if (c.dur == 0) {
                c.cur = c.to;
            } else {
                float f = (float)(int32_t)(now - c.t0) / (float)c.dur;
                f = std::clamp(f, 0.0f, 1.0f);
                f = f * f * (3.0f - 2.0f * f);  // easing halus
                c.cur = c.from + (c.to - c.from) * f;
            }
            Write(i);
        }
    }

    void StartNod(uint32_t now) {
        if (Busy(SV_NOD, now)) return;
        const Step s[] = {S(15, 200, 40), S(-8, 200, 40), S(15, 200, 40), S(-8, 200, 40), S(0, 250, 0)};
        Play(SV_NOD, s, 5, now);
    }

    void StartShake(uint32_t now) {
        if (Busy(SV_SHAKE, now)) return;
        const Step s[] = {S(-25, 220, 0), S(25, 320, 0), S(-25, 320, 0), S(25, 320, 0), S(0, 220, 0)};
        Play(SV_SHAKE, s, 5, now);
    }

    // Perilaku otomatis (dipanggil tiap 20 ms, mutex sudah dipegang)
    void Behave(uint32_t now) {
        const auto state = Application::GetInstance().GetDeviceState();
        const bool speaking = (state == kDeviceStateSpeaking || state == kDeviceStateNotifying);

        // servo1: telinga bolak-balik tiap 5 detik
        if (Due(now, next_ear_)) {
            if (!Busy(SV_EAR, now)) {
                const Step s[] = {S(kEarSwing, 350, 80), S(-kEarSwing, 500, 80), S(0, 350, 0)};
                Play(SV_EAR, s, 3, now);
            }
            next_ear_ = now + kEarPeriodMs;
        }

        // servo4 + servo8: kedip acak, kadang dua kali
        if (Due(now, next_blink_)) {
            const bool dbl = (esp_random() % 6) == 0;
            const int gap = dbl ? 120 : 0;
            const Step up[] = {S(kUpperLidClose, 70, 40), S(0, 110, gap),
                               S(kUpperLidClose, 70, 40), S(0, 110, 0)};
            const Step lo[] = {S(kLowerLidClose, 70, 40), S(0, 110, gap),
                               S(kLowerLidClose, 70, 40), S(0, 110, 0)};
            const int n = dbl ? 4 : 2;
            Play(SV_LID_UP, up, n, now);
            Play(SV_LID_LOW, lo, n, now);
            next_blink_ = now + 2500 + esp_random() % 3500;
        }

        // servo6: melirik kiri/kanan acak (berhenti selama "lihat ke arah" aktif)
        if (Due(now, look_lock_until_) && Due(now, next_eye_x_)) {
            int off = 8 + (int)(esp_random() % 18);  // 8..25 derajat
            if (esp_random() & 1) off = -off;
            if (esp_random() % 4 == 0) off = 0;      // sesekali kembali ke tengah
            Go(SV_EYE_X, (float)(CenterOf(SV_EYE_X) + off), 160, now);
            next_eye_x_ = now + 1500 + esp_random() % 3500;
        }

        // servo7: kembali ke tengah setelah melihat atas/bawah
        if (eye_y_active_ && Due(now, eye_y_revert_)) {
            Go(SV_EYE_Y, (float)CenterOf(SV_EYE_Y), 250, now);
            eye_y_active_ = false;
        }

        // servo5: mulut buka-tutup selama berbicara
        if (speaking) {
            if (!Busy(SV_MOUTH, now) && Due(now, next_mouth_)) {
                const int amp = 12 + (int)(esp_random() % 19);  // 12..30 derajat
                const Step s[] = {S(amp, 100, 15), S(0, 100, 0)};
                Play(SV_MOUTH, s, 2, now);
                next_mouth_ = now + 230 + esp_random() % 150;
            }
            mouth_was_speaking_ = true;
        } else if (mouth_was_speaking_) {
            ch_[SV_MOUTH].seq_n = 0;
            Go(SV_MOUTH, (float)CenterOf(SV_MOUTH), 150, now);
            mouth_was_speaking_ = false;
        }
    }

    void Loop() {
        while (true) {
            {
                std::lock_guard<std::mutex> lk(mu_);
                const uint32_t now = NowMs();
                Behave(now);
                Tick(now);
            }
            vTaskDelay(pdMS_TO_TICKS(20));
        }
    }

    // Dipanggil dari main task lewat g_emotion_hook setiap server mengirim emosi
    void OnEmotion(const char* emotion) {
        std::lock_guard<std::mutex> lk(mu_);
        const uint32_t now = NowMs();
        const std::string e = emotion ? emotion : "";

        if (EmotionIn(kLookUpEmotions, e)) {
            Go(SV_EYE_Y, (float)(CenterOf(SV_EYE_Y) + kEyeUpOffset), 200, now);
            eye_y_active_ = true;
            eye_y_revert_ = now + 3000;
        } else if (EmotionIn(kLookDownEmotions, e)) {
            Go(SV_EYE_Y, (float)(CenterOf(SV_EYE_Y) + kEyeDownOffset), 200, now);
            eye_y_active_ = true;
            eye_y_revert_ = now + 3000;
        }

        if (Due(now, last_neck_ms_ + kNeckCooldownMs)) {
            if (EmotionIn(kNodEmotions, e)) {
                StartNod(now);
                last_neck_ms_ = now;
            } else if (EmotionIn(kShakeEmotions, e)) {
                StartShake(now);
                last_neck_ms_ = now;
            }
        }
    }

    // ------------------------------------------------------------------
    // Kalibrasi + NVS
    // ------------------------------------------------------------------
    int IndexOfChannel(int channel) const {
        for (int i = 0; i < SV_COUNT; i++) {
            if (ch_[i].def.channel == channel) return i;
        }
        return -1;
    }

    static bool EntryValid(int min_a, int max_a, int center) {
        return min_a >= 0 && max_a <= 180 && min_a <= center && center <= max_a;
    }

    // -1 kalau semua valid, selain itu indeks servo pertama yang tidak valid
    int FirstInvalid() const {
        for (int i = 0; i < SV_COUNT; i++) {
            const ServoDef& d = ch_[i].def;
            if (!EntryValid(d.min_angle, d.max_angle, d.center)) return i;
        }
        return -1;
    }

    bool LoadNvs() {
        nvs_handle_t h;
        if (nvs_open("servo_cal", NVS_READONLY, &h) != ESP_OK) return false;
        CalBlob b = {};
        size_t len = sizeof(b);
        const esp_err_t err = nvs_get_blob(h, "cal", &b, &len);
        nvs_close(h);
        if (err != ESP_OK || len != sizeof(b) || b.magic != kCalMagic ||
            b.version != kCalVersion || b.count != SV_COUNT) {
            return false;
        }
        for (int i = 0; i < SV_COUNT; i++) {
            if (!EntryValid(b.e[i].min_angle, b.e[i].max_angle, b.e[i].center)) return false;
        }
        for (int i = 0; i < SV_COUNT; i++) {
            ch_[i].def.min_angle = b.e[i].min_angle;
            ch_[i].def.max_angle = b.e[i].max_angle;
            ch_[i].def.center = b.e[i].center;
            ch_[i].def.invert = b.e[i].invert != 0;
        }
        return true;
    }

    bool SaveNvs() {
        CalBlob b = {};
        b.magic = kCalMagic;
        b.version = kCalVersion;
        b.count = SV_COUNT;
        for (int i = 0; i < SV_COUNT; i++) {
            b.e[i].min_angle = (int16_t)ch_[i].def.min_angle;
            b.e[i].max_angle = (int16_t)ch_[i].def.max_angle;
            b.e[i].center = (int16_t)ch_[i].def.center;
            b.e[i].invert = ch_[i].def.invert ? 1 : 0;
        }
        nvs_handle_t h;
        if (nvs_open("servo_cal", NVS_READWRITE, &h) != ESP_OK) return false;
        esp_err_t err = nvs_set_blob(h, "cal", &b, sizeof(b));
        if (err == ESP_OK) err = nvs_commit(h);
        nvs_close(h);
        return err == ESP_OK;
    }

    void EraseNvs() {
        nvs_handle_t h;
        if (nvs_open("servo_cal", NVS_READWRITE, &h) != ESP_OK) return;
        nvs_erase_key(h, "cal");
        nvs_commit(h);
        nvs_close(h);
    }

    std::string Describe() const {
        std::string out = dirty_ ? "Kalibrasi servo (ada perubahan yang BELUM disimpan):\n"
                                 : "Kalibrasi servo:\n";
        char buf[112];
        for (int i = 0; i < SV_COUNT; i++) {
            const ServoDef& d = ch_[i].def;
            snprintf(buf, sizeof(buf), "channel %d %s: min=%d max=%d tengah=%d invert=%d\n",
                     d.channel, d.name, d.min_angle, d.max_angle, d.center, d.invert ? 1 : 0);
            out += buf;
        }
        return out;
    }

    // Gerak manual ke sudut tertentu; perilaku otomatis channel itu dikunci sementara
    void GoManual(int i, int angle, uint32_t now) {
        Chan& c = ch_[i];
        c.seq_n = 0;
        c.manual_flag = true;
        c.manual_until = now + kManualHoldMs;
        GoRaw(i, (float)angle, 250, now);
    }

    ReturnValue Calibrate(const std::string& action, int channel, int value) {
        std::lock_guard<std::mutex> lk(mu_);
        const uint32_t now = NowMs();

        if (action == "show") {
            return Describe();
        }
        if (action == "save") {
            const int bad = FirstInvalid();
            if (bad >= 0) {
                const ServoDef& d = ch_[bad].def;
                char buf[128];
                snprintf(buf, sizeof(buf),
                         "Gagal: channel %d %s tidak valid (harus min <= tengah <= max). Perbaiki dulu.",
                         d.channel, d.name);
                return std::string(buf);
            }
            if (!SaveNvs()) return std::string("Gagal menulis ke memori device.");
            dirty_ = false;
            return std::string("Kalibrasi tersimpan permanen di memori device.");
        }
        if (action == "reset") {
            EraseNvs();
            for (int i = 0; i < SV_COUNT; i++) {
                ch_[i].def = kServos[i];
                ch_[i].seq_n = 0;
                ch_[i].manual_flag = false;
                ch_[i].manual_until = now;
                GoRaw(i, (float)ch_[i].def.center, 300, now);
                Write(i, true);
            }
            dirty_ = false;
            return std::string("Kalibrasi dihapus, kembali ke nilai bawaan.");
        }

        const int i = IndexOfChannel(channel);
        if (i < 0) return std::string("Channel itu tidak terdaftar sebagai servo.");
        Chan& c = ch_[i];

        if (action == "set_invert") {
            c.def.invert = (value != 0);
            Write(i, true);
            dirty_ = true;
            return std::string("Arah servo ") + c.def.name + (c.def.invert ? " dibalik." : " normal.");
        }

        const int lo = std::max(0, c.def.min_angle - kCalibrationMargin);
        const int hi = std::min(180, c.def.max_angle + kCalibrationMargin);
        const int v = std::clamp(value, lo, hi);

        if (action == "move") {
            GoManual(i, v, now);
        } else if (action == "set_center") {
            c.def.center = v;
            dirty_ = true;
            GoManual(i, v, now);
        } else if (action == "set_min") {
            c.def.min_angle = v;
            dirty_ = true;
            GoManual(i, v, now);
        } else if (action == "set_max") {
            c.def.max_angle = v;
            dirty_ = true;
            GoManual(i, v, now);
        } else {
            return std::string("action tidak dikenal. Pilihan: move, set_center, set_min, set_max, "
                               "set_invert, show, save, reset.");
        }
        char buf[96];
        snprintf(buf, sizeof(buf), "OK: servo %s (channel %d) %s ke %d%s.", c.def.name, c.def.channel,
                 action.c_str(), v, v != value ? " (dibatasi)" : "");
        return std::string(buf);
    }

    void RegisterTools() {
        auto& mcp = McpServer::GetInstance();

        mcp.AddTool(
            "self.animatronic.gesture",
            "Gerakkan leher animatronic. name: nod = mengangguk angguk untuk menunjukkan setuju atau "
            "mengiyakan, shake_head = menggeleng untuk tidak setuju atau menolak. Kedip, telinga, "
            "mulut, dan lirikan mata sudah otomatis, jangan dipanggil.",
            PropertyList({Property("name", kPropertyTypeString)}),
            [this](const PropertyList& properties) -> ReturnValue {
                const std::string name = properties["name"].value<std::string>();
                std::lock_guard<std::mutex> lk(mu_);
                const uint32_t now = NowMs();
                if (name == "nod") {
                    StartNod(now);
                    return true;
                }
                if (name == "shake_head") {
                    StartShake(now);
                    return true;
                }
                return false;
            });

        mcp.AddTool(
            "self.animatronic.look_at",
            "Arahkan mata animatronic. direction: front = lurus ke depan, ke arah manusia yang sedang "
            "berbicara; left = ke kiri; right = ke kanan. seconds = berapa lama mata menahan arah itu "
            "sebelum kembali melirik acak. Pakai saat pengguna menyuruh melihat ke dirinya atau ke arah tertentu.",
            PropertyList({Property("direction", kPropertyTypeString),
                          Property("seconds", kPropertyTypeInteger, 6, 1, 30)}),
            [this](const PropertyList& properties) -> ReturnValue {
                const std::string dir = properties["direction"].value<std::string>();
                const int seconds = properties["seconds"].value<int>();
                int offset = 0;
                if (dir == "left" || dir == "kiri") {
                    offset = -kEyeSideOffset;
                } else if (dir == "right" || dir == "kanan") {
                    offset = kEyeSideOffset;
                } else if (dir != "front" && dir != "depan" && dir != "human") {
                    return false;
                }
                std::lock_guard<std::mutex> lk(mu_);
                const uint32_t now = NowMs();
                Go(SV_EYE_X, (float)(CenterOf(SV_EYE_X) + offset), 200, now);
                Go(SV_EYE_Y, (float)CenterOf(SV_EYE_Y), 200, now);
                eye_y_active_ = false;
                look_lock_until_ = now + (uint32_t)seconds * 1000;
                return true;
            });

        mcp.AddTool(
            "self.servo.calibrate",
            "HANYA UNTUK KALIBRASI, panggil hanya jika pengguna memintanya secara eksplisit. "
            "Channel: 0=telinga, 1=angguk, 2=geleng, 3=kelopak atas, 4=mulut, 5=mata kiri-kanan, "
            "6=mata atas-bawah, 7=kelopak bawah. action: move = coba sudut (belum menyimpan apa pun); "
            "set_center = jadikan sudut ini posisi netral (kelopak: terbuka, mulut: tertutup); "
            "set_min / set_max = jadikan sudut ini batas aman bawah / atas; "
            "set_invert = balik arah putar (value 1) atau normal (value 0); "
            "show = tampilkan semua nilai kalibrasi; "
            "save = simpan semua nilai secara permanen di memori device; "
            "reset = hapus kalibrasi tersimpan dan kembali ke nilai bawaan. "
            "Setelah move/set, servo itu berhenti bergerak otomatis 15 detik. "
            "Ubah sudut bertahap sekitar 5 derajat supaya mekanik tidak terbentur.",
            PropertyList({Property("action", kPropertyTypeString),
                          Property("channel", kPropertyTypeInteger, 0, 0, 15),
                          Property("value", kPropertyTypeInteger, 90, 0, 180)}),
            [this](const PropertyList& properties) -> ReturnValue {
                return Calibrate(properties["action"].value<std::string>(),
                                 properties["channel"].value<int>(),
                                 properties["value"].value<int>());
            });
    }

    Pca9685 pwm_;
    Chan ch_[SV_COUNT];
    std::mutex mu_;

    uint32_t next_ear_ = 0;
    uint32_t next_blink_ = 0;
    uint32_t next_eye_x_ = 0;
    uint32_t next_mouth_ = 0;
    uint32_t look_lock_until_ = 0;
    uint32_t eye_y_revert_ = 0;
    uint32_t last_neck_ms_ = 0;
    bool eye_y_active_ = false;
    bool mouth_was_speaking_ = false;
    bool dirty_ = false;
};