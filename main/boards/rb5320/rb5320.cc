#include "wifi_board.h"
#include "codecs/no_audio_codec.h"
#include "display/lcd_display.h"
#include "system_reset.h"
#include "application.h"
#include "button.h"
#include "config.h"
#include "power_save_timer.h"
#include "led/single_led.h"
#include "assets/lang_config.h"
#include "power_manager.h"
#include "mcp_server.h"
#include "device_state.h"

#include <esp_log.h>
#include <esp_lcd_panel_vendor.h>
#include <esp_lcd_panel_io.h>
#include <esp_lcd_panel_ops.h>
#include <driver/gpio.h>
#include <driver/rtc_io.h>
#include <esp_sleep.h>
#include <esp_timer.h>
#include <esp_random.h>
#include <esp_rom_sys.h>

#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include <string>

#define TAG "RB5320"

// Thời gian quay 1 vòng 360 độ (ms) — chỉnh nếu quay thiếu/thừa
#define SPIN_360_MS  2200

class RB5320 : public WifiBoard {
private:
    Button boot_button_;
    Button volume_up_button_;
    Button volume_down_button_;
    SpiLcdDisplay* display_ = nullptr;
    PowerSaveTimer* power_save_timer_ = nullptr;
    PowerManager* power_manager_ = nullptr;
    esp_lcd_panel_io_handle_t panel_io_ = nullptr;
    esp_lcd_panel_handle_t panel_ = nullptr;

    bool led1_on_ = false;
    bool led2_on_ = false;
    bool led_force_on_ = false;
    bool led_force_off_ = false;

    volatile bool auto_avoid_enabled_ = false;
    int avoid_count_ = 0;
    TaskHandle_t avoid_task_handle_ = nullptr;
    TaskHandle_t idle_spin_task_handle_ = nullptr;
    TaskHandle_t speak_wiggle_task_handle_ = nullptr;
    volatile bool motor_command_active_ = false;

    void SetLeds(bool on) {
        led1_on_ = on;
        led2_on_ = on;
        gpio_set_level(LED1_GPIO, on ? 1 : 0);
        gpio_set_level(LED2_GPIO, on ? 1 : 0);
    }

    static void LedBootTask(void* arg) {
        RB5320* self = static_cast<RB5320*>(arg);
        vTaskDelay(pdMS_TO_TICKS(300000));  // 5 phút
        if (!self->led_force_on_ && !self->led_force_off_) {
            self->SetLeds(false);
            ESP_LOGI(TAG, "LED auto off after 5 minutes");
        }
        vTaskDelete(nullptr);
    }

    void MotorStop() {
        gpio_set_level(MOTOR_LEFT_IN1, 0);
        gpio_set_level(MOTOR_LEFT_IN2, 0);
        gpio_set_level(MOTOR_RIGHT_IN3, 0);
        gpio_set_level(MOTOR_RIGHT_IN4, 0);
    }

    void MotorForward() {
        gpio_set_level(MOTOR_LEFT_IN1, 0);
        gpio_set_level(MOTOR_LEFT_IN2, 1);
        gpio_set_level(MOTOR_RIGHT_IN3, 1);
        gpio_set_level(MOTOR_RIGHT_IN4, 0);
    }

    void MotorBackward() {
        gpio_set_level(MOTOR_LEFT_IN1, 1);
        gpio_set_level(MOTOR_LEFT_IN2, 0);
        gpio_set_level(MOTOR_RIGHT_IN3, 0);
        gpio_set_level(MOTOR_RIGHT_IN4, 1);
    }

    void MotorTurnLeft() {
        gpio_set_level(MOTOR_LEFT_IN1, 1);
        gpio_set_level(MOTOR_LEFT_IN2, 0);
        gpio_set_level(MOTOR_RIGHT_IN3, 1);
        gpio_set_level(MOTOR_RIGHT_IN4, 0);
    }

    void MotorTurnRight() {
        gpio_set_level(MOTOR_LEFT_IN1, 0);
        gpio_set_level(MOTOR_LEFT_IN2, 1);
        gpio_set_level(MOTOR_RIGHT_IN3, 0);
        gpio_set_level(MOTOR_RIGHT_IN4, 1);
    }

    void MotorSpinLeft(int ms = SPIN_360_MS) {
        MotorTurnLeft();
        vTaskDelay(pdMS_TO_TICKS(ms));
        MotorStop();
    }

    void MotorSpinRight(int ms = SPIN_360_MS) {
        MotorTurnRight();
        vTaskDelay(pdMS_TO_TICKS(ms));
        MotorStop();
    }

    void MotorWiggleSide() {
        for (int i = 0; i < 3; i++) {
            MotorTurnLeft();
            vTaskDelay(pdMS_TO_TICKS(180));
            MotorTurnRight();
            vTaskDelay(pdMS_TO_TICKS(180));
        }
        MotorStop();
    }

    void MotorJerk() {
        for (int i = 0; i < 3; i++) {
            MotorForward();
            vTaskDelay(pdMS_TO_TICKS(150));
            MotorBackward();
            vTaskDelay(pdMS_TO_TICKS(150));
        }
        MotorStop();
    }

    static void SpeakWiggleTask(void* arg) {
        RB5320* self = static_cast<RB5320*>(arg);
        // Ngẫu nhiên: lắc lư trái-phải HOẶC cà giựt tiến-lùi (đỡ chán)
        bool do_jerk = (esp_random() % 2) == 0;
        for (int i = 0; i < 4; i++) {
            if (Application::GetInstance().GetDeviceState() != kDeviceStateSpeaking) break;
            if (self->motor_command_active_) break;
            if (do_jerk) {
                self->MotorForward();
                vTaskDelay(pdMS_TO_TICKS(120));
                self->MotorBackward();
                vTaskDelay(pdMS_TO_TICKS(120));
            } else {
                self->MotorTurnLeft();
                vTaskDelay(pdMS_TO_TICKS(140));
                self->MotorTurnRight();
                vTaskDelay(pdMS_TO_TICKS(140));
            }
        }
        if (!self->motor_command_active_) {
            self->MotorStop();
        }
        self->speak_wiggle_task_handle_ = nullptr;
        vTaskDelete(nullptr);
    }

    void StartSpeakWiggle() {
        if (speak_wiggle_task_handle_ || auto_avoid_enabled_ || motor_command_active_) return;
        xTaskCreate(SpeakWiggleTask, "speak_wiggle", 3072, this, 4, &speak_wiggle_task_handle_);
    }

    static void SpeakWatchTask(void* arg) {
        RB5320* self = static_cast<RB5320*>(arg);
        bool was_speaking = false;
        while (true) {
            auto state = Application::GetInstance().GetDeviceState();
            bool speaking = (state == kDeviceStateSpeaking);
            if (speaking && !was_speaking && !self->motor_command_active_) {
                self->StartSpeakWiggle();
            }
            was_speaking = speaking;
            vTaskDelay(pdMS_TO_TICKS(100));
        }
    }

    static void IdleSpinTask(void* arg) {
        RB5320* self = static_cast<RB5320*>(arg);
        while (true) {
            int wait_ms = 6000 + (esp_random() % 2001);
            vTaskDelay(pdMS_TO_TICKS(wait_ms));

            auto state = Application::GetInstance().GetDeviceState();
            if (state == kDeviceStateSpeaking || state == kDeviceStateListening || self->auto_avoid_enabled_) {
                continue;
            }

            int action = esp_random() % 4;
            switch (action) {
                case 0:
                    ESP_LOGI(TAG, "Idle: spin LEFT 360");
                    self->MotorSpinLeft(SPIN_360_MS);
                    break;
                case 1:
                    ESP_LOGI(TAG, "Idle: spin RIGHT 360");
                    self->MotorSpinRight(SPIN_360_MS);
                    break;
                case 2:
                    ESP_LOGI(TAG, "Idle: wiggle side");
                    self->MotorWiggleSide();
                    break;
                default:
                    ESP_LOGI(TAG, "Idle: jerk forward-back");
                    self->MotorJerk();
                    break;
            }
            self->MotorStop();
        }
    }

    void InitializePowerManager() {
        power_manager_ = new PowerManager(GPIO_NUM_38);
        power_manager_->OnChargingStatusChanged([this](bool is_charging) {
            if (is_charging) power_save_timer_->SetEnabled(false);
            else             power_save_timer_->SetEnabled(true);
        });
    }

    void InitializePowerSaveTimer() {
        power_save_timer_ = new PowerSaveTimer(-1, 60, 300);
        power_save_timer_->OnEnterSleepMode([this]() {
            GetDisplay()->SetPowerSaveMode(true);
            GetBacklight()->SetBrightness(1);
            MotorStop();
            StopAutoAvoid();
        });
        power_save_timer_->OnExitSleepMode([this]() {
            GetDisplay()->SetPowerSaveMode(false);
            GetBacklight()->RestoreBrightness();
        });
        power_save_timer_->OnShutdownRequest([this]() {
            ESP_LOGI(TAG, "Shutting down");
            MotorStop();
            StopAutoAvoid();
            if (panel_) esp_lcd_panel_disp_on_off(panel_, false);
            esp_deep_sleep_start();
        });
        power_save_timer_->SetEnabled(true);
    }

    void InitializeSpi() {
        spi_bus_config_t buscfg = {};
        buscfg.mosi_io_num = DISPLAY_SDA;
        buscfg.miso_io_num = GPIO_NUM_NC;
        buscfg.sclk_io_num = DISPLAY_SCL;
        buscfg.quadwp_io_num = GPIO_NUM_NC;
        buscfg.quadhd_io_num = GPIO_NUM_NC;
        buscfg.max_transfer_sz = DISPLAY_WIDTH * DISPLAY_HEIGHT * sizeof(uint16_t);
        ESP_ERROR_CHECK(spi_bus_initialize(SPI3_HOST, &buscfg, SPI_DMA_CH_AUTO));
    }

    void InitializeButtons() {
        boot_button_.OnClick([this]() {
            power_save_timer_->WakeUp();
            auto& app = Application::GetInstance();
            if (app.GetDeviceState() == kDeviceStateStarting) {
                EnterWifiConfigMode();
                return;
            }
            app.ToggleChatState();
        });

        volume_up_button_.OnClick([this]() {
            power_save_timer_->WakeUp();
            auto codec = GetAudioCodec();
            int vol = codec->output_volume() + 10;
            if (vol > 100) vol = 100;
            codec->SetOutputVolume(vol);
            GetDisplay()->ShowNotification("Vol " + std::to_string(vol));
        });

        volume_down_button_.OnClick([this]() {
            power_save_timer_->WakeUp();
            auto codec = GetAudioCodec();
            int vol = codec->output_volume() - 10;
            if (vol < 0) vol = 0;
            codec->SetOutputVolume(vol);
            if (vol == 0) GetDisplay()->ShowNotification(Lang::Strings::MUTED);
            else          GetDisplay()->ShowNotification("Vol " + std::to_string(vol));
        });

        volume_down_button_.OnLongPress([this]() {
            GetAudioCodec()->SetOutputVolume(0);
            GetDisplay()->ShowNotification(Lang::Strings::MUTED);
        });
    }

    void InitializeSt7789Display() {
        esp_lcd_panel_io_spi_config_t io_config = {};
        io_config.cs_gpio_num = DISPLAY_CS;
        io_config.dc_gpio_num = DISPLAY_DC;
        io_config.spi_mode = DISPLAY_SPI_MODE;
        io_config.pclk_hz = 40 * 1000 * 1000;
        io_config.trans_queue_depth = 10;
        io_config.lcd_cmd_bits = 8;
        io_config.lcd_param_bits = 8;
        ESP_ERROR_CHECK(esp_lcd_new_panel_io_spi(SPI3_HOST, &io_config, &panel_io_));

        esp_lcd_panel_dev_config_t panel_config = {};
        panel_config.reset_gpio_num = DISPLAY_RST;
        panel_config.rgb_ele_order = DISPLAY_RGB_ORDER;
        panel_config.bits_per_pixel = 16;
        ESP_ERROR_CHECK(esp_lcd_new_panel_st7789(panel_io_, &panel_config, &panel_));

        ESP_ERROR_CHECK(esp_lcd_panel_reset(panel_));
        ESP_ERROR_CHECK(esp_lcd_panel_init(panel_));
        ESP_ERROR_CHECK(esp_lcd_panel_invert_color(panel_, DISPLAY_INVERT_COLOR));
        ESP_ERROR_CHECK(esp_lcd_panel_swap_xy(panel_, DISPLAY_SWAP_XY));
        ESP_ERROR_CHECK(esp_lcd_panel_mirror(panel_, DISPLAY_MIRROR_X, DISPLAY_MIRROR_Y));

        display_ = new SpiLcdDisplay(
            panel_io_, panel_,
            DISPLAY_WIDTH, DISPLAY_HEIGHT,
            DISPLAY_OFFSET_X, DISPLAY_OFFSET_Y,
            DISPLAY_MIRROR_X, DISPLAY_MIRROR_Y, DISPLAY_SWAP_XY
        );
    }

    void InitializeMotor() {
        gpio_config_t io_conf = {};
        io_conf.mode = GPIO_MODE_OUTPUT;
        io_conf.pin_bit_mask =
            (1ULL << MOTOR_LEFT_IN1) | (1ULL << MOTOR_LEFT_IN2) |
            (1ULL << MOTOR_RIGHT_IN3) | (1ULL << MOTOR_RIGHT_IN4);
        ESP_ERROR_CHECK(gpio_config(&io_conf));
        MotorStop();
        ESP_LOGI(TAG, "Motor initialized");
    }

    void InitializeLeds() {
        gpio_config_t io_conf = {};
        io_conf.mode = GPIO_MODE_OUTPUT;
        io_conf.pin_bit_mask = (1ULL << LED1_GPIO) | (1ULL << LED2_GPIO);
        ESP_ERROR_CHECK(gpio_config(&io_conf));
        SetLeds(true);
        led_force_on_ = false;
        led_force_off_ = false;
        xTaskCreate(LedBootTask, "led_boot", 2048, this, 3, nullptr);
        ESP_LOGI(TAG, "LEDs ON (auto off after 5 min)");
    }

    void InitializeHc04() {
        gpio_config_t out_conf = {};
        out_conf.mode = GPIO_MODE_OUTPUT;
        out_conf.pin_bit_mask = (1ULL << HC04_TRIG_GPIO);
        ESP_ERROR_CHECK(gpio_config(&out_conf));
        gpio_set_level(HC04_TRIG_GPIO, 0);

        gpio_config_t in_conf = {};
        in_conf.mode = GPIO_MODE_INPUT;
        in_conf.pin_bit_mask = (1ULL << HC04_ECHO_GPIO);
        ESP_ERROR_CHECK(gpio_config(&in_conf));
        ESP_LOGI(TAG, "HC-SR04 initialized on %d/%d", HC04_TRIG_GPIO, HC04_ECHO_GPIO);
    }

    float ReadDistanceCm() {
        gpio_set_level(HC04_TRIG_GPIO, 0);
        esp_rom_delay_us(2);
        gpio_set_level(HC04_TRIG_GPIO, 1);
        esp_rom_delay_us(10);
        gpio_set_level(HC04_TRIG_GPIO, 0);

        int64_t t0 = esp_timer_get_time();
        while (gpio_get_level(HC04_ECHO_GPIO) == 0) {
            if (esp_timer_get_time() - t0 > 20000) return -1;
            taskYIELD();
        }
        int64_t t1 = esp_timer_get_time();
        while (gpio_get_level(HC04_ECHO_GPIO) == 1) {
            if (esp_timer_get_time() - t1 > 20000) return -1;
            taskYIELD();
        }
        int64_t t2 = esp_timer_get_time();
        float cm = (t2 - t1) / 58.0f;
        if (cm < 2.0f || cm > 400.0f) return -1;
        return cm;
    }

    // consecutive obstacles without clear path
    int consecutive_blocks_ = 0;
    int64_t last_clear_time_us_ = 0;

    static void AvoidTask(void* arg) {
        RB5320* self = static_cast<RB5320*>(arg);
        self->consecutive_blocks_ = 0;
        self->last_clear_time_us_ = esp_timer_get_time();

        while (self->auto_avoid_enabled_) {
            float dist = self->ReadDistanceCm();
            ESP_LOGI(TAG, "Distance: %.1f cm  blocks=%d  avoid=%d",
                     dist, self->consecutive_blocks_, self->avoid_count_);

            bool blocked = (dist > 0 && dist < OBSTACLE_DISTANCE_CM);

            if (blocked) {
                self->consecutive_blocks_++;
                self->last_clear_time_us_ = esp_timer_get_time();

                // 7 lần liên tiếp bị chặn → tức giận + quay 180
                if (self->consecutive_blocks_ >= 11) {
                    ESP_LOGW(TAG, "Blocked 11 times -> angry + 180 turn");
                    self->MotorStop();
                    vTaskDelay(pdMS_TO_TICKS(150));
                    // lắc lư + cà giựt
                    self->MotorWiggleSide();
                    self->MotorJerk();
                    // quay đầu 180 độ
                    self->MotorSpinRight(SPIN_360_MS / 2);
                    self->MotorStop();
                    self->consecutive_blocks_ = 0;
                    self->avoid_count_ = 0;
                    self->MotorForward();
                    vTaskDelay(pdMS_TO_TICKS(300));
                    continue;
                }

                // Né vật cản: 3 lần trái rồi 3 lần phải
                self->MotorStop();
                vTaskDelay(pdMS_TO_TICKS(150));
                self->MotorBackward();
                vTaskDelay(pdMS_TO_TICKS(500));
                self->MotorStop();
                vTaskDelay(pdMS_TO_TICKS(150));

                int phase = self->avoid_count_ % 6;  // 0,1,2 = trái; 3,4,5 = phải
                if (phase < 3) {
                    ESP_LOGI(TAG, "Dodge LEFT (%d/3)", phase + 1);
                    self->MotorTurnLeft();
                } else {
                    ESP_LOGI(TAG, "Dodge RIGHT (%d/3)", phase - 2);
                    self->MotorTurnRight();
                }
                vTaskDelay(pdMS_TO_TICKS(450));
                self->MotorStop();
                vTaskDelay(pdMS_TO_TICKS(100));

                self->avoid_count_++;

                // Hết 3 trái + 3 phải → quay 180 độ đổi hướng
                if (self->avoid_count_ > 0 && (self->avoid_count_ % 6) == 0) {
                    ESP_LOGI(TAG, "6 dodges done -> turn 180");
                    self->MotorSpinLeft(SPIN_360_MS / 2);
                    self->MotorStop();
                    vTaskDelay(pdMS_TO_TICKS(200));
                }

                self->MotorForward();
            } else {
                // Đường trống
                self->consecutive_blocks_ = 0;
                int64_t now = esp_timer_get_time();
                int64_t clear_ms = (now - self->last_clear_time_us_) / 1000;

                // Đi thẳng không vật cản >= 7 giây → quay vòng chọn hướng mới
                if (clear_ms >= 7000) {
                    static const int spin_choices[] = {3000, 5000, 7000, 9000};
                    int spin_ms = spin_choices[esp_random() % 4];
                    bool left = (esp_random() % 2) == 0;
                    ESP_LOGI(TAG, "Clear 7s -> spin %s %dms then forward",
                             left ? "LEFT" : "RIGHT", spin_ms);
                    self->MotorStop();
                    if (left) self->MotorSpinLeft(spin_ms);
                    else      self->MotorSpinRight(spin_ms);
                    self->MotorStop();
                    self->last_clear_time_us_ = esp_timer_get_time();
                    self->avoid_count_ = 0;
                }

                self->MotorForward();
            }

            vTaskDelay(pdMS_TO_TICKS(180));
        }

        self->MotorStop();
        self->avoid_task_handle_ = nullptr;
        vTaskDelete(nullptr);
    }

    void StartAutoAvoid() {
        if (auto_avoid_enabled_) return;
        auto_avoid_enabled_ = true;
        avoid_count_ = 0;
        if (xTaskCreate(AvoidTask, "avoid_task", 8192, this, 5, &avoid_task_handle_) != pdPASS) {
            auto_avoid_enabled_ = false;
            ESP_LOGE(TAG, "Create avoid task failed");
        } else {
            ESP_LOGI(TAG, "Auto avoid started");
        }
    }

    void StopAutoAvoid() {
        auto_avoid_enabled_ = false;
    }

    void RunMotorWhileSpeaking(void (RB5320::*move_fn)()) {
        if (auto_avoid_enabled_) StopAutoAvoid();
        motor_command_active_ = true;
        // Dừng lắc lư nếu đang chạy
        speak_wiggle_task_handle_ = nullptr;
        (this->*move_fn)();
        xTaskCreate([](void* arg) {
            auto* self = static_cast<RB5320*>(arg);
            for (int i = 0; i < 30; ++i) {
                if (self->auto_avoid_enabled_) {
                    self->motor_command_active_ = false;
                    vTaskDelete(nullptr);
                    return;
                }
                if (Application::GetInstance().GetDeviceState() == kDeviceStateSpeaking) break;
                vTaskDelay(pdMS_TO_TICKS(100));
            }
            while (Application::GetInstance().GetDeviceState() == kDeviceStateSpeaking) {
                if (self->auto_avoid_enabled_) {
                    self->motor_command_active_ = false;
                    vTaskDelete(nullptr);
                    return;
                }
                // Giữ đúng hướng lệnh, không để task khác xen vào
                vTaskDelay(pdMS_TO_TICKS(50));
            }
            if (!self->auto_avoid_enabled_) self->MotorStop();
            self->motor_command_active_ = false;
            vTaskDelete(nullptr);
        }, "motor_speak_sync", 4096, this, 5, nullptr);
    }

    void InitializeTools() {
        auto& mcp = McpServer::GetInstance();

        mcp.AddTool("self.chassis.go_forward",
            "Tien, di toi, chay thang, di thang, tien len, di ve phia truoc, "
            "di tiep, chay tiep, tien lai, di ra truoc, move forward, go forward, "
            "di len phia truoc, chay ve phia truoc, tien len di, di toi di.",
            PropertyList(),
            [this](const PropertyList&) -> ReturnValue {
                RunMotorWhileSpeaking(&RB5320::MotorForward);
                return true;
            });

        mcp.AddTool("self.chassis.go_back",
            "Lui, di lui, lui lai, di ve phia sau, thut lui, lui xuong, "
            "di ra sau, reverse, move back, go back, lui lai di, di lui lai.",
            PropertyList(),
            [this](const PropertyList&) -> ReturnValue {
                RunMotorWhileSpeaking(&RB5320::MotorBackward);
                return true;
            });

        mcp.AddTool("self.chassis.turn_left",
            "Re trai, cua trai, quay trai, sang trai, trai, quay sang trai, "
            "re ben trai, cua ben trai, turn left, go left, trai nay, qua trai.",
            PropertyList(),
            [this](const PropertyList&) -> ReturnValue {
                RunMotorWhileSpeaking(&RB5320::MotorTurnLeft);
                return true;
            });

        mcp.AddTool("self.chassis.turn_right",
            "Re phai, cua phai, quay phai, sang phai, phai, quay sang phai, "
            "re ben phai, cua ben phai, turn right, go right, phai nay, qua phai.",
            PropertyList(),
            [this](const PropertyList&) -> ReturnValue {
                RunMotorWhileSpeaking(&RB5320::MotorTurnRight);
                return true;
            });

        mcp.AddTool("self.chassis.stop",
            "Dung, dung lai, dung xe, dung yen, stop, thang lai, dung chay nua, "
            "dung ngay, dung lai di, ngung lai, dung het, thoi dung.",
            PropertyList(),
            [this](const PropertyList&) -> ReturnValue {
                StopAutoAvoid();
                MotorStop();
                return true;
            });

        mcp.AddTool("self.chassis.start_auto_avoid",
            "Chay tu dong, bat tu dong, che do tu dong, tranh vat can, "
            "tu tranh chuong ngai, tu chay, auto, autonomous, di tu dong, "
            "bat tranh vat can, bat dau tranh vat can, tu ne, tu tranh, "
            "chay mot minh, tu hanh trinh.",
            PropertyList(),
            [this](const PropertyList&) -> ReturnValue {
                StartAutoAvoid();
                return true;
            });

        mcp.AddTool("self.chassis.stop_auto_avoid",
            "Dung tu dong, tat tu dong, tat tranh vat can, dung che do tu dong, "
            "het tu dong, stop auto, tat auto, thoi tu dong, ngung tu chay.",
            PropertyList(),
            [this](const PropertyList&) -> ReturnValue {
                StopAutoAvoid();
                MotorStop();
                return true;
            });

        mcp.AddTool("self.led.turn_on",
            "Bat den, mo den, bat led, light on, bat sang, mo sang, "
            "bat den len, mo den len, sang len, bat het den.",
            PropertyList(),
            [this](const PropertyList&) -> ReturnValue {
                led_force_on_ = true;
                led_force_off_ = false;
                SetLeds(true);
                return true;
            });

        mcp.AddTool("self.led.turn_off",
            "Tat den, dong den, tat led, light off, tat sang, "
            "tat den di, dong den lai, tat het den, tat sang di.",
            PropertyList(),
            [this](const PropertyList&) -> ReturnValue {
                led_force_on_ = false;
                led_force_off_ = true;
                SetLeds(false);
                return true;
            });

        mcp.AddTool("self.sensor.get_distance",
            "Do khoang cach, doc khoang cach, khoang cach bao nhieu, "
            "cam bien sieu am, distance, do vat can, con bao xa, "
            "cach bao nhieu, khoang cach hien tai, do xa gan.",
            PropertyList(),
            [this](const PropertyList&) -> ReturnValue {
                float d = ReadDistanceCm();
                if (d < 0) return "Loi doc cam bien";
                return std::to_string((int)d) + " cm";
            });

        mcp.AddTool("self.chassis.wiggle",
            "Lac lu, lac lu trai phai, lung tung, lac qua lac lai, "
            "wiggle, sway, lac nhe, lac lu di, vui ve lac lu.",
            PropertyList(),
            [this](const PropertyList&) -> ReturnValue {
                if (auto_avoid_enabled_) StopAutoAvoid();
                motor_command_active_ = true;
                MotorWiggleSide();
                motor_command_active_ = false;
                return true;
            });

        mcp.AddTool("self.chassis.jerk",
            "Ca giut, tien lui ca giut, giat manh, giat lui giat toi, "
            "jerk, shake, ca giut di, the hien manh, giat giat.",
            PropertyList(),
            [this](const PropertyList&) -> ReturnValue {
                if (auto_avoid_enabled_) StopAutoAvoid();
                motor_command_active_ = true;
                MotorJerk();
                motor_command_active_ = false;
                return true;
            });

        mcp.AddTool("self.emotion.surprise",
            "Bat ngo, soc, ngac nhien, tuc gian, gian du, shock, angry, "
            "the hien su bat ngo, the hien su tuc gian, gian qua, soc qua, "
            "ngac nhien qua, bi soc, ca giut, giat minh, phan ung bat ngo, "
            "the hien cam xuc manh, gian du len.",
            PropertyList(),
            [this](const PropertyList&) -> ReturnValue {
                if (auto_avoid_enabled_) StopAutoAvoid();
                for (int i = 0; i < 3; i++) {
                    MotorForward();
                    vTaskDelay(pdMS_TO_TICKS(150));
                    MotorBackward();
                    vTaskDelay(pdMS_TO_TICKS(150));
                }
                MotorStop();
                return true;
            });
    }

public:
    RB5320() :
        boot_button_(BOOT_BUTTON_GPIO),
        volume_up_button_(VOLUME_UP_BUTTON_GPIO),
        volume_down_button_(VOLUME_DOWN_BUTTON_GPIO) {

        InitializePowerManager();
        InitializePowerSaveTimer();
        InitializeSpi();
        InitializeButtons();
        InitializeSt7789Display();
        InitializeMotor();
        InitializeLeds();
        InitializeHc04();
        InitializeTools();

        xTaskCreate(IdleSpinTask, "idle_spin", 4096, this, 3, &idle_spin_task_handle_);
        xTaskCreate(SpeakWatchTask, "speak_watch", 3072, this, 3, nullptr);

        GetBacklight()->RestoreBrightness();
    }

    virtual AudioCodec* GetAudioCodec() override {
        static NoAudioCodecSimplex audio_codec(
            AUDIO_INPUT_SAMPLE_RATE, AUDIO_OUTPUT_SAMPLE_RATE,
            AUDIO_I2S_SPK_GPIO_BCLK, AUDIO_I2S_SPK_GPIO_LRCK, AUDIO_I2S_SPK_GPIO_DOUT,
            AUDIO_I2S_MIC_GPIO_SCK, AUDIO_I2S_MIC_GPIO_WS, AUDIO_I2S_MIC_GPIO_DIN);
        return &audio_codec;
    }

    virtual Display* GetDisplay() override { return display_; }

    virtual Backlight* GetBacklight() override {
        static PwmBacklight backlight(DISPLAY_BACKLIGHT_PIN, DISPLAY_BACKLIGHT_OUTPUT_INVERT);
        return &backlight;
    }

    virtual bool GetBatteryLevel(int& level, bool& charging, bool& discharging) override {
        static bool last_discharging = false;
        charging = power_manager_->IsCharging();
        discharging = power_manager_->IsDischarging();
        if (discharging != last_discharging) {
            power_save_timer_->SetEnabled(discharging);
            last_discharging = discharging;
        }
        level = power_manager_->GetBatteryLevel();
        return true;
    }

    virtual void SetPowerSaveLevel(PowerSaveLevel level) override {
        if (level != PowerSaveLevel::LOW_POWER) power_save_timer_->WakeUp();
        WifiBoard::SetPowerSaveLevel(level);
    }
};

DECLARE_BOARD(RB5320);
