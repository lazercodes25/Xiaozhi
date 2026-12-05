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
#include "lvgl_theme.h"
#include "lvgl_image.h"
#include "display.h"
#include <memory>
#include <functional>
#include <array>

#include <esp_log.h>
#include <esp_lcd_panel_vendor.h>
#include <esp_adc/adc_oneshot.h>
#include <esp_timer.h>

#include <driver/rtc_io.h>
#include <esp_sleep.h>

#define TAG "XINGZHI_CUBE_1_54TFT_WIFI"

LV_IMAGE_DECLARE(bg_light);
LV_IMAGE_DECLARE(bg_dark);
LV_IMAGE_DECLARE(boot_logo);

class LvglStaticImage : public LvglImage {
public:
    explicit LvglStaticImage(const lv_img_dsc_t* dsc) : dsc_(dsc) {}
    const lv_img_dsc_t* image_dsc() const override { return dsc_; }
private:
    const lv_img_dsc_t* dsc_;
};

class SplashLcdDisplay : public SpiLcdDisplay {
public:
    using SpiLcdDisplay::SpiLcdDisplay;

    void SetupUI() override {
        SpiLcdDisplay::SetupUI();
        ShowBootLogo();
    }

    void ShowBootLogo() {
        DisplayLockGuard lock(this);
        if (splash_ != nullptr) {
            return;
        }
        splash_ = lv_obj_create(lv_screen_active());
        lv_obj_remove_style_all(splash_);
        lv_obj_set_size(splash_, LV_HOR_RES, LV_VER_RES);
        lv_obj_set_pos(splash_, 0, 0);
        lv_obj_set_style_bg_color(splash_, lv_color_black(), 0);
        lv_obj_set_style_bg_opa(splash_, LV_OPA_COVER, 0);
        lv_obj_set_style_pad_all(splash_, 0, 0);
        lv_obj_set_style_border_width(splash_, 0, 0);
        lv_obj_set_style_radius(splash_, 0, 0);
        lv_obj_clear_flag(splash_, LV_OBJ_FLAG_SCROLLABLE);
        lv_obj_move_foreground(splash_);

        lv_obj_t* img = lv_image_create(splash_);
        lv_image_set_src(img, &boot_logo);
        lv_obj_center(img);
    }

    void HideBootLogo() {
        DisplayLockGuard lock(this);
        if (splash_ == nullptr) {
            return;
        }
        lv_obj_del(splash_);
        splash_ = nullptr;
    }

private:
    lv_obj_t* splash_ = nullptr;
};

class XINGZHI_CUBE_1_54TFT_WIFI : public WifiBoard {
private:
    static constexpr int kVertexCount = 8;
    static constexpr int64_t kSimultaneousPressWindowUs = 300000;

    Button boot_button_;
    Button volume_up_button_;
    Button volume_down_button_;
    Button dinh_a_button_;
    Button dinh_b_button_;
    Button dinh_c_button_;
    Button dinh_d_button_;

    Button dinh_a_p_button_;
    Button dinh_b_p_button_;
    Button dinh_c_p_button_;
    Button dinh_d_p_button_;
    std::array<Button*, kVertexCount> vertex_buttons_;
    std::array<bool, kVertexCount> vertex_pressed_{};
    std::array<bool, kVertexCount> suppress_vertex_click_{};
    int last_pressed_vertex_ = -1;
    int64_t last_vertex_press_time_us_ = 0;
    adc_oneshot_unit_handle_t mat_adc_handle_ = nullptr;
    esp_timer_handle_t mat_adc_timer_ = nullptr;
    int mat_last_face_ = -1;
    int mat_candidate_face_ = -1;
    uint8_t mat_candidate_count_ = 0;
    int64_t mat_last_log_time_us_ = 0;
    SplashLcdDisplay* display_;
    PowerSaveTimer* power_save_timer_;
    PowerManager* power_manager_;
    esp_lcd_panel_io_handle_t panel_io_ = nullptr;
    esp_lcd_panel_handle_t panel_ = nullptr;

    void InitializePowerManager() {
        power_manager_ = new PowerManager(GPIO_NUM_38);
        power_manager_->OnChargingStatusChanged([this](bool is_charging) {
            if (is_charging) {
                power_save_timer_->SetEnabled(false);
            } else {
                power_save_timer_->SetEnabled(true);
            }
        });
    }

    void InitializePowerSaveTimer() {
        // rtc_gpio_init(GPIO_NUM_21);
        // rtc_gpio_set_direction(GPIO_NUM_21, RTC_GPIO_MODE_OUTPUT_ONLY);
        // rtc_gpio_set_level(GPIO_NUM_21, 1);

        power_save_timer_ = new PowerSaveTimer(-1, 60, 300);
        power_save_timer_->OnEnterSleepMode([this]() {
            GetDisplay()->SetPowerSaveMode(true);
            GetBacklight()->SetBrightness(1);
        });
        power_save_timer_->OnExitSleepMode([this]() {
            GetDisplay()->SetPowerSaveMode(false);
            GetBacklight()->RestoreBrightness();
        });
        power_save_timer_->OnShutdownRequest([this]() {
            ESP_LOGI(TAG, "Shutting down");
            // rtc_gpio_set_level(GPIO_NUM_21, 0);
            // // 启用保持功能，确保睡眠期间电平不变
            // rtc_gpio_hold_en(GPIO_NUM_21);
            esp_lcd_panel_disp_on_off(panel_, false); //关闭显示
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
            auto volume = codec->output_volume() + 10;
            if (volume > 100) {
                volume = 100;
            }
            codec->SetOutputVolume(volume);
            GetDisplay()->ShowNotification(Lang::Strings::VOLUME + std::to_string(volume));
        });

        volume_up_button_.OnLongPress([this]() {
            power_save_timer_->WakeUp();
            GetAudioCodec()->SetOutputVolume(100);
            GetDisplay()->ShowNotification(Lang::Strings::MAX_VOLUME);
        });

        volume_down_button_.OnClick([this]() {
            power_save_timer_->WakeUp();
            auto codec = GetAudioCodec();
            auto volume = codec->output_volume() - 10;
            if (volume < 0) {
                volume = 0;
            }
            codec->SetOutputVolume(volume);
            GetDisplay()->ShowNotification(Lang::Strings::VOLUME + std::to_string(volume));
        });

        volume_down_button_.OnLongPress([this]() {
            power_save_timer_->WakeUp();
            GetAudioCodec()->SetOutputVolume(0);
            GetDisplay()->ShowNotification(Lang::Strings::MUTED);
        });

        vertex_buttons_ = {&dinh_a_button_, &dinh_b_button_, &dinh_c_button_, &dinh_d_button_,
                           &dinh_a_p_button_, &dinh_b_p_button_, &dinh_c_p_button_, &dinh_d_p_button_};
        for (int vertex = 0; vertex < kVertexCount; ++vertex) {
            vertex_buttons_[vertex]->OnPressDown([this, vertex]() {
                const int64_t now_us = esp_timer_get_time();
                vertex_pressed_[vertex] = true;
                if (last_pressed_vertex_ >= 0 &&
                    now_us - last_vertex_press_time_us_ <= kSimultaneousPressWindowUs) {
                    const int other = last_pressed_vertex_;
                    const int first = vertex < other ? vertex : other;
                    const int second = vertex < other ? other : vertex;
                    static constexpr int kEdges[][2] = {
                        {3, 4}, {4, 6}, {6, 3},  // ABC
                        {7, 5}, {5, 2}, {2, 7},  // A'B'C'
                        {3, 7}, {4, 5}, {6, 2},  // AA', BB', CC'
                    };
                    bool is_edge = false;
                    for (const auto& edge : kEdges) {
                        if ((first == edge[0] && second == edge[1]) ||
                            (first == edge[1] && second == edge[0])) {
                            is_edge = true;
                            break;
                        }
                    }
                    if (is_edge) {
                        static constexpr const char* names[kVertexCount] = {
                            "1", "B phẩy", "C phẩy", "A", "B", "B phẩy", "C", "A phẩy"};
                        power_save_timer_->WakeUp();
                        Application::GetInstance().WakeWordInvoke(
                            "Cạnh " + std::string(names[first]) + std::string(names[second]));
                        suppress_vertex_click_[vertex] = true;
                        suppress_vertex_click_[other] = true;
                    }
                }
                last_pressed_vertex_ = vertex;
                last_vertex_press_time_us_ = now_us;
            });
            vertex_buttons_[vertex]->OnPressUp([this, vertex]() {
                vertex_pressed_[vertex] = false;
                if (last_pressed_vertex_ == vertex) {
                    last_pressed_vertex_ = -1;
                }
            });
        }

        dinh_a_button_.OnClick([this]() {
            if (suppress_vertex_click_[0]) { suppress_vertex_click_[0] = false; return; }
            power_save_timer_->WakeUp();
            Application::GetInstance().WakeWordInvoke("Đỉnh 1");
        });

        dinh_b_button_.OnClick([this]() {
            if (suppress_vertex_click_[1]) { suppress_vertex_click_[1] = false; return; }
            power_save_timer_->WakeUp();
            Application::GetInstance().WakeWordInvoke("Đỉnh B phẩy");
        });

        dinh_c_button_.OnClick([this]() {
            if (suppress_vertex_click_[2]) { suppress_vertex_click_[2] = false; return; }
            power_save_timer_->WakeUp();
            Application::GetInstance().WakeWordInvoke("Đỉnh C phẩy");
        });

        dinh_d_button_.OnClick([this]() {
            if (suppress_vertex_click_[3]) { suppress_vertex_click_[3] = false; return; }
            power_save_timer_->WakeUp();
            Application::GetInstance().WakeWordInvoke("Đỉnh A");
        });

        dinh_a_p_button_.OnClick([this]() {
            if (suppress_vertex_click_[4]) { suppress_vertex_click_[4] = false; return; }
            power_save_timer_->WakeUp();
            Application::GetInstance().WakeWordInvoke("Đỉnh B");
        });

        dinh_b_p_button_.OnClick([this]() {
            if (suppress_vertex_click_[5]) { suppress_vertex_click_[5] = false; return; }
            power_save_timer_->WakeUp();
            Application::GetInstance().WakeWordInvoke("Đỉnh B phẩy");
        });

        dinh_c_p_button_.OnClick([this]() {
            if (suppress_vertex_click_[6]) { suppress_vertex_click_[6] = false; return; }
            power_save_timer_->WakeUp();
            Application::GetInstance().WakeWordInvoke("Đỉnh C");
        });

        dinh_d_p_button_.OnClick([this]() {
            if (suppress_vertex_click_[7]) { suppress_vertex_click_[7] = false; return; }
            power_save_timer_->WakeUp();
            Application::GetInstance().WakeWordInvoke("Đỉnh A phẩy");
        });

    }

    int ReadMatFace(int raw) const {
        static constexpr int kRanges[][2] = {
            {0, 600}, {600, 1400}, {1400, 1800}, {1800, 2400},
            {2400, 3100}, {3100, 4000},
        };
        for (int face = 0; face < 6; ++face) {
            if (raw >= kRanges[face][0] && raw <= kRanges[face][1]) {
                return face;
            }
        }
        return -1;
    }

    void PollMatButtons() {
        int raw = 0;
        if (adc_oneshot_read(mat_adc_handle_, ADC_CHANNEL_1, &raw) != ESP_OK) {
            return;
        }

        const int face = ReadMatFace(raw);
        const int64_t now_us = esp_timer_get_time();
        if (now_us - mat_last_log_time_us_ >= 100000) {
            // GPIO2 dùng một mạch phân áp chung cho 6 nút mặt, vì vậy raw là
            // giá trị của nút đang được nhấn (không phải 6 kênh ADC riêng).
            //const int voltage_mv = raw * 3300 / 4095;
            //ESP_LOGI(TAG, "MAT ADC raw=%d voltage=%dmV detected_face=%d candidate=%d",
            //         raw, voltage_mv, face >= 0 ? face + 1 : 0,
            //         mat_candidate_face_ >= 0 ? mat_candidate_face_ + 1 : 0);
            //mat_last_log_time_us_ = now_us;
        }
        if (face != mat_candidate_face_) {
            mat_candidate_face_ = face;
            mat_candidate_count_ = 1;
            return;
        }
        // Hai mẫu liên tiếp (khoảng 40 ms) đủ để chống nhiễu nhưng vẫn
        // phản hồi ngay trong một lần nhấn.
        if (mat_candidate_count_ < 2) {
            ++mat_candidate_count_;
            return;
        }
        if (face == mat_last_face_) {
            return;
        }

        mat_last_face_ = face;
        if (face >= 0) {
            power_save_timer_->WakeUp();
            Application::GetInstance().WakeWordInvoke("Mặt " + std::to_string(face + 1));
        }
    }

    void InitializeMatButtons() {
        const adc_oneshot_unit_init_cfg_t unit_config = {
            .unit_id = ADC_UNIT_1,
        };
        ESP_ERROR_CHECK(adc_oneshot_new_unit(&unit_config, &mat_adc_handle_));

        const adc_oneshot_chan_cfg_t channel_config = {
            .atten = ADC_ATTEN_DB_12,
            .bitwidth = ADC_BITWIDTH_12,
        };
        ESP_ERROR_CHECK(adc_oneshot_config_channel(mat_adc_handle_, ADC_CHANNEL_1, &channel_config));

        const esp_timer_create_args_t timer_config = {
            .callback = [](void* arg) {
                static_cast<XINGZHI_CUBE_1_54TFT_WIFI*>(arg)->PollMatButtons();
            },
            .arg = this,
            .dispatch_method = ESP_TIMER_TASK,
            .name = "mat_buttons",
        };
        ESP_ERROR_CHECK(esp_timer_create(&timer_config, &mat_adc_timer_));
        ESP_ERROR_CHECK(esp_timer_start_periodic(mat_adc_timer_, 20000));
    }

    void InitializeSt7789Display() {
        ESP_LOGD(TAG, "Install panel IO");
        esp_lcd_panel_io_spi_config_t io_config = {};
        io_config.cs_gpio_num = DISPLAY_CS;
        io_config.dc_gpio_num = DISPLAY_DC;
        io_config.spi_mode = 3;
        io_config.pclk_hz = 80 * 1000 * 1000;
        io_config.trans_queue_depth = 10;
        io_config.lcd_cmd_bits = 8;
        io_config.lcd_param_bits = 8;
        ESP_ERROR_CHECK(esp_lcd_new_panel_io_spi(SPI3_HOST, &io_config, &panel_io_));

        ESP_LOGD(TAG, "Install LCD driver");
        esp_lcd_panel_dev_config_t panel_config = {};
        panel_config.reset_gpio_num = DISPLAY_RES;
        panel_config.rgb_ele_order = LCD_RGB_ELEMENT_ORDER_RGB;
        panel_config.bits_per_pixel = 16;
        ESP_ERROR_CHECK(esp_lcd_new_panel_st7789(panel_io_, &panel_config, &panel_));
        ESP_ERROR_CHECK(esp_lcd_panel_reset(panel_));
        ESP_ERROR_CHECK(esp_lcd_panel_init(panel_));
        ESP_ERROR_CHECK(esp_lcd_panel_swap_xy(panel_, DISPLAY_SWAP_XY));
        ESP_ERROR_CHECK(esp_lcd_panel_mirror(panel_, DISPLAY_MIRROR_X, DISPLAY_MIRROR_Y));
        ESP_ERROR_CHECK(esp_lcd_panel_invert_color(panel_, true));

        display_ = new SplashLcdDisplay(panel_io_, panel_, DISPLAY_WIDTH, DISPLAY_HEIGHT, DISPLAY_OFFSET_X, DISPLAY_OFFSET_Y, 
            DISPLAY_MIRROR_X, DISPLAY_MIRROR_Y, DISPLAY_SWAP_XY);
        ApplyRobot5320Wallpapers();
    }

    void ApplyRobot5320Wallpapers() {
        auto& mgr = LvglThemeManager::GetInstance();
        if (auto light = mgr.GetTheme("light")) {
            light->set_background_image(std::make_shared<LvglStaticImage>(&bg_light));
        }
        if (auto dark = mgr.GetTheme("dark")) {
            dark->set_background_image(std::make_shared<LvglStaticImage>(&bg_dark));
        }
    }

public:
    XINGZHI_CUBE_1_54TFT_WIFI() :
        boot_button_(BOOT_BUTTON_GPIO),
        volume_up_button_(VOLUME_UP_BUTTON_GPIO),
        volume_down_button_(VOLUME_DOWN_BUTTON_GPIO),
        dinh_a_button_(DINH_A),
        dinh_b_button_(DINH_B),
        dinh_c_button_(DINH_C),
        dinh_d_button_(DINH_D),

        dinh_a_p_button_(DINH_A_P),
        dinh_b_p_button_(DINH_B_P),
        dinh_c_p_button_(DINH_C_P),
        dinh_d_p_button_(DINH_D_P) {
        InitializePowerManager();
        InitializePowerSaveTimer();
        InitializeSpi();
        InitializeButtons();
        InitializeMatButtons();
        InitializeSt7789Display();
        GetBacklight()->RestoreBrightness();
    }

    virtual AudioCodec* GetAudioCodec() override {
        static NoAudioCodecSimplex audio_codec(AUDIO_INPUT_SAMPLE_RATE, AUDIO_OUTPUT_SAMPLE_RATE,
            AUDIO_I2S_SPK_GPIO_BCLK, AUDIO_I2S_SPK_GPIO_LRCK, AUDIO_I2S_SPK_GPIO_DOUT, AUDIO_I2S_MIC_GPIO_SCK, AUDIO_I2S_MIC_GPIO_WS, AUDIO_I2S_MIC_GPIO_DIN);
        return &audio_codec;
    }

    virtual Display* GetDisplay() override {
        return display_;
    }
    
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
        if (level != PowerSaveLevel::LOW_POWER) {
            power_save_timer_->WakeUp();
        }
        WifiBoard::SetPowerSaveLevel(level);
    }

    virtual void SetNetworkEventCallback(NetworkEventCallback callback) override {
        WifiBoard::SetNetworkEventCallback([this, callback](NetworkEvent event, const std::string& data) {
            if (display_ != nullptr &&
                (event == NetworkEvent::Connected ||
                 event == NetworkEvent::WifiConfigModeEnter)) {
                display_->HideBootLogo();
            }
            if (callback) {
                callback(event, data);
            }
        });
    }
};

DECLARE_BOARD(XINGZHI_CUBE_1_54TFT_WIFI);
