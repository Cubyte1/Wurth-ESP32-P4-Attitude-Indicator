#include "sdkconfig.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_err.h"
#include "esp_log.h"
#include "driver/i2c_master.h"
#include "esp_lcd_touch_gt911.h"
#include "gt911_touch.h"

#define CONFIG_LCD_HRES 480
#define CONFIG_LCD_VRES 800

static const char *TAG = "example";

esp_lcd_touch_handle_t tp;
esp_lcd_panel_io_handle_t tp_io_handle;

uint16_t touch_strength[1];
uint8_t touch_cnt = 0;

gt911_touch::gt911_touch(int8_t sda_pin, int8_t scl_pin, int8_t rst_pin, int8_t int_pin)
{
    _sda = sda_pin;
    _scl = scl_pin;
    _rst = rst_pin;
    _int = int_pin;
}

void gt911_touch::begin()
{
    // i2c_config_t i2c_conf = {
    //     .mode = I2C_MODE_MASTER,
    //     .sda_io_num = (gpio_num_t)_sda,
    //     .scl_io_num = (gpio_num_t)_scl,
    //     .sda_pullup_en = GPIO_PULLUP_ENABLE,
    //     .scl_pullup_en = GPIO_PULLUP_ENABLE,
    // };
    // i2c_conf.master.clk_speed = 400000; // 400kHz


    // ESP_ERROR_CHECK(i2c_param_config(I2C_NUM_0, &i2c_conf));
    // ESP_ERROR_CHECK(i2c_driver_install(I2C_NUM_0, i2c_conf.mode, 0, 0, 0));
    // JC4880P443C: the display BSP creates ESP-IDF I2C bus 1 on GPIO7/GPIO8.
    // Do not create or use Arduino Wire here. GT911 must attach to this bus.
    i2c_master_bus_handle_t i2c_handle = NULL;
    esp_err_t bus_err = i2c_master_get_bus_handle(I2C_NUM_1, &i2c_handle);
    if (bus_err != ESP_OK || i2c_handle == NULL) {
        ESP_LOGE(TAG, "GT911: I2C1 bus handle not available: %s. Touch disabled.", esp_err_to_name(bus_err));
        tp = NULL;
        return;
    }

    esp_lcd_panel_io_i2c_config_t tp_io_config = ESP_LCD_TOUCH_IO_I2C_GT911_CONFIG();
    tp_io_config.scl_speed_hz = 100000;
    ESP_LOGI(TAG, "GT911: Initialize touch IO on JC4880P443C I2C1");
    esp_err_t io_err = esp_lcd_new_panel_io_i2c(i2c_handle, &tp_io_config, &tp_io_handle);
    if (io_err != ESP_OK || tp_io_handle == NULL) {
        ESP_LOGE(TAG, "GT911 touch IO init failed: %s. Touch disabled.", esp_err_to_name(io_err));
        tp = NULL;
        return;
    }

    esp_lcd_touch_config_t tp_cfg = {
        .x_max = CONFIG_LCD_HRES,
        .y_max = CONFIG_LCD_VRES,
        .rst_gpio_num = (gpio_num_t)_rst,
        .int_gpio_num = (gpio_num_t)_int,
        .levels = {
            .reset = 0,
            .interrupt = 0,
        },
        .flags = {
            .swap_xy = 0,
            .mirror_x = 0,
            .mirror_y = 0,
        },
    };

    ESP_LOGI(TAG, "GT911: Initialize touch controller");
    esp_err_t tp_err = esp_lcd_touch_new_i2c_gt911(tp_io_handle, &tp_cfg, &tp);
    if (tp_err != ESP_OK || tp == NULL) {
        ESP_LOGE(TAG, "GT911 touch controller init failed: %s. Touch disabled.", esp_err_to_name(tp_err));
        tp = NULL;
        return;
    }
    ESP_LOGI(TAG, "GT911: OK");
}

bool gt911_touch::getTouch(uint16_t *x, uint16_t *y)
{
    if (tp == NULL) return false;
    esp_lcd_touch_read_data(tp);
    bool touchpad_pressed = esp_lcd_touch_get_coordinates(tp, x, y, touch_strength, &touch_cnt, 1);

    return touchpad_pressed;
}

void gt911_touch::set_rotation(uint8_t r){
if (tp == NULL) return;
switch(r){
    case 0:
        esp_lcd_touch_set_swap_xy(tp, false);   
        esp_lcd_touch_set_mirror_x(tp, false);
        esp_lcd_touch_set_mirror_y(tp, false);
        break;
    case 1:
        esp_lcd_touch_set_swap_xy(tp, false);
        esp_lcd_touch_set_mirror_x(tp, true);
        esp_lcd_touch_set_mirror_y(tp, true);
        break;
    case 2:
        esp_lcd_touch_set_swap_xy(tp, false);   
        esp_lcd_touch_set_mirror_x(tp, false);
        esp_lcd_touch_set_mirror_y(tp, false);
        break;
    case 3:
        esp_lcd_touch_set_swap_xy(tp, false);   
        esp_lcd_touch_set_mirror_x(tp, true);
        esp_lcd_touch_set_mirror_y(tp, true);
        break;
    }

}