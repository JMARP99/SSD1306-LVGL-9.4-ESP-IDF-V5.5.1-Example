/*
 * SSD1306 + LVGL + ESP-IDF Example
 * ---------------------------------
 * Display: SSD1306 128x64 (I2C Master)
 * Framework: ESP-IDF + LVGL 9.4
 * Render Mode: Full buffer (1 KB)
 * Tick Source: esp_timer (1 ms)
 * Task: LVGL main loop pinned to core 1
 * Author: Jose Rosario
 *
 * Description:
 * This example demonstrates how to integrate LVGL with a monochrome
 * SSD1306 OLED display using the ESP-IDF `esp_lcd` component over I2C.
 * The flush callback converts LVGL’s horizontal 1-bit format into the
 * SSD1306 native vertical byte format (1 byte = 8 vertical pixels).
 */


// ANSI C
#include <stdio.h>
#include <stdint.h>
// ESP IDF
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "esp_err.h"
#include "esp_check.h"
#include "driver/i2c_master.h"
#include "esp_lcd_io_i2c.h"
#include "esp_lcd_panel_ssd1306.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_panel_io.h"
#include "lvgl.h"

// LCD Configuration
#define LCD_H_RES 128
#define LCD_V_RES 64
#define LV_BUFFER_SIZE (LCD_H_RES * LCD_V_RES)
#define LV_RESERVE_SPACE  8 // bytes reserved by LVGL for palette

// I2C Master Configuration
#define I2C0_SDA_PIN 8
#define I2C0_SCL_PIN 9
#define SSD1306_ADDRESS 0x3C

// LVGL Configuration
#define LVGL_TICK_PERIOD_MS    		1
#define LVGL_TASK_MAX_DELAY_MS 		500
#define LVGL_TASK_MIN_DELAY_MS 		10 

// Framebuffer: SSD1306 uses 1 byte per 8 vertical pixels
static uint8_t oled_buffer[LV_BUFFER_SIZE];

// Handles
i2c_master_bus_handle_t i2c0_bus_handle = NULL;
esp_lcd_panel_handle_t panel_handle = NULL;
esp_lcd_panel_io_handle_t io_handle = NULL;
lv_disp_t *disp = NULL;

// Semphore(Synchronization)
SemaphoreHandle_t lvgl_mux = NULL;

// LVGL tick timer (ESP Timer, not Freertos Timer)
esp_timer_handle_t lvgl_tick_timer = NULL;

// Logging tag
static const char *TAG = "app_main";

// Function Prototypes
void i2c0_master_init(void);
void i2c_scan(i2c_master_bus_handle_t bus_handle);
void app_lcd_init(void);

// ----------------------------------------------------
// LVGL → SSD1306 Flush Callback
// Converts LVGL’s 1-bit pixel map (horizontal) to the
// SSD1306 native vertical byte format (1 byte = 8 pixels).
// LVGL reserves 8 bytes at the start for a palette (skip it).
// ----------------------------------------------------
static void my_disp_flush_cb(lv_display_t *display, const lv_area_t *area, uint8_t *px_map)
{
    // This is necessary because LVGL reserves 2 x 4 bytes in the buffer, as these are assumed to be used as a palette. Skip the palette here
    // More information about the monochrome, please refer to https://docs.lvgl.io/9.2/porting/display.html#monochrome-displays
    px_map += 8;

    uint16_t hor_res = lv_display_get_physical_horizontal_resolution(display);
    int x1 = area->x1;
    int x2 = area->x2;
    int y1 = area->y1;
    int y2 = area->y2;

    for (int y = y1; y <= y2; y++) {
        for (int x = x1; x <= x2; x++) {
            /* The order of bits is MSB first
                        MSB           LSB
               bits      7 6 5 4 3 2 1 0
               pixels    0 1 2 3 4 5 6 7
                        Left         Right
            */
            bool chroma_color = (px_map[(hor_res >> 3) * y  + (x >> 3)] & 1 << (7 - x % 8));

            /* Write to the buffer as required for the display.
            * It writes only 1-bit for monochrome displays mapped vertically.*/
            uint8_t *buf = oled_buffer + hor_res * (y >> 3) + (x);
            if (chroma_color) {
                (*buf) &= ~(1 << (y % 8));
            } else {
                (*buf) |= (1 << (y % 8));
            }
        }
    }
    // pass the draw buffer to the driver
    esp_lcd_panel_draw_bitmap(panel_handle, x1, y1, x2 + 1, y2 + 1, oled_buffer);
}

// ----------------------------------------------------
// LVGL Flush Complete Callback
// Called after every I2C transaction is done.
// It notifies LVGL that the previous frame has finished
// transferring so it can render the next one.
// ----------------------------------------------------
static bool notify_lvgl_flush_ready(esp_lcd_panel_io_handle_t io_panel, esp_lcd_panel_io_event_data_t *edata, void *user_ctx)
{
    lv_display_t *display = (lv_display_t *)user_ctx;
    lv_display_flush_ready(display);
    return false;
}

// ----------------------------------------------------
// LVGL Tick ISR (1 ms period)
// Called by ESP timer to increment LVGL’s internal tick counter.
// ----------------------------------------------------
static void lvgl_tick_isr(void * arg) {
    lv_tick_inc(LVGL_TICK_PERIOD_MS);
}

// Recursive lock/unlock helpers
bool lvgl_lock(int timeout_ms)
{
    const TickType_t timeout_ticks = (timeout_ms == -1) ? portMAX_DELAY : pdMS_TO_TICKS(timeout_ms);
    return xSemaphoreTakeRecursive(lvgl_mux, timeout_ticks) == pdTRUE;
}

void lvgl_unlock(void)
{
    xSemaphoreGiveRecursive(lvgl_mux);
}

// ----------------------------------------------------
// LVGL Main Task
// Periodically runs lv_timer_handler() to update animations,
// handle events, and refresh the screen.
// Delay is dynamically adjusted within [MIN, MAX] range.
// ----------------------------------------------------
void lvgl_task(void *pvParameters){
    uint32_t task_delay_ms = 0;
    while (1)
    {
        //Si esta disponible el mutex
         if (lvgl_lock(-1)) {
            task_delay_ms = lv_timer_handler(); // <- guardar tiempo segun evento
            lvgl_unlock();
        }

        // Limitar el delay de lv_timer_handler dentro de [MIN,MAX]
        task_delay_ms = (task_delay_ms < LVGL_TASK_MIN_DELAY_MS) ? LVGL_TASK_MIN_DELAY_MS :
                        (task_delay_ms > LVGL_TASK_MAX_DELAY_MS) ? LVGL_TASK_MAX_DELAY_MS :
                        task_delay_ms;

        vTaskDelay(pdMS_TO_TICKS(task_delay_ms));
    }
}


// ----------------------------------------------------
// Simple LVGL UI test with scrolling label animation
// ----------------------------------------------------
void ui_test(void)
{
    static lv_anim_t anim_test;
    static lv_style_t label_style;

    lv_anim_init(&anim_test);
    lv_anim_set_delay(&anim_test, 2000); // Wait 2 seconds
    lv_anim_set_repeat_delay(&anim_test, 8000);
    lv_anim_set_repeat_count(&anim_test, LV_ANIM_REPEAT_INFINITE);

    lv_style_init(&label_style);
    lv_style_set_anim(&label_style, &anim_test);

    lv_obj_t *label = lv_label_create(lv_screen_active());
    lv_obj_set_width(label, 128);
    lv_obj_center(label);
    lv_label_set_long_mode(label, LV_LABEL_LONG_MODE_SCROLL_CIRCULAR);
    lv_label_set_text(label, "Hi everyone, LVGL is working correctly on monochrome displays. I'm using "
                        "Full Mode Render");
    lv_obj_add_style(label, &label_style, LV_STATE_DEFAULT);
}

void app_main(void)
{
    // Initialize Hardware
    i2c0_master_init();
    app_lcd_init();

    // Initialize LVGL and Register Display
    lv_init();
    disp = lv_display_create(LCD_H_RES, LCD_V_RES);
    lv_display_set_flush_cb(disp, my_disp_flush_cb);
    
    // Allocate LVGL draw buffer (1KB full mode + pallete space(8bytes))
    void *buff1 = NULL;
    buff1 = (uint8_t *)heap_caps_malloc(LV_BUFFER_SIZE, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (buff1 == NULL){
        ESP_LOGE(TAG, "There's no space in RAM");
    }
    // This is necessary because LVGL reserves 2 x 4 bytes in the buffer, as these are assumed to be used as a palette.
    // I'm using FULL MODE 1kb DRAM
    lv_display_set_buffers(disp, buff1, NULL, LV_BUFFER_SIZE + LV_RESERVE_SPACE, LV_DISPLAY_RENDER_MODE_FULL);
    
    // Create Sempahore
    lvgl_mux = xSemaphoreCreateRecursiveMutex();
    assert(lvgl_mux);

    // Register panel callback later because it has lv_disp_ready(), this cb is call after every i2c transaction,
    // the lv_disp_ready tells LVGL that it's ready to a new buffer data
    const esp_lcd_panel_io_callbacks_t cbs = {
        .on_color_trans_done = notify_lvgl_flush_ready,
    };
    esp_lcd_panel_io_register_event_callbacks(io_handle, &cbs, disp);

    // Create a periodic esp_timer (1ms tick)
    const esp_timer_create_args_t lvgl_tick_timer_args = {
        .callback = lvgl_tick_isr,
        .arg = NULL,
        .name = "lvgl_tick",
        .skip_unhandled_events = false,
    };
    ESP_ERROR_CHECK(esp_timer_create(&lvgl_tick_timer_args, &lvgl_tick_timer));
    ESP_ERROR_CHECK(esp_timer_start_periodic(lvgl_tick_timer, LVGL_TICK_PERIOD_MS * 1000));

    // Create LVGL Task
    xTaskCreatePinnedToCore(lvgl_task, "lvgl_task", 2048 * 3, NULL, 4, NULL, 1);

    // Create simple UI
    lvgl_lock(-1);
    ui_test();
    lvgl_unlock();
}

// Initialize I2C Master 0
void i2c0_master_init(void)
{
    i2c_master_bus_config_t i2c0_bus_config = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = I2C0_SDA_PIN,
        .scl_io_num = I2C0_SCL_PIN,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .intr_priority = 0,
        .flags.enable_internal_pullup = true
    };
    ESP_ERROR_CHECK(i2c_new_master_bus(&i2c0_bus_config, &i2c0_bus_handle));
}

// Register SD1306 in ESP_LCD INTERFACE
void app_lcd_init(void)
{
    esp_lcd_panel_io_i2c_config_t io_config = {
        .dev_addr = SSD1306_ADDRESS,
        .control_phase_bytes = 1,
        .dc_bit_offset = 6,
        .lcd_cmd_bits = 8,
        .lcd_param_bits = 8,
        .scl_speed_hz = 400000,
    };
    ESP_ERROR_CHECK(esp_lcd_new_panel_io_i2c(i2c0_bus_handle, &io_config, &io_handle));

    esp_lcd_panel_ssd1306_config_t ssd1306_config = {
        .height = 64,
    };

    esp_lcd_panel_dev_config_t panel_config = {
        .reset_gpio_num = -1,
        .color_space = ESP_LCD_COLOR_SPACE_MONOCHROME,
        .bits_per_pixel = 1,
        .vendor_config = &ssd1306_config,
    };
    ESP_ERROR_CHECK(esp_lcd_new_panel_ssd1306(io_handle, &panel_config, &panel_handle));

    esp_lcd_panel_reset(panel_handle);
    esp_lcd_panel_init(panel_handle);
    esp_lcd_panel_mirror(panel_handle, true, true);
    esp_lcd_panel_disp_on_off(panel_handle, true); // Turn On ssd1306
}
