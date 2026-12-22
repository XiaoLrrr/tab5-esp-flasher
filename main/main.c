#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "bsp/m5stack_tab5.h"

#include "app_state.h"
#include "board_hw.h"
#include "fw_store.h"
#include "usb_flasher.h"
#include "usb_upload.h"
#include "wifi_web.h"
#include "ui_workbench.h"

static const char *TAG = "main";

void app_main(void)
{
    ESP_LOGI(TAG, "=== M5Stack Tab5 ESP32 Offline Flasher starting ===");

    /* 1. NVS (required by Wi-Fi / settings) */
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    /* 1.5 Enable ESP32-C6 Wi-Fi power rail immediately on PI4IOE5V6408-2 */
    bsp_feature_enable(BSP_FEATURE_WIFI, true);

    /* 2. Start Tab5 MIPI-DSI Display + Touch + LVGL */
    bsp_display_cfg_t dcfg = {
        .lvgl_port_cfg = ESP_LVGL_PORT_INIT_CONFIG(),
        .buffer_size = BSP_LCD_H_RES * CONFIG_BSP_LCD_DRAW_BUF_HEIGHT,
        .double_buffer = true,
        .flags = {
            .buff_dma = false,
            .buff_spiram = true,
            .sw_rotate = true,
        },
    };
    dcfg.lvgl_port_cfg.task_stack = 10240;
    dcfg.lvgl_port_cfg.task_priority = 4;

    lv_display_t *disp = bsp_display_start_with_config(&dcfg);
    if (!disp) {
        ESP_LOGE(TAG, "bsp_display_start_with_config failed!");
        return;
    }
    bsp_display_brightness_set(85);

    /* 3. Init all backend modules BEFORE starting UI timers */
    board_hw_init();
    fw_store_init();
    wifi_web_init();
    esp_err_t usb_ret = usb_flasher_init();

    /* 4. Build 1280x720 Workbench UI */
    if (bsp_display_lock(0)) {
        ui_workbench_init(disp);
        bsp_display_unlock();
    }

    ui_post_log("[BOOT] Tab5 Display & Touch ready");
    storage_status_t st;
    fw_store_get_storage_status(&st);
    ui_post_log("[FS] SD=%s, Internal=%s, Firmware=%d",
                st.sd_mounted ? "OK" : "None",
                st.internal_mounted ? "OK" : "Fail",
                fw_store_get_count());
    if (usb_ret == ESP_OK) {
        ui_post_log("[USB] USB-A Host ready (5V VBUS ON). Plug in any ESP32 board!");
    } else {
        ui_post_log("[ERR] USB-A Host init failed: %s", esp_err_to_name(usb_ret));
    }

    /* 5. Auto-start Direct Wi-Fi AP (Tab5-Flasher / 192.168.4.1) & USB-C Direct Upload */
    wifi_web_toggle_async();
    if (usb_upload_init() == ESP_OK) {
        ui_post_log("[USB-UP] USB-C direct firmware upload ready (T5UP)");
    }

    ESP_LOGI(TAG, "=== Tab5 ESP32 Offline Flasher ready ===");
}
