#include "usb_flasher.h"
#include "board_hw.h"
#include "fw_store.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdarg.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/stream_buffer.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include "bsp/m5stack_tab5.h"

#include "usb/usb_host.h"
#include "usb/cdc_acm_host.h"
#include "usb/vcp_cp210x.h"
#include "usb/vcp_ch34x.h"
#include "usb/vcp_ftdi.h"

#include "esp_loader.h"
#include "esp_loader_io.h"

static const char *TAG = "usb_flasher";

#define ESPRESSIF_USB_VID   0x303A
#define ESPRESSIF_JTAG_PID  0x1001
#define WCH_CH343_PID       0x55D3
#define WCH_CH9102_PID      0x55D4

#define FLASH_CHUNK_SIZE    4096
#define AUTO_UNPLUG_MIN_MS  1500
#define AUTO_COOLDOWN_MS    3500

typedef enum {
    CMD_USB_ATTACH = 1,
    CMD_USB_DETACH,
    CMD_IDENTIFY,
    CMD_FLASH,
    CMD_ERASE,
    CMD_RESET_TARGET,
    CMD_VBUS_CYCLE,
} worker_cmd_type_t;

typedef struct {
    worker_cmd_type_t type;
    uint16_t vid;
    uint16_t pid;
} worker_cmd_t;

typedef struct {
    esp_loader_port_t base;
    int64_t time_end_us;
} usb_loader_port_t;

static SemaphoreHandle_t s_lock = NULL;
static QueueHandle_t s_cmd_queue = NULL;
static StreamBufferHandle_t s_rx_stream = NULL;
static cdc_acm_dev_hdl_t s_dev_hdl = NULL;

static volatile bool s_loader_active = false;
static volatile bool s_dev_disconnected = false;
static bool s_auto_armed = true;
static int64_t s_last_detach_us = 0;
static int64_t s_last_flash_end_us = 0;
static bool s_has_selected_fw = false;
static fw_entry_t s_selected_fw;
static fw_entry_t s_job_fw;

static flasher_status_t s_status = {
    .vbus_enabled = true,
    .auto_flash = false,
    .auto_monitor = true,
    .verify_md5 = true,
    .flash_baud = 460800,
    .monitor_baud = 115200,
    .state = FLASHER_STATE_IDLE,
};

static const char *chip_to_name(target_chip_t chip)
{
    switch (chip) {
    case ESP8266_CHIP:  return "ESP8266";
    case ESP32_CHIP:    return "ESP32";
    case ESP32S2_CHIP:  return "ESP32-S2";
    case ESP32C3_CHIP:  return "ESP32-C3";
    case ESP32S3_CHIP:  return "ESP32-S3";
    case ESP32C2_CHIP:  return "ESP32-C2";
    case ESP32C5_CHIP:  return "ESP32-C5";
    case ESP32H2_CHIP:  return "ESP32-H2";
    case ESP32C6_CHIP:  return "ESP32-C6";
    case ESP32P4_CHIP:  return "ESP32-P4";
    case ESP32C61_CHIP: return "ESP32-C61";
    case ESP32S31_CHIP: return "ESP32-S31";
    case ESP32H21_CHIP: return "ESP32-H21";
    case ESP32H4_CHIP:  return "ESP32-H4";
    default:            return "Unknown";
    }
}

static const char *loader_err_str(esp_loader_error_t err)
{
    switch (err) {
    case ESP_LOADER_SUCCESS:                       return "OK";
    case ESP_LOADER_ERROR_FAIL:                    return "FAIL";
    case ESP_LOADER_ERROR_TIMEOUT:                 return "TIMEOUT";
    case ESP_LOADER_ERROR_IMAGE_SIZE:              return "IMAGE_TOO_LARGE";
    case ESP_LOADER_ERROR_INVALID_MD5:             return "MD5_MISMATCH";
    case ESP_LOADER_ERROR_INVALID_PARAM:           return "INVALID_PARAM";
    case ESP_LOADER_ERROR_INVALID_TARGET:          return "INVALID_TARGET";
    case ESP_LOADER_ERROR_UNSUPPORTED_CHIP:        return "UNSUPPORTED_CHIP";
    case ESP_LOADER_ERROR_UNSUPPORTED_FUNC:        return "UNSUPPORTED_FUNC";
    case ESP_LOADER_ERROR_INVALID_RESPONSE:        return "INVALID_RESPONSE";
    default:                                       return "LOADER_ERR";
    }
}

static void set_status_msg(flasher_state_t st, const char *fmt, ...)
{
    char buf[128];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);

    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_status.state = st;
    snprintf(s_status.status_msg, sizeof(s_status.status_msg), "%s", buf);
    xSemaphoreGive(s_lock);
    ui_notify_flasher_changed();
}

/* ==================== USB CDC/VCP Callbacks ==================== */

static bool on_usb_rx_data(const uint8_t *data, size_t data_len, void *user_arg)
{
    (void)user_arg;
    if (!data || data_len == 0) {
        return true;
    }

    if (s_loader_active) {
        if (s_rx_stream) {
            size_t sent = xStreamBufferSend(s_rx_stream, data, data_len, 0);
            if (sent < data_len) {
                ESP_LOGW(TAG, "USB RX stream overflow: dropped %u bytes", (unsigned)(data_len - sent));
            }
        }
    } else if (s_status.auto_monitor) {
        ui_post_serial_data((const char *)data, data_len);
    }
    return true;
}

static void on_usb_dev_event(const cdc_acm_host_dev_event_data_t *event, void *user_ctx)
{
    (void)user_ctx;
    switch (event->type) {
    case CDC_ACM_HOST_ERROR:
        ESP_LOGW(TAG, "USB CDC error: %d", event->data.error);
        break;
    case CDC_ACM_HOST_DEVICE_DISCONNECTED:
        ESP_LOGI(TAG, "USB target disconnected");
        s_dev_disconnected = true;
        if (s_cmd_queue) {
            worker_cmd_t cmd = { .type = CMD_USB_DETACH };
            xQueueSend(s_cmd_queue, &cmd, 0);
        }
        break;
    case CDC_ACM_HOST_SERIAL_STATE:
        break;
    default:
        break;
    }
}

static void on_new_usb_device(usb_device_handle_t usb_dev)
{
    const usb_device_desc_t *desc = NULL;
    if (usb_host_get_device_descriptor(usb_dev, &desc) != ESP_OK || !desc) {
        return;
    }

    ESP_LOGI(TAG, "USB device plugged: VID=0x%04X PID=0x%04X", desc->idVendor, desc->idProduct);
    ui_post_log("[USB] Detected VID=0x%04X PID=0x%04X", desc->idVendor, desc->idProduct);
    if (s_cmd_queue) {
        worker_cmd_t cmd = {
            .type = CMD_USB_ATTACH,
            .vid = desc->idVendor,
            .pid = desc->idProduct,
        };
        xQueueSend(s_cmd_queue, &cmd, 0);
    }
}

/* ==================== esp-serial-flasher Port Ops ==================== */

static bool is_jtag_bridge(void)
{
    return (s_status.bridge_type == USB_BRIDGE_ESP_JTAG);
}

static esp_loader_error_t port_init(esp_loader_port_t *port)
{
    (void)port;
    if (!s_dev_hdl || s_dev_disconnected) {
        return ESP_LOADER_ERROR_FAIL;
    }
    if (s_rx_stream) {
        xStreamBufferReset(s_rx_stream);
    }
    return ESP_LOADER_SUCCESS;
}

static void port_deinit(esp_loader_port_t *port)
{
    (void)port;
    /* Keep s_dev_hdl open for seamless serial monitor transition */
}

static void port_delay_ms(esp_loader_port_t *port, uint32_t ms)
{
    (void)port;
    vTaskDelay(pdMS_TO_TICKS(ms));
}

static void port_reset_target(esp_loader_port_t *port)
{
    (void)port;
    if (!s_dev_hdl || s_dev_disconnected) {
        return;
    }
    if (s_rx_stream) {
        xStreamBufferReset(s_rx_stream);
    }
    cdc_acm_host_set_control_line_state(s_dev_hdl, false, true);
    vTaskDelay(pdMS_TO_TICKS(100));
    cdc_acm_host_set_control_line_state(s_dev_hdl, false, false);
}

static void port_enter_bootloader(esp_loader_port_t *port)
{
    (void)port;
    if (!s_dev_hdl || s_dev_disconnected) {
        return;
    }
    if (s_rx_stream) {
        xStreamBufferReset(s_rx_stream);
    }

    if (is_jtag_bridge()) {
        /* Espressif native USB-Serial/JTAG bootloader entry sequence */
        cdc_acm_host_set_control_line_state(s_dev_hdl, true, false);
        vTaskDelay(pdMS_TO_TICKS(50));
        cdc_acm_host_set_control_line_state(s_dev_hdl, true, true);
        vTaskDelay(pdMS_TO_TICKS(50));
        cdc_acm_host_set_control_line_state(s_dev_hdl, false, true);
        vTaskDelay(pdMS_TO_TICKS(100));
        cdc_acm_host_set_control_line_state(s_dev_hdl, false, false);
    } else {
        /* Classic auto-reset circuit on CP210x / CH34x / FTDI dev boards */
        cdc_acm_host_set_control_line_state(s_dev_hdl, false, true);
        vTaskDelay(pdMS_TO_TICKS(60));
        cdc_acm_host_set_control_line_state(s_dev_hdl, true, false);
        vTaskDelay(pdMS_TO_TICKS(100));
        cdc_acm_host_set_control_line_state(s_dev_hdl, false, false);
    }
    vTaskDelay(pdMS_TO_TICKS(50));
}

static void port_start_timer(esp_loader_port_t *port, uint32_t ms)
{
    usb_loader_port_t *p = container_of(port, usb_loader_port_t, base);
    /* Give a generous minimum floor so slow flash sector writes never falsely time out */
    uint32_t eff_ms = (ms < 2500) ? (ms + 1500) : ms;
    p->time_end_us = esp_timer_get_time() + (int64_t)eff_ms * 1000LL;
}

static uint32_t port_remaining_time(esp_loader_port_t *port)
{
    usb_loader_port_t *p = container_of(port, usb_loader_port_t, base);
    int64_t rem = (p->time_end_us - esp_timer_get_time()) / 1000LL;
    return (rem > 0) ? (uint32_t)rem : 0;
}

static esp_loader_error_t port_write(esp_loader_port_t *port, const uint8_t *data,
                                     uint16_t size, uint32_t timeout)
{
    (void)port;
    if (!s_dev_hdl || s_dev_disconnected) {
        return ESP_LOADER_ERROR_FAIL;
    }
    esp_err_t err = cdc_acm_host_data_tx_blocking(s_dev_hdl, (uint8_t *)data, size, timeout);
    if (err == ESP_OK) return ESP_LOADER_SUCCESS;
    if (err == ESP_ERR_TIMEOUT) return ESP_LOADER_ERROR_TIMEOUT;
    return ESP_LOADER_ERROR_FAIL;
}

static esp_loader_error_t port_read(esp_loader_port_t *port, uint8_t *data,
                                    uint16_t size, uint32_t timeout)
{
    (void)port;
    if (!s_dev_hdl || s_dev_disconnected || !s_rx_stream) {
        return ESP_LOADER_ERROR_FAIL;
    }
    size_t got = 0;
    int64_t deadline = esp_timer_get_time() + (int64_t)timeout * 1000LL;

    while (got < size) {
        if (s_dev_disconnected) {
            return ESP_LOADER_ERROR_FAIL;
        }
        int64_t rem_ms = (deadline - esp_timer_get_time()) / 1000LL;
        if (rem_ms <= 0 && got == 0) {
            return ESP_LOADER_ERROR_TIMEOUT;
        }
        TickType_t wait_ticks = (rem_ms > 0) ? pdMS_TO_TICKS((uint32_t)rem_ms) : 0;
        size_t n = xStreamBufferReceive(s_rx_stream, data + got, size - got, wait_ticks);
        if (n == 0) {
            return ESP_LOADER_ERROR_TIMEOUT;
        }
        got += n;
    }
    return ESP_LOADER_SUCCESS;
}

static esp_loader_error_t port_change_rate(esp_loader_port_t *port, uint32_t baudrate)
{
    (void)port;
    if (!s_dev_hdl || s_dev_disconnected) {
        return ESP_LOADER_ERROR_FAIL;
    }
    if (is_jtag_bridge()) {
        /* USB-Serial/JTAG runs at USB Full-Speed regardless of line coding */
        return ESP_LOADER_SUCCESS;
    }
    cdc_acm_line_coding_t lc = {
        .dwDTERate = baudrate,
        .bCharFormat = 0,
        .bParityType = 0,
        .bDataBits = 8,
    };
    esp_err_t err = cdc_acm_host_line_coding_set(s_dev_hdl, &lc);
    return (err == ESP_OK) ? ESP_LOADER_SUCCESS : ESP_LOADER_ERROR_FAIL;
}

static void port_log_cb(esp_loader_port_t *port, esp_loader_log_level_t level,
                        const char *fmt, va_list args)
{
    (void)port;
    if (level > ESP_LOADER_LOG_LEVEL_INFO) {
        return;
    }
    char buf[160];
    vsnprintf(buf, sizeof(buf), fmt, args);
    ESP_LOGI("esf", "%s", buf);
}

static const esp_loader_port_ops_t s_usb_port_ops = {
    .init                     = port_init,
    .deinit                   = port_deinit,
    .enter_bootloader         = port_enter_bootloader,
    .reset_target             = port_reset_target,
    .start_timer              = port_start_timer,
    .remaining_time           = port_remaining_time,
    .delay_ms                 = port_delay_ms,
    .log                      = port_log_cb,
    .log_hex                  = NULL,
    .change_transmission_rate = port_change_rate,
    .write                    = port_write,
    .read                     = port_read,
};

/* ==================== USB Device Open / Close ==================== */

static void close_usb_device_if_open(void)
{
    s_loader_active = false;
    if (s_dev_hdl) {
        cdc_acm_host_close(s_dev_hdl);
        s_dev_hdl = NULL;
    }
    s_dev_disconnected = false;

    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_status.connected = false;
    s_status.chip_identified = false;
    s_status.vid = 0;
    s_status.pid = 0;
    s_status.bridge_type = USB_BRIDGE_NONE;
    s_status.bridge_name[0] = '\0';
    s_status.chip_name[0] = '\0';
    s_status.chip_rev[0] = '\0';
    s_status.mac_str[0] = '\0';
    s_status.flash_size_bytes = 0;
    s_status.state = FLASHER_STATE_IDLE;
    snprintf(s_status.status_msg, sizeof(s_status.status_msg), "Waiting for USB target...");
    xSemaphoreGive(s_lock);
    ui_notify_flasher_changed();
}

static void apply_line_coding(uint32_t baud)
{
    if (!s_dev_hdl || s_dev_disconnected) {
        return;
    }
    cdc_acm_line_coding_t lc = {
        .dwDTERate = baud,
        .bCharFormat = 0,
        .bParityType = 0,
        .bDataBits = 8,
    };
    cdc_acm_host_line_coding_set(s_dev_hdl, &lc);
}

static bool open_usb_device(uint16_t vid, uint16_t pid)
{
    if (s_dev_hdl) {
        close_usb_device_if_open();
    }

    const cdc_acm_host_device_config_t dev_cfg = {
        .connection_timeout_ms = 1500,
        .out_buffer_size       = 8192,
        .in_buffer_size        = 2048,
        .event_cb              = on_usb_dev_event,
        .data_cb               = on_usb_rx_data,
        .user_arg              = NULL,
    };

    esp_err_t err = ESP_ERR_NOT_FOUND;
    usb_bridge_type_t btype = USB_BRIDGE_NONE;
    const char *bname = "USB CDC";

    if (vid == ESPRESSIF_USB_VID) {
        err = cdc_acm_host_open(vid, pid, 0, &dev_cfg, &s_dev_hdl);
        if (err != ESP_OK) {
            err = cdc_acm_host_open(vid, pid, 1, &dev_cfg, &s_dev_hdl);
        }
        if (err != ESP_OK) {
            err = cdc_acm_host_open(vid, pid, 2, &dev_cfg, &s_dev_hdl);
        }
        btype = (pid == ESPRESSIF_JTAG_PID) ? USB_BRIDGE_ESP_JTAG : USB_BRIDGE_CDC_ACM;
        bname = (pid == ESPRESSIF_JTAG_PID) ? "ESP USB-Serial/JTAG" : "ESP Native USB-CDC";
    } else if (vid == SILICON_LABS_VID) {
        err = cp210x_vcp_open(pid, 0, &dev_cfg, &s_dev_hdl);
        if (err != ESP_OK) {
            err = cp210x_vcp_open(CP210X_PID_AUTO, 0, &dev_cfg, &s_dev_hdl);
        }
        btype = USB_BRIDGE_CP210X;
        bname = "CP210x UART Bridge";
    } else if (vid == NANJING_QINHENG_MICROE_VID) {
        if (pid == WCH_CH343_PID || pid == WCH_CH9102_PID) {
            err = cdc_acm_host_open(vid, pid, 0, &dev_cfg, &s_dev_hdl);
            btype = USB_BRIDGE_CH343_CDC;
            bname = (pid == WCH_CH9102_PID) ? "CH9102 CDC-ACM" : "CH343 CDC-ACM";
        } else {
            err = ch34x_vcp_open(pid, 0, &dev_cfg, &s_dev_hdl);
            if (err != ESP_OK) {
                err = cdc_acm_host_open(vid, pid, 0, &dev_cfg, &s_dev_hdl);
                btype = USB_BRIDGE_CH343_CDC;
                bname = "WCH CDC-ACM";
            } else {
                btype = USB_BRIDGE_CH34X;
                bname = "CH340/CH341 VCP";
            }
        }
    } else if (vid == FTDI_VID) {
        err = ftdi_vcp_open(pid, 0, &dev_cfg, &s_dev_hdl);
        if (err != ESP_OK) {
            err = ftdi_vcp_open(FTDI_PID_AUTO, 0, &dev_cfg, &s_dev_hdl);
        }
        btype = USB_BRIDGE_FTDI;
        bname = "FTDI UART Bridge";
    } else {
        err = cdc_acm_host_open(vid, pid, 0, &dev_cfg, &s_dev_hdl);
        btype = USB_BRIDGE_CDC_ACM;
        bname = "Generic USB CDC";
    }

    if (err != ESP_OK || !s_dev_hdl) {
        ESP_LOGW(TAG, "Unsupported or busy USB device 0x%04X:0x%04X (%s)", vid, pid, esp_err_to_name(err));
        ui_post_log("[USB] Failed to open 0x%04X:0x%04X (%s)", vid, pid, esp_err_to_name(err));
        return false;
    }

    s_dev_disconnected = false;
    s_loader_active = false;
    apply_line_coding(s_status.monitor_baud);
    /* Release EN/BOOT so target runs normally when attached */
    cdc_acm_host_set_control_line_state(s_dev_hdl, false, false);

    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_status.connected = true;
    s_status.chip_identified = false;
    s_status.vid = vid;
    s_status.pid = pid;
    s_status.bridge_type = btype;
    snprintf(s_status.bridge_name, sizeof(s_status.bridge_name), "%s", bname);
    s_status.chip_name[0] = '\0';
    s_status.chip_rev[0] = '\0';
    s_status.mac_str[0] = '\0';
    s_status.flash_size_bytes = 0;
    s_status.progress_pct = 0;
    s_status.state = FLASHER_STATE_CONNECTED;
    snprintf(s_status.status_msg, sizeof(s_status.status_msg), "Connected: %s (0x%04X:0x%04X)", bname, vid, pid);
    xSemaphoreGive(s_lock);

    board_hw_beep_plug();
    ui_post_log("[USB] Attached: %s (VID=0x%04X PID=0x%04X)", bname, vid, pid);
    ui_notify_flasher_changed();
    return true;
}

/* ==================== Loader Session Helpers ==================== */

static esp_loader_error_t connect_and_probe(esp_loader_t *loader, usb_loader_port_t *port, bool use_high_baud)
{
    memset(port, 0, sizeof(*port));
    port->base.ops = &s_usb_port_ops;

    apply_line_coding(115200);
    s_loader_active = true;
    xStreamBufferReset(s_rx_stream);

    esp_loader_error_t err = esp_loader_init_serial(loader, &port->base);
    if (err != ESP_LOADER_SUCCESS) {
        return err;
    }

    esp_loader_connect_args_t args = {
        .sync_timeout = 180,
        .trials = 12,
    };

    /* Try stub loader first on ALL interfaces (much faster & more reliable on ESP32-S3 USB-JTAG too),
     * automatically falling back to ROM bootloader if stub is unsupported. */
    err = esp_loader_connect_with_stub(loader, &args);
    if (err != ESP_LOADER_SUCCESS) {
        ui_post_log("[FLASH] Stub connect failed (%s), retrying ROM loader...", loader_err_str(err));
        err = esp_loader_connect(loader, &args);
    }
    if (err != ESP_LOADER_SUCCESS) {
        return err;
    }

    target_chip_t chip = esp_loader_get_target(loader);
    uint16_t rev = 0;
    bool has_rev = (esp_loader_get_chip_revision(loader, &rev) == ESP_LOADER_SUCCESS);
    uint32_t flash_sz = 0;
    esp_loader_flash_detect_size(loader, &flash_sz);
    uint8_t mac[6] = {0};
    bool has_mac = (esp_loader_read_mac(loader, mac) == ESP_LOADER_SUCCESS);

    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_status.chip_identified = true;
    snprintf(s_status.chip_name, sizeof(s_status.chip_name), "%s", chip_to_name(chip));
    if (has_rev) {
        snprintf(s_status.chip_rev, sizeof(s_status.chip_rev), "v%u.%u", rev / 100, rev % 100);
    } else {
        snprintf(s_status.chip_rev, sizeof(s_status.chip_rev), "-");
    }
    if (has_mac) {
        snprintf(s_status.mac_str, sizeof(s_status.mac_str), "%02X:%02X:%02X:%02X:%02X:%02X",
                 mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    } else {
        snprintf(s_status.mac_str, sizeof(s_status.mac_str), "N/A");
    }
    s_status.flash_size_bytes = flash_sz;
    xSemaphoreGive(s_lock);
    ui_notify_flasher_changed();

    ui_post_log("[CHIP] %s %s | Flash: %lu MB | MAC: %s",
                s_status.chip_name, s_status.chip_rev,
                (unsigned long)(flash_sz / (1024 * 1024)), s_status.mac_str);

    /* Bump baud rate on UART bridges */
    if (use_high_baud && !is_jtag_bridge() && s_status.flash_baud > 115200 && chip != ESP8266_CHIP) {
        esp_loader_error_t berr = esp_loader_change_transmission_rate(loader, s_status.flash_baud);
        if (berr == ESP_LOADER_SUCCESS) {
            ui_post_log("[FLASH] Baud switched to %lu bps", (unsigned long)s_status.flash_baud);
        } else {
            ui_post_log("[FLASH] Baud switch to %lu skipped (%s), staying at 115200",
                        (unsigned long)s_status.flash_baud, loader_err_str(berr));
            apply_line_coding(115200);
        }
    }

    return ESP_LOADER_SUCCESS;
}

static void finish_loader_and_run_target(esp_loader_t *loader, bool reset_target)
{
    if (reset_target && s_dev_hdl && !s_dev_disconnected) {
        esp_loader_reset_target(loader);
    }
    esp_loader_deinit(loader);
    s_loader_active = false;
    if (s_dev_hdl && !s_dev_disconnected) {
        apply_line_coding(s_status.monitor_baud);
        cdc_acm_host_set_control_line_state(s_dev_hdl, false, false);
    }
}

/* ==================== Worker Actions ==================== */

static void do_identify(void)
{
    if (!s_dev_hdl || s_dev_disconnected) {
        set_status_msg(FLASHER_STATE_ERROR, "No USB target connected");
        return;
    }

    set_status_msg(FLASHER_STATE_IDENTIFYING, "Syncing with target ROM bootloader...");
    esp_loader_t loader;
    usb_loader_port_t port;

    esp_loader_error_t err = connect_and_probe(&loader, &port, false);
    if (err != ESP_LOADER_SUCCESS) {
        finish_loader_and_run_target(&loader, false);
        set_status_msg(FLASHER_STATE_ERROR, "Identify failed: %s", loader_err_str(err));
        ui_post_log("[ERR] Identify failed: %s", loader_err_str(err));
        board_hw_beep_err();
        return;
    }

    finish_loader_and_run_target(&loader, true);
    set_status_msg(FLASHER_STATE_CONNECTED, "Identified: %s (%lu MB) MAC %s",
                   s_status.chip_name,
                   (unsigned long)(s_status.flash_size_bytes / (1024 * 1024)),
                   s_status.mac_str);
    board_hw_beep_ok();
}

static void do_erase(void)
{
    if (!s_dev_hdl || s_dev_disconnected) {
        set_status_msg(FLASHER_STATE_ERROR, "No USB target connected");
        return;
    }

    set_status_msg(FLASHER_STATE_ERASING, "Connecting to erase full flash...");
    esp_loader_t loader;
    usb_loader_port_t port;

    esp_loader_error_t err = connect_and_probe(&loader, &port, false);
    if (err != ESP_LOADER_SUCCESS) {
        finish_loader_and_run_target(&loader, false);
        set_status_msg(FLASHER_STATE_ERROR, "Connect failed: %s", loader_err_str(err));
        board_hw_beep_err();
        return;
    }

    int64_t t0 = esp_timer_get_time();
    set_status_msg(FLASHER_STATE_ERASING, "Erasing entire flash chip (please wait)...");
    ui_post_log("[ERASE] Erasing entire flash on %s...", s_status.chip_name);

    err = esp_loader_flash_erase(&loader);
    uint32_t elapsed = (uint32_t)((esp_timer_get_time() - t0) / 1000LL);
    finish_loader_and_run_target(&loader, true);

    if (err == ESP_LOADER_SUCCESS) {
        set_status_msg(FLASHER_STATE_SUCCESS, "Flash erased in %.1fs", elapsed / 1000.0f);
        ui_post_log("[ERASE] Done in %.1fs", elapsed / 1000.0f);
        board_hw_beep_ok();
    } else {
        set_status_msg(FLASHER_STATE_ERROR, "Erase failed: %s", loader_err_str(err));
        ui_post_log("[ERR] Erase failed: %s", loader_err_str(err));
        board_hw_beep_err();
    }
}

static void do_flash(const fw_entry_t *fw)
{
    if (!s_dev_hdl || s_dev_disconnected) {
        set_status_msg(FLASHER_STATE_ERROR, "No USB target connected");
        return;
    }
    if (!fw || fw->segment_count <= 0) {
        set_status_msg(FLASHER_STATE_ERROR, "No firmware selected");
        return;
    }

    uint32_t total_bytes = 0;
    for (int i = 0; i < fw->segment_count; i++) {
        total_bytes += (fw->segments[i].size + 3U) & ~3U;
    }
    if (total_bytes == 0) {
        set_status_msg(FLASHER_STATE_ERROR, "Selected firmware is empty");
        return;
    }

    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_status.state = FLASHER_STATE_FLASHING;
    s_status.progress_pct = 0;
    s_status.bytes_written = 0;
    s_status.bytes_total = total_bytes;
    s_status.elapsed_ms = 0;
    s_status.speed_kbps = 0;
    snprintf(s_status.status_msg, sizeof(s_status.status_msg), "Connecting to target...");
    xSemaphoreGive(s_lock);
    ui_notify_flasher_changed();

    ui_post_log("[FLASH] Start: %s (%d seg, %lu KB)",
                fw->name, fw->segment_count, (unsigned long)(total_bytes / 1024));

    esp_loader_t loader;
    usb_loader_port_t port;
    int64_t t_start = esp_timer_get_time();

    esp_loader_error_t err = connect_and_probe(&loader, &port, true);
    if (err != ESP_LOADER_SUCCESS) {
        finish_loader_and_run_target(&loader, false);
        s_auto_armed = false;
        s_last_flash_end_us = esp_timer_get_time();
        xSemaphoreTake(s_lock, portMAX_DELAY);
        s_status.fail_count++;
        xSemaphoreGive(s_lock);
        set_status_msg(FLASHER_STATE_ERROR, "Connect failed: %s", loader_err_str(err));
        ui_post_log("[ERR] Connect failed: %s", loader_err_str(err));
        board_hw_beep_err();
        return;
    }

    uint8_t *buf = heap_caps_malloc(FLASH_CHUNK_SIZE, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!buf) {
        buf = malloc(FLASH_CHUNK_SIZE);
    }
    if (!buf) {
        finish_loader_and_run_target(&loader, false);
        set_status_msg(FLASHER_STATE_ERROR, "Out of memory");
        board_hw_beep_err();
        return;
    }

    /* Prevent Auto-Flash from re-triggering on post-flash reboot USB re-enumeration */
    s_auto_armed = false;

    uint32_t written_total = 0;
    int64_t t_last_ui = 0;

    for (int s = 0; s < fw->segment_count && err == ESP_LOADER_SUCCESS; s++) {
        const fw_segment_t *seg = &fw->segments[s];
        FILE *fp = fopen(seg->path, "rb");
        if (!fp) {
            ui_post_log("[ERR] Cannot open %s", seg->path);
            err = ESP_LOADER_ERROR_FAIL;
            break;
        }

        uint32_t aligned_sz = (seg->size + 3U) & ~3U;

        /* Preload entire segment from SD/Flash into 32MB PSRAM before flashing so SDMMC I/O
         * never stalls or competes during USB bulk transfers. */
        uint8_t *seg_ram = heap_caps_malloc(aligned_sz, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (seg_ram) {
            set_status_msg(FLASHER_STATE_FLASHING, "Loading %s (%lu KB) to RAM...",
                           seg->label, (unsigned long)((seg->size + 1023) / 1024));
            size_t rd = fread(seg_ram, 1, seg->size, fp);
            fclose(fp);
            fp = NULL;
            if (rd < seg->size) {
                ui_post_log("[ERR] Short read on %s (%u/%lu)", seg->path, (unsigned)rd, (unsigned long)seg->size);
                heap_caps_free(seg_ram);
                err = ESP_LOADER_ERROR_FAIL;
                break;
            }
            if (aligned_sz > seg->size) {
                memset(seg_ram + seg->size, 0xFF, aligned_sz - seg->size);
            }
        }

        ui_post_log("[FLASH] Seg %d/%d: %s @ 0x%06lX (%lu B%s)",
                    s + 1, fw->segment_count, seg->label,
                    (unsigned long)seg->offset, (unsigned long)seg->size,
                    seg_ram ? ", RAM-cached" : "");

        set_status_msg(FLASHER_STATE_FLASHING, "Erasing 0x%lX - %s",
                       (unsigned long)seg->offset, seg->label);

        esp_loader_flash_cfg_t fcfg = {
            .offset = seg->offset,
            .image_size = aligned_sz,
            .block_size = FLASH_CHUNK_SIZE,
            .skip_verify = !s_status.verify_md5,
            .encrypt = false,
        };

        err = esp_loader_flash_start(&loader, &fcfg);
        if (err != ESP_LOADER_SUCCESS) {
            ui_post_log("[ERR] flash_start @ 0x%lX failed: %s",
                        (unsigned long)seg->offset, loader_err_str(err));
            if (seg_ram) heap_caps_free(seg_ram);
            if (fp) fclose(fp);
            break;
        }

        uint32_t seg_sent = 0;
        while (seg_sent < aligned_sz) {
            if (s_dev_disconnected) {
                ui_post_log("[ERR] USB target disconnected during flash at 0x%lX",
                            (unsigned long)(seg->offset + seg_sent));
                err = ESP_LOADER_ERROR_FAIL;
                break;
            }
            uint32_t want = aligned_sz - seg_sent;
            if (want > FLASH_CHUNK_SIZE) {
                want = FLASH_CHUNK_SIZE;
            }
            const uint8_t *chunk_ptr = NULL;
            if (seg_ram) {
                chunk_ptr = seg_ram + seg_sent;
            } else {
                size_t got = fread(buf, 1, want, fp);
                if (got < want) {
                    memset(buf + got, 0xFF, want - got);
                }
                chunk_ptr = buf;
            }

            err = esp_loader_flash_write(&loader, &fcfg, chunk_ptr, want);
            if (err != ESP_LOADER_SUCCESS) {
                ui_post_log("[ERR] flash_write failed at 0x%lX: %s",
                            (unsigned long)(seg->offset + seg_sent), loader_err_str(err));
                break;
            }

            seg_sent += want;
            written_total += want;

            int64_t now = esp_timer_get_time();
            if (now - t_last_ui > 120000 || written_total == total_bytes) {
                t_last_ui = now;
                uint32_t elapsed_ms = (uint32_t)((now - t_start) / 1000LL);
                float kbps = (elapsed_ms > 50) ? ((float)written_total / (float)elapsed_ms) : 0.0f;
                uint8_t pct = (uint8_t)((uint64_t)written_total * 100ULL / total_bytes);

                xSemaphoreTake(s_lock, portMAX_DELAY);
                s_status.bytes_written = written_total;
                s_status.progress_pct = pct;
                s_status.elapsed_ms = elapsed_ms;
                s_status.speed_kbps = kbps;
                snprintf(s_status.status_msg, sizeof(s_status.status_msg),
                         "Flashing %u%% (%.0f KB/s) - %s", pct, kbps, seg->label);
                xSemaphoreGive(s_lock);
                ui_notify_flasher_changed();
            }
        }
        if (seg_ram) heap_caps_free(seg_ram);
        if (fp) fclose(fp);

        if (err == ESP_LOADER_SUCCESS) {
            err = esp_loader_flash_finish(&loader, &fcfg);
            if (err != ESP_LOADER_SUCCESS) {
                ui_post_log("[ERR] flash_finish / MD5 verify failed: %s", loader_err_str(err));
            }
        }
    }

    free(buf);
    s_last_flash_end_us = esp_timer_get_time();
    uint32_t total_ms = (uint32_t)((s_last_flash_end_us - t_start) / 1000LL);
    float avg_kbps = (total_ms > 50) ? ((float)written_total / (float)total_ms) : 0.0f;

    finish_loader_and_run_target(&loader, (err == ESP_LOADER_SUCCESS));

    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_status.elapsed_ms = total_ms;
    s_status.speed_kbps = avg_kbps;
    if (err == ESP_LOADER_SUCCESS) {
        s_status.progress_pct = 100;
        s_status.ok_count++;
    } else {
        s_status.fail_count++;
    }
    xSemaphoreGive(s_lock);

    fw_store_append_log(fw->name, s_status.chip_name, s_status.mac_str,
                        (err == ESP_LOADER_SUCCESS), total_ms, loader_err_str(err));

    if (err == ESP_LOADER_SUCCESS) {
        set_status_msg(FLASHER_STATE_SUCCESS, "PASS! %.1fs (%.1f KB/s)%s - Target Running",
                       total_ms / 1000.0f, avg_kbps, s_status.verify_md5 ? " MD5 OK" : "");
        ui_post_log("[PASS] %s flashed to %s (%s) in %.1fs (%.1f KB/s)",
                    fw->name, s_status.chip_name, s_status.mac_str, total_ms / 1000.0f, avg_kbps);
        board_hw_beep_ok();
    } else {
        set_status_msg(FLASHER_STATE_ERROR, "FAIL: %s (%.1fs)", loader_err_str(err), total_ms / 1000.0f);
        ui_post_log("[FAIL] %s failed: %s", fw->name, loader_err_str(err));
        board_hw_beep_err();
    }
}

static void do_reset_target(void)
{
    if (!s_dev_hdl || s_dev_disconnected) {
        set_status_msg(FLASHER_STATE_ERROR, "No USB target connected");
        return;
    }
    ui_post_log("[USB] Resetting target via RTS pulse...");
    cdc_acm_host_set_control_line_state(s_dev_hdl, false, true);
    vTaskDelay(pdMS_TO_TICKS(100));
    cdc_acm_host_set_control_line_state(s_dev_hdl, false, false);
    set_status_msg(FLASHER_STATE_CONNECTED, "Target reset pulse sent");
}

static void do_vbus_cycle(void)
{
    ui_post_log("[USB] Power-cycling USB-A 5V VBUS (600ms off)...");
    close_usb_device_if_open();
    bsp_feature_enable(BSP_FEATURE_USB, false);
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_status.vbus_enabled = false;
    xSemaphoreGive(s_lock);
    ui_notify_flasher_changed();

    vTaskDelay(pdMS_TO_TICKS(600));

    bsp_feature_enable(BSP_FEATURE_USB, true);
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_status.vbus_enabled = true;
    xSemaphoreGive(s_lock);
    ui_notify_flasher_changed();
    ui_post_log("[USB] USB-A 5V VBUS restored");
}

static void usb_worker_task(void *arg)
{
    (void)arg;
    worker_cmd_t cmd;

    while (xQueueReceive(s_cmd_queue, &cmd, portMAX_DELAY) == pdTRUE) {
        switch (cmd.type) {
        case CMD_USB_ATTACH:
            /* Ignore duplicate attach events if a healthy device is already open */
            if (s_dev_hdl && !s_dev_disconnected) {
                break;
            }
            vTaskDelay(pdMS_TO_TICKS(250));
            if (open_usb_device(cmd.vid, cmd.pid)) {
                int64_t now = esp_timer_get_time();
                int64_t unplug_ms = (s_last_detach_us > 0) ? ((now - s_last_detach_us) / 1000LL) : 999999LL;
                int64_t since_flash_ms = (s_last_flash_end_us > 0) ? ((now - s_last_flash_end_us) / 1000LL) : 999999LL;

                /* Re-arm Auto-Flash ONLY after a real physical unplug (>=1.5s) and outside post-flash cooldown.
                 * Native USB chips (ESP32-S3/C3/C6) re-enumerate in <1s after reset, so this prevents loops! */
                if (!s_auto_armed && unplug_ms >= AUTO_UNPLUG_MIN_MS && since_flash_ms >= AUTO_COOLDOWN_MS) {
                    s_auto_armed = true;
                }

                bool want_auto = false;
                bool auto_enabled = false;
                xSemaphoreTake(s_lock, portMAX_DELAY);
                auto_enabled = s_status.auto_flash;
                want_auto = auto_enabled && s_has_selected_fw && s_auto_armed;
                if (want_auto) {
                    s_job_fw = s_selected_fw;
                }
                xSemaphoreGive(s_lock);

                if (want_auto) {
                    s_auto_armed = false;
                    ui_post_log("[AUTO] New target detected -> Auto-Flash in 500ms...");
                    vTaskDelay(pdMS_TO_TICKS(500));
                    if (!s_dev_disconnected && s_dev_hdl) {
                        do_flash(&s_job_fw);
                    }
                } else if (auto_enabled && !s_auto_armed) {
                    ui_post_log("[AUTO] Target rebooted after flash (unplug >1.5s for next board)");
                }
            }
            break;

        case CMD_USB_DETACH:
            s_last_detach_us = esp_timer_get_time();
            close_usb_device_if_open();
            ui_post_log("[USB] Target unplugged");
            break;

        case CMD_IDENTIFY:
            do_identify();
            break;

        case CMD_FLASH:
            do_flash(&s_job_fw);
            break;

        case CMD_ERASE:
            do_erase();
            break;

        case CMD_RESET_TARGET:
            do_reset_target();
            break;

        case CMD_VBUS_CYCLE:
            do_vbus_cycle();
            break;
        }
    }
}

/* ==================== Public API ==================== */

esp_err_t usb_flasher_init(void)
{
    s_lock = xSemaphoreCreateMutex();
    s_cmd_queue = xQueueCreate(8, sizeof(worker_cmd_t));
    s_rx_stream = xStreamBufferCreate(16384, 1);

    snprintf(s_status.status_msg, sizeof(s_status.status_msg), "Waiting for USB target...");

    /* Start Tab5 USB-A Host + enable 5V VBUS rail via PI4IOE5V6408 */
    esp_err_t err = bsp_usb_host_start(BSP_USB_HOST_POWER_MODE_USB_DEV, false);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "bsp_usb_host_start failed: %s", esp_err_to_name(err));
        return err;
    }

    const cdc_acm_host_driver_config_t cdc_cfg = {
        .driver_task_stack_size = 4096,
        .driver_task_priority   = 11,
        .xCoreID                = 0,
        .new_dev_cb             = on_new_usb_device,
    };
    err = cdc_acm_host_install(&cdc_cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "cdc_acm_host_install failed: %s", esp_err_to_name(err));
        return err;
    }

    xTaskCreate(usb_worker_task, "usb_flasher", 8192, NULL, 6, NULL);
    ESP_LOGI(TAG, "USB-A Host Flasher ready (VBUS 5V ON)");
    return ESP_OK;
}

void usb_flasher_get_status(flasher_status_t *out)
{
    if (!out || !s_lock) return;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    *out = s_status;
    xSemaphoreGive(s_lock);
}

void usb_flasher_set_vbus(bool enable)
{
    bsp_feature_enable(BSP_FEATURE_USB, enable);
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_status.vbus_enabled = enable;
    xSemaphoreGive(s_lock);
    ui_post_log("[USB] 5V VBUS %s", enable ? "ON" : "OFF");
    ui_notify_flasher_changed();
}

void usb_flasher_power_cycle_vbus(void)
{
    if (!s_cmd_queue) return;
    worker_cmd_t cmd = { .type = CMD_VBUS_CYCLE };
    xQueueSend(s_cmd_queue, &cmd, 0);
}

void usb_flasher_set_auto_flash(bool enable)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_status.auto_flash = enable;
    if (enable) {
        /* If no device is currently attached, arm immediately for the next plug-in.
         * If a device is already attached, require unplug (>1.5s) first. */
        s_auto_armed = !s_status.connected;
    }
    xSemaphoreGive(s_lock);
    ui_post_log("[CFG] Auto-Flash on plug: %s", enable ? "ON" : "OFF");
    ui_notify_flasher_changed();
}

void usb_flasher_set_auto_monitor(bool enable)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_status.auto_monitor = enable;
    xSemaphoreGive(s_lock);
    ui_notify_flasher_changed();
}

void usb_flasher_set_verify_md5(bool enable)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_status.verify_md5 = enable;
    xSemaphoreGive(s_lock);
    ui_notify_flasher_changed();
}

void usb_flasher_set_flash_baud(uint32_t baud)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_status.flash_baud = baud;
    xSemaphoreGive(s_lock);
    ui_post_log("[CFG] UART Bridge Flash Baud: %lu", (unsigned long)baud);
    ui_notify_flasher_changed();
}

void usb_flasher_set_monitor_baud(uint32_t baud)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_status.monitor_baud = baud;
    xSemaphoreGive(s_lock);
    if (!s_loader_active && s_dev_hdl && !s_dev_disconnected) {
        apply_line_coding(baud);
    }
    ui_post_log("[CFG] Serial Monitor Baud: %lu", (unsigned long)baud);
    ui_notify_flasher_changed();
}

void usb_flasher_reset_counters(void)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_status.ok_count = 0;
    s_status.fail_count = 0;
    xSemaphoreGive(s_lock);
    ui_notify_flasher_changed();
}

void usb_flasher_set_selected_firmware(const fw_entry_t *fw)
{
    if (!s_lock) return;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (fw) {
        s_selected_fw = *fw;
        s_has_selected_fw = true;
    } else {
        s_has_selected_fw = false;
    }
    xSemaphoreGive(s_lock);
}

bool usb_flasher_cmd_identify(void)
{
    if (!s_cmd_queue) return false;
    worker_cmd_t cmd = { .type = CMD_IDENTIFY };
    return xQueueSend(s_cmd_queue, &cmd, 0) == pdTRUE;
}

bool usb_flasher_cmd_flash(const fw_entry_t *fw)
{
    if (!s_cmd_queue || !fw || !s_lock) return false;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_job_fw = *fw;
    xSemaphoreGive(s_lock);
    worker_cmd_t cmd = { .type = CMD_FLASH };
    return xQueueSend(s_cmd_queue, &cmd, 0) == pdTRUE;
}

bool usb_flasher_cmd_erase(void)
{
    if (!s_cmd_queue) return false;
    worker_cmd_t cmd = { .type = CMD_ERASE };
    return xQueueSend(s_cmd_queue, &cmd, 0) == pdTRUE;
}

bool usb_flasher_cmd_reset_target(void)
{
    if (!s_cmd_queue) return false;
    worker_cmd_t cmd = { .type = CMD_RESET_TARGET };
    return xQueueSend(s_cmd_queue, &cmd, 0) == pdTRUE;
}

bool usb_flasher_serial_send(const uint8_t *data, size_t len)
{
    if (s_loader_active || !s_dev_hdl || s_dev_disconnected || !data || len == 0) {
        return false;
    }
    return cdc_acm_host_data_tx_blocking(s_dev_hdl, (uint8_t *)data, len, 300) == ESP_OK;
}
