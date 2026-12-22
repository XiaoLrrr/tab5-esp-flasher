#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define FW_MAX_ENTRIES      64
#define FW_MAX_SEGMENTS     12
#define FW_PATH_MAX         256
#define FW_NAME_MAX         96

typedef enum {
    FW_SOURCE_SDCARD = 0,
    FW_SOURCE_INTERNAL = 1,
} fw_source_t;

typedef enum {
    FW_TYPE_SINGLE_BIN = 0,
    FW_TYPE_IDF_BUNDLE = 1,
} fw_type_t;

typedef struct {
    uint32_t offset;
    uint32_t size;
    char path[FW_PATH_MAX];
    char label[48];
} fw_segment_t;

typedef struct {
    char name[FW_NAME_MAX];
    char root_path[FW_PATH_MAX];
    char chip_hint[24];
    fw_source_t source;
    fw_type_t type;
    bool is_dumped;
    uint32_t total_size;
    int segment_count;
    fw_segment_t segments[FW_MAX_SEGMENTS];
} fw_entry_t;

typedef enum {
    USB_BRIDGE_NONE = 0,
    USB_BRIDGE_ESP_JTAG,
    USB_BRIDGE_CP210X,
    USB_BRIDGE_CH34X,
    USB_BRIDGE_CH343_CDC,
    USB_BRIDGE_FTDI,
    USB_BRIDGE_CDC_ACM,
} usb_bridge_type_t;

typedef enum {
    FLASHER_STATE_IDLE = 0,
    FLASHER_STATE_CONNECTED,
    FLASHER_STATE_IDENTIFYING,
    FLASHER_STATE_FLASHING,
    FLASHER_STATE_READING,
    FLASHER_STATE_ERASING,
    FLASHER_STATE_SUCCESS,
    FLASHER_STATE_ERROR,
} flasher_state_t;

typedef struct {
    bool connected;
    bool vbus_enabled;
    bool auto_flash;
    bool auto_monitor;
    bool verify_md5;
    uint32_t flash_baud;
    uint32_t monitor_baud;
    uint16_t vid;
    uint16_t pid;
    usb_bridge_type_t bridge_type;
    char bridge_name[32];
    char chip_name[24];
    char chip_rev[16];
    char mac_str[24];
    uint32_t flash_size_bytes;
    bool chip_identified;

    flasher_state_t state;
    uint8_t progress_pct;
    uint32_t bytes_written;
    uint32_t bytes_total;
    uint32_t elapsed_ms;
    float speed_kbps;
    char status_msg[128];

    uint32_t ok_count;
    uint32_t fail_count;
} flasher_status_t;

typedef struct {
    bool sd_mounted;
    bool internal_mounted;
    uint64_t sd_total_mb;
    uint64_t sd_free_mb;
    uint64_t int_total_kb;
    uint64_t int_free_kb;
} storage_status_t;

typedef struct {
    bool running;
    bool starting;
    char ssid[32];
    char password[32];
    char ip_str[24];
    char status_msg[96];
} wifi_web_status_t;

typedef struct {
    bool valid;
    float voltage_v;
    float current_ma;      /* +mA = charging into battery, -mA = discharging */
    float avg_current_ma;  /* EWMA smoothed current for stable runtime estimate */
    float power_w;
    int percent;
    bool is_charging;
    bool is_discharging;
    bool chg_enabled;
    bool qc_enabled;
    int capacity_mah;
    int est_minutes;       /* >0: remaining runtime (discharge) or time-to-full (charge); -1: N/A */
} battery_status_t;

/* Callback hooks from backend modules to UI */
void ui_post_log(const char *fmt, ...);
void ui_post_serial_data(const char *data, size_t len);
void ui_notify_flasher_changed(void);
void ui_notify_firmware_changed(void);
void ui_notify_wifi_changed(void);

#ifdef __cplusplus
}
#endif
