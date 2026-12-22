#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"
#include "app_state.h"

#ifdef __cplusplus
extern "C" {
#endif

#define FW_SD_MOUNT_POINT       "/sdcard"
#define FW_INT_MOUNT_POINT      "/internal"
#define FW_SUBDIR_NAME          "firmware"

esp_err_t fw_store_init(void);
esp_err_t fw_store_remount_sd(void);
void fw_store_get_storage_status(storage_status_t *out);

int fw_store_scan(void);
int fw_store_get_count(void);
bool fw_store_get_entry(int index, fw_entry_t *out);

/* Update offset for single-bin firmware entry */
bool fw_store_set_single_bin_offset(int index, uint32_t offset);

/* File/folder management used by UI and Wi-Fi upload server */
const char *fw_store_get_active_base(bool prefer_sd);
bool fw_store_ensure_dir(const char *path);
bool fw_store_delete_entry(int index);
bool fw_store_delete_path(const char *path);

/* Append flashing history record to CSV */
void fw_store_append_log(const char *fw_name, const char *chip, const char *mac,
                         bool pass, uint32_t elapsed_ms, const char *detail);
const char *fw_store_get_log_path(void);

#ifdef __cplusplus
}
#endif
