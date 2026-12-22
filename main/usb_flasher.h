#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "app_state.h"

#ifdef __cplusplus
extern "C" {
#endif

esp_err_t usb_flasher_init(void);

void usb_flasher_get_status(flasher_status_t *out);
void usb_flasher_set_vbus(bool enable);
void usb_flasher_power_cycle_vbus(void);
void usb_flasher_set_auto_flash(bool enable);
void usb_flasher_set_auto_monitor(bool enable);
void usb_flasher_set_verify_md5(bool enable);
void usb_flasher_set_flash_baud(uint32_t baud);
void usb_flasher_set_monitor_baud(uint32_t baud);
void usb_flasher_reset_counters(void);

/* Select firmware entry used for manual and auto-flash operations */
void usb_flasher_set_selected_firmware(const fw_entry_t *fw);

/* Special read size values for usb_flasher_cmd_read_flash() */
#define USB_READ_SIZE_FULL   0U
#define USB_READ_SIZE_SMART  0xFFFFFFFFU

/* Asynchronous commands queued to USB worker task */
bool usb_flasher_cmd_identify(void);
bool usb_flasher_cmd_flash(const fw_entry_t *fw);
bool usb_flasher_cmd_read_flash(uint32_t offset, uint32_t size, bool trim_ff);
bool usb_flasher_cmd_erase(void);
bool usb_flasher_cmd_reset_target(void);

/* Send manual serial text to connected target when in monitor mode */
bool usb_flasher_serial_send(const uint8_t *data, size_t len);

#ifdef __cplusplus
}
#endif
