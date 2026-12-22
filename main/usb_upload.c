#include "usb_upload.h"
#include "app_state.h"
#include "board_hw.h"
#include "fw_store.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/usb_serial_jtag.h"
#include "esp_log.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "esp_rom_crc.h"
#include "cJSON.h"

static const char *TAG = "usb_up";

#define MAGIC_REQ_0 'T'
#define MAGIC_REQ_1 '5'
#define MAGIC_REQ_2 'U'
#define MAGIC_REQ_3 'P'

#define CMD_PING    0x01
#define CMD_LIST    0x02
#define CMD_BEGIN   0x03
#define CMD_DATA    0x04
#define CMD_END     0x05
#define CMD_DELETE  0x06

#define MAX_PAYLOAD_LEN     8192
#define MAX_UPLOAD_BYTES    (20U * 1024U * 1024U)
#define SESSION_TIMEOUT_US  (10LL * 1000000LL)

typedef struct {
    bool active;
    uint8_t *buf;
    size_t total_size;
    size_t received_bytes;
    uint32_t expected_crc;
    char dest_dir[FW_PATH_MAX];
    char full_path[FW_PATH_MAX];
    char name[128];
    int64_t t_start_us;
    int64_t t_last_us;
} usb_stage_t;

static usb_stage_t s_stage = {0};

static inline uint32_t rd_u32_le(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static inline void wr_u32_le(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFF);
    p[1] = (uint8_t)((v >> 8) & 0xFF);
    p[2] = (uint8_t)((v >> 16) & 0xFF);
    p[3] = (uint8_t)((v >> 24) & 0xFF);
}

static void sanitize_path_part(char *s)
{
    for (char *p = s; *p; p++) {
        if (*p == '/' || *p == '\\' || (*p == '.' && *(p + 1) == '.')) {
            *p = '_';
        }
    }
}

static void stage_abort(void)
{
    if (s_stage.buf) {
        heap_caps_free(s_stage.buf);
        s_stage.buf = NULL;
    }
    if (s_stage.active) {
        s_stage.active = false;
        esp_log_level_set("*", ESP_LOG_INFO);
    }
    memset(&s_stage, 0, sizeof(s_stage));
}

static void send_resp(bool ok, uint8_t cmd, uint8_t seq, const void *payload, uint16_t len)
{
    uint8_t hdr[8];
    hdr[0] = 'T';
    hdr[1] = '5';
    hdr[2] = ok ? 'O' : 'E';
    hdr[3] = ok ? 'K' : 'R';
    hdr[4] = cmd;
    hdr[5] = seq;
    hdr[6] = (uint8_t)(len & 0xFF);
    hdr[7] = (uint8_t)((len >> 8) & 0xFF);

    uint32_t crc = esp_rom_crc32_le(0, hdr + 4, 4);
    if (len > 0 && payload) {
        crc = esp_rom_crc32_le(crc, (const uint8_t *)payload, len);
    }
    uint8_t crc_b[4];
    wr_u32_le(crc_b, crc);

    /* Write header + payload + crc reliably */
    usb_serial_jtag_write_bytes(hdr, sizeof(hdr), pdMS_TO_TICKS(500));
    if (len > 0 && payload) {
        size_t sent = 0;
        while (sent < len) {
            size_t chunk = len - sent;
            if (chunk > 512) chunk = 512;
            int w = usb_serial_jtag_write_bytes((const uint8_t *)payload + sent, chunk, pdMS_TO_TICKS(500));
            if (w <= 0) break;
            sent += (size_t)w;
        }
    }
    usb_serial_jtag_write_bytes(crc_b, sizeof(crc_b), pdMS_TO_TICKS(500));
}

static void send_err_str(uint8_t cmd, uint8_t seq, const char *msg)
{
    send_resp(false, cmd, seq, msg, (uint16_t)strlen(msg));
}

static bool read_exact(uint8_t *dst, size_t len, uint32_t timeout_ms)
{
    size_t got = 0;
    int64_t deadline = esp_timer_get_time() + (int64_t)timeout_ms * 1000LL;
    while (got < len) {
        int64_t rem_ms = (deadline - esp_timer_get_time()) / 1000LL;
        if (rem_ms <= 0) return false;
        int n = usb_serial_jtag_read_bytes(dst + got, len - got, pdMS_TO_TICKS((uint32_t)(rem_ms > 100 ? 100 : rem_ms)));
        if (n > 0) {
            got += (size_t)n;
        }
    }
    return true;
}

/* ==================== Command Handlers ==================== */

static void handle_ping(uint8_t seq)
{
    storage_status_t st;
    fw_store_get_storage_status(&st);

    cJSON *root = cJSON_CreateObject();
    cJSON_AddStringToObject(root, "device", "Tab5-ESP-Flasher");
    cJSON_AddBoolToObject(root, "sd_mounted", st.sd_mounted);
    cJSON_AddNumberToObject(root, "sd_total_mb", (double)st.sd_total_mb);
    cJSON_AddNumberToObject(root, "sd_free_mb", (double)st.sd_free_mb);
    cJSON_AddBoolToObject(root, "int_mounted", st.internal_mounted);
    cJSON_AddNumberToObject(root, "int_total_kb", (double)st.int_total_kb);
    cJSON_AddNumberToObject(root, "int_free_kb", (double)st.int_free_kb);
    cJSON_AddNumberToObject(root, "fw_count", fw_store_get_count());

    char *out = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    if (out) {
        send_resp(true, CMD_PING, seq, out, (uint16_t)strlen(out));
        free(out);
    } else {
        send_err_str(CMD_PING, seq, "OOM");
    }
}

static void handle_list(uint8_t seq)
{
    storage_status_t st;
    fw_store_get_storage_status(&st);

    cJSON *root = cJSON_CreateObject();
    cJSON_AddBoolToObject(root, "sd_mounted", st.sd_mounted);
    cJSON_AddNumberToObject(root, "sd_free_mb", (double)st.sd_free_mb);
    cJSON_AddNumberToObject(root, "sd_total_mb", (double)st.sd_total_mb);
    cJSON_AddNumberToObject(root, "int_free_kb", (double)st.int_free_kb);
    cJSON_AddNumberToObject(root, "int_total_kb", (double)st.int_total_kb);

    cJSON *arr = cJSON_AddArrayToObject(root, "items");
    int count = fw_store_get_count();
    fw_entry_t *e = malloc(sizeof(fw_entry_t));
    if (e) {
        for (int i = 0; i < count; i++) {
            if (!fw_store_get_entry(i, e)) continue;
            cJSON *o = cJSON_CreateObject();
            cJSON_AddStringToObject(o, "name", e->name);
            cJSON_AddStringToObject(o, "path", e->root_path);
            cJSON_AddStringToObject(o, "source", e->source == FW_SOURCE_SDCARD ? "SD" : "INT");
            cJSON_AddStringToObject(o, "type", e->type == FW_TYPE_IDF_BUNDLE ? "IDF-Bundle" : "Single-BIN");
            cJSON_AddBoolToObject(o, "dumped", e->is_dumped);
            cJSON_AddNumberToObject(o, "segs", e->segment_count);
            cJSON_AddNumberToObject(o, "size", e->total_size);
            cJSON_AddItemToArray(arr, o);
        }
        free(e);
    }

    char *out = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    if (out) {
        size_t len = strlen(out);
        if (len > MAX_PAYLOAD_LEN) len = MAX_PAYLOAD_LEN;
        send_resp(true, CMD_LIST, seq, out, (uint16_t)len);
        free(out);
    } else {
        send_err_str(CMD_LIST, seq, "OOM");
    }
}

static void handle_begin(uint8_t seq, const uint8_t *payload, uint16_t len)
{
    stage_abort();

    char *json_str = malloc((size_t)len + 1);
    if (!json_str) {
        send_err_str(CMD_BEGIN, seq, "OOM");
        return;
    }
    memcpy(json_str, payload, len);
    json_str[len] = '\0';

    cJSON *root = cJSON_Parse(json_str);
    free(json_str);
    if (!root) {
        send_err_str(CMD_BEGIN, seq, "Bad JSON");
        return;
    }

    const char *target = "sd";
    const char *dir = "";
    const char *name = "";
    cJSON *jt = cJSON_GetObjectItem(root, "target");
    cJSON *jd = cJSON_GetObjectItem(root, "dir");
    cJSON *jn = cJSON_GetObjectItem(root, "name");
    cJSON *js = cJSON_GetObjectItem(root, "size");
    cJSON *jc = cJSON_GetObjectItem(root, "crc32");

    if (cJSON_IsString(jt) && jt->valuestring) target = jt->valuestring;
    if (cJSON_IsString(jd) && jd->valuestring) dir = jd->valuestring;
    if (cJSON_IsString(jn) && jn->valuestring) name = jn->valuestring;

    size_t total_size = cJSON_IsNumber(js) ? (size_t)js->valuedouble : 0;
    uint32_t expected_crc = cJSON_IsNumber(jc) ? (uint32_t)jc->valuedouble : 0;

    char dir_clean[96] = {0};
    char name_clean[128] = {0};
    snprintf(dir_clean, sizeof(dir_clean), "%s", dir);
    snprintf(name_clean, sizeof(name_clean), "%s", name);
    sanitize_path_part(dir_clean);
    sanitize_path_part(name_clean);
    cJSON_Delete(root);

    if (name_clean[0] == '\0' || total_size > MAX_UPLOAD_BYTES) {
        send_err_str(CMD_BEGIN, seq, "Invalid name or size");
        return;
    }

    bool prefer_sd = (strcmp(target, "int") != 0);
    const char *base = fw_store_get_active_base(prefer_sd);
    if (!base) {
        send_err_str(CMD_BEGIN, seq, "No storage available");
        return;
    }

    if (dir_clean[0] != '\0') {
        snprintf(s_stage.dest_dir, sizeof(s_stage.dest_dir), "%s/%s", base, dir_clean);
    } else {
        snprintf(s_stage.dest_dir, sizeof(s_stage.dest_dir), "%s", base);
    }
    int pn = snprintf(s_stage.full_path, sizeof(s_stage.full_path), "%s/%s", s_stage.dest_dir, name_clean);
    if (pn <= 0 || pn >= (int)sizeof(s_stage.full_path)) {
        send_err_str(CMD_BEGIN, seq, "Path too long");
        return;
    }
    snprintf(s_stage.name, sizeof(s_stage.name), "%s", name_clean);

    size_t alloc_sz = total_size > 0 ? total_size : 1;
    s_stage.buf = heap_caps_malloc(alloc_sz, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!s_stage.buf) {
        send_err_str(CMD_BEGIN, seq, "PSRAM alloc failed");
        return;
    }

    s_stage.total_size = total_size;
    s_stage.received_bytes = 0;
    s_stage.expected_crc = expected_crc;
    s_stage.t_start_us = esp_timer_get_time();
    s_stage.t_last_us = s_stage.t_start_us;
    s_stage.active = true;

    /* Silence ESP-IDF stdout logs while binary protocol is active on USB-Serial/JTAG */
    esp_log_level_set("*", ESP_LOG_NONE);

    ui_post_log("[USB-UP] Receiving %s (%u KB)...", s_stage.name, (unsigned)((total_size + 1023) / 1024));
    send_resp(true, CMD_BEGIN, seq, "READY", 5);
}

static void handle_data(uint8_t seq, const uint8_t *payload, uint16_t len)
{
    if (!s_stage.active || !s_stage.buf || len < 4) {
        send_err_str(CMD_DATA, seq, "No active session");
        return;
    }
    uint32_t offset = rd_u32_le(payload);
    size_t dlen = (size_t)len - 4;
    if (offset + dlen > s_stage.total_size) {
        send_err_str(CMD_DATA, seq, "Offset out of range");
        return;
    }
    if (dlen > 0) {
        memcpy(s_stage.buf + offset, payload + 4, dlen);
    }
    if (offset + dlen > s_stage.received_bytes) {
        s_stage.received_bytes = offset + dlen;
    }
    s_stage.t_last_us = esp_timer_get_time();

    uint8_t ack[4];
    wr_u32_le(ack, (uint32_t)(offset + dlen));
    send_resp(true, CMD_DATA, seq, ack, 4);
}

static void handle_end(uint8_t seq)
{
    if (!s_stage.active || !s_stage.buf) {
        send_err_str(CMD_END, seq, "No active session");
        return;
    }

    uint32_t calc_crc = esp_rom_crc32_le(0, s_stage.buf, s_stage.total_size);
    if (s_stage.expected_crc != 0 && calc_crc != s_stage.expected_crc) {
        char emsg[64];
        snprintf(emsg, sizeof(emsg), "CRC mismatch got=%08lX exp=%08lX",
                 (unsigned long)calc_crc, (unsigned long)s_stage.expected_crc);
        stage_abort();
        board_hw_beep_err();
        ui_post_log("[USB-UP] %s", emsg);
        send_err_str(CMD_END, seq, emsg);
        return;
    }

    fw_store_ensure_dir(s_stage.dest_dir);
    FILE *fp = fopen(s_stage.full_path, "wb");
    if (!fp) {
        stage_abort();
        board_hw_beep_err();
        send_err_str(CMD_END, seq, "fopen failed");
        return;
    }

    bool wr_ok = true;
    size_t pos = 0;
    const size_t wr_chunk = 32768;
    while (pos < s_stage.total_size) {
        size_t n = s_stage.total_size - pos;
        if (n > wr_chunk) n = wr_chunk;
        if (fwrite(s_stage.buf + pos, 1, n, fp) != n) {
            wr_ok = false;
            break;
        }
        pos += n;
        vTaskDelay(1);
    }
    fflush(fp);
    fclose(fp);

    int64_t total_ms = (esp_timer_get_time() - s_stage.t_start_us) / 1000LL;
    char saved_path[FW_PATH_MAX];
    char saved_name[128];
    size_t saved_bytes = s_stage.total_size;
    snprintf(saved_path, sizeof(saved_path), "%s", s_stage.full_path);
    snprintf(saved_name, sizeof(saved_name), "%s", s_stage.name);

    stage_abort(); /* frees PSRAM & restores ESP_LOG level */

    if (!wr_ok) {
        unlink(saved_path);
        board_hw_beep_err();
        ui_post_log("[USB-UP] Write failed: %s", saved_name);
        send_err_str(CMD_END, seq, "Disk write failed");
        return;
    }

    fw_store_scan();
    ui_notify_firmware_changed();
    board_hw_beep_ok();
    ui_post_log("[USB-UP] Saved %s (%u KB in %.1fs)",
                saved_name, (unsigned)((saved_bytes + 1023) / 1024), (float)total_ms / 1000.0f);

    char resp[320];
    snprintf(resp, sizeof(resp), "{\"ok\":true,\"path\":\"%s\",\"bytes\":%u,\"ms\":%lld}",
             saved_path, (unsigned)saved_bytes, (long long)total_ms);
    send_resp(true, CMD_END, seq, resp, (uint16_t)strlen(resp));
}

static void handle_delete(uint8_t seq, const uint8_t *payload, uint16_t len)
{
    char path[FW_PATH_MAX] = {0};
    size_t n = len < sizeof(path) - 1 ? len : sizeof(path) - 1;
    memcpy(path, payload, n);
    path[n] = '\0';

    if (fw_store_delete_path(path)) {
        ui_post_log("[USB-UP] Deleted %s", path);
        send_resp(true, CMD_DELETE, seq, "OK", 2);
    } else {
        send_err_str(CMD_DELETE, seq, "Delete failed");
    }
}

/* ==================== Receiver Task ==================== */

static void usb_upload_task(void *arg)
{
    (void)arg;
    uint8_t *payload = heap_caps_malloc(MAX_PAYLOAD_LEN, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!payload) {
        payload = malloc(MAX_PAYLOAD_LEN);
    }
    if (!payload) {
        ESP_LOGE(TAG, "Failed to allocate USB upload buffer");
        vTaskDelete(NULL);
        return;
    }

    uint8_t magic_win[4] = {0};

    while (1) {
        if (s_stage.active && (esp_timer_get_time() - s_stage.t_last_us > SESSION_TIMEOUT_US)) {
            stage_abort();
            ui_post_log("[USB-UP] Session timed out, aborted");
        }

        uint8_t b = 0;
        int n = usb_serial_jtag_read_bytes(&b, 1, pdMS_TO_TICKS(100));
        if (n <= 0) {
            continue;
        }

        magic_win[0] = magic_win[1];
        magic_win[1] = magic_win[2];
        magic_win[2] = magic_win[3];
        magic_win[3] = b;

        if (magic_win[0] != MAGIC_REQ_0 || magic_win[1] != MAGIC_REQ_1 ||
            magic_win[2] != MAGIC_REQ_2 || magic_win[3] != MAGIC_REQ_3) {
            continue;
        }

        /* Reset window and read 4-byte frame header: [cmd, seq, len_lo, len_hi] */
        memset(magic_win, 0, sizeof(magic_win));
        uint8_t hdr[4];
        if (!read_exact(hdr, sizeof(hdr), 500)) {
            continue;
        }
        uint8_t cmd = hdr[0];
        uint8_t seq = hdr[1];
        uint16_t plen = (uint16_t)hdr[2] | ((uint16_t)hdr[3] << 8);
        if (plen > MAX_PAYLOAD_LEN) {
            send_err_str(cmd, seq, "Payload too large");
            continue;
        }

        if (plen > 0 && !read_exact(payload, plen, 2000)) {
            send_err_str(cmd, seq, "Payload read timeout");
            continue;
        }

        uint8_t crc_raw[4];
        if (!read_exact(crc_raw, 4, 500)) {
            send_err_str(cmd, seq, "CRC read timeout");
            continue;
        }

        uint32_t exp_crc = rd_u32_le(crc_raw);
        uint32_t calc_crc = esp_rom_crc32_le(0, hdr, 4);
        if (plen > 0) {
            calc_crc = esp_rom_crc32_le(calc_crc, payload, plen);
        }
        if (calc_crc != exp_crc) {
            send_err_str(cmd, seq, "Frame CRC error");
            continue;
        }

        /* Quiet stdout briefly for PING/LIST/DELETE too so response isn't interleaved */
        bool temp_mute = (!s_stage.active && cmd != CMD_BEGIN);
        if (temp_mute) {
            esp_log_level_set("*", ESP_LOG_NONE);
        }

        switch (cmd) {
        case CMD_PING:   handle_ping(seq); break;
        case CMD_LIST:   handle_list(seq); break;
        case CMD_BEGIN:  handle_begin(seq, payload, plen); break;
        case CMD_DATA:   handle_data(seq, payload, plen); break;
        case CMD_END:    handle_end(seq); break;
        case CMD_DELETE: handle_delete(seq, payload, plen); break;
        default:         send_err_str(cmd, seq, "Unknown cmd"); break;
        }

        if (temp_mute) {
            esp_log_level_set("*", ESP_LOG_INFO);
        }
    }
}

esp_err_t usb_upload_init(void)
{
    if (!usb_serial_jtag_is_driver_installed()) {
        usb_serial_jtag_driver_config_t cfg = {
            .tx_buffer_size = 8192,
            .rx_buffer_size = 16384,
        };
        esp_err_t err = usb_serial_jtag_driver_install(&cfg);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "usb_serial_jtag_driver_install failed: %s", esp_err_to_name(err));
            return err;
        }
    }

    xTaskCreate(usb_upload_task, "usb_upload", 6144, NULL, 7, NULL);
    ESP_LOGI(TAG, "USB-C direct upload service ready (T5UP protocol)");
    return ESP_OK;
}
