#include "ui_workbench.h"
#include "app_state.h"
#include "board_hw.h"
#include "fw_store.h"
#include "usb_flasher.h"
#include "wifi_web.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdarg.h>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "bsp/m5stack_tab5.h"

static const char *TAG = "ui_wb";

LV_FONT_DECLARE(font_cjk_18);
LV_FONT_DECLARE(font_cjk_14);

/* Dark industrial palette */
#define COL_BG          lv_color_hex(0x0B1120)
#define COL_PANEL       lv_color_hex(0x131C31)
#define COL_CARD        lv_color_hex(0x1A2540)
#define COL_BORDER      lv_color_hex(0x2A3A5E)
#define COL_TEXT        lv_color_hex(0xE2E8F0)
#define COL_MUTED       lv_color_hex(0x94A3B8)
#define COL_ACCENT      lv_color_hex(0x0EA5E9)
#define COL_SUCCESS     lv_color_hex(0x22C55E)
#define COL_WARN        lv_color_hex(0xF59E0B)
#define COL_DANGER      lv_color_hex(0xEF4444)
#define COL_TERM_BG     lv_color_hex(0x070B14)

#define TERM_BUF_CAP    6144
#define LOG_BUF_CAP     4096

static lv_display_t *s_disp = NULL;
static bool s_rot_270 = false;

static SemaphoreHandle_t s_ui_mutex = NULL;
static volatile bool s_dirty_flasher = true;
static volatile bool s_dirty_firmware = true;
static volatile bool s_dirty_wifi = true;
static volatile bool s_dirty_serial = false;
static volatile bool s_dirty_log = false;

static char s_serial_buf[TERM_BUF_CAP];
static size_t s_serial_len = 0;
static char s_log_buf[LOG_BUF_CAP];
static size_t s_log_len = 0;
static bool s_monitor_paused = false;
static bool s_show_serial_tab = true;

static int s_selected_fw_idx = -1;
static fw_entry_t s_selected_fw;

/* Top bar widgets */
static lv_obj_t *s_lbl_storage = NULL;
static lv_obj_t *s_btn_wifi = NULL;
static lv_obj_t *s_lbl_wifi_btn = NULL;
static lv_obj_t *s_lbl_mute_btn = NULL;
static lv_obj_t *s_btn_chg = NULL;
static lv_obj_t *s_lbl_chg_btn = NULL;
static lv_obj_t *s_btn_bat = NULL;
static lv_obj_t *s_lbl_bat = NULL;

/* Power & Charge modal widgets */
static lv_obj_t *s_pwr_modal = NULL;
static lv_obj_t *s_lbl_pwr_volt = NULL;
static lv_obj_t *s_lbl_pwr_curr = NULL;
static lv_obj_t *s_lbl_pwr_est = NULL;
static lv_obj_t *s_sw_chg_modal = NULL;
static lv_obj_t *s_sw_qc_modal = NULL;
static lv_obj_t *s_lbl_cap_btn = NULL;

/* Left panel widgets */
static lv_obj_t *s_fw_list = NULL;
static lv_obj_t *s_lbl_fw_detail = NULL;
static lv_obj_t *s_offset_row = NULL;
static lv_obj_t *s_btn_del_fw = NULL;

/* Right panel A: target info */
static lv_obj_t *s_dot_usb = NULL;
static lv_obj_t *s_lbl_bridge = NULL;
static lv_obj_t *s_lbl_chip = NULL;
static lv_obj_t *s_lbl_mac = NULL;
static lv_obj_t *s_sw_vbus = NULL;
static lv_obj_t *s_sw_auto = NULL;
static lv_obj_t *s_sw_md5 = NULL;
static lv_obj_t *s_lbl_flash_baud = NULL;

/* Right panel B: progress & controls */
static lv_obj_t *s_lbl_status = NULL;
static lv_obj_t *s_bar_prog = NULL;
static lv_obj_t *s_lbl_prog_pct = NULL;
static lv_obj_t *s_btn_flash = NULL;
static lv_obj_t *s_btn_read = NULL;
static lv_obj_t *s_btn_ident = NULL;
static lv_obj_t *s_btn_erase = NULL;
static lv_obj_t *s_btn_reset = NULL;
static lv_obj_t *s_lbl_counts = NULL;

/* Read Flash modal widgets */
static lv_obj_t *s_read_modal = NULL;
static lv_obj_t *s_read_sz_btns[6] = {0};
static lv_obj_t *s_read_off_btns[3] = {0};
static lv_obj_t *s_sw_read_trim = NULL;
static lv_obj_t *s_lbl_read_preview = NULL;
static uint32_t  s_read_sel_size = USB_READ_SIZE_SMART; /* Default: Smart partition-table auto-size */
static uint32_t  s_read_sel_offset = 0;
static bool      s_read_trim_ff = true;

/* Right panel C: terminal */
static lv_obj_t *s_btn_tab_serial = NULL;
static lv_obj_t *s_btn_tab_log = NULL;
static lv_obj_t *s_lbl_mon_baud = NULL;
static lv_obj_t *s_lbl_pause = NULL;
static lv_obj_t *s_ta_term = NULL;

/* Wi-Fi modal widgets */
static lv_obj_t *s_wifi_modal = NULL;
static lv_obj_t *s_lbl_wifi_modal_st = NULL;
static lv_obj_t *s_lbl_wifi_toggle = NULL;

/* Confirm modal */
static lv_obj_t *s_confirm_modal = NULL;

/* ==================== Thread-Safe Backend Hooks ==================== */

static void append_ring_text(char *buf, size_t *len, size_t cap, const char *data, size_t n)
{
    if (n == 0) return;
    if (n >= cap - 1) {
        data += n - (cap - 1);
        n = cap - 1;
        *len = 0;
    }
    if (*len + n >= cap - 1) {
        size_t drop = (*len + n) - (cap - 1);
        /* Align drop to next newline if possible */
        size_t cut = drop;
        while (cut < *len && buf[cut] != '\n') {
            cut++;
        }
        if (cut < *len) cut++;
        else cut = drop;
        memmove(buf, buf + cut, *len - cut);
        *len -= cut;
    }
    memcpy(buf + *len, data, n);
    *len += n;
    buf[*len] = '\0';
}

void ui_post_log(const char *fmt, ...)
{
    char line[256];
    uint32_t ts = esp_log_timestamp();
    int off = snprintf(line, sizeof(line), "[%02lu:%02lu.%01lu] ",
                       (unsigned long)(ts / 60000U),
                       (unsigned long)((ts / 1000U) % 60U),
                       (unsigned long)((ts / 100U) % 10U));
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(line + off, sizeof(line) - (size_t)off - 2, fmt, ap);
    va_end(ap);
    if (n < 0) n = 0;
    size_t total = (size_t)off + (size_t)n;
    if (total > sizeof(line) - 2) total = sizeof(line) - 2;
    line[total++] = '\n';
    line[total] = '\0';

    if (!s_ui_mutex) return;
    xSemaphoreTake(s_ui_mutex, portMAX_DELAY);
    append_ring_text(s_log_buf, &s_log_len, LOG_BUF_CAP, line, total);
    s_dirty_log = true;
    xSemaphoreGive(s_ui_mutex);
}

void ui_post_serial_data(const char *data, size_t len)
{
    if (!s_ui_mutex || !data || len == 0 || s_monitor_paused) return;

    /* Filter raw bytes to printable ASCII / UTF-8 / LF / TAB so LVGL textarea stays clean */
    char clean[512];
    size_t out_n = 0;
    for (size_t i = 0; i < len && out_n < sizeof(clean) - 1; i++) {
        unsigned char c = (unsigned char)data[i];
        if (c == '\r') continue;
        if (c == '\n' || c == '\t' || (c >= 0x20 && c <= 0x7E) || c >= 0x80) {
            clean[out_n++] = (char)c;
        }
    }
    if (out_n == 0) return;

    xSemaphoreTake(s_ui_mutex, portMAX_DELAY);
    append_ring_text(s_serial_buf, &s_serial_len, TERM_BUF_CAP, clean, out_n);
    s_dirty_serial = true;
    xSemaphoreGive(s_ui_mutex);
}

void ui_notify_flasher_changed(void)  { s_dirty_flasher = true; }
void ui_notify_firmware_changed(void) { s_dirty_firmware = true; }
void ui_notify_wifi_changed(void)     { s_dirty_wifi = true; }

/* ==================== Helpers ==================== */

static lv_obj_t *make_card(lv_obj_t *parent, lv_coord_t w, lv_coord_t h)
{
    lv_obj_t *c = lv_obj_create(parent);
    lv_obj_set_size(c, w, h);
    lv_obj_set_style_bg_color(c, COL_PANEL, 0);
    lv_obj_set_style_bg_opa(c, LV_OPA_COVER, 0);
    lv_obj_set_style_border_color(c, COL_BORDER, 0);
    lv_obj_set_style_border_width(c, 1, 0);
    lv_obj_set_style_radius(c, 10, 0);
    lv_obj_set_style_pad_all(c, 10, 0);
    lv_obj_clear_flag(c, LV_OBJ_FLAG_SCROLLABLE);
    return c;
}

static lv_obj_t *make_btn(lv_obj_t *parent, const char *text, lv_color_t bg,
                          lv_coord_t w, lv_coord_t h, lv_event_cb_t cb, void *user_data,
                          lv_obj_t **out_lbl)
{
    lv_obj_t *b = lv_button_create(parent);
    if (w > 0 && h > 0) {
        lv_obj_set_size(b, w, h);
    } else if (h > 0) {
        lv_obj_set_height(b, h);
    }
    lv_obj_set_style_bg_color(b, bg, 0);
    lv_obj_set_style_bg_opa(b, LV_OPA_COVER, 0);
    lv_obj_set_style_radius(b, 8, 0);
    lv_obj_set_style_shadow_width(b, 0, 0);
    lv_obj_set_style_pad_hor(b, 12, 0);
    if (cb) {
        lv_obj_add_event_cb(b, cb, LV_EVENT_CLICKED, user_data);
    }
    lv_obj_t *lbl = lv_label_create(b);
    lv_label_set_text(lbl, text);
    lv_obj_set_style_text_color(lbl, lv_color_hex(0xFFFFFF), 0);
    lv_obj_center(lbl);
    if (out_lbl) *out_lbl = lbl;
    return b;
}

/* ==================== Firmware List Refresh ==================== */

static void update_selected_fw_detail(void)
{
    if (s_selected_fw_idx < 0 || !fw_store_get_entry(s_selected_fw_idx, &s_selected_fw)) {
        s_selected_fw_idx = -1;
        usb_flasher_set_selected_firmware(NULL);
        lv_label_set_text(s_lbl_fw_detail, "Select a firmware from the list above,\nor insert microSD / use Wi-Fi Upload.");
        lv_obj_add_flag(s_offset_row, LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_state(s_btn_del_fw, LV_STATE_DISABLED);
        return;
    }

    usb_flasher_set_selected_firmware(&s_selected_fw);
    lv_obj_clear_state(s_btn_del_fw, LV_STATE_DISABLED);

    char detail[384];
    int pos = 0;
    if (s_selected_fw.type == FW_TYPE_SINGLE_BIN) {
        pos = snprintf(detail, sizeof(detail), "%s\n%sSize: %lu KB  |  Offset: 0x%lX",
                       s_selected_fw.name,
                       s_selected_fw.is_dumped ? "[DUMP] " : "",
                       (unsigned long)((s_selected_fw.total_size + 1023) / 1024),
                       (unsigned long)s_selected_fw.segments[0].offset);
    } else {
        pos = snprintf(detail, sizeof(detail), "%s  (%lu KB%s%s)\n",
                       s_selected_fw.name,
                       (unsigned long)((s_selected_fw.total_size + 1023) / 1024),
                       s_selected_fw.chip_hint[0] ? ", " : "",
                       s_selected_fw.chip_hint);

        for (int i = 0; i < s_selected_fw.segment_count && pos < (int)sizeof(detail) - 48; i++) {
            pos += snprintf(detail + pos, sizeof(detail) - (size_t)pos,
                            "%s0x%lX:%s",
                            (i > 0) ? " | " : "",
                            (unsigned long)s_selected_fw.segments[i].offset,
                            s_selected_fw.segments[i].label);
        }
    }
    lv_label_set_text(s_lbl_fw_detail, detail);

    if (s_selected_fw.type == FW_TYPE_SINGLE_BIN) {
        lv_obj_clear_flag(s_offset_row, LV_OBJ_FLAG_HIDDEN);
    } else {
        lv_obj_add_flag(s_offset_row, LV_OBJ_FLAG_HIDDEN);
    }
}

static void update_fw_list_selection_styles(void)
{
    static fw_entry_t tmp;
    uint32_t cnt = lv_obj_get_child_count(s_fw_list);
    for (uint32_t i = 0; i < cnt; i++) {
        lv_obj_t *item = lv_obj_get_child(s_fw_list, (int32_t)i);
        if (!item) continue;
        bool sel = ((int)i == s_selected_fw_idx);
        bool dumped = (fw_store_get_entry((int)i, &tmp) && tmp.is_dumped);
        lv_obj_set_style_bg_color(item, sel ? lv_color_hex(0x1E3A5F) :
                                  (dumped ? lv_color_hex(0x211938) : COL_CARD), 0);
        lv_obj_set_style_border_color(item, sel ? COL_ACCENT :
                                      (dumped ? lv_color_hex(0x7C3AED) : COL_BORDER), 0);
        lv_obj_set_style_border_width(item, sel ? 2 : 1, 0);
        lv_obj_t *l_meta = lv_obj_get_child(item, 1);
        if (l_meta) {
            lv_obj_set_style_text_color(l_meta, dumped ? lv_color_hex(0xC084FC) :
                                        (sel ? lv_color_hex(0x7DD3FC) : COL_MUTED), 0);
        }
    }
}

static void on_fw_item_click(lv_event_t *e)
{
    int idx = (int)(intptr_t)lv_event_get_user_data(e);
    s_selected_fw_idx = idx;
    update_selected_fw_detail();
    /* Update highlight in-place so the firmware list NEVER resets its scroll position */
    update_fw_list_selection_styles();
}

static void rebuild_firmware_list_ui(void)
{
    storage_status_t st;
    fw_store_get_storage_status(&st);

    char stor_txt[96];
    if (st.sd_mounted) {
        snprintf(stor_txt, sizeof(stor_txt), LV_SYMBOL_SD_CARD " SD:%lluM | INT:%lluK",
                 (unsigned long long)st.sd_free_mb, (unsigned long long)st.int_free_kb);
    } else {
        snprintf(stor_txt, sizeof(stor_txt), LV_SYMBOL_SD_CARD " SD:None | INT:%lluK",
                 (unsigned long long)st.int_free_kb);
    }
    lv_label_set_text(s_lbl_storage, stor_txt);

    int32_t saved_scroll_y = lv_obj_get_scroll_y(s_fw_list);
    lv_obj_clean(s_fw_list);
    int count = fw_store_get_count();
    if (count == 0) {
        s_selected_fw_idx = -1;
        lv_obj_t *empty = lv_label_create(s_fw_list);
        lv_label_set_text(empty,
                          "No firmware found.\n\n"
                          "Put .bin or ESP-IDF folders\n"
                          "(with flasher_args.json) in:\n"
                          "  /sdcard/firmware/\n\n"
                          "Or tap [Wi-Fi Upload] above.");
        lv_obj_set_style_text_color(empty, COL_MUTED, 0);
        lv_obj_set_style_pad_all(empty, 12, 0);
        update_selected_fw_detail();
        return;
    }

    if (s_selected_fw_idx < 0 || s_selected_fw_idx >= count) {
        s_selected_fw_idx = 0;
    }

    static fw_entry_t e;
    for (int i = 0; i < count; i++) {
        if (!fw_store_get_entry(i, &e)) continue;
        bool sel = (i == s_selected_fw_idx);

        lv_obj_t *item = lv_obj_create(s_fw_list);
        lv_obj_set_size(item, LV_PCT(100), LV_SIZE_CONTENT);
        lv_obj_set_style_bg_color(item, sel ? lv_color_hex(0x1E3A5F) :
                                  (e.is_dumped ? lv_color_hex(0x211938) : COL_CARD), 0);
        lv_obj_set_style_border_color(item, sel ? COL_ACCENT :
                                      (e.is_dumped ? lv_color_hex(0x7C3AED) : COL_BORDER), 0);
        lv_obj_set_style_border_width(item, sel ? 2 : 1, 0);
        lv_obj_set_style_radius(item, 8, 0);
        lv_obj_set_style_pad_all(item, 10, 0);
        lv_obj_set_flex_flow(item, LV_FLEX_FLOW_COLUMN);
        lv_obj_set_style_pad_row(item, 4, 0);
        lv_obj_clear_flag(item, LV_OBJ_FLAG_SCROLLABLE);
        lv_obj_add_flag(item, LV_OBJ_FLAG_CLICKABLE);
        lv_obj_add_event_cb(item, on_fw_item_click, LV_EVENT_CLICKED, (void *)(intptr_t)i);

        lv_obj_t *l_name = lv_label_create(item);
        lv_label_set_text(l_name, e.name);
        lv_label_set_long_mode(l_name, LV_LABEL_LONG_DOT);
        lv_obj_set_width(l_name, LV_PCT(100));
        lv_obj_set_style_text_font(l_name, &font_cjk_18, 0);
        lv_obj_set_style_text_color(l_name, lv_color_hex(0xF8FAFC), 0);

        char meta[128];
        if (e.type == FW_TYPE_IDF_BUNDLE) {
            snprintf(meta, sizeof(meta), "[%s] IDF %d segs | %lu KB%s%s",
                     e.source == FW_SOURCE_SDCARD ? "SD" : "INT",
                     e.segment_count,
                     (unsigned long)((e.total_size + 1023) / 1024),
                     e.chip_hint[0] ? " | " : "",
                     e.chip_hint);
        } else if (e.is_dumped) {
            snprintf(meta, sizeof(meta), "[%s] [DUMP] BIN @ 0x%lX | %lu KB",
                     e.source == FW_SOURCE_SDCARD ? "SD" : "INT",
                     (unsigned long)e.segments[0].offset,
                     (unsigned long)((e.total_size + 1023) / 1024));
        } else {
            snprintf(meta, sizeof(meta), "[%s] BIN @ 0x%lX | %lu KB",
                     e.source == FW_SOURCE_SDCARD ? "SD" : "INT",
                     (unsigned long)e.segments[0].offset,
                     (unsigned long)((e.total_size + 1023) / 1024));
        }
        lv_obj_t *l_meta = lv_label_create(item);
        lv_label_set_text(l_meta, meta);
        lv_obj_set_style_text_font(l_meta, &lv_font_montserrat_14, 0);
        lv_obj_set_style_text_color(l_meta, e.is_dumped ? lv_color_hex(0xC084FC) :
                                    (sel ? lv_color_hex(0x7DD3FC) : COL_MUTED), 0);
    }

    update_selected_fw_detail();
    if (saved_scroll_y > 0) {
        lv_obj_update_layout(s_fw_list);
        lv_obj_scroll_to_y(s_fw_list, saved_scroll_y, LV_ANIM_OFF);
    }
}

/* ==================== Confirm Dialog ==================== */

static void close_confirm_modal(void)
{
    if (s_confirm_modal) {
        lv_obj_delete(s_confirm_modal);
        s_confirm_modal = NULL;
    }
}

static void on_confirm_cancel(lv_event_t *e) { (void)e; close_confirm_modal(); }

static void on_confirm_erase_ok(lv_event_t *e)
{
    (void)e;
    close_confirm_modal();
    usb_flasher_cmd_erase();
}

static void on_confirm_del_ok(lv_event_t *e)
{
    (void)e;
    close_confirm_modal();
    if (s_selected_fw_idx >= 0) {
        fw_store_delete_entry(s_selected_fw_idx);
        s_selected_fw_idx = -1;
    }
}

static void show_confirm_modal(const char *title, const char *body, lv_event_cb_t ok_cb)
{
    close_confirm_modal();

    s_confirm_modal = lv_obj_create(lv_layer_top());
    lv_obj_set_size(s_confirm_modal, LV_PCT(100), LV_PCT(100));
    lv_obj_set_style_bg_color(s_confirm_modal, lv_color_hex(0x000000), 0);
    lv_obj_set_style_bg_opa(s_confirm_modal, LV_OPA_70, 0);
    lv_obj_set_style_border_width(s_confirm_modal, 0, 0);

    lv_obj_t *box = make_card(s_confirm_modal, 460, 220);
    lv_obj_center(box);
    lv_obj_set_style_pad_all(box, 20, 0);
    lv_obj_set_flex_flow(box, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_style_pad_row(box, 14, 0);

    lv_obj_t *lt = lv_label_create(box);
    lv_label_set_text(lt, title);
    lv_obj_set_style_text_font(lt, &lv_font_montserrat_24, 0);
    lv_obj_set_style_text_color(lt, COL_WARN, 0);

    lv_obj_t *lb = lv_label_create(box);
    lv_label_set_text(lb, body);
    lv_obj_set_width(lb, LV_PCT(100));
    lv_obj_set_style_text_font(lb, &font_cjk_18, 0);
    lv_obj_set_style_text_color(lb, COL_TEXT, 0);

    lv_obj_t *row = lv_obj_create(box);
    lv_obj_set_size(row, LV_PCT(100), 52);
    lv_obj_set_style_bg_opa(row, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(row, 0, 0);
    lv_obj_set_style_pad_all(row, 0, 0);
    lv_obj_set_flex_flow(row, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(row, LV_FLEX_ALIGN_END, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_pad_column(row, 12, 0);

    make_btn(row, "Cancel", lv_color_hex(0x475569), 120, 44, on_confirm_cancel, NULL, NULL);
    make_btn(row, "Confirm", COL_DANGER, 130, 44, ok_cb, NULL, NULL);
}

/* ==================== Wi-Fi Upload Modal ==================== */

static void on_wifi_modal_close(lv_event_t *e)
{
    (void)e;
    if (s_wifi_modal) {
        lv_obj_delete(s_wifi_modal);
        s_wifi_modal = NULL;
        s_lbl_wifi_modal_st = NULL;
        s_lbl_wifi_toggle = NULL;
    }
}

static void on_wifi_toggle_btn(lv_event_t *e)
{
    (void)e;
    wifi_web_toggle_async();
}

static void open_wifi_modal(void)
{
    if (s_wifi_modal) return;

    wifi_web_status_t ws;
    wifi_web_get_status(&ws);

    s_wifi_modal = lv_obj_create(lv_layer_top());
    lv_obj_set_size(s_wifi_modal, LV_PCT(100), LV_PCT(100));
    lv_obj_set_style_bg_color(s_wifi_modal, lv_color_hex(0x000000), 0);
    lv_obj_set_style_bg_opa(s_wifi_modal, LV_OPA_70, 0);
    lv_obj_set_style_border_width(s_wifi_modal, 0, 0);

    lv_obj_t *box = make_card(s_wifi_modal, 720, 440);
    lv_obj_center(box);
    lv_obj_set_style_pad_all(box, 20, 0);
    lv_obj_set_flex_flow(box, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_style_pad_row(box, 12, 0);

    lv_obj_t *lt = lv_label_create(box);
    lv_label_set_text(lt, LV_SYMBOL_WIFI "  Direct Wi-Fi Upload (Tab5 SoftAP)");
    lv_obj_set_style_text_font(lt, &lv_font_montserrat_20, 0);
    lv_obj_set_style_text_color(lt, COL_ACCENT, 0);

    s_lbl_wifi_modal_st = lv_label_create(box);
    lv_label_set_text(s_lbl_wifi_modal_st, ws.status_msg);
    lv_obj_set_style_text_font(s_lbl_wifi_modal_st, &lv_font_montserrat_16, 0);
    lv_obj_set_style_text_color(s_lbl_wifi_modal_st, ws.running ? COL_SUCCESS : COL_WARN, 0);

    /* QR Code + Credentials Row */
    lv_obj_t *mid = lv_obj_create(box);
    lv_obj_set_size(mid, LV_PCT(100), 235);
    lv_obj_set_style_bg_color(mid, COL_CARD, 0);
    lv_obj_set_style_border_color(mid, COL_BORDER, 0);
    lv_obj_set_style_radius(mid, 10, 0);
    lv_obj_set_style_pad_all(mid, 14, 0);
    lv_obj_set_flex_flow(mid, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(mid, LV_FLEX_ALIGN_SPACE_AROUND, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_clear_flag(mid, LV_OBJ_FLAG_SCROLLABLE);

    /* QR 1: Join Wi-Fi */
    lv_obj_t *q1_box = lv_obj_create(mid);
    lv_obj_set_size(q1_box, 185, 210);
    lv_obj_set_style_bg_opa(q1_box, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(q1_box, 0, 0);
    lv_obj_set_style_pad_all(q1_box, 0, 0);
    lv_obj_set_flex_flow(q1_box, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_flex_align(q1_box, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_pad_row(q1_box, 6, 0);
    lv_obj_clear_flag(q1_box, LV_OBJ_FLAG_SCROLLABLE);

    char wifi_qr[128];
    snprintf(wifi_qr, sizeof(wifi_qr), "WIFI:T:WPA;S:%s;P:%s;;", ws.ssid, ws.password);
    lv_obj_t *qr1 = lv_qrcode_create(q1_box);
    lv_qrcode_set_size(qr1, 160);
    lv_qrcode_set_dark_color(qr1, lv_color_hex(0x0B1120));
    lv_qrcode_set_light_color(qr1, lv_color_hex(0xFFFFFF));
    lv_qrcode_update(qr1, wifi_qr, strlen(wifi_qr));
    lv_obj_set_style_border_color(qr1, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_border_width(qr1, 6, 0);
    lv_obj_t *ql1 = lv_label_create(q1_box);
    lv_label_set_text(ql1, "1. Scan to Join AP");
    lv_obj_set_style_text_color(ql1, COL_TEXT, 0);

    /* QR 2: Open Web URL */
    lv_obj_t *q2_box = lv_obj_create(mid);
    lv_obj_set_size(q2_box, 185, 210);
    lv_obj_set_style_bg_opa(q2_box, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(q2_box, 0, 0);
    lv_obj_set_style_pad_all(q2_box, 0, 0);
    lv_obj_set_flex_flow(q2_box, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_flex_align(q2_box, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_pad_row(q2_box, 6, 0);
    lv_obj_clear_flag(q2_box, LV_OBJ_FLAG_SCROLLABLE);

    char url_qr[64];
    snprintf(url_qr, sizeof(url_qr), "http://%s", ws.ip_str);
    lv_obj_t *qr2 = lv_qrcode_create(q2_box);
    lv_qrcode_set_size(qr2, 160);
    lv_qrcode_set_dark_color(qr2, lv_color_hex(0x0B1120));
    lv_qrcode_set_light_color(qr2, lv_color_hex(0xFFFFFF));
    lv_qrcode_update(qr2, url_qr, strlen(url_qr));
    lv_obj_set_style_border_color(qr2, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_border_width(qr2, 6, 0);
    lv_obj_t *ql2 = lv_label_create(q2_box);
    lv_label_set_text(ql2, "2. Open Upload Page");
    lv_obj_set_style_text_color(ql2, COL_TEXT, 0);

    /* Credentials text */
    lv_obj_t *info = lv_label_create(mid);
    char info_txt[200];
    snprintf(info_txt, sizeof(info_txt),
             "SSID:\n  %s\n\nPassword:\n  %s\n\nWeb URL:\n  http://%s",
             ws.ssid, ws.password, ws.ip_str);
    lv_label_set_text(info, info_txt);
    lv_obj_set_style_text_color(info, COL_TEXT, 0);
    lv_obj_set_style_text_font(info, &lv_font_montserrat_16, 0);

    /* Bottom buttons */
    lv_obj_t *brow = lv_obj_create(box);
    lv_obj_set_size(brow, LV_PCT(100), 54);
    lv_obj_set_style_bg_opa(brow, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(brow, 0, 0);
    lv_obj_set_style_pad_all(brow, 0, 0);
    lv_obj_set_flex_flow(brow, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(brow, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);

    make_btn(brow, ws.running ? "Stop Wi-Fi AP" : "Start Wi-Fi AP",
             ws.running ? COL_DANGER : COL_SUCCESS, 200, 46,
             on_wifi_toggle_btn, NULL, &s_lbl_wifi_toggle);
    make_btn(brow, "Close (Keep Running)", lv_color_hex(0x475569), 210, 46,
             on_wifi_modal_close, NULL, NULL);
}

/* ==================== Power & Charge Control Modal ==================== */

static void update_power_widgets(void)
{
    battery_status_t bat;
    board_hw_read_battery(&bat);

    /* Sync Top Bar CHG button */
    if (s_btn_chg && s_lbl_chg_btn) {
        lv_obj_set_style_bg_color(s_btn_chg, bat.chg_enabled ? lv_color_hex(0x15803D) : lv_color_hex(0x475569), 0);
        lv_label_set_text(s_lbl_chg_btn, bat.chg_enabled ? LV_SYMBOL_CHARGE " CHG:ON" : LV_SYMBOL_CHARGE " CHG:OFF");
    }

    /* Update Top Bar INA226 live battery + current + runtime pill */
    if (s_lbl_bat) {
        char bstr[64];
        if (!bat.valid) {
            snprintf(bstr, sizeof(bstr), LV_SYMBOL_CHARGE " USB PWR");
            lv_obj_set_style_text_color(s_lbl_bat, COL_ACCENT, 0);
        } else if (bat.is_discharging) {
            if (bat.est_minutes >= 60) {
                snprintf(bstr, sizeof(bstr), LV_SYMBOL_BATTERY_FULL " %.2fV %d%% %.0fmA %dh%02dm",
                         bat.voltage_v, bat.percent, bat.current_ma,
                         bat.est_minutes / 60, bat.est_minutes % 60);
            } else if (bat.est_minutes >= 0) {
                snprintf(bstr, sizeof(bstr), LV_SYMBOL_BATTERY_FULL " %.2fV %d%% %.0fmA %dm",
                         bat.voltage_v, bat.percent, bat.current_ma, bat.est_minutes);
            } else {
                snprintf(bstr, sizeof(bstr), LV_SYMBOL_BATTERY_FULL " %.2fV %d%% %.0fmA",
                         bat.voltage_v, bat.percent, bat.current_ma);
            }
            lv_obj_set_style_text_color(s_lbl_bat, bat.percent <= 20 ? COL_DANGER :
                                        (bat.percent <= 40 ? COL_WARN : COL_SUCCESS), 0);
        } else if (bat.is_charging) {
            if (bat.est_minutes >= 60) {
                snprintf(bstr, sizeof(bstr), LV_SYMBOL_CHARGE " %.2fV %d%% +%.0fmA ~%dh%02dm",
                         bat.voltage_v, bat.percent, bat.current_ma,
                         bat.est_minutes / 60, bat.est_minutes % 60);
            } else if (bat.est_minutes > 0) {
                snprintf(bstr, sizeof(bstr), LV_SYMBOL_CHARGE " %.2fV %d%% +%.0fmA ~%dm",
                         bat.voltage_v, bat.percent, bat.current_ma, bat.est_minutes);
            } else {
                snprintf(bstr, sizeof(bstr), LV_SYMBOL_CHARGE " %.2fV %d%% +%.0fmA CHG",
                         bat.voltage_v, bat.percent, bat.current_ma);
            }
            lv_obj_set_style_text_color(s_lbl_bat, COL_ACCENT, 0);
        } else {
            snprintf(bstr, sizeof(bstr), LV_SYMBOL_BATTERY_FULL " %.2fV %d%% 0mA",
                     bat.voltage_v, bat.percent);
            lv_obj_set_style_text_color(s_lbl_bat, COL_SUCCESS, 0);
        }
        lv_label_set_text(s_lbl_bat, bstr);
    }

    /* Update Power Modal if open */
    if (s_pwr_modal) {
        char buf[128];
        if (s_lbl_pwr_volt) {
            if (bat.valid) {
                snprintf(buf, sizeof(buf), "Voltage: %.3f V   |   SOC: %d%%   |   Power: %.2f W",
                         bat.voltage_v, bat.percent, bat.power_w);
            } else {
                snprintf(buf, sizeof(buf), "No battery detected (Running on USB-C Power)");
            }
            lv_label_set_text(s_lbl_pwr_volt, buf);
        }
        if (s_lbl_pwr_curr) {
            const char *mode_s = bat.is_charging ? "CHARGING" :
                                 (bat.is_discharging ? "DISCHARGING" : "IDLE / FULL");
            snprintf(buf, sizeof(buf), "INA226 Current: %+.0f mA  (Avg: %+.0f mA)  [%s]",
                     bat.current_ma, bat.avg_current_ma, mode_s);
            lv_label_set_text(s_lbl_pwr_curr, buf);
            lv_obj_set_style_text_color(s_lbl_pwr_curr,
                                        bat.is_charging ? COL_ACCENT :
                                        (bat.is_discharging ? COL_WARN : COL_SUCCESS), 0);
        }
        if (s_lbl_pwr_est) {
            if (!bat.valid) {
                snprintf(buf, sizeof(buf), "Estimated Runtime: External USB-C Power");
            } else if (bat.is_discharging && bat.est_minutes >= 0) {
                snprintf(buf, sizeof(buf), "Est. Remaining Runtime: %dh %02dm  (@ %.0f mA, %d mAh)",
                         bat.est_minutes / 60, bat.est_minutes % 60,
                         -bat.avg_current_ma, bat.capacity_mah);
            } else if (bat.is_charging && bat.est_minutes > 0) {
                snprintf(buf, sizeof(buf), "Est. Time to Full: ~%dh %02dm  (@ +%.0f mA, %d mAh)",
                         bat.est_minutes / 60, bat.est_minutes % 60,
                         bat.avg_current_ma, bat.capacity_mah);
            } else {
                snprintf(buf, sizeof(buf), "Battery Full / External Power (%s)",
                         bat.chg_enabled ? "Charge ON" : "Charge OFF");
            }
            lv_label_set_text(s_lbl_pwr_est, buf);
        }
        if (s_sw_chg_modal) {
            if (bat.chg_enabled) lv_obj_add_state(s_sw_chg_modal, LV_STATE_CHECKED);
            else                 lv_obj_clear_state(s_sw_chg_modal, LV_STATE_CHECKED);
        }
        if (s_sw_qc_modal) {
            if (bat.qc_enabled) lv_obj_add_state(s_sw_qc_modal, LV_STATE_CHECKED);
            else                lv_obj_clear_state(s_sw_qc_modal, LV_STATE_CHECKED);
        }
        if (s_lbl_cap_btn) {
            snprintf(buf, sizeof(buf), "Capacity: %d mAh", bat.capacity_mah);
            lv_label_set_text(s_lbl_cap_btn, buf);
        }
    }
}

static void on_pwr_modal_close(lv_event_t *e)
{
    (void)e;
    if (s_pwr_modal) {
        lv_obj_delete(s_pwr_modal);
        s_pwr_modal = NULL;
        s_lbl_pwr_volt = NULL;
        s_lbl_pwr_curr = NULL;
        s_lbl_pwr_est = NULL;
        s_sw_chg_modal = NULL;
        s_sw_qc_modal = NULL;
        s_lbl_cap_btn = NULL;
    }
}

static void on_btn_chg_top(lv_event_t *e)
{
    (void)e;
    bool next = !board_hw_get_charge_enable();
    board_hw_set_charge_enable(next);
    ui_post_log("[PWR] Tab5 Battery Charge %s", next ? "ON" : "OFF");
    update_power_widgets();
}

static void on_sw_chg_modal(lv_event_t *e)
{
    bool on = lv_obj_has_state(lv_event_get_target(e), LV_STATE_CHECKED);
    board_hw_set_charge_enable(on);
    ui_post_log("[PWR] Tab5 Battery Charge %s", on ? "ON" : "OFF");
    update_power_widgets();
}

static void on_sw_qc_modal(lv_event_t *e)
{
    bool on = lv_obj_has_state(lv_event_get_target(e), LV_STATE_CHECKED);
    board_hw_set_qc_enable(on);
    ui_post_log("[PWR] Tab5 Quick Charge (QC) %s", on ? "ON" : "OFF");
    update_power_widgets();
}

static void on_btn_cycle_cap(lv_event_t *e)
{
    (void)e;
    static const int caps[] = { 2000, 2600, 4400, 6600 };
    int cur = board_hw_get_battery_capacity_mah();
    int next = caps[0];
    for (int i = 0; i < 4; i++) {
        if (caps[i] == cur) {
            next = caps[(i + 1) % 4];
            break;
        }
    }
    board_hw_set_battery_capacity_mah(next);
    ui_post_log("[PWR] Battery capacity set to %d mAh", next);
    update_power_widgets();
}

static void open_power_modal(void)
{
    if (s_pwr_modal) return;

    s_pwr_modal = lv_obj_create(lv_layer_top());
    lv_obj_set_size(s_pwr_modal, LV_PCT(100), LV_PCT(100));
    lv_obj_set_style_bg_color(s_pwr_modal, lv_color_hex(0x000000), 0);
    lv_obj_set_style_bg_opa(s_pwr_modal, LV_OPA_70, 0);
    lv_obj_set_style_border_width(s_pwr_modal, 0, 0);

    lv_obj_t *box = make_card(s_pwr_modal, 600, 356);
    lv_obj_center(box);
    lv_obj_set_style_pad_all(box, 18, 0);
    lv_obj_set_flex_flow(box, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_style_pad_row(box, 12, 0);

    lv_obj_t *lt = lv_label_create(box);
    lv_label_set_text(lt, LV_SYMBOL_CHARGE "  Tab5 Power, INA226 & Charge Control");
    lv_obj_set_style_text_font(lt, &lv_font_montserrat_20, 0);
    lv_obj_set_style_text_color(lt, COL_ACCENT, 0);

    /* Live telemetry card */
    lv_obj_t *tcard = lv_obj_create(box);
    lv_obj_set_size(tcard, LV_PCT(100), 110);
    lv_obj_set_style_bg_color(tcard, COL_CARD, 0);
    lv_obj_set_style_border_color(tcard, COL_BORDER, 0);
    lv_obj_set_style_radius(tcard, 8, 0);
    lv_obj_set_style_pad_all(tcard, 12, 0);
    lv_obj_set_flex_flow(tcard, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_style_pad_row(tcard, 8, 0);
    lv_obj_clear_flag(tcard, LV_OBJ_FLAG_SCROLLABLE);

    s_lbl_pwr_volt = lv_label_create(tcard);
    lv_obj_set_style_text_font(s_lbl_pwr_volt, &lv_font_montserrat_16, 0);
    lv_obj_set_style_text_color(s_lbl_pwr_volt, COL_TEXT, 0);

    s_lbl_pwr_curr = lv_label_create(tcard);
    lv_obj_set_style_text_font(s_lbl_pwr_curr, &lv_font_montserrat_18, 0);
    lv_obj_set_style_text_color(s_lbl_pwr_curr, COL_WARN, 0);

    s_lbl_pwr_est = lv_label_create(tcard);
    lv_obj_set_style_text_font(s_lbl_pwr_est, &lv_font_montserrat_16, 0);
    lv_obj_set_style_text_color(s_lbl_pwr_est, COL_SUCCESS, 0);

    /* Charge controls row */
    lv_obj_t *crow = lv_obj_create(box);
    lv_obj_set_size(crow, LV_PCT(100), 52);
    lv_obj_set_style_bg_opa(crow, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(crow, 0, 0);
    lv_obj_set_style_pad_all(crow, 0, 0);
    lv_obj_set_flex_flow(crow, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(crow, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_clear_flag(crow, LV_OBJ_FLAG_SCROLLABLE);

    lv_obj_t *cg1 = lv_obj_create(crow);
    lv_obj_set_size(cg1, LV_SIZE_CONTENT, 44);
    lv_obj_set_style_bg_opa(cg1, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(cg1, 0, 0);
    lv_obj_set_style_pad_all(cg1, 0, 0);
    lv_obj_set_flex_flow(cg1, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(cg1, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_pad_column(cg1, 10, 0);
    lv_obj_clear_flag(cg1, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_t *lc1 = lv_label_create(cg1);
    lv_label_set_text(lc1, "Battery Charge");
    lv_obj_set_style_text_font(lc1, &lv_font_montserrat_16, 0);
    lv_obj_set_style_text_color(lc1, COL_TEXT, 0);
    s_sw_chg_modal = lv_switch_create(cg1);
    lv_obj_add_event_cb(s_sw_chg_modal, on_sw_chg_modal, LV_EVENT_VALUE_CHANGED, NULL);

    lv_obj_t *cg2 = lv_obj_create(crow);
    lv_obj_set_size(cg2, LV_SIZE_CONTENT, 44);
    lv_obj_set_style_bg_opa(cg2, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(cg2, 0, 0);
    lv_obj_set_style_pad_all(cg2, 0, 0);
    lv_obj_set_flex_flow(cg2, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(cg2, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_pad_column(cg2, 10, 0);
    lv_obj_clear_flag(cg2, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_t *lc2 = lv_label_create(cg2);
    lv_label_set_text(lc2, "Quick Charge (Wall Only)");
    lv_obj_set_style_text_font(lc2, &lv_font_montserrat_16, 0);
    lv_obj_set_style_text_color(lc2, COL_WARN, 0);
    s_sw_qc_modal = lv_switch_create(cg2);
    lv_obj_add_event_cb(s_sw_qc_modal, on_sw_qc_modal, LV_EVENT_VALUE_CHANGED, NULL);

    /* Bottom row: Capacity selector + Close */
    lv_obj_t *brow = lv_obj_create(box);
    lv_obj_set_size(brow, LV_PCT(100), 48);
    lv_obj_set_style_bg_opa(brow, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(brow, 0, 0);
    lv_obj_set_style_pad_all(brow, 0, 0);
    lv_obj_set_flex_flow(brow, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(brow, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_clear_flag(brow, LV_OBJ_FLAG_SCROLLABLE);

    make_btn(brow, "Capacity: 2000 mAh", lv_color_hex(0x1D4ED8), 220, 42,
             on_btn_cycle_cap, NULL, &s_lbl_cap_btn);
    make_btn(brow, "Close", lv_color_hex(0x475569), 130, 42,
             on_pwr_modal_close, NULL, NULL);

    update_power_widgets();
}

static void on_btn_bat_top(lv_event_t *e) { (void)e; open_power_modal(); }

/* ==================== Read Flash to SD Modal ==================== */

static const uint32_t s_read_sz_vals[6] = {
    USB_READ_SIZE_SMART,
    1U * 1024U * 1024U,
    2U * 1024U * 1024U,
    4U * 1024U * 1024U,
    8U * 1024U * 1024U,
    USB_READ_SIZE_FULL,
};
static const char *s_read_sz_names[6] = { "Smart", "1 MB", "2 MB", "4 MB", "8 MB", "Full" };
static const uint32_t s_read_off_vals[3] = { 0x0, 0x1000, 0x10000 };
static const char *s_read_off_names[3] = { "0x0", "0x1000", "0x10000" };

static void update_read_modal_ui(void)
{
    if (s_read_sel_size == USB_READ_SIZE_SMART) {
        s_read_sel_offset = 0;
    }
    for (int i = 0; i < 6; i++) {
        if (!s_read_sz_btns[i]) continue;
        bool active = (s_read_sel_size == s_read_sz_vals[i]);
        lv_obj_set_style_bg_color(s_read_sz_btns[i], active ? lv_color_hex(0x7C3AED) : lv_color_hex(0x334155), 0);
    }
    for (int i = 0; i < 3; i++) {
        if (!s_read_off_btns[i]) continue;
        bool active = (s_read_sel_offset == s_read_off_vals[i]);
        lv_obj_set_style_bg_color(s_read_off_btns[i], active ? lv_color_hex(0x0284C7) : lv_color_hex(0x334155), 0);
    }
    if (s_lbl_read_preview) {
        char buf[180];
        if (s_read_sel_size == USB_READ_SIZE_SMART) {
            snprintf(buf, sizeof(buf),
                     "Smart Mode: auto-reads 0x8000 partition table -> dumps exact app firmware only -> [DUMP]_<Chip>_<MAC>_<Size>_0x0.bin");
        } else {
            const char *sz_s = "Full";
            for (int i = 0; i < 6; i++) {
                if (s_read_sel_size == s_read_sz_vals[i]) {
                    sz_s = s_read_sz_names[i];
                    break;
                }
            }
            snprintf(buf, sizeof(buf),
                     "Save to SD: /sdcard/firmware/[DUMP]_<Chip>_<MAC>_%s_0x%lX.bin%s",
                     sz_s, (unsigned long)s_read_sel_offset,
                     s_read_trim_ff ? " (Trim 0xFF)" : "");
        }
        lv_label_set_text(s_lbl_read_preview, buf);
    }
}

static void close_read_modal(void)
{
    if (s_read_modal) {
        lv_obj_delete(s_read_modal);
        s_read_modal = NULL;
        memset(s_read_sz_btns, 0, sizeof(s_read_sz_btns));
        memset(s_read_off_btns, 0, sizeof(s_read_off_btns));
        s_sw_read_trim = NULL;
        s_lbl_read_preview = NULL;
    }
}

static void on_read_sz_click(lv_event_t *e)
{
    int idx = (int)(intptr_t)lv_event_get_user_data(e);
    if (idx >= 0 && idx < 6) {
        s_read_sel_size = s_read_sz_vals[idx];
        update_read_modal_ui();
    }
}

static void on_read_off_click(lv_event_t *e)
{
    int idx = (int)(intptr_t)lv_event_get_user_data(e);
    if (idx >= 0 && idx < 3) {
        s_read_sel_offset = s_read_off_vals[idx];
        update_read_modal_ui();
    }
}

static void on_read_trim_sw(lv_event_t *e)
{
    s_read_trim_ff = lv_obj_has_state(lv_event_get_target(e), LV_STATE_CHECKED);
    update_read_modal_ui();
}

static void on_read_cancel(lv_event_t *e) { (void)e; close_read_modal(); }

static void on_read_start(lv_event_t *e)
{
    (void)e;
    uint32_t off = s_read_sel_offset;
    uint32_t sz = s_read_sel_size;
    bool trim = s_read_trim_ff;
    close_read_modal();
    usb_flasher_cmd_read_flash(off, sz, trim);
}

static void open_read_modal(void)
{
    if (s_read_modal) return;

    s_read_modal = lv_obj_create(lv_layer_top());
    lv_obj_set_size(s_read_modal, LV_PCT(100), LV_PCT(100));
    lv_obj_set_style_bg_color(s_read_modal, lv_color_hex(0x000000), 0);
    lv_obj_set_style_bg_opa(s_read_modal, LV_OPA_70, 0);
    lv_obj_set_style_border_width(s_read_modal, 0, 0);

    lv_obj_t *box = make_card(s_read_modal, 620, 354);
    lv_obj_center(box);
    lv_obj_set_style_pad_all(box, 18, 0);
    lv_obj_set_flex_flow(box, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_style_pad_row(box, 12, 0);

    lv_obj_t *lt = lv_label_create(box);
    lv_label_set_text(lt, LV_SYMBOL_UPLOAD "  Read Target Firmware to SD Card  [DUMP]");
    lv_obj_set_style_text_font(lt, &lv_font_montserrat_20, 0);
    lv_obj_set_style_text_color(lt, lv_color_hex(0xC084FC), 0);

    /* Size selector row */
    lv_obj_t *lsz = lv_label_create(box);
    lv_label_set_text(lsz, "Read Mode (Smart = exact used firmware only; Full = entire chip):");
    lv_obj_set_style_text_font(lsz, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(lsz, COL_MUTED, 0);

    lv_obj_t *sz_row = lv_obj_create(box);
    lv_obj_set_size(sz_row, LV_PCT(100), 42);
    lv_obj_set_style_bg_opa(sz_row, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(sz_row, 0, 0);
    lv_obj_set_style_pad_all(sz_row, 0, 0);
    lv_obj_set_flex_flow(sz_row, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(sz_row, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_clear_flag(sz_row, LV_OBJ_FLAG_SCROLLABLE);

    for (int i = 0; i < 6; i++) {
        s_read_sz_btns[i] = make_btn(sz_row, s_read_sz_names[i], lv_color_hex(0x334155),
                                     88, 38, on_read_sz_click, (void *)(intptr_t)i, NULL);
    }

    /* Offset + Trim row */
    lv_obj_t *opt_row = lv_obj_create(box);
    lv_obj_set_size(opt_row, LV_PCT(100), 44);
    lv_obj_set_style_bg_opa(opt_row, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(opt_row, 0, 0);
    lv_obj_set_style_pad_all(opt_row, 0, 0);
    lv_obj_set_flex_flow(opt_row, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(opt_row, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_clear_flag(opt_row, LV_OBJ_FLAG_SCROLLABLE);

    lv_obj_t *off_grp = lv_obj_create(opt_row);
    lv_obj_set_size(off_grp, LV_SIZE_CONTENT, 40);
    lv_obj_set_style_bg_opa(off_grp, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(off_grp, 0, 0);
    lv_obj_set_style_pad_all(off_grp, 0, 0);
    lv_obj_set_flex_flow(off_grp, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(off_grp, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_pad_column(off_grp, 6, 0);
    lv_obj_clear_flag(off_grp, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_t *lo = lv_label_create(off_grp);
    lv_label_set_text(lo, "Offset:");
    lv_obj_set_style_text_color(lo, COL_TEXT, 0);
    for (int i = 0; i < 3; i++) {
        s_read_off_btns[i] = make_btn(off_grp, s_read_off_names[i], lv_color_hex(0x334155),
                                      0, 34, on_read_off_click, (void *)(intptr_t)i, NULL);
    }

    lv_obj_t *trim_grp = lv_obj_create(opt_row);
    lv_obj_set_size(trim_grp, LV_SIZE_CONTENT, 40);
    lv_obj_set_style_bg_opa(trim_grp, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(trim_grp, 0, 0);
    lv_obj_set_style_pad_all(trim_grp, 0, 0);
    lv_obj_set_flex_flow(trim_grp, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(trim_grp, LV_FLEX_ALIGN_END, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_pad_column(trim_grp, 8, 0);
    lv_obj_clear_flag(trim_grp, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_t *ltrim = lv_label_create(trim_grp);
    lv_label_set_text(ltrim, "Trim 0xFF Tail");
    lv_obj_set_style_text_color(ltrim, COL_TEXT, 0);
    s_sw_read_trim = lv_switch_create(trim_grp);
    if (s_read_trim_ff) lv_obj_add_state(s_sw_read_trim, LV_STATE_CHECKED);
    lv_obj_add_event_cb(s_sw_read_trim, on_read_trim_sw, LV_EVENT_VALUE_CHANGED, NULL);

    /* Destination tag preview */
    s_lbl_read_preview = lv_label_create(box);
    lv_obj_set_width(s_lbl_read_preview, LV_PCT(100));
    lv_label_set_long_mode(s_lbl_read_preview, LV_LABEL_LONG_WRAP);
    lv_obj_set_style_text_font(s_lbl_read_preview, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(s_lbl_read_preview, lv_color_hex(0x7DD3FC), 0);

    /* Action buttons */
    lv_obj_t *brow = lv_obj_create(box);
    lv_obj_set_size(brow, LV_PCT(100), 48);
    lv_obj_set_style_bg_opa(brow, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(brow, 0, 0);
    lv_obj_set_style_pad_all(brow, 0, 0);
    lv_obj_set_flex_flow(brow, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(brow, LV_FLEX_ALIGN_END, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_pad_column(brow, 12, 0);
    lv_obj_clear_flag(brow, LV_OBJ_FLAG_SCROLLABLE);

    make_btn(brow, "Cancel", lv_color_hex(0x475569), 130, 44, on_read_cancel, NULL, NULL);
    make_btn(brow, LV_SYMBOL_UPLOAD " Start Read to SD", lv_color_hex(0x7C3AED), 210, 44,
             on_read_start, NULL, NULL);

    update_read_modal_ui();
}

static void on_btn_read_fw(lv_event_t *e) { (void)e; open_read_modal(); }

/* ==================== Button Event Handlers ==================== */

static void on_btn_wifi_top(lv_event_t *e) { (void)e; open_wifi_modal(); }

static void on_btn_rotate(lv_event_t *e)
{
    (void)e;
    s_rot_270 = !s_rot_270;
    bsp_display_rotate(s_disp, s_rot_270 ? LV_DISPLAY_ROTATION_270 : LV_DISPLAY_ROTATION_90);
}

static void on_btn_mute(lv_event_t *e)
{
    (void)e;
    bool next = !board_hw_is_muted();
    board_hw_set_mute(next);
    lv_label_set_text(s_lbl_mute_btn, next ? LV_SYMBOL_MUTE " Muted" : LV_SYMBOL_VOLUME_MAX " Beep");
}

static void on_btn_refresh_fw(lv_event_t *e)
{
    (void)e;
    storage_status_t st;
    fw_store_get_storage_status(&st);
    if (!st.sd_mounted) {
        fw_store_remount_sd();
    }
    int n = fw_store_scan();
    ui_post_log("[FS] Refreshed: %d firmware item(s)", n);
    s_dirty_firmware = true;
}

static void on_btn_set_offset(lv_event_t *e)
{
    uint32_t off = (uint32_t)(uintptr_t)lv_event_get_user_data(e);
    if (s_selected_fw_idx >= 0) {
        fw_store_set_single_bin_offset(s_selected_fw_idx, off);
        ui_post_log("[FS] Offset set to 0x%lX", (unsigned long)off);
        s_dirty_firmware = true;
    }
}

static void on_btn_del_fw(lv_event_t *e)
{
    (void)e;
    if (s_selected_fw_idx < 0) return;
    char msg[160];
    snprintf(msg, sizeof(msg), "Delete \"%s\" permanently from storage?", s_selected_fw.name);
    show_confirm_modal("Delete Firmware", msg, on_confirm_del_ok);
}

static void on_sw_vbus(lv_event_t *e)
{
    bool on = lv_obj_has_state(lv_event_get_target(e), LV_STATE_CHECKED);
    usb_flasher_set_vbus(on);
}

static void on_btn_vbus_cycle(lv_event_t *e)
{
    (void)e;
    usb_flasher_power_cycle_vbus();
}

static void on_sw_auto(lv_event_t *e)
{
    bool on = lv_obj_has_state(lv_event_get_target(e), LV_STATE_CHECKED);
    usb_flasher_set_auto_flash(on);
}

static void on_sw_md5(lv_event_t *e)
{
    bool on = lv_obj_has_state(lv_event_get_target(e), LV_STATE_CHECKED);
    usb_flasher_set_verify_md5(on);
}

static void on_btn_flash_baud(lv_event_t *e)
{
    (void)e;
    flasher_status_t st;
    usb_flasher_get_status(&st);
    uint32_t next = (st.flash_baud == 115200) ? 460800 :
                    (st.flash_baud == 460800) ? 921600 :
                    (st.flash_baud == 921600) ? 1500000 : 115200;
    usb_flasher_set_flash_baud(next);
}

static void on_btn_flash(lv_event_t *e)
{
    (void)e;
    if (s_selected_fw_idx < 0 || !fw_store_get_entry(s_selected_fw_idx, &s_selected_fw)) {
        ui_post_log("[WARN] Please select a firmware first");
        board_hw_beep_err();
        return;
    }
    usb_flasher_cmd_flash(&s_selected_fw);
}

static void on_btn_identify(lv_event_t *e) { (void)e; usb_flasher_cmd_identify(); }

static void on_btn_erase(lv_event_t *e)
{
    (void)e;
    show_confirm_modal("Erase Entire Flash",
                       "This will completely erase all flash sectors on the connected ESP32 target. Continue?",
                       on_confirm_erase_ok);
}

static void on_btn_reset(lv_event_t *e) { (void)e; usb_flasher_cmd_reset_target(); }
static void on_btn_clr_counts(lv_event_t *e) { (void)e; usb_flasher_reset_counters(); }

static void refresh_terminal_tab_styles(void)
{
    lv_obj_set_style_bg_color(s_btn_tab_serial, s_show_serial_tab ? COL_ACCENT : lv_color_hex(0x24324E), 0);
    lv_obj_set_style_bg_color(s_btn_tab_log,    !s_show_serial_tab ? COL_ACCENT : lv_color_hex(0x24324E), 0);
    s_dirty_serial = true;
    s_dirty_log = true;
}

static void on_btn_tab_serial(lv_event_t *e) { (void)e; s_show_serial_tab = true;  refresh_terminal_tab_styles(); }
static void on_btn_tab_log(lv_event_t *e)    { (void)e; s_show_serial_tab = false; refresh_terminal_tab_styles(); }

static void on_btn_mon_baud(lv_event_t *e)
{
    (void)e;
    flasher_status_t st;
    usb_flasher_get_status(&st);
    uint32_t next = (st.monitor_baud == 115200) ? 460800 :
                    (st.monitor_baud == 460800) ? 74880 : 115200;
    usb_flasher_set_monitor_baud(next);
}

static void on_btn_pause(lv_event_t *e)
{
    (void)e;
    s_monitor_paused = !s_monitor_paused;
    lv_label_set_text(s_lbl_pause, s_monitor_paused ? LV_SYMBOL_PLAY " Resume" : LV_SYMBOL_PAUSE " Pause");
}

static void on_btn_clear_term(lv_event_t *e)
{
    (void)e;
    xSemaphoreTake(s_ui_mutex, portMAX_DELAY);
    if (s_show_serial_tab) {
        s_serial_len = 0;
        s_serial_buf[0] = '\0';
        s_dirty_serial = true;
    } else {
        s_log_len = 0;
        s_log_buf[0] = '\0';
        s_dirty_log = true;
    }
    xSemaphoreGive(s_ui_mutex);
}

/* ==================== Periodic UI Sync Timer (80ms) ==================== */

static void update_flasher_widgets(void)
{
    flasher_status_t st;
    usb_flasher_get_status(&st);

    lv_obj_set_style_bg_color(s_dot_usb, st.connected ? COL_SUCCESS : COL_DANGER, 0);

    char bbuf[96];
    if (st.connected) {
        snprintf(bbuf, sizeof(bbuf), "%s  (%04X:%04X)", st.bridge_name, st.vid, st.pid);
    } else {
        snprintf(bbuf, sizeof(bbuf), "No USB Target Connected (Plug into USB-A)");
    }
    lv_label_set_text(s_lbl_bridge, bbuf);

    if (st.chip_identified) {
        char cbuf[64];
        snprintf(cbuf, sizeof(cbuf), "%s %s  |  Flash: %lu MB",
                 st.chip_name, st.chip_rev, (unsigned long)(st.flash_size_bytes / (1024 * 1024)));
        lv_label_set_text(s_lbl_chip, cbuf);
        char mbuf[48];
        snprintf(mbuf, sizeof(mbuf), "MAC: %s", st.mac_str);
        lv_label_set_text(s_lbl_mac, mbuf);
    } else {
        lv_label_set_text(s_lbl_chip, st.connected ? "Chip: Click [Identify] or [Flash]" : "Chip: -");
        lv_label_set_text(s_lbl_mac, "MAC: --:--:--:--:--:--");
    }

    if (st.vbus_enabled) lv_obj_add_state(s_sw_vbus, LV_STATE_CHECKED);
    else                 lv_obj_clear_state(s_sw_vbus, LV_STATE_CHECKED);

    char fbaud[32];
    snprintf(fbaud, sizeof(fbaud), "Baud:%luk", (unsigned long)(st.flash_baud / 1000));
    lv_label_set_text(s_lbl_flash_baud, fbaud);

    char mbaud[24];
    snprintf(mbaud, sizeof(mbaud), "%lu", (unsigned long)st.monitor_baud);
    lv_label_set_text(s_lbl_mon_baud, mbaud);

    lv_label_set_text(s_lbl_status, st.status_msg);
    lv_bar_set_value(s_bar_prog, st.progress_pct, LV_ANIM_OFF);

    lv_color_t bar_col = COL_ACCENT;
    if (st.state == FLASHER_STATE_SUCCESS) bar_col = COL_SUCCESS;
    else if (st.state == FLASHER_STATE_ERROR) bar_col = COL_DANGER;
    else if (st.state == FLASHER_STATE_ERASING) bar_col = COL_WARN;
    else if (st.state == FLASHER_STATE_READING) bar_col = lv_color_hex(0xA855F7);
    lv_obj_set_style_bg_color(s_bar_prog, bar_col, LV_PART_INDICATOR);

    char ptxt[48];
    if ((st.state == FLASHER_STATE_FLASHING || st.state == FLASHER_STATE_READING) && st.speed_kbps > 0.1f) {
        snprintf(ptxt, sizeof(ptxt), "%u%%   (%.1f KB/s)", st.progress_pct, st.speed_kbps);
    } else if (st.state == FLASHER_STATE_SUCCESS) {
        snprintf(ptxt, sizeof(ptxt), "100%%  DONE (%.1fs)", st.elapsed_ms / 1000.0f);
    } else if (st.state == FLASHER_STATE_ERROR) {
        snprintf(ptxt, sizeof(ptxt), "ERROR");
    } else {
        snprintf(ptxt, sizeof(ptxt), "%u%%", st.progress_pct);
    }
    lv_label_set_text(s_lbl_prog_pct, ptxt);

    char cnt[48];
    snprintf(cnt, sizeof(cnt), "PASS: %lu  FAIL: %lu",
             (unsigned long)st.ok_count, (unsigned long)st.fail_count);
    lv_label_set_text(s_lbl_counts, cnt);

    bool busy = (st.state == FLASHER_STATE_FLASHING ||
                 st.state == FLASHER_STATE_READING ||
                 st.state == FLASHER_STATE_ERASING ||
                 st.state == FLASHER_STATE_IDENTIFYING);
    bool can_op = st.connected && !busy;

    if (can_op) {
        lv_obj_clear_state(s_btn_flash, LV_STATE_DISABLED);
        lv_obj_clear_state(s_btn_read, LV_STATE_DISABLED);
        lv_obj_clear_state(s_btn_ident, LV_STATE_DISABLED);
        lv_obj_clear_state(s_btn_erase, LV_STATE_DISABLED);
        lv_obj_clear_state(s_btn_reset, LV_STATE_DISABLED);
    } else {
        lv_obj_add_state(s_btn_flash, LV_STATE_DISABLED);
        lv_obj_add_state(s_btn_read, LV_STATE_DISABLED);
        lv_obj_add_state(s_btn_ident, LV_STATE_DISABLED);
        lv_obj_add_state(s_btn_erase, LV_STATE_DISABLED);
        lv_obj_add_state(s_btn_reset, LV_STATE_DISABLED);
    }
}

static void update_wifi_widgets(void)
{
    wifi_web_status_t ws;
    wifi_web_get_status(&ws);

    lv_obj_set_style_bg_color(s_btn_wifi, ws.running ? COL_SUCCESS :
                              (ws.starting ? COL_WARN : lv_color_hex(0x2563EB)), 0);
    lv_label_set_text(s_lbl_wifi_btn, ws.running ? LV_SYMBOL_WIFI " AP 192.168.4.1" :
                      (ws.starting ? LV_SYMBOL_WIFI " Starting..." : LV_SYMBOL_WIFI " Direct AP"));

    if (s_lbl_wifi_modal_st) {
        lv_label_set_text(s_lbl_wifi_modal_st, ws.status_msg);
        lv_obj_set_style_text_color(s_lbl_wifi_modal_st, ws.running ? COL_SUCCESS : COL_WARN, 0);
    }
    if (s_lbl_wifi_toggle) {
        lv_label_set_text(s_lbl_wifi_toggle, ws.running ? "Stop Wi-Fi AP" : "Start Wi-Fi AP");
    }
}

static void ui_poll_timer_cb(lv_timer_t *t)
{
    (void)t;
    static int s_bat_tick = 0;

    if (s_dirty_firmware) {
        s_dirty_firmware = false;
        rebuild_firmware_list_ui();
    }
    if (s_dirty_flasher) {
        s_dirty_flasher = false;
        update_flasher_widgets();
    }
    if (s_dirty_wifi) {
        s_dirty_wifi = false;
        update_wifi_widgets();
    }

    if ((s_show_serial_tab && s_dirty_serial) || (!s_show_serial_tab && s_dirty_log)) {
        xSemaphoreTake(s_ui_mutex, portMAX_DELAY);
        if (s_show_serial_tab) {
            s_dirty_serial = false;
            lv_textarea_set_text(s_ta_term, s_serial_len ? s_serial_buf : "(Waiting for target serial output...)");
        } else {
            s_dirty_log = false;
            lv_textarea_set_text(s_ta_term, s_log_len ? s_log_buf : "(No system logs yet)");
        }
        xSemaphoreGive(s_ui_mutex);
        lv_textarea_set_cursor_pos(s_ta_term, LV_TEXTAREA_CURSOR_LAST);
    }

    if (++s_bat_tick >= 12) { /* ~1.0 second live INA226 update */
        s_bat_tick = 0;
        update_power_widgets();
    }
}

/* ==================== UI Layout Construction (1280 x 720) ==================== */

void ui_workbench_init(lv_display_t *disp)
{
    s_disp = disp;
    s_ui_mutex = xSemaphoreCreateMutex();

    /* Rotate Tab5 native 720x1280 portrait panel into 1280x720 landscape */
    bsp_display_rotate(disp, LV_DISPLAY_ROTATION_90);

    lv_obj_t *scr = lv_screen_active();
    lv_obj_set_style_bg_color(scr, COL_BG, 0);
    lv_obj_set_style_bg_opa(scr, LV_OPA_COVER, 0);
    lv_obj_set_style_pad_all(scr, 0, 0);
    lv_obj_clear_flag(scr, LV_OBJ_FLAG_SCROLLABLE);

    /* ---------- 1. TOP BAR (1280 x 58) ---------- */
    lv_obj_t *top = lv_obj_create(scr);
    lv_obj_set_size(top, 1280, 58);
    lv_obj_set_pos(top, 0, 0);
    lv_obj_set_style_bg_color(top, COL_PANEL, 0);
    lv_obj_set_style_border_side(top, LV_BORDER_SIDE_BOTTOM, 0);
    lv_obj_set_style_border_color(top, COL_BORDER, 0);
    lv_obj_set_style_border_width(top, 1, 0);
    lv_obj_set_style_radius(top, 0, 0);
    lv_obj_set_style_pad_hor(top, 14, 0);
    lv_obj_set_style_pad_ver(top, 6, 0);
    lv_obj_set_flex_flow(top, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(top, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_clear_flag(top, LV_OBJ_FLAG_SCROLLABLE);

    /* Brand title */
    lv_obj_t *title = lv_label_create(top);
    lv_label_set_text(title, LV_SYMBOL_USB " Tab5 Flasher");
    lv_obj_set_style_text_font(title, &lv_font_montserrat_20, 0);
    lv_obj_set_style_text_color(title, COL_ACCENT, 0);

    /* Storage badge */
    s_lbl_storage = lv_label_create(top);
    lv_label_set_text(s_lbl_storage, LV_SYMBOL_SD_CARD " Scanning...");
    lv_obj_set_style_text_font(s_lbl_storage, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(s_lbl_storage, COL_TEXT, 0);

    /* Right top actions */
    lv_obj_t *top_r = lv_obj_create(top);
    lv_obj_set_size(top_r, LV_SIZE_CONTENT, 44);
    lv_obj_set_style_bg_opa(top_r, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(top_r, 0, 0);
    lv_obj_set_style_pad_all(top_r, 0, 0);
    lv_obj_set_flex_flow(top_r, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(top_r, LV_FLEX_ALIGN_END, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_pad_column(top_r, 8, 0);
    lv_obj_clear_flag(top_r, LV_OBJ_FLAG_SCROLLABLE);

    s_btn_wifi = make_btn(top_r, LV_SYMBOL_WIFI " Direct AP", lv_color_hex(0x2563EB),
                          0, 36, on_btn_wifi_top, NULL, &s_lbl_wifi_btn);
    make_btn(top_r, LV_SYMBOL_REFRESH " 180", lv_color_hex(0x334155),
             0, 36, on_btn_rotate, NULL, NULL);
    make_btn(top_r, LV_SYMBOL_VOLUME_MAX " Beep", lv_color_hex(0x334155),
             0, 36, on_btn_mute, NULL, &s_lbl_mute_btn);
    s_btn_chg = make_btn(top_r, LV_SYMBOL_CHARGE " CHG:ON", lv_color_hex(0x15803D),
                         0, 36, on_btn_chg_top, NULL, &s_lbl_chg_btn);
    s_btn_bat = make_btn(top_r, LV_SYMBOL_CHARGE " PWR", COL_CARD,
                         0, 36, on_btn_bat_top, NULL, &s_lbl_bat);
    lv_obj_set_style_border_color(s_btn_bat, COL_BORDER, 0);
    lv_obj_set_style_border_width(s_btn_bat, 1, 0);
    lv_obj_set_style_text_font(s_lbl_bat, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(s_lbl_bat, COL_SUCCESS, 0);

    /* ---------- 2. LEFT PANEL: FIRMWARE LIBRARY (420 x 642) ---------- */
    lv_obj_t *left = make_card(scr, 420, 642);
    lv_obj_set_pos(left, 12, 68);
    lv_obj_set_flex_flow(left, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_style_pad_row(left, 8, 0);

    lv_obj_t *l_hdr = lv_obj_create(left);
    lv_obj_set_size(l_hdr, LV_PCT(100), 40);
    lv_obj_set_style_bg_opa(l_hdr, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(l_hdr, 0, 0);
    lv_obj_set_style_pad_all(l_hdr, 0, 0);
    lv_obj_set_flex_flow(l_hdr, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(l_hdr, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_clear_flag(l_hdr, LV_OBJ_FLAG_SCROLLABLE);

    lv_obj_t *l_title = lv_label_create(l_hdr);
    lv_label_set_text(l_title, "FIRMWARE LIBRARY");
    lv_obj_set_style_text_font(l_title, &lv_font_montserrat_16, 0);
    lv_obj_set_style_text_color(l_title, COL_MUTED, 0);

    make_btn(l_hdr, LV_SYMBOL_REFRESH " Refresh", lv_color_hex(0x1D4ED8), 0, 36,
             on_btn_refresh_fw, NULL, NULL);

    /* Scrollable list */
    s_fw_list = lv_obj_create(left);
    lv_obj_set_width(s_fw_list, LV_PCT(100));
    lv_obj_set_flex_grow(s_fw_list, 1);
    lv_obj_set_style_bg_color(s_fw_list, COL_TERM_BG, 0);
    lv_obj_set_style_border_color(s_fw_list, COL_BORDER, 0);
    lv_obj_set_style_border_width(s_fw_list, 1, 0);
    lv_obj_set_style_radius(s_fw_list, 8, 0);
    lv_obj_set_style_pad_all(s_fw_list, 8, 0);
    lv_obj_set_flex_flow(s_fw_list, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_style_pad_row(s_fw_list, 8, 0);

    /* Selected firmware detail + offset selector (compact 114px card, 14px CJK font, scrollable text) */
    lv_obj_t *det_box = lv_obj_create(left);
    lv_obj_set_size(det_box, LV_PCT(100), 114);
    lv_obj_set_style_bg_color(det_box, COL_CARD, 0);
    lv_obj_set_style_border_color(det_box, COL_BORDER, 0);
    lv_obj_set_style_radius(det_box, 8, 0);
    lv_obj_set_style_pad_hor(det_box, 8, 0);
    lv_obj_set_style_pad_ver(det_box, 6, 0);
    lv_obj_set_flex_flow(det_box, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_style_pad_row(det_box, 4, 0);
    lv_obj_clear_flag(det_box, LV_OBJ_FLAG_SCROLLABLE);

    lv_obj_t *det_scroll = lv_obj_create(det_box);
    lv_obj_set_width(det_scroll, LV_PCT(100));
    lv_obj_set_flex_grow(det_scroll, 1);
    lv_obj_set_style_bg_opa(det_scroll, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(det_scroll, 0, 0);
    lv_obj_set_style_pad_all(det_scroll, 0, 0);

    s_lbl_fw_detail = lv_label_create(det_scroll);
    lv_obj_set_width(s_lbl_fw_detail, LV_PCT(100));
    lv_label_set_long_mode(s_lbl_fw_detail, LV_LABEL_LONG_WRAP);
    lv_obj_set_style_text_font(s_lbl_fw_detail, &font_cjk_14, 0);
    lv_obj_set_style_text_line_space(s_lbl_fw_detail, -2, 0);
    lv_obj_set_style_text_color(s_lbl_fw_detail, COL_TEXT, 0);
    lv_label_set_text(s_lbl_fw_detail, "No firmware selected");

    lv_obj_t *det_act = lv_obj_create(det_box);
    lv_obj_set_size(det_act, LV_PCT(100), 34);
    lv_obj_set_style_bg_opa(det_act, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(det_act, 0, 0);
    lv_obj_set_style_pad_all(det_act, 0, 0);
    lv_obj_set_flex_flow(det_act, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(det_act, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_clear_flag(det_act, LV_OBJ_FLAG_SCROLLABLE);

    s_offset_row = lv_obj_create(det_act);
    lv_obj_set_size(s_offset_row, LV_SIZE_CONTENT, 32);
    lv_obj_set_style_bg_opa(s_offset_row, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(s_offset_row, 0, 0);
    lv_obj_set_style_pad_all(s_offset_row, 0, 0);
    lv_obj_set_flex_flow(s_offset_row, LV_FLEX_FLOW_ROW);
    lv_obj_set_style_pad_column(s_offset_row, 6, 0);
    lv_obj_clear_flag(s_offset_row, LV_OBJ_FLAG_SCROLLABLE);

    make_btn(s_offset_row, "0x0",     lv_color_hex(0x334155), 0, 30, on_btn_set_offset, (void *)0x0, NULL);
    make_btn(s_offset_row, "0x1000",  lv_color_hex(0x334155), 0, 30, on_btn_set_offset, (void *)0x1000, NULL);
    make_btn(s_offset_row, "0x10000", lv_color_hex(0x334155), 0, 30, on_btn_set_offset, (void *)0x10000, NULL);

    s_btn_del_fw = make_btn(det_act, LV_SYMBOL_TRASH, COL_DANGER, 42, 30, on_btn_del_fw, NULL, NULL);

    /* ---------- 3. RIGHT WORKBENCH (824 x 642) ---------- */
    /* 3A. Target Device Card (824 x 126) */
    lv_obj_t *card_dev = make_card(scr, 824, 126);
    lv_obj_set_pos(card_dev, 444, 68);
    lv_obj_set_style_pad_ver(card_dev, 8, 0);
    lv_obj_set_flex_flow(card_dev, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_style_pad_row(card_dev, 6, 0);

    lv_obj_t *dev_top = lv_obj_create(card_dev);
    lv_obj_set_size(dev_top, LV_PCT(100), 56);
    lv_obj_set_style_bg_color(dev_top, COL_CARD, 0);
    lv_obj_set_style_border_color(dev_top, COL_BORDER, 0);
    lv_obj_set_style_radius(dev_top, 8, 0);
    lv_obj_set_style_pad_hor(dev_top, 12, 0);
    lv_obj_set_style_pad_ver(dev_top, 6, 0);
    lv_obj_set_flex_flow(dev_top, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(dev_top, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_clear_flag(dev_top, LV_OBJ_FLAG_SCROLLABLE);

    lv_obj_t *dev_l = lv_obj_create(dev_top);
    lv_obj_set_size(dev_l, 450, LV_SIZE_CONTENT);
    lv_obj_set_style_bg_opa(dev_l, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(dev_l, 0, 0);
    lv_obj_set_style_pad_all(dev_l, 0, 0);
    lv_obj_set_flex_flow(dev_l, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(dev_l, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_pad_column(dev_l, 12, 0);
    lv_obj_clear_flag(dev_l, LV_OBJ_FLAG_SCROLLABLE);

    s_dot_usb = lv_obj_create(dev_l);
    lv_obj_set_size(s_dot_usb, 16, 16);
    lv_obj_set_style_radius(s_dot_usb, LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_bg_color(s_dot_usb, COL_DANGER, 0);
    lv_obj_set_style_border_width(s_dot_usb, 0, 0);

    lv_obj_t *dev_l_txt = lv_obj_create(dev_l);
    lv_obj_set_size(dev_l_txt, 410, LV_SIZE_CONTENT);
    lv_obj_set_style_bg_opa(dev_l_txt, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(dev_l_txt, 0, 0);
    lv_obj_set_style_pad_all(dev_l_txt, 0, 0);
    lv_obj_set_flex_flow(dev_l_txt, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_style_pad_row(dev_l_txt, 2, 0);
    lv_obj_clear_flag(dev_l_txt, LV_OBJ_FLAG_SCROLLABLE);

    s_lbl_bridge = lv_label_create(dev_l_txt);
    lv_label_set_text(s_lbl_bridge, "Waiting for USB target...");
    lv_obj_set_style_text_font(s_lbl_bridge, &lv_font_montserrat_18, 0);
    lv_obj_set_style_text_color(s_lbl_bridge, lv_color_hex(0xF8FAFC), 0);

    s_lbl_chip = lv_label_create(dev_l_txt);
    lv_label_set_text(s_lbl_chip, "Chip: -");
    lv_obj_set_style_text_font(s_lbl_chip, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(s_lbl_chip, lv_color_hex(0x7DD3FC), 0);

    s_lbl_mac = lv_label_create(dev_top);
    lv_label_set_text(s_lbl_mac, "MAC: --:--:--:--:--:--");
    lv_obj_set_style_text_font(s_lbl_mac, &lv_font_montserrat_16, 0);
    lv_obj_set_style_text_color(s_lbl_mac, COL_TEXT, 0);

    /* Control switches row */
    lv_obj_t *dev_bot = lv_obj_create(card_dev);
    lv_obj_set_size(dev_bot, LV_PCT(100), 44);
    lv_obj_set_style_bg_opa(dev_bot, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(dev_bot, 0, 0);
    lv_obj_set_style_pad_all(dev_bot, 0, 0);
    lv_obj_set_flex_flow(dev_bot, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(dev_bot, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_clear_flag(dev_bot, LV_OBJ_FLAG_SCROLLABLE);

    /* VBUS 5V Switch */
    lv_obj_t *g1 = lv_obj_create(dev_bot);
    lv_obj_set_size(g1, LV_SIZE_CONTENT, 38);
    lv_obj_set_style_bg_opa(g1, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(g1, 0, 0);
    lv_obj_set_style_pad_all(g1, 0, 0);
    lv_obj_set_flex_flow(g1, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(g1, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_pad_column(g1, 8, 0);
    lv_obj_clear_flag(g1, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_t *lv_v = lv_label_create(g1);
    lv_label_set_text(lv_v, "VBUS 5V");
    lv_obj_set_style_text_color(lv_v, COL_TEXT, 0);
    s_sw_vbus = lv_switch_create(g1);
    lv_obj_add_state(s_sw_vbus, LV_STATE_CHECKED);
    lv_obj_add_event_cb(s_sw_vbus, on_sw_vbus, LV_EVENT_VALUE_CHANGED, NULL);
    make_btn(g1, LV_SYMBOL_POWER " Cycle", lv_color_hex(0x334155), 0, 34, on_btn_vbus_cycle, NULL, NULL);

    /* Auto-Flash Switch */
    lv_obj_t *g2 = lv_obj_create(dev_bot);
    lv_obj_set_size(g2, LV_SIZE_CONTENT, 38);
    lv_obj_set_style_bg_opa(g2, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(g2, 0, 0);
    lv_obj_set_style_pad_all(g2, 0, 0);
    lv_obj_set_flex_flow(g2, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(g2, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_pad_column(g2, 8, 0);
    lv_obj_clear_flag(g2, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_t *lv_a = lv_label_create(g2);
    lv_label_set_text(lv_a, "Auto-Flash");
    lv_obj_set_style_text_color(lv_a, COL_WARN, 0);
    s_sw_auto = lv_switch_create(g2);
    lv_obj_add_event_cb(s_sw_auto, on_sw_auto, LV_EVENT_VALUE_CHANGED, NULL);

    /* MD5 Verify Switch */
    lv_obj_t *g3 = lv_obj_create(dev_bot);
    lv_obj_set_size(g3, LV_SIZE_CONTENT, 38);
    lv_obj_set_style_bg_opa(g3, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(g3, 0, 0);
    lv_obj_set_style_pad_all(g3, 0, 0);
    lv_obj_set_flex_flow(g3, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(g3, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_pad_column(g3, 8, 0);
    lv_obj_clear_flag(g3, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_t *lv_m = lv_label_create(g3);
    lv_label_set_text(lv_m, "MD5");
    lv_obj_set_style_text_color(lv_m, COL_TEXT, 0);
    s_sw_md5 = lv_switch_create(g3);
    lv_obj_add_state(s_sw_md5, LV_STATE_CHECKED);
    lv_obj_add_event_cb(s_sw_md5, on_sw_md5, LV_EVENT_VALUE_CHANGED, NULL);

    /* Flash Baud selector */
    make_btn(dev_bot, "Baud:921k", lv_color_hex(0x334155), 116, 36,
             on_btn_flash_baud, NULL, &s_lbl_flash_baud);

    /* 3B. Progress & Action Controls Card (compact 824 x 134 to leave big room for log) */
    lv_obj_t *card_act = make_card(scr, 824, 134);
    lv_obj_set_pos(card_act, 444, 202);
    lv_obj_set_style_pad_ver(card_act, 8, 0);
    lv_obj_set_flex_flow(card_act, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_style_pad_row(card_act, 6, 0);

    lv_obj_t *st_row = lv_obj_create(card_act);
    lv_obj_set_size(st_row, LV_PCT(100), 30);
    lv_obj_set_style_bg_opa(st_row, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(st_row, 0, 0);
    lv_obj_set_style_pad_all(st_row, 0, 0);
    lv_obj_set_flex_flow(st_row, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(st_row, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_pad_column(st_row, 8, 0);
    lv_obj_clear_flag(st_row, LV_OBJ_FLAG_SCROLLABLE);

    /* Explicit single-line size (556 x 27) + LONG_DOT prevents wrapping and never pushes PASS/FAIL/Clr */
    s_lbl_status = lv_label_create(st_row);
    lv_obj_set_size(s_lbl_status, 556, 27);
    lv_label_set_text(s_lbl_status, "Waiting for USB target...");
    lv_label_set_long_mode(s_lbl_status, LV_LABEL_LONG_DOT);
    lv_obj_set_style_text_font(s_lbl_status, &font_cjk_18, 0);
    lv_obj_set_style_text_color(s_lbl_status, COL_TEXT, 0);

    lv_obj_t *cnt_wrap = lv_obj_create(st_row);
    lv_obj_set_size(cnt_wrap, 236, 30);
    lv_obj_set_style_bg_opa(cnt_wrap, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(cnt_wrap, 0, 0);
    lv_obj_set_style_pad_all(cnt_wrap, 0, 0);
    lv_obj_set_flex_flow(cnt_wrap, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(cnt_wrap, LV_FLEX_ALIGN_END, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_pad_column(cnt_wrap, 8, 0);
    lv_obj_clear_flag(cnt_wrap, LV_OBJ_FLAG_SCROLLABLE);

    s_lbl_counts = lv_label_create(cnt_wrap);
    lv_label_set_text(s_lbl_counts, "PASS: 0  FAIL: 0");
    lv_obj_set_style_text_font(s_lbl_counts, &lv_font_montserrat_16, 0);
    lv_obj_set_style_text_color(s_lbl_counts, COL_SUCCESS, 0);
    lv_obj_t *btn_clr_cnt = make_btn(cnt_wrap, "Clr", lv_color_hex(0x334155), 58, 28, on_btn_clr_counts, NULL, NULL);
    lv_obj_set_style_pad_hor(btn_clr_cnt, 6, 0);

    /* Sleek Progress Bar */
    s_bar_prog = lv_bar_create(card_act);
    lv_obj_set_size(s_bar_prog, LV_PCT(100), 28);
    lv_bar_set_range(s_bar_prog, 0, 100);
    lv_bar_set_value(s_bar_prog, 0, LV_ANIM_OFF);
    lv_obj_set_style_bg_color(s_bar_prog, COL_TERM_BG, LV_PART_MAIN);
    lv_obj_set_style_bg_color(s_bar_prog, COL_ACCENT, LV_PART_INDICATOR);
    lv_obj_set_style_radius(s_bar_prog, 8, LV_PART_MAIN);
    lv_obj_set_style_radius(s_bar_prog, 8, LV_PART_INDICATOR);

    s_lbl_prog_pct = lv_label_create(s_bar_prog);
    lv_label_set_text(s_lbl_prog_pct, "0%");
    lv_obj_set_style_text_font(s_lbl_prog_pct, &lv_font_montserrat_16, 0);
    lv_obj_set_style_text_color(s_lbl_prog_pct, lv_color_hex(0xFFFFFF), 0);
    lv_obj_center(s_lbl_prog_pct);

    /* Main Action Buttons Row (5 buttons fit cleanly in 804px: 242+132+134+128+128 + 4*8 = 796px) */
    lv_obj_t *btn_row = lv_obj_create(card_act);
    lv_obj_set_size(btn_row, LV_PCT(100), 46);
    lv_obj_set_style_bg_opa(btn_row, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(btn_row, 0, 0);
    lv_obj_set_style_pad_all(btn_row, 0, 0);
    lv_obj_set_flex_flow(btn_row, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(btn_row, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_pad_column(btn_row, 8, 0);
    lv_obj_clear_flag(btn_row, LV_OBJ_FLAG_SCROLLABLE);

    lv_obj_t *lbl_f = NULL;
    s_btn_flash = make_btn(btn_row, LV_SYMBOL_DOWNLOAD " FLASH", COL_SUCCESS,
                           242, 42, on_btn_flash, NULL, &lbl_f);
    lv_obj_set_style_text_font(lbl_f, &lv_font_montserrat_18, 0);

    s_btn_read  = make_btn(btn_row, LV_SYMBOL_UPLOAD " Read", lv_color_hex(0x7C3AED),
                           132, 42, on_btn_read_fw, NULL, NULL);
    s_btn_ident = make_btn(btn_row, LV_SYMBOL_EYE_OPEN " Identify", lv_color_hex(0x0284C7),
                           134, 42, on_btn_identify, NULL, NULL);
    s_btn_erase = make_btn(btn_row, LV_SYMBOL_TRASH " Erase", lv_color_hex(0xB91C1C),
                           128, 42, on_btn_erase, NULL, NULL);
    s_btn_reset = make_btn(btn_row, LV_SYMBOL_REFRESH " Reset", lv_color_hex(0x475569),
                           128, 42, on_btn_reset, NULL, NULL);

    /* 3C. Serial Monitor & Log Terminal (expanded 824 x 366 -> +92px taller!) */
    lv_obj_t *card_term = make_card(scr, 824, 366);
    lv_obj_set_pos(card_term, 444, 344);
    lv_obj_set_style_pad_all(card_term, 8, 0);
    lv_obj_set_flex_flow(card_term, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_style_pad_row(card_term, 6, 0);

    lv_obj_t *term_hdr = lv_obj_create(card_term);
    lv_obj_set_size(term_hdr, LV_PCT(100), 36);
    lv_obj_set_style_bg_opa(term_hdr, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(term_hdr, 0, 0);
    lv_obj_set_style_pad_all(term_hdr, 0, 0);
    lv_obj_set_flex_flow(term_hdr, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(term_hdr, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_clear_flag(term_hdr, LV_OBJ_FLAG_SCROLLABLE);

    lv_obj_t *tabs_l = lv_obj_create(term_hdr);
    lv_obj_set_size(tabs_l, LV_SIZE_CONTENT, 34);
    lv_obj_set_style_bg_opa(tabs_l, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(tabs_l, 0, 0);
    lv_obj_set_style_pad_all(tabs_l, 0, 0);
    lv_obj_set_flex_flow(tabs_l, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(tabs_l, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_pad_column(tabs_l, 8, 0);
    lv_obj_clear_flag(tabs_l, LV_OBJ_FLAG_SCROLLABLE);

    s_btn_tab_serial = make_btn(tabs_l, LV_SYMBOL_LIST " Serial Monitor", COL_ACCENT,
                                156, 32, on_btn_tab_serial, NULL, NULL);
    s_btn_tab_log    = make_btn(tabs_l, LV_SYMBOL_FILE " Flasher Log", lv_color_hex(0x24324E),
                                136, 32, on_btn_tab_log, NULL, NULL);

    lv_obj_t *tabs_r = lv_obj_create(term_hdr);
    lv_obj_set_size(tabs_r, LV_SIZE_CONTENT, 34);
    lv_obj_set_style_bg_opa(tabs_r, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(tabs_r, 0, 0);
    lv_obj_set_style_pad_all(tabs_r, 0, 0);
    lv_obj_set_flex_flow(tabs_r, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(tabs_r, LV_FLEX_ALIGN_END, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_pad_column(tabs_r, 8, 0);
    lv_obj_clear_flag(tabs_r, LV_OBJ_FLAG_SCROLLABLE);

    make_btn(tabs_r, "115200", lv_color_hex(0x334155), 88, 32, on_btn_mon_baud, NULL, &s_lbl_mon_baud);
    make_btn(tabs_r, LV_SYMBOL_PAUSE " Pause", lv_color_hex(0x334155), 96, 32, on_btn_pause, NULL, &s_lbl_pause);
    make_btn(tabs_r, LV_SYMBOL_CLOSE " Clear", lv_color_hex(0x334155), 92, 32, on_btn_clear_term, NULL, NULL);

    s_ta_term = lv_textarea_create(card_term);
    lv_obj_set_width(s_ta_term, LV_PCT(100));
    lv_obj_set_flex_grow(s_ta_term, 1);
    lv_obj_set_style_bg_color(s_ta_term, COL_TERM_BG, 0);
    lv_obj_set_style_text_color(s_ta_term, lv_color_hex(0xA7F3D0), 0);
    lv_obj_set_style_text_font(s_ta_term, &font_cjk_18, 0);
    lv_obj_set_style_border_color(s_ta_term, COL_BORDER, 0);
    lv_obj_set_style_radius(s_ta_term, 8, 0);
    lv_obj_set_style_pad_all(s_ta_term, 8, 0);
    lv_textarea_set_text(s_ta_term, "(Waiting for target serial output...)");

    update_power_widgets();
    lv_timer_create(ui_poll_timer_cb, 80, NULL);
    ESP_LOGI(TAG, "Tab5 1280x720 Workbench UI initialized");
}
