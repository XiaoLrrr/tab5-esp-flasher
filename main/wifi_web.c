#include "wifi_web.h"
#include "fw_store.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>
#include <unistd.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "esp_hosted.h"
#include "esp_http_server.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "cJSON.h"
#include "bsp/m5stack_tab5.h"

static const char *TAG = "wifi_web";

#define AP_SSID_DEFAULT "Tab5-Flasher"
#define AP_PASS_DEFAULT "12345678"

static SemaphoreHandle_t s_lock = NULL;
static httpd_handle_t s_httpd = NULL;
static esp_netif_t *s_ap_netif = NULL;
static bool s_wifi_inited = false;

/* PSRAM staging state for chunked upload (avoids SDMMC Slot 0 vs Slot 1 contention) */
typedef struct {
    uint8_t *buf;
    size_t total_size;
    size_t received_max;
    char full_path[FW_PATH_MAX];
    char name[128];
    int64_t t_start_us;
} upload_stage_t;

static upload_stage_t s_stage = {0};

static wifi_web_status_t s_status = {
    .running = false,
    .starting = false,
    .ssid = AP_SSID_DEFAULT,
    .password = AP_PASS_DEFAULT,
    .ip_str = "192.168.4.1",
    .status_msg = "Wi-Fi AP OFF",
};

static const char INDEX_HTML[] =
"<!doctype html><html lang='zh-CN'><head><meta charset='utf-8'>"
"<meta name='viewport' content='width=device-width,initial-scale=1'>"
"<title>M5Stack Tab5 ESP32 Flasher</title>"
"<style>"
"body{font-family:system-ui,-apple-system,sans-serif;background:#0f172a;color:#e2e8f0;margin:0;padding:16px;}"
".wrap{max-width:860px;margin:0 auto;}"
"h1{font-size:22px;margin:0 0 6px;color:#38bdf8;}"
".sub{color:#94a3b8;font-size:13px;margin-bottom:16px;}"
".card{background:#1e293b;border:1px solid #334155;border-radius:12px;padding:16px;margin-bottom:16px;}"
".row{display:flex;gap:10px;flex-wrap:wrap;align-items:center;margin-bottom:10px;}"
"input,select,button{border-radius:8px;border:1px solid #475569;padding:9px 12px;font-size:14px;}"
"input,select{background:#0f172a;color:#f8fafc;}"
"button{background:#0284c7;color:#fff;border:none;cursor:pointer;font-weight:600;}"
"button:hover{background:#0369a1;} button:disabled{opacity:.5;cursor:not-allowed;}"
"button.danger{background:#dc2626;} button.sec{background:#475569;}"
".prog{height:12px;background:#0f172a;border-radius:6px;overflow:hidden;margin-top:8px;}"
".bar{height:100%;width:0%;background:#22c55e;transition:width .12s;}"
"table{width:100%;border-collapse:collapse;font-size:14px;}"
"th,td{padding:8px;border-bottom:1px solid #334155;text-align:left;}"
".tag{display:inline-block;padding:2px 7px;border-radius:5px;font-size:12px;background:#334155;}"
".tag.sd{background:#166534;color:#bbf7d0;} .tag.int{background:#1d4ed8;color:#bfdbfe;} .tag.dump{background:#6b21a8;color:#f3e8ff;margin-left:4px;}"
".msg{font-size:13px;color:#38bdf8;margin-top:8px;min-height:18px;}"
"</style></head><body><div class='wrap'>"
"<h1>M5Stack Tab5 ESP32 Offline Flasher</h1>"
"<div class='sub' id='stor'>Loading storage status...</div>"
"<div class='card'>"
"<h3 style='margin:0 0 10px'>1. Upload Firmware (64KB Chunked Reliable Upload)</h3>"
"<div class='row'>"
"<label>Target:</label><select id='target'><option value='sd'>microSD (/sdcard/firmware)</option><option value='int'>Internal Flash (/internal/firmware)</option></select>"
"<input id='dir' placeholder='Optional project folder (e.g. lora1280_v1)' style='flex:1;min-width:220px'>"
"</div>"
"<div class='row'>"
"<input id='files' type='file' multiple style='flex:1'>"
"<button id='upBtn' onclick='uploadAll()'>Upload Selected Files</button>"
"</div>"
"<div style='font-size:12px;color:#94a3b8'>Tip: Single merged .bin -> leave folder empty. ESP-IDF multi-segment -> enter folder name and select flasher_args.json + all .bin files.</div>"
"<div class='prog'><div class='bar' id='bar'></div></div>"
"<div class='msg' id='msg'></div>"
"</div>"
"<div class='card'>"
"<div class='row' style='justify-content:space-between;margin-bottom:8px'>"
"<h3 style='margin:0'>2. Stored Firmware</h3>"
"<div><button class='sec' onclick='loadList()'>Refresh</button> <a href='/api/log' style='color:#38bdf8;margin-left:10px;font-size:13px'>Download flash_log.csv</a></div>"
"</div>"
"<table><thead><tr><th>Name</th><th>Storage</th><th>Type / Segs</th><th>Size</th><th>Action</th></tr></thead><tbody id='tbody'></tbody></table>"
"</div></div>"
"<script>"
"const CHUNK=65536;"
"async function loadList(){"
" const r=await fetch('/api/list'); const d=await r.json();"
" document.getElementById('stor').innerText="
"  'Direct AP: Tab5-Flasher (192.168.4.1)  |  '+"
"  (d.sd_mounted?('SD: '+d.sd_free_mb+'/'+d.sd_total_mb+' MB free'):'SD: Not inserted')+"
"  '  |  Internal: '+d.int_free_kb+'/'+d.int_total_kb+' KB free';"
" if(!d.sd_mounted) document.getElementById('target').value='int';"
" const tb=document.getElementById('tbody'); tb.innerHTML='';"
" for(const f of d.items){"
"  const tr=document.createElement('tr');"
"  tr.innerHTML='<td><b>'+f.name+'</b></td>'"
"   +'<td><span class=\"tag '+(f.source==='SD'?'sd':'int')+'\">'+f.source+'</span>'+(f.dumped?'<span class=\"tag dump\">DUMP</span>':'')+'</td>'"
"   +'<td>'+f.type+' ('+f.segs+')</td>'"
"   +'<td>'+(f.size/1024).toFixed(1)+' KB</td>'"
"   +'<td><button class=\"danger\" onclick=\"delItem(\\''+encodeURIComponent(f.path)+'\\')\">Delete</button></td>';"
"  tb.appendChild(tr);"
" }"
"}"
"async function sendChunk(url,blob){"
" for(let attempt=1;attempt<=3;attempt++){"
"  try{"
"   const ctrl=new AbortController();"
"   const tid=setTimeout(()=>ctrl.abort(),12000);"
"   const r=await fetch(url,{method:'POST',body:blob,signal:ctrl.signal});"
"   clearTimeout(tid);"
"   if(r.ok) return;"
"   const t=await r.text(); throw new Error(t||('HTTP '+r.status));"
"  }catch(e){"
"   if(attempt===3) throw e;"
"   await new Promise(r=>setTimeout(r,400));"
"  }"
" }"
"}"
"async function uploadAll(){"
" const inp=document.getElementById('files'); const files=inp.files;"
" const btn=document.getElementById('upBtn'); const bar=document.getElementById('bar'); const msg=document.getElementById('msg');"
" if(!files.length){msg.innerText='Please choose file(s) first.';return;}"
" btn.disabled=true;"
" const target=document.getElementById('target').value;"
" const dir=document.getElementById('dir').value.trim();"
" try{"
"  for(let i=0;i<files.length;i++){"
"   const f=files[i]; const t0=Date.now();"
"   const total=f.size;"
"   let off=0;"
"   while(off<total||total===0){"
"    const end=Math.min(off+CHUNK,total);"
"    const fin=(end>=total)?1:0;"
"    const q='target='+encodeURIComponent(target)+'&dir='+encodeURIComponent(dir)"
"     +'&name='+encodeURIComponent(f.name)+'&offset='+off+'&total='+total+'&final='+fin;"
"    const pct=total?((end/total)*100).toFixed(1):'100';"
"    const dt=(Date.now()-t0)/1000; const spd=dt>0.1?((off/1024)/dt).toFixed(0)+' KB/s':'';"
"    msg.innerText='['+(i+1)+'/'+files.length+'] '+f.name+' '+pct+'% '+spd+(fin?' (saving to storage...)':'');"
"    await sendChunk('/api/upload?'+q,f.slice(off,end));"
"    bar.style.width=pct+'%';"
"    off=end; if(total===0) break;"
"   }"
"  }"
"  bar.style.width='100%'; msg.innerText='Upload complete! Tab5 list refreshed.';"
"  inp.value=''; await loadList();"
" }catch(e){"
"  msg.innerText='Upload error: '+e.message;"
" }finally{btn.disabled=false;}"
"}"
"async function delItem(p){"
" if(!confirm('Delete this firmware?')) return;"
" await fetch('/api/delete?path='+p,{method:'DELETE'}); loadList();"
"}"
"loadList();"
"</script></body></html>";

static void url_decode(char *dst, const char *src, size_t dst_sz)
{
    size_t di = 0;
    for (size_t si = 0; src[si] && di + 1 < dst_sz; si++) {
        if (src[si] == '%' && isxdigit((unsigned char)src[si + 1]) && isxdigit((unsigned char)src[si + 2])) {
            char hex[3] = { src[si + 1], src[si + 2], 0 };
            dst[di++] = (char)strtol(hex, NULL, 16);
            si += 2;
        } else if (src[si] == '+') {
            dst[di++] = ' ';
        } else {
            dst[di++] = src[si];
        }
    }
    dst[di] = '\0';
}

static void sanitize_name(char *s)
{
    for (char *p = s; *p; p++) {
        if (*p == '/' || *p == '\\' || (*p == '.' && *(p + 1) == '.')) {
            *p = '_';
        }
    }
}

static void stage_reset(void)
{
    if (s_stage.buf) {
        heap_caps_free(s_stage.buf);
        s_stage.buf = NULL;
    }
    memset(&s_stage, 0, sizeof(s_stage));
}

/* ==================== HTTP Handlers ==================== */

static esp_err_t handle_index(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    return httpd_resp_send(req, INDEX_HTML, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t handle_api_list(httpd_req_t *req)
{
    storage_status_t st;
    fw_store_get_storage_status(&st);

    cJSON *root = cJSON_CreateObject();
    cJSON_AddBoolToObject(root, "sd_mounted", st.sd_mounted);
    cJSON_AddNumberToObject(root, "sd_total_mb", (double)st.sd_total_mb);
    cJSON_AddNumberToObject(root, "sd_free_mb", (double)st.sd_free_mb);
    cJSON_AddBoolToObject(root, "int_mounted", st.internal_mounted);
    cJSON_AddNumberToObject(root, "int_total_kb", (double)st.int_total_kb);
    cJSON_AddNumberToObject(root, "int_free_kb", (double)st.int_free_kb);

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
    httpd_resp_set_type(req, "application/json");
    esp_err_t ret = httpd_resp_send(req, out ? out : "{}", HTTPD_RESP_USE_STRLEN);
    free(out);
    return ret;
}

static esp_err_t handle_api_upload(httpd_req_t *req)
{
    char query[384] = {0};
    if (httpd_req_get_url_query_str(req, query, sizeof(query)) != ESP_OK) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Missing query");
        return ESP_FAIL;
    }

    char raw_target[16] = "sd";
    char raw_dir[96] = {0};
    char raw_name[128] = {0};
    char raw_off[24] = "0";
    char raw_tot[24] = "0";
    char raw_fin[8] = "1";

    httpd_query_key_value(query, "target", raw_target, sizeof(raw_target));
    httpd_query_key_value(query, "dir", raw_dir, sizeof(raw_dir));
    if (httpd_query_key_value(query, "name", raw_name, sizeof(raw_name)) != ESP_OK) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Missing filename");
        return ESP_FAIL;
    }
    bool has_chunk_params = (httpd_query_key_value(query, "offset", raw_off, sizeof(raw_off)) == ESP_OK);
    httpd_query_key_value(query, "total", raw_tot, sizeof(raw_tot));
    httpd_query_key_value(query, "final", raw_fin, sizeof(raw_fin));

    size_t offset = (size_t)strtoul(raw_off, NULL, 10);
    size_t total  = has_chunk_params ? (size_t)strtoul(raw_tot, NULL, 10) : (size_t)req->content_len;
    bool is_final = has_chunk_params ? (atoi(raw_fin) != 0) : true;

    char dir_dec[96] = {0};
    char name_dec[128] = {0};
    url_decode(dir_dec, raw_dir, sizeof(dir_dec));
    url_decode(name_dec, raw_name, sizeof(name_dec));
    sanitize_name(dir_dec);
    sanitize_name(name_dec);

    if (name_dec[0] == '\0') {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid filename");
        return ESP_FAIL;
    }

    bool prefer_sd = (strcmp(raw_target, "int") != 0);
    const char *base = fw_store_get_active_base(prefer_sd);
    if (!base) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "No writable storage");
        return ESP_FAIL;
    }

    char dest_dir[FW_PATH_MAX];
    if (dir_dec[0] != '\0') {
        snprintf(dest_dir, sizeof(dest_dir), "%s/%s", base, dir_dec);
    } else {
        snprintf(dest_dir, sizeof(dest_dir), "%s", base);
    }

    char full_path[FW_PATH_MAX];
    int plen = snprintf(full_path, sizeof(full_path), "%s/%s", dest_dir, name_dec);
    if (plen <= 0 || plen >= (int)sizeof(full_path)) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Path too long");
        return ESP_FAIL;
    }

    int chunk_len = req->content_len;
    if (chunk_len < 0 || total > 20U * 1024U * 1024U || offset + (size_t)chunk_len > total) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid upload size/range");
        return ESP_FAIL;
    }

    /* Start or resume PSRAM staging buffer on offset==0 */
    if (offset == 0) {
        stage_reset();
        size_t alloc_sz = total > 0 ? total : 1;
        s_stage.buf = heap_caps_malloc(alloc_sz, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (!s_stage.buf) {
            httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "PSRAM alloc failed");
            return ESP_FAIL;
        }
        s_stage.total_size = total;
        s_stage.received_max = 0;
        snprintf(s_stage.full_path, sizeof(s_stage.full_path), "%s", full_path);
        snprintf(s_stage.name, sizeof(s_stage.name), "%s", name_dec);
        s_stage.t_start_us = esp_timer_get_time();
        ESP_LOGI(TAG, "Chunk upload start: %s (%u bytes)", full_path, (unsigned)total);
        ui_post_log("[WEB] Receiving %s (%u KB)...", name_dec, (unsigned)((total + 1023) / 1024));
    } else if (!s_stage.buf || strcmp(s_stage.full_path, full_path) != 0 || s_stage.total_size != total) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Upload session mismatch, retry");
        return ESP_FAIL;
    }

    /* Receive this 64KB chunk directly into PSRAM (zero SDMMC/Flash interference!) */
    int received = 0;
    int timeout_streak = 0;
    while (received < chunk_len) {
        int want = chunk_len - received;
        if (want > 4096) want = 4096;
        int got = httpd_req_recv(req, (char *)(s_stage.buf + offset + (size_t)received), want);
        if (got <= 0) {
            if (got == HTTPD_SOCK_ERR_TIMEOUT && ++timeout_streak <= 2) {
                continue;
            }
            ESP_LOGE(TAG, "Chunk recv failed at off=%u+%d (err=%d)", (unsigned)offset, received, got);
            httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Chunk recv failed");
            return ESP_FAIL;
        }
        timeout_streak = 0;
        received += got;
    }

    if (offset + (size_t)received > s_stage.received_max) {
        s_stage.received_max = offset + (size_t)received;
    }

    if (is_final) {
        int64_t t_rx = esp_timer_get_time();
        ESP_LOGI(TAG, "All chunks received (%u B in %lld ms), flushing to disk...",
                 (unsigned)s_stage.received_max, (long long)((t_rx - s_stage.t_start_us) / 1000LL));

        fw_store_ensure_dir(dest_dir);
        FILE *fp = fopen(full_path, "wb");
        if (!fp) {
            stage_reset();
            httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Cannot open destination file");
            return ESP_FAIL;
        }

        bool wr_ok = true;
        size_t pos = 0;
        const size_t wr_chunk = 32768;
        while (pos < s_stage.received_max) {
            size_t n = s_stage.received_max - pos;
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
        size_t saved_bytes = pos;
        stage_reset();

        if (!wr_ok) {
            unlink(full_path);
            ui_post_log("[WEB] Disk write FAILED: %s", name_dec);
            httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Disk write failed");
            return ESP_FAIL;
        }

        ESP_LOGI(TAG, "Saved %s (%u KB in %lld ms)",
                 full_path, (unsigned)(saved_bytes / 1024), (long long)total_ms);
        ui_post_log("[WEB] Saved %s (%u KB in %.1fs)",
                    name_dec, (unsigned)(saved_bytes / 1024), (float)total_ms / 1000.0f);
        fw_store_scan();
        ui_notify_firmware_changed();
    }

    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, "{\"ok\":true}");
}

static esp_err_t handle_api_delete(httpd_req_t *req)
{
    char query[320] = {0};
    char raw_path[256] = {0};
    if (httpd_req_get_url_query_str(req, query, sizeof(query)) != ESP_OK ||
        httpd_query_key_value(query, "path", raw_path, sizeof(raw_path)) != ESP_OK) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Missing path");
        return ESP_FAIL;
    }
    char dec[FW_PATH_MAX] = {0};
    url_decode(dec, raw_path, sizeof(dec));
    bool ok = fw_store_delete_path(dec);
    if (!ok) {
        httpd_resp_send_err(req, HTTPD_404_NOT_FOUND, "Delete failed");
        return ESP_FAIL;
    }
    ui_post_log("[WEB] Deleted %s", dec);
    return httpd_resp_sendstr(req, "{\"ok\":true}");
}

static esp_err_t handle_api_log(httpd_req_t *req)
{
    const char *lp = fw_store_get_log_path();
    FILE *fp = lp ? fopen(lp, "rb") : NULL;
    if (!fp) {
        httpd_resp_set_type(req, "text/plain");
        return httpd_resp_sendstr(req, "No flash log yet.\n");
    }
    httpd_resp_set_type(req, "text/csv");
    httpd_resp_set_hdr(req, "Content-Disposition", "attachment; filename=\"flash_log.csv\"");
    char chunk[1024];
    size_t n;
    while ((n = fread(chunk, 1, sizeof(chunk), fp)) > 0) {
        if (httpd_resp_send_chunk(req, chunk, (ssize_t)n) != ESP_OK) {
            break;
        }
    }
    fclose(fp);
    return httpd_resp_send_chunk(req, NULL, 0);
}

static esp_err_t start_http_server(void)
{
    if (s_httpd) return ESP_OK;

    httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
    cfg.max_uri_handlers = 8;
    cfg.max_open_sockets = 7;
    cfg.lru_purge_enable = true;
    cfg.stack_size = 8192;
    cfg.recv_wait_timeout = 10;
    cfg.send_wait_timeout = 10;

    esp_err_t err = httpd_start(&s_httpd, &cfg);
    if (err != ESP_OK) return err;

    const httpd_uri_t uris[] = {
        { .uri = "/",           .method = HTTP_GET,    .handler = handle_index },
        { .uri = "/api/list",   .method = HTTP_GET,    .handler = handle_api_list },
        { .uri = "/api/upload", .method = HTTP_POST,   .handler = handle_api_upload },
        { .uri = "/api/delete", .method = HTTP_DELETE, .handler = handle_api_delete },
        { .uri = "/api/log",    .method = HTTP_GET,    .handler = handle_api_log },
    };
    for (size_t i = 0; i < sizeof(uris) / sizeof(uris[0]); i++) {
        httpd_register_uri_handler(s_httpd, &uris[i]);
    }
    return ESP_OK;
}

static void stop_http_server(void)
{
    stage_reset();
    if (s_httpd) {
        httpd_stop(s_httpd);
        s_httpd = NULL;
    }
}

/* ==================== Async Direct SoftAP Toggle Task ==================== */

static void wifi_toggle_task(void *arg)
{
    bool want_start = (bool)(uintptr_t)arg;

    if (want_start) {
        ui_post_log("[WIFI] Starting direct SoftAP (%s)...", AP_SSID_DEFAULT);
        bsp_feature_enable(BSP_FEATURE_WIFI, true);
        vTaskDelay(pdMS_TO_TICKS(150));

        int hret = esp_hosted_connect_to_slave();
        if (hret != 0) {
            ESP_LOGW(TAG, "esp_hosted_connect_to_slave=%d, retrying...", hret);
            vTaskDelay(pdMS_TO_TICKS(300));
            hret = esp_hosted_connect_to_slave();
        }
        ESP_LOGI(TAG, "esp_hosted_connect_to_slave=%d", hret);

        esp_err_t err = ESP_OK;
        if (!s_wifi_inited) {
            err = esp_netif_init();
            if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) goto fail;
            err = esp_event_loop_create_default();
            if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) goto fail;

            s_ap_netif = esp_netif_create_default_wifi_ap();
            wifi_init_config_t wcfg = WIFI_INIT_CONFIG_DEFAULT();
            err = esp_wifi_init(&wcfg);
            if (err != ESP_OK) goto fail;
            s_wifi_inited = true;
        }

        wifi_config_t ap_cfg = {0};
        snprintf((char *)ap_cfg.ap.ssid, sizeof(ap_cfg.ap.ssid), "%s", AP_SSID_DEFAULT);
        ap_cfg.ap.ssid_len = strlen(AP_SSID_DEFAULT);
        snprintf((char *)ap_cfg.ap.password, sizeof(ap_cfg.ap.password), "%s", AP_PASS_DEFAULT);
        ap_cfg.ap.max_connection = 4;
        ap_cfg.ap.channel = 6;
        ap_cfg.ap.authmode = WIFI_AUTH_WPA2_PSK;

        err = esp_wifi_set_mode(WIFI_MODE_AP);
        if (err != ESP_OK) goto fail;
        err = esp_wifi_set_config(WIFI_IF_AP, &ap_cfg);
        if (err != ESP_OK) goto fail;
        err = esp_wifi_start();
        if (err != ESP_OK) goto fail;
        esp_wifi_set_ps(WIFI_PS_NONE);

        err = start_http_server();
        if (err != ESP_OK) goto fail;

        xSemaphoreTake(s_lock, portMAX_DELAY);
        s_status.running = true;
        s_status.starting = false;
        snprintf(s_status.status_msg, sizeof(s_status.status_msg),
                 "Direct AP Ready: %s | http://192.168.4.1", AP_SSID_DEFAULT);
        xSemaphoreGive(s_lock);

        ESP_LOGI(TAG, "Direct AP READY: SSID=%s PASS=%s URL=http://192.168.4.1",
                 AP_SSID_DEFAULT, AP_PASS_DEFAULT);
        ui_post_log("[WIFI] Direct AP Ready! SSID=%s PASS=%s http://192.168.4.1",
                    AP_SSID_DEFAULT, AP_PASS_DEFAULT);
        ui_notify_wifi_changed();
        vTaskDelete(NULL);
        return;

    fail:
        ESP_LOGE(TAG, "Direct AP start failed: %s", esp_err_to_name(err));
        xSemaphoreTake(s_lock, portMAX_DELAY);
        s_status.running = false;
        s_status.starting = false;
        snprintf(s_status.status_msg, sizeof(s_status.status_msg),
                 "Wi-Fi AP error: %s", esp_err_to_name(err));
        xSemaphoreGive(s_lock);
        ui_post_log("[WIFI] AP start failed: %s", esp_err_to_name(err));
        ui_notify_wifi_changed();
        vTaskDelete(NULL);
        return;
    } else {
        stop_http_server();
        if (s_wifi_inited) {
            esp_wifi_stop();
        }
        xSemaphoreTake(s_lock, portMAX_DELAY);
        s_status.running = false;
        s_status.starting = false;
        snprintf(s_status.status_msg, sizeof(s_status.status_msg), "Wi-Fi AP OFF");
        xSemaphoreGive(s_lock);
        ui_post_log("[WIFI] Direct AP stopped");
        ui_notify_wifi_changed();
        vTaskDelete(NULL);
    }
}

void wifi_web_init(void)
{
    s_lock = xSemaphoreCreateMutex();
}

void wifi_web_toggle_async(void)
{
    if (!s_lock) return;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (s_status.starting) {
        xSemaphoreGive(s_lock);
        return;
    }
    bool want_start = !s_status.running;
    s_status.starting = true;
    snprintf(s_status.status_msg, sizeof(s_status.status_msg),
             want_start ? "Starting Direct Wi-Fi AP..." : "Stopping Wi-Fi AP...");
    xSemaphoreGive(s_lock);
    ui_notify_wifi_changed();

    xTaskCreate(wifi_toggle_task, "wifi_toggle", 6144, (void *)(uintptr_t)want_start, 5, NULL);
}

void wifi_web_get_status(wifi_web_status_t *out)
{
    if (!out) return;
    memset(out, 0, sizeof(*out));
    if (!s_lock) return;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    *out = s_status;
    xSemaphoreGive(s_lock);
}
