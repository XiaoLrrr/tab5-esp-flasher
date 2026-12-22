#include "fw_store.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>
#include <dirent.h>
#include <sys/stat.h>
#include <unistd.h>
#include <errno.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_vfs_fat.h"
#include "wear_levelling.h"
#include "cJSON.h"
#include "bsp/m5stack_tab5.h"

static const char *TAG = "fw_store";

static SemaphoreHandle_t s_lock = NULL;
static wl_handle_t s_wl_handle = WL_INVALID_HANDLE;
static storage_status_t s_storage = {0};

static fw_entry_t *s_entries = NULL;
static int s_entry_count = 0;

static bool ends_with_ci(const char *str, const char *suffix)
{
    size_t slen = strlen(str);
    size_t suflen = strlen(suffix);
    if (slen < suflen) return false;
    const char *p = str + slen - suflen;
    for (size_t i = 0; i < suflen; i++) {
        if (tolower((unsigned char)p[i]) != tolower((unsigned char)suffix[i])) {
            return false;
        }
    }
    return true;
}

static uint32_t parse_hex_or_dec(const char *s)
{
    if (!s) return 0;
    return (uint32_t)strtoul(s, NULL, 0);
}

static uint32_t guess_offset_from_name(const char *filename)
{
    /* Match patterns like foo_0x10000.bin or foo_0x1000.bin */
    const char *p = strstr(filename, "0x");
    if (!p) p = strstr(filename, "0X");
    if (p) {
        char *end = NULL;
        unsigned long val = strtoul(p, &end, 16);
        if (end && end > p + 2 && (val % 4 == 0) && val < 0x4000000UL) {
            return (uint32_t)val;
        }
    }
    return 0x0;
}

static const char *path_basename(const char *path)
{
    const char *slash = strrchr(path, '/');
    return slash ? (slash + 1) : path;
}

static bool file_size_bytes(const char *path, uint32_t *out_size)
{
    struct stat st;
    if (stat(path, &st) != 0 || !S_ISREG(st.st_mode)) {
        return false;
    }
    if (out_size) {
        *out_size = (uint32_t)st.st_size;
    }
    return true;
}

bool fw_store_ensure_dir(const char *path)
{
    if (!path || path[0] == '\0') return false;
    char tmp[FW_PATH_MAX];
    snprintf(tmp, sizeof(tmp), "%s", path);
    size_t len = strlen(tmp);
    while (len > 1 && tmp[len - 1] == '/') {
        tmp[--len] = '\0';
    }
    for (char *p = tmp + 1; *p; p++) {
        if (*p == '/') {
            *p = '\0';
            mkdir(tmp, 0775);
            *p = '/';
        }
    }
    if (mkdir(tmp, 0775) == 0 || errno == EEXIST) {
        return true;
    }
    struct stat st;
    return (stat(tmp, &st) == 0 && S_ISDIR(st.st_mode));
}

static void refresh_free_space_locked(void)
{
    uint64_t total = 0, free_b = 0;
    if (s_storage.sd_mounted) {
        if (esp_vfs_fat_info(FW_SD_MOUNT_POINT, &total, &free_b) == ESP_OK) {
            s_storage.sd_total_mb = total / (1024ULL * 1024ULL);
            s_storage.sd_free_mb  = free_b / (1024ULL * 1024ULL);
        }
    } else {
        s_storage.sd_total_mb = 0;
        s_storage.sd_free_mb  = 0;
    }

    if (s_storage.internal_mounted) {
        if (esp_vfs_fat_info(FW_INT_MOUNT_POINT, &total, &free_b) == ESP_OK) {
            s_storage.int_total_kb = total / 1024ULL;
            s_storage.int_free_kb  = free_b / 1024ULL;
        }
    } else {
        s_storage.int_total_kb = 0;
        s_storage.int_free_kb  = 0;
    }
}

static int cmp_segments_by_offset(const void *a, const void *b)
{
    const fw_segment_t *sa = (const fw_segment_t *)a;
    const fw_segment_t *sb = (const fw_segment_t *)b;
    if (sa->offset < sb->offset) return -1;
    if (sa->offset > sb->offset) return 1;
    return 0;
}

static int cmp_entries_by_name(const void *a, const void *b)
{
    const fw_entry_t *ea = (const fw_entry_t *)a;
    const fw_entry_t *eb = (const fw_entry_t *)b;
    if (ea->source != eb->source) {
        return (int)ea->source - (int)eb->source; /* SD first */
    }
    return strcasecmp(ea->name, eb->name);
}

static char *read_text_file(const char *path)
{
    FILE *f = fopen(path, "rb");
    if (!f) return NULL;
    fseek(f, 0, SEEK_END);
    long sz = ftell(f);
    if (sz <= 0 || sz > 65536) {
        fclose(f);
        return NULL;
    }
    fseek(f, 0, SEEK_SET);
    char *buf = malloc((size_t)sz + 1);
    if (!buf) {
        fclose(f);
        return NULL;
    }
    size_t got = fread(buf, 1, (size_t)sz, f);
    buf[got] = '\0';
    fclose(f);
    return buf;
}

/* Parse ESP-IDF flasher_args.json or custom manifest.json inside a folder */
static bool try_parse_bundle_folder(const char *dir_path, const char *folder_name,
                                    fw_source_t src, fw_entry_t *out)
{
    char json_path[FW_PATH_MAX];
    bool is_idf_args = false;

    snprintf(json_path, sizeof(json_path), "%s/flasher_args.json", dir_path);
    if (file_size_bytes(json_path, NULL)) {
        is_idf_args = true;
    } else {
        snprintf(json_path, sizeof(json_path), "%s/manifest.json", dir_path);
        if (!file_size_bytes(json_path, NULL)) {
            return false;
        }
    }

    char *text = read_text_file(json_path);
    if (!text) return false;

    cJSON *root = cJSON_Parse(text);
    free(text);
    if (!root) return false;

    memset(out, 0, sizeof(*out));
    snprintf(out->name, sizeof(out->name), "%s", folder_name);
    snprintf(out->root_path, sizeof(out->root_path), "%s", dir_path);
    out->source = src;
    out->type = FW_TYPE_IDF_BUNDLE;

    if (is_idf_args) {
        cJSON *extra = cJSON_GetObjectItem(root, "extra_esptool_args");
        if (extra) {
            cJSON *chip = cJSON_GetObjectItem(extra, "chip");
            if (cJSON_IsString(chip) && chip->valuestring) {
                snprintf(out->chip_hint, sizeof(out->chip_hint), "%s", chip->valuestring);
            }
        }
        cJSON *files = cJSON_GetObjectItem(root, "flash_files");
        if (cJSON_IsObject(files)) {
            cJSON *item = NULL;
            cJSON_ArrayForEach(item, files) {
                if (out->segment_count >= FW_MAX_SEGMENTS) break;
                if (!item->string || !cJSON_IsString(item) || !item->valuestring) continue;

                uint32_t offset = parse_hex_or_dec(item->string);
                const char *rel = item->valuestring;
                char full[FW_PATH_MAX];
                uint32_t fsz = 0;

                snprintf(full, sizeof(full), "%s/%s", dir_path, rel);
                if (!file_size_bytes(full, &fsz)) {
                    /* Fallback: flat copy where user dropped basename directly in bundle folder */
                    snprintf(full, sizeof(full), "%s/%s", dir_path, path_basename(rel));
                    if (!file_size_bytes(full, &fsz)) {
                        continue;
                    }
                }

                fw_segment_t *seg = &out->segments[out->segment_count++];
                seg->offset = offset;
                seg->size = fsz;
                snprintf(seg->path, sizeof(seg->path), "%s", full);
                snprintf(seg->label, sizeof(seg->label), "%s", path_basename(rel));
                out->total_size += fsz;
            }
        }
    } else {
        cJSON *chip = cJSON_GetObjectItem(root, "chip");
        if (cJSON_IsString(chip) && chip->valuestring) {
            snprintf(out->chip_hint, sizeof(out->chip_hint), "%s", chip->valuestring);
        }
        cJSON *segs = cJSON_GetObjectItem(root, "segments");
        if (cJSON_IsArray(segs)) {
            cJSON *item = NULL;
            cJSON_ArrayForEach(item, segs) {
                if (out->segment_count >= FW_MAX_SEGMENTS) break;
                cJSON *j_off = cJSON_GetObjectItem(item, "offset");
                cJSON *j_file = cJSON_GetObjectItem(item, "file");
                if (!cJSON_IsString(j_file) || !j_file->valuestring) continue;

                uint32_t offset = 0;
                if (cJSON_IsString(j_off) && j_off->valuestring) {
                    offset = parse_hex_or_dec(j_off->valuestring);
                } else if (cJSON_IsNumber(j_off)) {
                    offset = (uint32_t)j_off->valuedouble;
                }

                char full[FW_PATH_MAX];
                uint32_t fsz = 0;
                snprintf(full, sizeof(full), "%s/%s", dir_path, j_file->valuestring);
                if (!file_size_bytes(full, &fsz)) continue;

                fw_segment_t *seg = &out->segments[out->segment_count++];
                seg->offset = offset;
                seg->size = fsz;
                snprintf(seg->path, sizeof(seg->path), "%s", full);
                snprintf(seg->label, sizeof(seg->label), "%s", path_basename(j_file->valuestring));
                out->total_size += fsz;
            }
        }
    }

    cJSON_Delete(root);
    if (out->segment_count <= 0) {
        return false;
    }
    qsort(out->segments, (size_t)out->segment_count, sizeof(fw_segment_t), cmp_segments_by_offset);
    return true;
}

static void add_single_bin_locked(const char *full_path, const char *name,
                                  uint32_t size, fw_source_t src)
{
    if (s_entry_count >= FW_MAX_ENTRIES) return;
    /* Deduplicate by path */
    for (int i = 0; i < s_entry_count; i++) {
        if (strcmp(s_entries[i].root_path, full_path) == 0) {
            return;
        }
    }
    fw_entry_t *e = &s_entries[s_entry_count++];
    memset(e, 0, sizeof(*e));
    snprintf(e->name, sizeof(e->name), "%s", name);
    snprintf(e->root_path, sizeof(e->root_path), "%s", full_path);
    e->source = src;
    e->type = FW_TYPE_SINGLE_BIN;
    e->is_dumped = (strncmp(name, "[DUMP]", 6) == 0 ||
                    strncmp(name, "[READ]", 6) == 0 ||
                    strncmp(name, "DUMP_", 5) == 0);
    e->total_size = size;
    e->segment_count = 1;
    e->segments[0].offset = guess_offset_from_name(name);
    e->segments[0].size = size;
    snprintf(e->segments[0].path, sizeof(e->segments[0].path), "%s", full_path);
    snprintf(e->segments[0].label, sizeof(e->segments[0].label), "%s", name);
}

static void scan_directory_locked(const char *dir_path, fw_source_t src, bool scan_subdirs)
{
    DIR *dir = opendir(dir_path);
    if (!dir) return;

    struct dirent *ent;
    while ((ent = readdir(dir)) != NULL && s_entry_count < FW_MAX_ENTRIES) {
        if (ent->d_name[0] == '.') continue;
        if (strcmp(ent->d_name, "System Volume Information") == 0) continue;

        char full[FW_PATH_MAX];
        int n = snprintf(full, sizeof(full), "%s/%s", dir_path, ent->d_name);
        if (n <= 0 || n >= (int)sizeof(full)) continue;

        struct stat st;
        if (stat(full, &st) != 0) continue;

        if (S_ISDIR(st.st_mode)) {
            if (!scan_subdirs) continue;
            static fw_entry_t bundle;
            if (try_parse_bundle_folder(full, ent->d_name, src, &bundle)) {
                s_entries[s_entry_count++] = bundle;
            }
        } else if (S_ISREG(st.st_mode)) {
            if (ends_with_ci(ent->d_name, ".bin") && st.st_size > 0) {
                add_single_bin_locked(full, ent->d_name, (uint32_t)st.st_size, src);
            }
        }
    }
    closedir(dir);
}

static bool remove_recursive(const char *path)
{
    struct stat st;
    if (stat(path, &st) != 0) return false;
    if (!S_ISDIR(st.st_mode)) {
        return unlink(path) == 0;
    }

    DIR *dir = opendir(path);
    if (!dir) return false;
    struct dirent *ent;
    while ((ent = readdir(dir)) != NULL) {
        if (strcmp(ent->d_name, ".") == 0 || strcmp(ent->d_name, "..") == 0) continue;
        char child[FW_PATH_MAX + 260];
        int n = snprintf(child, sizeof(child), "%s/%s", path, ent->d_name);
        if (n <= 0 || n >= (int)sizeof(child)) continue;
        remove_recursive(child);
    }
    closedir(dir);
    return rmdir(path) == 0;
}

/* ==================== Public API ==================== */

esp_err_t fw_store_init(void)
{
    s_lock = xSemaphoreCreateMutex();
    s_entries = calloc(FW_MAX_ENTRIES, sizeof(fw_entry_t));
    if (!s_entries) {
        return ESP_ERR_NO_MEM;
    }

    /* 1. Mount internal FAT partition (/internal) as always-available fallback */
    const esp_vfs_fat_mount_config_t int_cfg = {
        .max_files = 8,
        .format_if_mount_failed = true,
        .allocation_unit_size = 4096,
    };
    esp_err_t err = esp_vfs_fat_spiflash_mount_rw_wl(FW_INT_MOUNT_POINT, "storage", &int_cfg, &s_wl_handle);
    if (err == ESP_OK) {
        s_storage.internal_mounted = true;
        fw_store_ensure_dir(FW_INT_MOUNT_POINT "/" FW_SUBDIR_NAME);
        ESP_LOGI(TAG, "Internal FAT storage mounted at %s", FW_INT_MOUNT_POINT);
    } else {
        ESP_LOGW(TAG, "Internal FAT mount failed: %s", esp_err_to_name(err));
    }

    /* 2. Try mounting microSD card (/sdcard) */
    fw_store_remount_sd();

    /* 3. Initial scan */
    fw_store_scan();
    return ESP_OK;
}

esp_err_t fw_store_remount_sd(void)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (s_storage.sd_mounted) {
        bsp_sdcard_unmount();
        s_storage.sd_mounted = false;
    }
    esp_err_t err = bsp_sdcard_mount();
    if (err == ESP_OK) {
        s_storage.sd_mounted = true;
        fw_store_ensure_dir(FW_SD_MOUNT_POINT "/" FW_SUBDIR_NAME);
        ESP_LOGI(TAG, "microSD mounted at %s", FW_SD_MOUNT_POINT);
    } else {
        s_storage.sd_mounted = false;
        ESP_LOGW(TAG, "microSD not present or mount failed (%s)", esp_err_to_name(err));
    }
    refresh_free_space_locked();
    xSemaphoreGive(s_lock);
    return err;
}

void fw_store_get_storage_status(storage_status_t *out)
{
    if (!out || !s_lock) return;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    refresh_free_space_locked();
    *out = s_storage;
    xSemaphoreGive(s_lock);
}

int fw_store_scan(void)
{
    if (!s_lock || !s_entries) return 0;

    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_entry_count = 0;

    if (s_storage.sd_mounted) {
        scan_directory_locked(FW_SD_MOUNT_POINT "/" FW_SUBDIR_NAME, FW_SOURCE_SDCARD, true);
        scan_directory_locked(FW_SD_MOUNT_POINT, FW_SOURCE_SDCARD, false);
    }
    if (s_storage.internal_mounted) {
        scan_directory_locked(FW_INT_MOUNT_POINT "/" FW_SUBDIR_NAME, FW_SOURCE_INTERNAL, true);
    }

    if (s_entry_count > 1) {
        qsort(s_entries, (size_t)s_entry_count, sizeof(fw_entry_t), cmp_entries_by_name);
    }
    refresh_free_space_locked();
    int count = s_entry_count;
    xSemaphoreGive(s_lock);

    ESP_LOGI(TAG, "Scanned %d firmware item(s)", count);
    return count;
}

int fw_store_get_count(void)
{
    if (!s_lock) return 0;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    int c = s_entry_count;
    xSemaphoreGive(s_lock);
    return c;
}

bool fw_store_get_entry(int index, fw_entry_t *out)
{
    if (!out || !s_lock) return false;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    bool ok = (index >= 0 && index < s_entry_count);
    if (ok) {
        *out = s_entries[index];
    }
    xSemaphoreGive(s_lock);
    return ok;
}

bool fw_store_set_single_bin_offset(int index, uint32_t offset)
{
    if (!s_lock) return false;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    bool ok = (index >= 0 && index < s_entry_count && s_entries[index].type == FW_TYPE_SINGLE_BIN);
    if (ok) {
        s_entries[index].segments[0].offset = offset;
    }
    xSemaphoreGive(s_lock);
    return ok;
}

const char *fw_store_get_active_base(bool prefer_sd)
{
    if (prefer_sd && s_storage.sd_mounted) {
        return FW_SD_MOUNT_POINT "/" FW_SUBDIR_NAME;
    }
    if (s_storage.internal_mounted) {
        return FW_INT_MOUNT_POINT "/" FW_SUBDIR_NAME;
    }
    if (s_storage.sd_mounted) {
        return FW_SD_MOUNT_POINT "/" FW_SUBDIR_NAME;
    }
    return NULL;
}

bool fw_store_delete_entry(int index)
{
    char target[FW_PATH_MAX] = {0};
    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (index < 0 || index >= s_entry_count) {
        xSemaphoreGive(s_lock);
        return false;
    }
    snprintf(target, sizeof(target), "%s", s_entries[index].root_path);
    xSemaphoreGive(s_lock);
    return fw_store_delete_path(target);
}

bool fw_store_delete_path(const char *path)
{
    if (!path || path[0] == '\0') return false;
    /* Safety: only allow deletion inside /sdcard or /internal */
    if (strncmp(path, FW_SD_MOUNT_POINT "/", strlen(FW_SD_MOUNT_POINT) + 1) != 0 &&
        strncmp(path, FW_INT_MOUNT_POINT "/", strlen(FW_INT_MOUNT_POINT) + 1) != 0) {
        return false;
    }
    bool ok = remove_recursive(path);
    fw_store_scan();
    ui_notify_firmware_changed();
    return ok;
}

const char *fw_store_get_log_path(void)
{
    if (s_storage.sd_mounted) {
        return FW_SD_MOUNT_POINT "/flash_log.csv";
    }
    if (s_storage.internal_mounted) {
        return FW_INT_MOUNT_POINT "/flash_log.csv";
    }
    return NULL;
}

void fw_store_append_log(const char *fw_name, const char *chip, const char *mac,
                         bool pass, uint32_t elapsed_ms, const char *detail)
{
    const char *lp = fw_store_get_log_path();
    if (!lp) return;

    bool write_header = !file_size_bytes(lp, NULL);
    FILE *f = fopen(lp, "a");
    if (!f) return;
    if (write_header) {
        fprintf(f, "uptime_s,firmware,chip,mac,result,elapsed_ms,detail\n");
    }
    uint32_t up_s = (uint32_t)(esp_log_timestamp() / 1000U);
    fprintf(f, "%lu,\"%s\",\"%s\",\"%s\",%s,%lu,\"%s\"\n",
            (unsigned long)up_s,
            fw_name ? fw_name : "",
            chip ? chip : "",
            mac ? mac : "",
            pass ? "PASS" : "FAIL",
            (unsigned long)elapsed_ms,
            detail ? detail : "");
    fclose(f);
}
