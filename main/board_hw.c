#include "board_hw.h"

#include <math.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_log.h"
#include "driver/i2c_master.h"
#include "bsp/m5stack_tab5.h"

static const char *TAG = "board_hw";

#define INA226_I2C_ADDR     0x41
#define INA226_REG_CONFIG   0x00
#define INA226_REG_SHUNT    0x01
#define INA226_REG_BUS      0x02

/* PI4IOE5V6408-2 (0x44, bsp_io_expander1_init) charger control pins on M5Stack Tab5:
 *   P5 = nCHG_QC_EN (Active-LOW: 0 = Quick Charge ON, 1 = Quick Charge OFF)
 *   P6 = CHG_STAT   (Input: charger status)
 *   P7 = CHG_EN     (Active-HIGH: 1 = Battery Charging ON, 0 = Battery Charging OFF)
 */
#define TAB5_IOEX1_N_CHG_QC_EN  IO_EXPANDER_PIN_NUM_5
#define TAB5_IOEX1_CHG_STAT     IO_EXPANDER_PIN_NUM_6
#define TAB5_IOEX1_CHG_EN       IO_EXPANDER_PIN_NUM_7

typedef enum {
    BEEP_PLUG = 1,
    BEEP_OK   = 2,
    BEEP_ERR  = 3,
} beep_type_t;

static i2c_master_dev_handle_t s_ina226_dev = NULL;
static esp_codec_dev_handle_t s_spk_dev = NULL;
static QueueHandle_t s_beep_queue = NULL;
static volatile bool s_muted = false;

static bool s_chg_enabled = true;
static bool s_qc_enabled = false; /* Keep QC OFF by default so IP2326 never disturbs USB-C/USB-A 5V rails */
static int  s_bat_capacity_mah = 2000; /* Standard NP-F550 2S 7.4V = 2000 mAh */
static bool s_ewma_init = false;
static float s_ewma_ma = 0.0f;

/* 2S Li-Ion OCV (%) lookup table (accurate mid-discharge plateau) */
static int voltage_to_soc_2s(float v)
{
    static const struct { float v; int soc; } lut[] = {
        { 8.35f, 100 },
        { 8.20f,  95 },
        { 8.04f,  85 },
        { 7.90f,  75 },
        { 7.74f,  60 },
        { 7.58f,  45 },
        { 7.44f,  30 },
        { 7.30f,  18 },
        { 7.10f,   8 },
        { 6.80f,   3 },
        { 6.40f,   0 },
    };
    const int n = (int)(sizeof(lut) / sizeof(lut[0]));
    if (v >= lut[0].v) return 100;
    if (v <= lut[n - 1].v) return 0;
    for (int i = 0; i < n - 1; i++) {
        if (v >= lut[i + 1].v) {
            float t = (v - lut[i + 1].v) / (lut[i].v - lut[i + 1].v);
            return lut[i + 1].soc + (int)lroundf(t * (float)(lut[i].soc - lut[i + 1].soc));
        }
    }
    return 0;
}

static void apply_charger_pins(void)
{
    esp_io_expander_handle_t ioex1 = bsp_io_expander1_init();
    if (!ioex1) {
        ESP_LOGW(TAG, "PI4IOE5V6408-2 not ready for charger control");
        return;
    }

    /* Configure P6 (CHG_STAT) as input */
    esp_io_expander_set_dir(ioex1, TAB5_IOEX1_CHG_STAT, IO_EXPANDER_INPUT);

    /* Configure P7 (CHG_EN): 1 = Charge ON, 0 = Charge OFF */
    esp_io_expander_set_dir(ioex1, TAB5_IOEX1_CHG_EN, IO_EXPANDER_OUTPUT);
    esp_io_expander_set_output_mode(ioex1, TAB5_IOEX1_CHG_EN, IO_EXPANDER_OUTPUT_MODE_PUSH_PULL);
    esp_io_expander_set_level(ioex1, TAB5_IOEX1_CHG_EN, s_chg_enabled ? 1 : 0);

    /* Configure P5 (nCHG_QC_EN): Active-LOW -> 0 = QC ON, 1 = QC OFF */
    esp_io_expander_set_dir(ioex1, TAB5_IOEX1_N_CHG_QC_EN, IO_EXPANDER_OUTPUT);
    esp_io_expander_set_output_mode(ioex1, TAB5_IOEX1_N_CHG_QC_EN, IO_EXPANDER_OUTPUT_MODE_PUSH_PULL);
    esp_io_expander_set_level(ioex1, TAB5_IOEX1_N_CHG_QC_EN, s_qc_enabled ? 0 : 1);
}

static void play_tone(float freq_hz, int duration_ms, float gain)
{
    if (!s_spk_dev || s_muted) {
        return;
    }

    const int sample_rate = 16000;
    int total_samples = (sample_rate * duration_ms) / 1000;
    if (total_samples <= 0) {
        return;
    }

    int16_t chunk[256 * 2];
    int ramp_samples = (sample_rate * 5) / 1000;
    if (ramp_samples > total_samples / 2) {
        ramp_samples = total_samples / 2;
    }

    int written = 0;
    const float phase_inc = 2.0f * 3.14159265f * freq_hz / (float)sample_rate;

    while (written < total_samples) {
        int n = total_samples - written;
        if (n > 256) {
            n = 256;
        }
        for (int i = 0; i < n; i++) {
            int idx = written + i;
            float env = 1.0f;
            if (idx < ramp_samples) {
                env = (float)idx / (float)ramp_samples;
            } else if (idx > total_samples - ramp_samples) {
                env = (float)(total_samples - idx) / (float)ramp_samples;
            }
            float s = sinf(phase_inc * (float)idx) * env * gain * 16000.0f;
            int16_t v = (int16_t)s;
            chunk[i * 2]     = v;
            chunk[i * 2 + 1] = v;
        }
        esp_codec_dev_write(s_spk_dev, chunk, n * 4);
        written += n;
    }
}

static void beep_task(void *arg)
{
    (void)arg;
    beep_type_t type;
    while (xQueueReceive(s_beep_queue, &type, portMAX_DELAY) == pdTRUE) {
        if (!s_spk_dev || s_muted) {
            continue;
        }
        bsp_feature_enable(BSP_FEATURE_SPEAKER, true);
        esp_codec_dev_sample_info_t fs = {
            .sample_rate = 16000,
            .channel = 2,
            .bits_per_sample = 16,
        };
        if (esp_codec_dev_open(s_spk_dev, &fs) == ESP_OK) {
            esp_codec_dev_set_out_vol(s_spk_dev, 72);
            if (type == BEEP_PLUG) {
                play_tone(1200.0f, 55, 0.55f);
            } else if (type == BEEP_OK) {
                play_tone(1320.0f, 75, 0.70f);
                vTaskDelay(pdMS_TO_TICKS(45));
                play_tone(1760.0f, 110, 0.75f);
            } else if (type == BEEP_ERR) {
                play_tone(440.0f, 160, 0.75f);
                vTaskDelay(pdMS_TO_TICKS(50));
                play_tone(330.0f, 220, 0.75f);
            }
            esp_codec_dev_close(s_spk_dev);
        }
    }
}

void board_hw_init(void)
{
    /* 1. Probe & configure INA226 battery monitor on BSP I2C bus */
    if (bsp_i2c_init() == ESP_OK) {
        i2c_master_bus_handle_t bus = bsp_i2c_get_handle();
        if (bus && i2c_master_probe(bus, INA226_I2C_ADDR, 50) == ESP_OK) {
            i2c_device_config_t dev_cfg = {
                .dev_addr_length = I2C_ADDR_BIT_LEN_7,
                .device_address = INA226_I2C_ADDR,
                .scl_speed_hz = 100000,
            };
            if (i2c_master_bus_add_device(bus, &dev_cfg, &s_ina226_dev) == ESP_OK) {
                /* Config 0x4527: AVG=16 samples, VBUSCT=1.1ms, VSHCT=1.1ms, continuous shunt+bus */
                uint8_t cfg_cmd[3] = { INA226_REG_CONFIG, 0x45, 0x27 };
                i2c_master_transmit(s_ina226_dev, cfg_cmd, sizeof(cfg_cmd), 50);
                ESP_LOGI(TAG, "INA226 battery monitor ready at 0x%02X (16x avg, 5mOhm)", INA226_I2C_ADDR);
            }
        } else {
            ESP_LOGW(TAG, "INA226 not detected at 0x%02X", INA226_I2C_ADDR);
        }
    }

    /* 2. Apply default Tab5 battery charging control (CHG_EN=ON, QC=ON) */
    apply_charger_pins();

    /* 3. Speaker codec for non-blocking beep cues */
    s_beep_queue = xQueueCreate(6, sizeof(beep_type_t));
    s_spk_dev = bsp_audio_codec_speaker_init();
    if (s_spk_dev) {
        ESP_LOGI(TAG, "Speaker codec ready");
        xTaskCreate(beep_task, "beep_task", 3072, NULL, 3, NULL);
    } else {
        ESP_LOGW(TAG, "Speaker codec init skipped/failed");
    }
}

void board_hw_set_mute(bool mute) { s_muted = mute; }
bool board_hw_is_muted(void)      { return s_muted; }

void board_hw_set_charge_enable(bool enable)
{
    s_chg_enabled = enable;
    apply_charger_pins();
    s_ewma_init = false; /* reset EWMA so runtime/charge estimate reacts immediately */
    ESP_LOGI(TAG, "Tab5 Charge %s (CHG_EN=%d)", enable ? "ENABLED" : "DISABLED", enable ? 1 : 0);
}

bool board_hw_get_charge_enable(void) { return s_chg_enabled; }

void board_hw_set_qc_enable(bool enable)
{
    s_qc_enabled = enable;
    apply_charger_pins();
    ESP_LOGI(TAG, "Tab5 Quick Charge %s (nCHG_QC_EN=%d)", enable ? "ENABLED" : "DISABLED", enable ? 0 : 1);
}

bool board_hw_get_qc_enable(void) { return s_qc_enabled; }

void board_hw_set_battery_capacity_mah(int mah)
{
    if (mah >= 500 && mah <= 20000) {
        s_bat_capacity_mah = mah;
    }
}

int board_hw_get_battery_capacity_mah(void) { return s_bat_capacity_mah; }

static void enqueue_beep(beep_type_t type)
{
    if (s_beep_queue && !s_muted) {
        xQueueSend(s_beep_queue, &type, 0);
    }
}

void board_hw_beep_plug(void) { enqueue_beep(BEEP_PLUG); }
void board_hw_beep_ok(void)   { enqueue_beep(BEEP_OK); }
void board_hw_beep_err(void)  { enqueue_beep(BEEP_ERR); }

void board_hw_read_battery(battery_status_t *out)
{
    memset(out, 0, sizeof(*out));
    out->chg_enabled  = s_chg_enabled;
    out->qc_enabled   = s_qc_enabled;
    out->capacity_mah = s_bat_capacity_mah;
    out->est_minutes  = -1;

    if (!s_ina226_dev) {
        return;
    }

    uint8_t reg_bus = INA226_REG_BUS;
    uint8_t raw_bus[2] = {0};
    if (i2c_master_transmit_receive(s_ina226_dev, &reg_bus, 1, raw_bus, 2, 50) != ESP_OK) {
        return;
    }
    uint16_t bus_u16 = ((uint16_t)raw_bus[0] << 8) | raw_bus[1];
    float volts = (float)bus_u16 * 0.00125f;

    uint8_t reg_shunt = INA226_REG_SHUNT;
    uint8_t raw_shunt[2] = {0};
    float signed_ma = 0.0f;
    if (i2c_master_transmit_receive(s_ina226_dev, &reg_shunt, 1, raw_shunt, 2, 50) == ESP_OK) {
        int16_t shunt_i16 = (int16_t)(((uint16_t)raw_shunt[0] << 8) | raw_shunt[1]);
        /* Tab5 INA226 5mOhm shunt: 2.5uV/LSB -> 0.5mA/LSB.
         * Raw positive = discharging (BAT -> SYS), raw negative = charging (SYS -> BAT).
         * Negate so UI uses intuitive convention: +mA = Charging, -mA = Discharging. */
        signed_ma = -((float)shunt_i16 * 0.5f);
    }

    /* Update EWMA smoothed current (reset immediately if charge/discharge direction flips) */
    if (!s_ewma_init || (s_ewma_ma * signed_ma < 0.0f && fabsf(signed_ma) > 40.0f)) {
        s_ewma_ma = signed_ma;
        s_ewma_init = true;
    } else {
        s_ewma_ma = 0.25f * signed_ma + 0.75f * s_ewma_ma;
    }

    /* Compensate slight IR drop (~0.12 Ohm internal pack resistance) for cleaner SOC under load */
    float ocv_v = volts - (signed_ma / 1000.0f) * 0.12f;
    int pct = voltage_to_soc_2s(ocv_v);

    bool valid = (volts > 1.0f);
    bool is_chg = (signed_ma > 30.0f);
    bool is_dis = (signed_ma < -30.0f);

    int est_min = -1;
    if (valid) {
        if (is_dis && s_ewma_ma < -25.0f) {
            float drain_ma = -s_ewma_ma;
            float rem_mah = (float)s_bat_capacity_mah * ((float)pct / 100.0f);
            est_min = (int)((rem_mah / drain_ma) * 60.0f);
            if (est_min > 5999) est_min = 5999;
            if (est_min < 0) est_min = 0;
        } else if (is_chg && s_ewma_ma > 25.0f && pct < 100) {
            float chg_ma = s_ewma_ma;
            float need_mah = (float)s_bat_capacity_mah * ((float)(100 - pct) / 100.0f);
            /* x1.15 accounts for constant-voltage tapering phase */
            est_min = (int)((need_mah / chg_ma) * 60.0f * 1.15f);
            if (est_min > 5999) est_min = 5999;
            if (est_min < 1) est_min = 1;
        }
    }

    out->valid          = valid;
    out->voltage_v      = volts;
    out->current_ma     = signed_ma;
    out->avg_current_ma = s_ewma_ma;
    out->power_w        = volts * fabsf(signed_ma) / 1000.0f;
    out->percent        = pct;
    out->is_charging    = is_chg;
    out->is_discharging = is_dis;
    out->est_minutes    = est_min;
}
