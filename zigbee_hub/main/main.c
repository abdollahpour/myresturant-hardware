#include <string.h>
#include <stdio.h>
#include <time.h>
#include <math.h>
#include "nvs_flash.h"
#include "esp_log.h"
#include "esp_http_client.h"
#include "esp_crt_bundle.h"
#include "esp_sntp.h"
#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"
#include "esp_zigbee_core.h"
#include "mac/esp_zigbee_mac.h"
#include "test/esp_zigbee_test_utils.h"
#include "display.h"
#include "portal.h"

/* ---------- user config ---------- */
#define PAIRING_SECONDS    60      /* stay open a minute so every sensor can join */
#define SEND_PERIOD_MS     30000
#define REPORT_MIN_S       10      /* sensor reports at most every 10 s ...      */
#define REPORT_MAX_S       60      /* ... and at least every 60 s (battery cost) */
#define SENSOR_ENDPOINT    1       /* SNZB-02D exposes everything on endpoint 1  */
#define MAX_SENSORS        16
/* A sensor that slept through the outage polls again minutes later. Keep the
   bind queued, and keep trying for about 12 minutes. */
#define BIND_RETRY_MAX     16
#define BIND_RETRY_MS      45000
#define MAC_QUEUE_US       (10U * 60U * 1000000U)
/* After a long power cut the sensor may associate again instead of rejoining.
   Stay open in short stretches for about two hours. A secure rejoin does not
   need this; a sensor that forgot the parent does. */
#define RECOVERY_JOIN_S    180
#define RECOVERY_ROUNDS    40
/* A restored sensor is asked once. If it stays quiet, leave it on the list. */
#define RESTORE_WAIT_MS    10000
/* SNZB-02D reports on a temperature change and otherwise stays quiet.
   Read the current value when it connects, and repeat a few times while
   the battery device is still awake. */
#define READ_TRIES         5
#define READ_RETRY_MS      15000
/* Short press reopens pairing. Hold BOOT 10 s to erase Wi-Fi,
   the Zigbee network, and other saved settings.
   The pin depends on the panel and is read after display_start. */

static const char *TAG = "zb_hub";

/* ---------- shared state ---------- */
typedef struct {
    bool used;
    bool have_ieee;
    bool have_temp;
    bool have_hum;
    bool configured;
    bool cfg_failed;
    bool left_quiet;
    uint16_t short_addr;
    esp_zb_ieee_addr_t ieee;
    float temp_c;
    float hum;
} sensor_t;

static sensor_t g_sensors[MAX_SENSORS];
static portMUX_TYPE g_mux = portMUX_INITIALIZER_UNLOCKED;
static int g_cfg = -1;
static int g_retry = 0;
/* Sends stay held until a minute after pairing opens, so every sensor is in the POST. */
static volatile bool g_hold_send;
static volatile TickType_t g_hold_until;
static uint8_t g_recovery_left;
static bool g_ask_armed;

/* IEEE addresses are stored little-endian. Print them MSB-first, the form
   shown by Zigbee tools. */
static void format_ieee_id(const uint8_t ieee[8], char out[17])
{
    for (int i = 0; i < 8; i++) {
        sprintf(out + i * 2, "%02x", ieee[7 - i]);
    }
}

static int find_sensor_locked(const uint8_t *ieee, uint16_t short_addr, bool have_short)
{
    if (ieee) {
        for (int i = 0; i < MAX_SENSORS; i++) {
            if (g_sensors[i].used && g_sensors[i].have_ieee &&
                memcmp(g_sensors[i].ieee, ieee, sizeof(esp_zb_ieee_addr_t)) == 0) {
                return i;
            }
        }
    }
    if (have_short) {
        for (int i = 0; i < MAX_SENSORS; i++) {
            if (g_sensors[i].used && g_sensors[i].short_addr == short_addr) return i;
        }
    }
    return -1;
}

/* Called from the Zigbee task. Returns -1 when the table is full. */
static int ensure_sensor(const uint8_t *ieee, uint16_t short_addr, bool have_short)
{
    int idx;
    taskENTER_CRITICAL(&g_mux);
    idx = find_sensor_locked(ieee, short_addr, have_short);
    if (idx < 0) {
        for (int i = 0; i < MAX_SENSORS; i++) {
            if (!g_sensors[i].used) {
                idx = i;
                memset(&g_sensors[i], 0, sizeof(g_sensors[i]));
                g_sensors[i].used = true;
                break;
            }
        }
    }
    if (idx >= 0) {
        if (have_short) g_sensors[idx].short_addr = short_addr;
        if (ieee) {
            memcpy(g_sensors[idx].ieee, ieee, sizeof(esp_zb_ieee_addr_t));
            g_sensors[idx].have_ieee = true;
        }
    }
    taskEXIT_CRITICAL(&g_mux);
    return idx;
}

static void start_clock(void)
{
    if (esp_sntp_enabled()) return;
    esp_sntp_setoperatingmode(ESP_SNTP_OPMODE_POLL);
    esp_sntp_setservername(0, "pool.ntp.org");
    esp_sntp_init();
}

static bool clock_ready(void)
{
    time_t now = 0;
    time(&now);
    return now > 1700000000;
}

static bool add_window_open(void)
{
    if (!g_hold_send) return false;
    return (int32_t)(g_hold_until - xTaskGetTickCount()) > 0;
}

static void post_reading(const char *id, int temp, bool have_hum, int hum)
{
    if (!(xEventGroupGetBits(wifi_event_group()) & WIFI_OK_BIT)) {
        ESP_LOGW(TAG, "Wi-Fi not connected, skipping send");
        return;
    }

    char body[160];
    if (have_hum) {
        snprintf(body, sizeof(body),
                 "{\"id\":\"%s\",\"tempreture\":%d,\"humidity\":%d}", id, temp, hum);
    } else {
        snprintf(body, sizeof(body),
                 "{\"id\":\"%s\",\"tempreture\":%d}", id, temp);
    }

    const char *base = wifi_server_url();
    if (!base || !base[0]) {
        ESP_LOGW(TAG, "No server address saved, skipping send");
        return;
    }
    char url[256];
    size_t base_len = strlen(base);
    while (base_len > 0 && base[base_len - 1] == '/') base_len--;
    int wrote = snprintf(url, sizeof(url), "%.*s/api/v1/sensors/tempretures", (int)base_len, base);
    if (wrote < 0 || (size_t)wrote >= sizeof(url)) {
        ESP_LOGE(TAG, "Server URL is too long");
        return;
    }

    if (strncmp(url, "https://", 8) == 0 && !clock_ready()) {
        ESP_LOGW(TAG, "Clock not set yet, skipping HTTPS send");
        return;
    }

    esp_http_client_config_t cfg = {
        .url = url,
        .method = HTTP_METHOD_POST,
        .timeout_ms = 10000,
        .crt_bundle_attach = esp_crt_bundle_attach,
    };
    esp_http_client_handle_t c = esp_http_client_init(&cfg);
    if (!c) {
        ESP_LOGE(TAG, "HTTP client init failed for %s", url);
        return;
    }
    esp_http_client_set_header(c, "Content-Type", "application/json");
    esp_http_client_set_post_field(c, body, strlen(body));

    esp_err_t err = esp_http_client_perform(c);
    if (err == ESP_OK) {
        ESP_LOGI(TAG, "POST %s -> HTTP %d", body, esp_http_client_get_status_code(c));
    } else {
        ESP_LOGE(TAG, "POST to %s failed: %s (server down, wrong IP, or firewall?)",
                 url, esp_err_to_name(err));
    }
    esp_http_client_cleanup(c);
}

static void sender_task(void *arg)
{
    start_clock();
    bool logged_hold = false;

    while (1) {
        vTaskDelay(pdMS_TO_TICKS(SEND_PERIOD_MS));

        if (add_window_open()) {
            if (!logged_hold) {
                ESP_LOGI(TAG, "Waiting 1 minute so every sensor can join before sending");
                logged_hold = true;
            }
            continue;
        }
        logged_hold = false;

        typedef struct {
            uint8_t ieee[8];
            float temp;
            float hum;
            bool have_hum;
        } snap_t;
        snap_t snap[MAX_SENSORS];
        int count = 0;
        taskENTER_CRITICAL(&g_mux);
        for (int i = 0; i < MAX_SENSORS && count < MAX_SENSORS; i++) {
            if (!g_sensors[i].used || !g_sensors[i].have_ieee || !g_sensors[i].have_temp) continue;
            memcpy(snap[count].ieee, g_sensors[i].ieee, sizeof(snap[count].ieee));
            snap[count].temp = g_sensors[i].temp_c;
            snap[count].have_hum = g_sensors[i].have_hum;
            snap[count].hum = g_sensors[i].hum;
            count++;
        }
        taskEXIT_CRITICAL(&g_mux);

        if (count == 0) {
            ESP_LOGW(TAG, "No sensor temperatures yet");
            continue;
        }

        for (int i = 0; i < count; i++) {
            char id[17];
            format_ieee_id(snap[i].ieee, id);
            post_reading(id, (int)lroundf(snap[i].temp), snap[i].have_hum, (int)lroundf(snap[i].hum));
        }
    }
}

/* =====================  Zigbee: configure new sensor  ===================== */
/* step 0 = temperature, step 1 = humidity */
static void cfg_step(uint8_t step);

static void send_config_report(uint8_t step, uint16_t short_addr)
{
    uint16_t cluster = step == 0 ? ESP_ZB_ZCL_CLUSTER_ID_TEMP_MEASUREMENT
                                 : ESP_ZB_ZCL_CLUSTER_ID_REL_HUMIDITY_MEASUREMENT;
    uint16_t attr    = step == 0 ? ESP_ZB_ZCL_ATTR_TEMP_MEASUREMENT_VALUE_ID
                                 : ESP_ZB_ZCL_ATTR_REL_HUMIDITY_MEASUREMENT_VALUE_ID;
    static int16_t  dt = 10;   /* 0.10 °C   (unit 0.01 °C) */
    static uint16_t dh = 50;   /* 0.5 %RH   (unit 0.01 %)  */

    esp_zb_zcl_config_report_record_t rec = {
        .direction = ESP_ZB_ZCL_REPORT_DIRECTION_SEND,
        .attributeID = attr,
        .attrType = step == 0 ? ESP_ZB_ZCL_ATTR_TYPE_S16 : ESP_ZB_ZCL_ATTR_TYPE_U16,
        .min_interval = REPORT_MIN_S,
        .max_interval = REPORT_MAX_S,
        .reportable_change = step == 0 ? (void *)&dt : (void *)&dh,
    };
    esp_zb_zcl_config_report_cmd_t cmd = {0};
    cmd.zcl_basic_cmd.dst_addr_u.addr_short = short_addr;
    cmd.zcl_basic_cmd.dst_endpoint = SENSOR_ENDPOINT;
    cmd.zcl_basic_cmd.src_endpoint = 1;
    cmd.address_mode  = ESP_ZB_APS_ADDR_MODE_16_ENDP_PRESENT;
    cmd.clusterID     = cluster;
    cmd.record_number = 1;
    cmd.record_field  = &rec;
    esp_zb_zcl_config_report_cmd_req(&cmd);
    ESP_LOGI(TAG, "config-report sent for cluster 0x%04x", cluster);
}

static void config_next(uint8_t unused);

/* Queued at the parent until the battery sensor polls. */
static void request_reading(uint16_t short_addr)
{
    static uint16_t temp_attr = ESP_ZB_ZCL_ATTR_TEMP_MEASUREMENT_VALUE_ID;
    static uint16_t hum_attr = ESP_ZB_ZCL_ATTR_REL_HUMIDITY_MEASUREMENT_VALUE_ID;
    esp_zb_zcl_read_attr_cmd_t cmd = {0};
    cmd.zcl_basic_cmd.dst_addr_u.addr_short = short_addr;
    cmd.zcl_basic_cmd.dst_endpoint = SENSOR_ENDPOINT;
    cmd.zcl_basic_cmd.src_endpoint = 1;
    cmd.address_mode = ESP_ZB_APS_ADDR_MODE_16_ENDP_PRESENT;
    cmd.dis_default_resp = 1;
    cmd.attr_number = 1;

    cmd.clusterID = ESP_ZB_ZCL_CLUSTER_ID_TEMP_MEASUREMENT;
    cmd.attr_field = &temp_attr;
    esp_zb_zcl_read_attr_cmd_req(&cmd);

    cmd.clusterID = ESP_ZB_ZCL_CLUSTER_ID_REL_HUMIDITY_MEASUREMENT;
    cmd.attr_field = &hum_attr;
    esp_zb_zcl_read_attr_cmd_req(&cmd);
    ESP_LOGI(TAG, "Asked 0x%04x for a temperature and humidity reading", short_addr);
}

/* Reads every sensor that still has a blank value. One pass just happened. */
static void ask_silent(uint8_t try_n)
{
    int pending = 0;
    for (int i = 0; i < MAX_SENSORS; i++) {
        bool need;
        uint16_t short_addr;
        taskENTER_CRITICAL(&g_mux);
        need = g_sensors[i].used && g_sensors[i].have_ieee && !g_sensors[i].left_quiet &&
               (!g_sensors[i].have_temp || !g_sensors[i].have_hum);
        short_addr = g_sensors[i].short_addr;
        taskEXIT_CRITICAL(&g_mux);
        if (!need || short_addr == 0 || short_addr == 0xfffe) continue;
        request_reading(short_addr);
        pending++;
    }
    if (pending && (unsigned)try_n + 1 < READ_TRIES) {
        esp_zb_scheduler_alarm(ask_silent, try_n + 1, READ_RETRY_MS);
    } else {
        g_ask_armed = false;
    }
}

static void note_connected(uint16_t short_addr)
{
    if (short_addr == 0 || short_addr == 0xfffe) return;
    taskENTER_CRITICAL(&g_mux);
    for (int i = 0; i < MAX_SENSORS; i++) {
        if (g_sensors[i].used && g_sensors[i].short_addr == short_addr) {
            g_sensors[i].left_quiet = false;
        }
    }
    taskEXIT_CRITICAL(&g_mux);
    request_reading(short_addr);
    if (g_ask_armed) return;
    g_ask_armed = true;
    esp_zb_scheduler_alarm(ask_silent, 1, READ_RETRY_MS);
}

static void finish_cfg(bool ok)
{
    uint16_t short_addr = 0;
    bool ask = false;
    if (g_cfg >= 0 && g_cfg < MAX_SENSORS) {
        taskENTER_CRITICAL(&g_mux);
        if (ok) {
            g_sensors[g_cfg].configured = true;
            short_addr = g_sensors[g_cfg].short_addr;
            ask = true;
        } else {
            g_sensors[g_cfg].cfg_failed = true;
        }
        taskEXIT_CRITICAL(&g_mux);
    }
    g_cfg = -1;
    g_retry = 0;
    if (ask) request_reading(short_addr);
    config_next(0);
}

static void bind_cb(esp_zb_zdp_status_t status, void *ctx)
{
    uint8_t step = (uint8_t)(uintptr_t)ctx;
    if (g_cfg < 0) return;
    if (status == ESP_ZB_ZDP_STATUS_SUCCESS) {
        uint16_t short_addr;
        taskENTER_CRITICAL(&g_mux);
        short_addr = g_sensors[g_cfg].short_addr;
        taskEXIT_CRITICAL(&g_mux);
        ESP_LOGI(TAG, "bind ok (sensor %d step %d)", g_cfg, step);
        send_config_report(step, short_addr);
        g_retry = 0;
        if (step == 0) esp_zb_scheduler_alarm(cfg_step, 1, 1500);   /* then humidity */
        else finish_cfg(true);
    } else if (++g_retry < BIND_RETRY_MAX) {
        ESP_LOGW(TAG, "bind failed (0x%x), retry %d (sensor asleep?)", status, g_retry);
        esp_zb_scheduler_alarm(cfg_step, step, BIND_RETRY_MS);
    } else if (step == 1) {
        ESP_LOGW(TAG, "humidity bind failed, temperature binding kept");
        finish_cfg(true);
    } else {
        ESP_LOGW(TAG, "temperature bind failed, skipping this sensor for now");
        finish_cfg(false);
    }
}

static void cfg_step(uint8_t step)
{
    if (g_cfg < 0 || g_cfg >= MAX_SENSORS) return;
    esp_zb_ieee_addr_t ieee;
    uint16_t short_addr;
    bool ready;
    taskENTER_CRITICAL(&g_mux);
    ready = g_sensors[g_cfg].used && g_sensors[g_cfg].have_ieee;
    memcpy(ieee, g_sensors[g_cfg].ieee, sizeof(ieee));
    short_addr = g_sensors[g_cfg].short_addr;
    taskEXIT_CRITICAL(&g_mux);
    if (!ready) {
        finish_cfg(false);
        return;
    }

    esp_zb_zdo_bind_req_param_t b = {0};
    memcpy(b.src_address, ieee, sizeof(esp_zb_ieee_addr_t));
    b.src_endp = SENSOR_ENDPOINT;
    b.cluster_id = step == 0 ? ESP_ZB_ZCL_CLUSTER_ID_TEMP_MEASUREMENT
                             : ESP_ZB_ZCL_CLUSTER_ID_REL_HUMIDITY_MEASUREMENT;
    b.dst_addr_mode = ESP_ZB_ZDO_BIND_DST_ADDR_MODE_64_BIT_EXTENDED;
    esp_zb_get_long_address(b.dst_address_u.addr_long);
    b.dst_endp = 1;
    b.req_dst_addr = short_addr;
    esp_zb_zdo_device_bind_req(&b, bind_cb, (void *)(uintptr_t)step);
}

/* One sensor at a time, and only after the minute-long add window. */
static void config_next(uint8_t unused)
{
    (void)unused;
    if (add_window_open() || g_cfg >= 0) return;
    for (int i = 0; i < MAX_SENSORS; i++) {
        bool ready;
        taskENTER_CRITICAL(&g_mux);
        ready = g_sensors[i].used && g_sensors[i].have_ieee &&
                !g_sensors[i].configured && !g_sensors[i].cfg_failed;
        taskEXIT_CRITICAL(&g_mux);
        if (!ready) continue;
        g_cfg = i;
        g_retry = 0;
        uint8_t ieee[8];
        taskENTER_CRITICAL(&g_mux);
        memcpy(ieee, g_sensors[i].ieee, sizeof(ieee));
        taskEXIT_CRITICAL(&g_mux);
        char id[17];
        format_ieee_id(ieee, id);
        ESP_LOGI(TAG, "Configuring sensor %s", id);
        cfg_step(0);
        return;
    }
}

static void release_add_window(uint8_t unused)
{
    (void)unused;
    if (add_window_open()) return;
    g_hold_send = false;
    display_set_search(false);
    taskENTER_CRITICAL(&g_mux);
    for (int i = 0; i < MAX_SENSORS; i++) g_sensors[i].cfg_failed = false;
    taskEXIT_CRITICAL(&g_mux);
    ESP_LOGI(TAG, "Add window closed, configuring every joined sensor");
    config_next(0);
}

/* =====================  Zigbee: incoming reports  ===================== */
static void store_measurement(const uint8_t *ieee, uint16_t short_addr, bool have_short,
                              uint16_t cluster, uint16_t attr_id, const void *value)
{
    if (!value) return;
    int idx = ensure_sensor(ieee, short_addr, have_short);
    if (idx < 0) {
        ESP_LOGW(TAG, "Sensor table is full (%d)", MAX_SENSORS);
        return;
    }
    taskENTER_CRITICAL(&g_mux);
    g_sensors[idx].left_quiet = false;
    g_sensors[idx].cfg_failed = false;
    taskEXIT_CRITICAL(&g_mux);

    if (cluster == ESP_ZB_ZCL_CLUSTER_ID_TEMP_MEASUREMENT &&
        attr_id == ESP_ZB_ZCL_ATTR_TEMP_MEASUREMENT_VALUE_ID) {
        float c = *(const int16_t *)value / 100.0f;
        esp_zb_ieee_addr_t stored;
        bool have_ieee;
        bool have_hum;
        float hum;
        taskENTER_CRITICAL(&g_mux);
        g_sensors[idx].temp_c = c;
        g_sensors[idx].have_temp = true;
        have_ieee = g_sensors[idx].have_ieee;
        have_hum = g_sensors[idx].have_hum;
        hum = g_sensors[idx].hum;
        memcpy(stored, g_sensors[idx].ieee, sizeof(stored));
        taskEXIT_CRITICAL(&g_mux);
        char id[17] = "????????????????";
        if (have_ieee) format_ieee_id(stored, id);
        ESP_LOGI(TAG, "Temperature %s: %.2f C", id, c);
        if (have_ieee) {
            display_note_reading(id, c);
            if (have_hum) display_note_humidity(id, hum);
        }
    } else if (cluster == ESP_ZB_ZCL_CLUSTER_ID_REL_HUMIDITY_MEASUREMENT &&
               attr_id == ESP_ZB_ZCL_ATTR_REL_HUMIDITY_MEASUREMENT_VALUE_ID) {
        float h = *(const uint16_t *)value / 100.0f;
        esp_zb_ieee_addr_t stored;
        bool have_ieee;
        taskENTER_CRITICAL(&g_mux);
        g_sensors[idx].hum = h;
        g_sensors[idx].have_hum = true;
        have_ieee = g_sensors[idx].have_ieee;
        memcpy(stored, g_sensors[idx].ieee, sizeof(stored));
        taskEXIT_CRITICAL(&g_mux);
        ESP_LOGI(TAG, "Humidity: %.2f %%", h);
        if (have_ieee) {
            char id[17];
            format_ieee_id(stored, id);
            display_note_humidity(id, h);
        }
    }
    config_next(0);
}

static void store_from_addr(const esp_zb_zcl_addr_t *src, uint16_t cluster,
                            uint16_t attr_id, const void *value)
{
    const uint8_t *ieee = NULL;
    esp_zb_ieee_addr_t ieee_buf;
    uint16_t short_addr = 0;
    bool have_short = false;
    /* Reports usually carry the short address. Resolve the permanent IEEE
       here, in the Zigbee task, so a reboot still tags the sensor. */
    if (src->addr_type == ESP_ZB_ZCL_ADDR_TYPE_IEEE) {
        ieee = src->u.ieee_addr;
    } else if (src->addr_type == ESP_ZB_ZCL_ADDR_TYPE_SHORT) {
        short_addr = src->u.short_addr;
        have_short = true;
        if (esp_zb_ieee_address_by_short(short_addr, ieee_buf) == ESP_OK) ieee = ieee_buf;
    }
    store_measurement(ieee, short_addr, have_short, cluster, attr_id, value);
}

static esp_err_t zb_action_handler(esp_zb_core_action_callback_id_t id, const void *msg)
{
    if (id == ESP_ZB_CORE_REPORT_ATTR_CB_ID) {
        const esp_zb_zcl_report_attr_message_t *m = msg;
        if (m->status != ESP_ZB_ZCL_STATUS_SUCCESS || !m->attribute.data.value) return ESP_OK;
        store_from_addr(&m->src_address, m->cluster, m->attribute.id, m->attribute.data.value);
    } else if (id == ESP_ZB_CORE_CMD_READ_ATTR_RESP_CB_ID) {
        const esp_zb_zcl_cmd_read_attr_resp_message_t *m = msg;
        if (m->info.status != ESP_ZB_ZCL_STATUS_SUCCESS) return ESP_OK;
        for (const esp_zb_zcl_read_attr_resp_variable_t *v = m->variables; v; v = v->next) {
            if (v->status != ESP_ZB_ZCL_STATUS_SUCCESS || !v->attribute.data.value) continue;
            store_from_addr(&m->info.src_address, m->info.cluster,
                            v->attribute.id, v->attribute.data.value);
        }
    }
    return ESP_OK;
}

/* =====================  Zigbee: network / pairing  ===================== */
static void open_pairing(uint8_t unused)
{
    (void)unused;
    g_hold_until = xTaskGetTickCount() + pdMS_TO_TICKS(PAIRING_SECONDS * 1000);
    g_hold_send = true;
    ESP_LOGI(TAG, "Searching for devices for %d s ...", PAIRING_SECONDS);
    display_set_search(true);
    esp_zb_bdb_open_network(PAIRING_SECONDS);
    esp_zb_scheduler_alarm(release_add_window, 0, PAIRING_SECONDS * 1000);
}

/* Schematic: Key1 is RESET (ESP_RST, reboots). Key2, labeled BOOT, is GPIO9.
   The pin table also calls GPIO8 the BOOT pin, so either low counts. */
static int button_down(void)
{
    if (gpio_get_level(GPIO_NUM_9) == 0) return 9;
    if (gpio_get_level(GPIO_NUM_8) == 0) return 8;
    return 0;
}

static void button_task(void *arg)
{
    (void)arg;
    gpio_config_t io = {
        .pin_bit_mask = (1ULL << GPIO_NUM_8) | (1ULL << GPIO_NUM_9),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
    };
    gpio_config(&io);
    while (1) {
        int pin = button_down();
        if (pin) {
            int held_ms = 0;
            while (button_down()) {
                vTaskDelay(pdMS_TO_TICKS(100));
                held_ms += 100;
                if (held_ms >= 10000 && pin == hub_boot_gpio()) hub_factory_reset();
            }
            if (held_ms >= 80 && esp_zb_lock_acquire(portMAX_DELAY)) {
                ESP_LOGI(TAG, "Button GPIO%d, opening Zigbee search", pin);
                open_pairing(0);
                esp_zb_lock_release();
            }
        }
        vTaskDelay(pdMS_TO_TICKS(50));
    }
}

static void start_formation_cb(uint8_t mode_mask)
{
    esp_zb_bdb_start_top_level_commissioning(mode_mask);
}

static void note_policy(const char *what, esp_err_t err)
{
    if (err != ESP_OK) ESP_LOGW(TAG, "%s: %s", what, esp_err_to_name(err));
}

/* SNZB-02D sleeps through a new trust-center key exchange. After the hub has
   been off for hours the sensor rejoins that way; if the hub demands the
   exchange, it drops the sensor and the screen stays offline. */
static void allow_sensor_rejoin(void)
{
    esp_zb_secur_link_key_exchange_required_set(false);
    note_policy("trust-center rejoin", esp_zb_secur_tcpol_set_allow_tc_rejoins(1));
    note_policy("rejoin without a unique link key",
                esp_zb_secur_set_unsecure_tc_rejoin_enabled(true));
    note_policy("child aging", esp_zb_nwk_set_ed_timeout(ESP_ZB_ED_AGING_TIMEOUT_16384MIN));
    note_policy("keepalive", esp_zb_nwk_set_keepalive_mode(ESP_ZB_KEEPALIVE_MODE_BOTH));
}

static void arm_parent_queue(void)
{
    esp_err_t err = esp_zb_mac_set_transaction_persistence_time(MAC_QUEUE_US);
    if (err != ESP_OK) ESP_LOGW(TAG, "parent queue: %s", esp_err_to_name(err));
}

static void recovery_join(uint8_t unused)
{
    (void)unused;
    if (add_window_open()) {
        esp_zb_scheduler_alarm(recovery_join, 0, 5000);
        return;
    }
    if (g_recovery_left == 0) return;
    g_recovery_left--;
    ESP_LOGI(TAG, "Listening for a sensor that lost the hub (%d s, %d windows left)",
             RECOVERY_JOIN_S, g_recovery_left);
    esp_zb_bdb_open_network(RECOVERY_JOIN_S);
    if (g_recovery_left > 0) {
        esp_zb_scheduler_alarm(recovery_join, 0, (RECOVERY_JOIN_S + 5) * 1000);
    }
}

static void reconfigure_sensor(int idx)
{
    if (idx < 0 || idx >= MAX_SENSORS) return;
    taskENTER_CRITICAL(&g_mux);
    g_sensors[idx].configured = false;
    g_sensors[idx].cfg_failed = false;
    taskEXIT_CRITICAL(&g_mux);
}

/* One follow-up is enough. A sensor that stays quiet remains saved. */
static void finish_restore(uint8_t unused)
{
    (void)unused;
    for (int i = 0; i < MAX_SENSORS; i++) {
        bool quiet;
        uint8_t ieee[8];
        taskENTER_CRITICAL(&g_mux);
        quiet = g_sensors[i].used && g_sensors[i].have_ieee &&
                !g_sensors[i].have_temp && !g_sensors[i].have_hum;
        if (quiet) {
            g_sensors[i].left_quiet = true;
            g_sensors[i].cfg_failed = true;
        }
        memcpy(ieee, g_sensors[i].ieee, sizeof(ieee));
        taskEXIT_CRITICAL(&g_mux);
        if (!quiet) continue;
        char id[17];
        format_ieee_id(ieee, id);
        ESP_LOGI(TAG, "Sensor %s did not answer, leaving it for later", id);
    }
}

/* One restored sensor at a time, so a silent device cannot stall the others. */
static void ask_restored_at(uint8_t idx)
{
    if (idx >= MAX_SENSORS) return;
    uint16_t short_addr = 0;
    bool ask = false;
    taskENTER_CRITICAL(&g_mux);
    if (g_sensors[idx].used && g_sensors[idx].have_ieee && !g_sensors[idx].left_quiet &&
        !g_sensors[idx].have_temp && !g_sensors[idx].have_hum) {
        ask = true;
        short_addr = g_sensors[idx].short_addr;
    }
    taskEXIT_CRITICAL(&g_mux);
    if ((unsigned)idx + 1 < MAX_SENSORS) {
        esp_zb_scheduler_alarm(ask_restored_at, idx + 1, 200);
    }
    if (ask && short_addr != 0 && short_addr != 0xfffe) request_reading(short_addr);
}

/* Children saved in flash are still ours. Ask once, then leave quiet ones in place. */
static void adopt_children(uint8_t unused)
{
    (void)unused;
    esp_zb_ieee_addr_t saved_ieee[MAX_SENSORS];
    uint16_t saved_short[MAX_SENSORS];
    int found = 0;
    esp_zb_nwk_info_iterator_t it = ESP_ZB_NWK_INFO_ITERATOR_INIT;
    esp_zb_nwk_neighbor_info_t nbr;
    while (esp_zb_nwk_get_next_neighbor(&it, &nbr) == ESP_OK && found < MAX_SENSORS) {
        if (nbr.device_type != ESP_ZB_DEVICE_TYPE_ED) continue;
        if (nbr.relationship != ESP_ZB_NWK_RELATIONSHIP_CHILD &&
            nbr.relationship != ESP_ZB_NWK_RELATIONSHIP_UNAUTHENTICATED_CHILD) {
            continue;
        }
        memcpy(saved_ieee[found], nbr.ieee_addr, sizeof(saved_ieee[found]));
        saved_short[found] = nbr.short_addr;
        found++;
    }
    for (int n = 0; n < found; n++) {
        int idx = ensure_sensor(saved_ieee[n], saved_short[n], true);
        char id[17];
        format_ieee_id(saved_ieee[n], id);
        if (idx < 0) {
            ESP_LOGW(TAG, "Sensor table full, cannot restore %s", id);
            continue;
        }
        taskENTER_CRITICAL(&g_mux);
        g_sensors[idx].cfg_failed = true;
        taskEXIT_CRITICAL(&g_mux);
        display_expect_sensor(id);
        ESP_LOGI(TAG, "Restored sensor %s short 0x%04x", id, saved_short[n]);
    }
    if (found == 0) {
        ESP_LOGW(TAG, "No sensor in the child table yet. A short press on the sensor makes it rejoin");
    } else {
        ESP_LOGI(TAG, "Waiting %u s for %d restored sensor(s)",
                 (unsigned)(RESTORE_WAIT_MS / 1000), found);
        esp_zb_scheduler_alarm(ask_restored_at, 0, 1);
        esp_zb_scheduler_alarm(finish_restore, 0, RESTORE_WAIT_MS);
    }
}

void esp_zb_app_signal_handler(esp_zb_app_signal_t *sig)
{
    uint32_t *p = sig->p_app_signal;
    esp_err_t st = sig->esp_err_status;

    switch (*p) {
    case ESP_ZB_ZDO_SIGNAL_SKIP_STARTUP:
        esp_zb_bdb_start_top_level_commissioning(ESP_ZB_BDB_MODE_INITIALIZATION);
        break;

    case ESP_ZB_BDB_SIGNAL_DEVICE_FIRST_START:
    case ESP_ZB_BDB_SIGNAL_DEVICE_REBOOT:
        if (st != ESP_OK) { ESP_LOGE(TAG, "stack init failed: %s", esp_err_to_name(st)); break; }
        if (esp_zb_bdb_is_factory_new()) {
            ESP_LOGI(TAG, "Forming new network");
            esp_zb_bdb_start_top_level_commissioning(ESP_ZB_BDB_MODE_NETWORK_FORMATION);
        } else {
            ESP_LOGI(TAG, "Network restored from flash");
            /* NVRAM load puts the trust-center policy back. Set it again or a
               sensor that rejoins after a long outage is dropped. */
            allow_sensor_rejoin();
            arm_parent_queue();
            g_recovery_left = RECOVERY_ROUNDS;
            esp_zb_scheduler_alarm(adopt_children, 0, 2000);
            recovery_join(0);
        }
        break;

    case ESP_ZB_BDB_SIGNAL_FORMATION:
        if (st == ESP_OK) {
            ESP_LOGI(TAG, "Network formed: PAN 0x%04hx, channel %d",
                     esp_zb_get_pan_id(), esp_zb_get_current_channel());
            arm_parent_queue();
            open_pairing(0);
        } else {
            ESP_LOGW(TAG, "formation failed, retrying");
            esp_zb_scheduler_alarm(start_formation_cb, ESP_ZB_BDB_MODE_NETWORK_FORMATION, 1000);        }
        break;

    case ESP_ZB_NWK_SIGNAL_PERMIT_JOIN_STATUS:
        if (st == ESP_OK) {
            uint8_t secs = *(uint8_t *)esp_zb_app_signal_get_params(p);
            if (secs) ESP_LOGI(TAG, "Network open for %d s", secs);
            else      ESP_LOGI(TAG, "Network closed to new joins (press BOOT to open it)");
        }
        break;

    case ESP_ZB_ZDO_SIGNAL_DEVICE_ANNCE: {
        esp_zb_zdo_signal_device_annce_params_t *d = esp_zb_app_signal_get_params(p);
        int idx = ensure_sensor(d->ieee_addr, d->device_short_addr, true);
        char id[17];
        format_ieee_id(d->ieee_addr, id);
        if (idx < 0) {
            ESP_LOGW(TAG, "Sensor table full, ignored %s", id);
            break;
        }
        ESP_LOGI(TAG, "Device joined: short 0x%04hx ieee %s", d->device_short_addr, id);
        /* A rejoin often wipes the sensor's reporting setup. Bind again.
           The device is awake now, so also read the value it already has. */
        note_connected(d->device_short_addr);
        reconfigure_sensor(idx);
        if (!add_window_open()) config_next(0);
        break;
    }

    case ESP_ZB_ZDO_SIGNAL_DEVICE_UPDATE: {
        esp_zb_zdo_signal_device_update_params_t *u = esp_zb_app_signal_get_params(p);
        if (!u) break;
        ESP_LOGI(TAG, "Device update short 0x%04x status %u", u->short_addr, u->status);
        if (u->status == ESP_ZB_ZDO_STANDARD_DEV_SECURED_REJOIN ||
            u->status == ESP_ZB_ZDO_STANDARD_DEV_TC_REJOIN ||
            u->status == ESP_ZB_ZDO_STANDARD_DEV_UNSECURED_JOIN) {
            u->tc_action = ESP_ZB_ZDO_TC_ACTION_AUTHORIZE;
            int idx = ensure_sensor(u->long_addr, u->short_addr, true);
            note_connected(u->short_addr);
            reconfigure_sensor(idx);
            if (!add_window_open()) config_next(0);
        }
        break;
    }
    default:
        break;
    }
}

static void zigbee_task(void *arg)
{
    esp_zb_cfg_t cfg = {
        .esp_zb_role = ESP_ZB_DEVICE_TYPE_COORDINATOR,
        .install_code_policy = false,
        .nwk_cfg.zczr_cfg = { .max_children = MAX_SENSORS },
    };
    esp_zb_init(&cfg);
    allow_sensor_rejoin();

    /* minimal endpoint so we can receive reports */
    esp_zb_ep_list_t *eps = esp_zb_ep_list_create();
    esp_zb_cluster_list_t *cl = esp_zb_zcl_cluster_list_create();
    esp_zb_cluster_list_add_basic_cluster(cl, esp_zb_basic_cluster_create(NULL), ESP_ZB_ZCL_CLUSTER_SERVER_ROLE);
    esp_zb_cluster_list_add_temperature_meas_cluster(cl, esp_zb_temperature_meas_cluster_create(NULL), ESP_ZB_ZCL_CLUSTER_CLIENT_ROLE);
    esp_zb_cluster_list_add_humidity_meas_cluster(cl, esp_zb_humidity_meas_cluster_create(NULL), ESP_ZB_ZCL_CLUSTER_CLIENT_ROLE);
    esp_zb_endpoint_config_t ep = { .endpoint = 1, .app_profile_id = ESP_ZB_AF_HA_PROFILE_ID,
                                    .app_device_id = ESP_ZB_HA_CUSTOM_ATTR_DEVICE_ID };
    esp_zb_ep_list_add_ep(eps, cl, ep);
    esp_zb_device_register(eps);

    esp_zb_core_action_handler_register(zb_action_handler);
    esp_zb_set_primary_network_channel_set(1 << 25);
    ESP_ERROR_CHECK(esp_zb_start(false));
    esp_zb_stack_main_loop();
}

/* =====================  main  ===================== */
void app_main(void)
{
    /* System tags stay silent. These three are the lines this project prints. */
    esp_log_level_set("zb_hub", ESP_LOG_INFO);
    esp_log_level_set("lcd", ESP_LOG_INFO);
    esp_log_level_set("portal", ESP_LOG_INFO);

    ESP_ERROR_CHECK(nvs_flash_init());
    display_start();
    wifi_start();
    /* Let the handshake finish before 802.15.4 takes the shared radio.
       Setup mode returns only after a network has been chosen and joined. */
    if (xEventGroupWaitBits(wifi_event_group(), WIFI_OK_BIT, pdFALSE, pdTRUE, pdMS_TO_TICKS(20000)) & WIFI_OK_BIT) {
        ESP_LOGI(TAG, "Wi-Fi up, starting Zigbee");
    } else {
        ESP_LOGW(TAG, "Wi-Fi still down after 20 s, starting Zigbee anyway");
    }

    /* Keep 802.15.4 off until setup is finished. It shares the radio and drops the hotspot. */
    esp_zb_platform_config_t pc = {
        .radio_config.radio_mode = ZB_RADIO_MODE_NATIVE,
        .host_config.host_connection_mode = ZB_HOST_CONNECTION_MODE_NONE,
    };
    ESP_ERROR_CHECK(esp_zb_platform_config(&pc));
    xTaskCreate(zigbee_task, "zigbee", 8192, NULL, 5, NULL);
    xTaskCreate(sender_task, "sender", 16384, NULL, 4, NULL);
    xTaskCreate(button_task, "button", 3072, NULL, 3, NULL);
}