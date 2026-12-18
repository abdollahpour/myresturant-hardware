#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <errno.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_wifi.h"
#include "esp_coexist.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_http_server.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "esp_partition.h"
#include "lwip/sockets.h"
#include "driver/gpio.h"
#include "display.h"
#include "portal.h"

/* First boot (no saved network): open hotspot + QR, phone opens a page,
   picks an SSID, types the password and the server address. Stored in NVS.
   Hold BOOT ten seconds to erase Wi-Fi, the Zigbee network, and saved settings. */

static const char *TAG = "portal";
#define NVS_NS "hubwifi"
#define WIFI_FAIL_BIT BIT1
#define MAX_NETS 16

static EventGroupHandle_t g_wifi_ev;
static QueueHandle_t s_join_q;
static SemaphoreHandle_t s_mu;
static httpd_handle_t s_httpd;

static char g_ssid[33];
static char g_pass[65];
static char g_server[192];
static volatile bool g_have_creds;
static volatile bool g_portal;
static volatile bool g_joining;
static volatile bool g_sta_up;
static volatile bool g_ui_ready;
static volatile int g_join_tries;

static char s_try_ssid[33];
static char s_try_pass[65];
static char s_try_server[192];
static volatile bool s_busy;
static volatile int s_err;

typedef struct {
    char ssid[33];
    char pass[65];
    char server[192];
} join_req_t;

typedef struct {
    char ssid[33];
    int8_t rssi;
    uint8_t auth;
} ap_item_t;

static ap_item_t s_items[MAX_NETS];
static int s_count;

static int s_dns_sock = -1;
static volatile bool s_dns_run;
static volatile bool s_dns_done;

EventGroupHandle_t wifi_event_group(void)
{
    return g_wifi_ev;
}

void wifi_forget(void)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READWRITE, &h) == ESP_OK) {
        nvs_erase_all(h);
        nvs_commit(h);
        nvs_close(h);
    }
    g_ssid[0] = 0;
    g_pass[0] = 0;
    g_server[0] = 0;
    g_have_creds = false;
}

static void erase_partition(const char *label)
{
    const esp_partition_t *part = esp_partition_find_first(
        ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_ANY, label);
    if (!part) {
        ESP_LOGW(TAG, "partition %s missing", label);
        return;
    }
    esp_err_t err = esp_partition_erase_range(part, 0, part->size);
    if (err != ESP_OK) ESP_LOGE(TAG, "erase %s: %s", label, esp_err_to_name(err));
}

void hub_factory_reset(void)
{
    ESP_LOGW(TAG, "Erasing Wi-Fi, Zigbee network, and saved settings");
    esp_err_t err = nvs_flash_erase();
    if (err != ESP_OK) ESP_LOGE(TAG, "nvs erase: %s", esp_err_to_name(err));
    erase_partition("zb_storage");
    gpio_num_t boot = (gpio_num_t)hub_boot_gpio();
    if (gpio_get_level(boot) == 0) {
        ESP_LOGW(TAG, "Release BOOT to restart");
        while (gpio_get_level(boot) == 0) vTaskDelay(pdMS_TO_TICKS(50));
    }
    esp_restart();
}

const char *wifi_server_url(void)
{
    return g_server;
}

static bool load_creds(void)
{
    g_ssid[0] = 0;
    g_pass[0] = 0;
    g_server[0] = 0;
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READONLY, &h) != ESP_OK) return false;
    size_t n = sizeof(g_ssid);
    esp_err_t err = nvs_get_str(h, "ssid", g_ssid, &n);
    n = sizeof(g_pass);
    if (err == ESP_OK && nvs_get_str(h, "pass", g_pass, &n) != ESP_OK) g_pass[0] = 0;
    n = sizeof(g_server);
    if (err == ESP_OK && nvs_get_str(h, "server", g_server, &n) != ESP_OK) g_server[0] = 0;
    nvs_close(h);
    return err == ESP_OK && g_ssid[0] != 0;
}

static void save_creds(const char *ssid, const char *pass, const char *server)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READWRITE, &h) != ESP_OK) {
        ESP_LOGE(TAG, "Could not store Wi-Fi");
        return;
    }
    nvs_set_str(h, "ssid", ssid);
    nvs_set_str(h, "pass", pass ? pass : "");
    nvs_set_str(h, "server", server ? server : "");
    nvs_commit(h);
    nvs_close(h);
}

static const char *wifi_auth_name(wifi_auth_mode_t mode)
{
    switch (mode) {
    case WIFI_AUTH_OPEN:            return "open";
    case WIFI_AUTH_WEP:             return "WEP";
    case WIFI_AUTH_WPA_PSK:         return "WPA";
    case WIFI_AUTH_WPA2_PSK:        return "WPA2";
    case WIFI_AUTH_WPA_WPA2_PSK:    return "WPA2";
    case WIFI_AUTH_WPA3_PSK:        return "WPA3";
    case WIFI_AUTH_WPA2_WPA3_PSK:   return "WPA3";
    default:                        return "secured";
    }
}

static const char *wifi_disc_hint(uint8_t reason)
{
    switch (reason) {
    case WIFI_REASON_AUTH_EXPIRE:              return "AP dropped auth (band steering or radio busy)";
    case WIFI_REASON_4WAY_HANDSHAKE_TIMEOUT:   return "handshake timed out (PMF/WPA3, or radio yielded to Zigbee)";
    case WIFI_REASON_NO_AP_FOUND:              return "SSID not heard on 2.4 GHz";
    case WIFI_REASON_AUTH_FAIL:                return "authentication rejected";
    case WIFI_REASON_ASSOC_FAIL:               return "association rejected";
    case WIFI_REASON_HANDSHAKE_TIMEOUT:        return "handshake timed out";
    case WIFI_REASON_CONNECTION_FAIL:          return "connection failed";
    case WIFI_REASON_NO_AP_FOUND_W_COMPATIBLE_SECURITY: return "AP security is not WPA2/WPA3";
    case WIFI_REASON_NO_AP_FOUND_IN_AUTHMODE_THRESHOLD: return "AP auth mode below threshold";
    default:                                   return "retrying";
    }
}

static void fill_sta(wifi_config_t *wc, const char *ssid, const char *pass)
{
    memset(wc, 0, sizeof(*wc));
    strncpy((char *)wc->sta.ssid, ssid ? ssid : "", sizeof(wc->sta.ssid) - 1);
    strncpy((char *)wc->sta.password, pass ? pass : "", sizeof(wc->sta.password) - 1);
    wc->sta.scan_method = WIFI_ALL_CHANNEL_SCAN;
    wc->sta.sort_method = WIFI_CONNECT_AP_BY_SIGNAL;
    wc->sta.threshold.authmode = WIFI_AUTH_OPEN;
    wc->sta.threshold.rssi = -127;
    wc->sta.pmf_cfg.capable = true;
}

static void wifi_evt(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    (void)arg;
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
        g_sta_up = true;
        esp_wifi_set_ps(g_portal ? WIFI_PS_NONE : WIFI_PS_MIN_MODEM);
        if (!g_portal && g_have_creds) {
            ESP_LOGI(TAG, "Wi-Fi started, joining \"%s\"", g_ssid);
            esp_wifi_connect();
        }
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_STOP) {
        g_sta_up = false;
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_CONNECTED) {
        wifi_event_sta_connected_t *c = (wifi_event_sta_connected_t *)data;
        ESP_LOGI(TAG, "Associated on ch %u as %s", c->channel, wifi_auth_name(c->authmode));
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        wifi_event_sta_disconnected_t *d = (wifi_event_sta_disconnected_t *)data;
        ESP_LOGW(TAG, "Wi-Fi disconnected, reason %u (%s), rssi %d",
                 d->reason, wifi_disc_hint(d->reason), d->rssi);
        xEventGroupClearBits(g_wifi_ev, WIFI_OK_BIT);
        if (g_portal) {
            if (g_joining && d->reason != WIFI_REASON_ASSOC_LEAVE) {
                if (g_join_tries < 4) {
                    g_join_tries++;
                    esp_wifi_connect();
                } else {
                    xEventGroupSetBits(g_wifi_ev, WIFI_FAIL_BIT);
                }
            }
            return;
        }
        if (g_ui_ready) display_set_wifi(false);
        if (g_have_creds && d->reason != WIFI_REASON_ASSOC_LEAVE) esp_wifi_connect();
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_AP_STACONNECTED) {
        ESP_LOGI(TAG, "Phone joined " PORTAL_SSID);
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_AP_STADISCONNECTED) {
        wifi_event_ap_stadisconnected_t *e = (wifi_event_ap_stadisconnected_t *)data;
        ESP_LOGW(TAG, "Phone left " PORTAL_SSID ", reason %u", e->reason);
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *e = (ip_event_got_ip_t *)data;
        ESP_LOGI(TAG, "Wi-Fi connected, IP: " IPSTR, IP2STR(&e->ip_info.ip));
        xEventGroupSetBits(g_wifi_ev, WIFI_OK_BIT);
        if (!g_portal) {
            g_ui_ready = true;
            display_set_wifi(true);
        }
    }
}

static void boot_prepare(void)
{
    gpio_num_t boot = (gpio_num_t)hub_boot_gpio();
    gpio_config_t io = {
        .pin_bit_mask = 1ULL << boot,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&io);
}

static int64_t s_boot_us;

/* True once BOOT has been held for ten seconds. */
static bool boot_held_long(void)
{
    gpio_num_t boot = (gpio_num_t)hub_boot_gpio();
    if (gpio_get_level(boot) != 0) {
        s_boot_us = 0;
        return false;
    }
    int64_t now = esp_timer_get_time();
    if (s_boot_us == 0) s_boot_us = now;
    return now - s_boot_us >= 10000000;
}

static void forget_if_boot_held(void)
{
    if (!boot_held_long()) return;
    hub_factory_reset();
}

static bool join_network(const char *ssid, const char *pass)
{
    wifi_config_t wc;
    fill_sta(&wc, ssid, pass);
    g_join_tries = 0;
    g_joining = true;
    xEventGroupClearBits(g_wifi_ev, WIFI_OK_BIT | WIFI_FAIL_BIT);
    esp_err_t err = esp_wifi_set_config(WIFI_IF_STA, &wc);
    if (err != ESP_OK) {
        g_joining = false;
        ESP_LOGE(TAG, "sta config: %s", esp_err_to_name(err));
        return false;
    }
    err = esp_wifi_connect();
    if (err != ESP_OK) {
        vTaskDelay(pdMS_TO_TICKS(200));
        err = esp_wifi_connect();
    }
    if (err != ESP_OK) {
        g_joining = false;
        ESP_LOGW(TAG, "connect: %s", esp_err_to_name(err));
        return false;
    }

    int left = 20000;
    while (left > 0) {
        EventBits_t bits = xEventGroupWaitBits(g_wifi_ev, WIFI_OK_BIT | WIFI_FAIL_BIT,
                                                pdFALSE, pdFALSE, pdMS_TO_TICKS(200));
        if (bits & WIFI_OK_BIT) {
            g_joining = false;
            return true;
        }
        if (bits & WIFI_FAIL_BIT) {
            g_joining = false;
            return false;
        }
        forget_if_boot_held();
        left -= 200;
    }
    g_joining = false;
    return (xEventGroupGetBits(g_wifi_ev) & WIFI_OK_BIT) != 0;
}

static void scan_networks(void)
{
    wifi_scan_config_t cfg = {
        .show_hidden = true,
        .scan_type = WIFI_SCAN_TYPE_ACTIVE,
    };
    esp_err_t err = esp_wifi_scan_start(&cfg, true);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "scan: %s", esp_err_to_name(err));
        vTaskDelay(pdMS_TO_TICKS(300));
        err = esp_wifi_scan_start(&cfg, true);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "scan retry: %s", esp_err_to_name(err));
            return;
        }
    }

    static wifi_ap_record_t recs[MAX_NETS];
    uint16_t n = MAX_NETS;
    if (esp_wifi_scan_get_ap_records(&n, recs) != ESP_OK) return;

    s_count = 0;
    for (int i = 0; i < (int)n && s_count < MAX_NETS; i++) {
        char name[33];
        memcpy(name, recs[i].ssid, 32);
        name[32] = 0;
        if (name[0] == 0 || strcmp(name, PORTAL_SSID) == 0) continue;
        bool dup = false;
        for (int j = 0; j < s_count; j++) {
            if (strcmp(s_items[j].ssid, name) == 0) dup = true;
        }
        if (dup) continue;
        strncpy(s_items[s_count].ssid, name, sizeof(s_items[s_count].ssid) - 1);
        s_items[s_count].ssid[sizeof(s_items[s_count].ssid) - 1] = 0;
        s_items[s_count].rssi = recs[i].rssi;
        s_items[s_count].auth = recs[i].authmode;
        s_count++;
    }
    ESP_LOGI(TAG, "Saw %d networks on 2.4 GHz", s_count);
}

static int hex_nibble(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

static void url_decode(char *s)
{
    char *r = s;
    char *w = s;
    while (*r) {
        if (*r == '+') {
            *w++ = ' ';
            r++;
        } else if (*r == '%' && hex_nibble(r[1]) >= 0 && hex_nibble(r[2]) >= 0) {
            *w++ = (char)(hex_nibble(r[1]) * 16 + hex_nibble(r[2]));
            r += 3;
        } else {
            *w++ = *r++;
        }
    }
    *w = 0;
}

static bool form_get(const char *body, const char *key, char *out, size_t n)
{
    size_t klen = strlen(key);
    const char *p = body;
    out[0] = 0;
    while (*p) {
        if (strncmp(p, key, klen) == 0 && p[klen] == '=') {
            p += klen + 1;
            size_t i = 0;
            while (*p && *p != '&' && i + 1 < n) out[i++] = *p++;
            out[i] = 0;
            url_decode(out);
            return true;
        }
        while (*p && *p != '&') p++;
        if (*p == '&') p++;
    }
    return false;
}

static void html_escape(const char *in, char *out, size_t n)
{
    size_t o = 0;
    for (const char *p = in; *p && o + 6 < n; p++) {
        const char *rep = NULL;
        if (*p == '&') rep = "&amp;";
        else if (*p == '<') rep = "&lt;";
        else if (*p == '>') rep = "&gt;";
        else if (*p == '"') rep = "&quot;";
        else if (*p == '\'') rep = "&#39;";
        if (rep) {
            size_t len = strlen(rep);
            memcpy(out + o, rep, len);
            o += len;
        } else if ((unsigned char)*p >= 32) {
            out[o++] = *p;
        }
    }
    out[o] = 0;
}

static const char *PAGE_HEAD =
    "<!doctype html><html><head><meta charset=utf-8>"
    "<meta name=viewport content=\"width=device-width,initial-scale=1\">"
    "<title>Zigbee Hub</title><style>"
    "body{font:18px sans-serif;margin:1.2rem;background:#111;color:#eee}"
    "h1{font-size:1.35rem}button,select,input{font-size:1.05rem;width:100%;"
    "padding:.7rem;margin:.35rem 0;box-sizing:border-box}"
    "button{background:#0b8;color:#042;border:0;border-radius:10px;font-weight:700}"
    "a{color:#8df}.err{color:#f96}p{line-height:1.35}"
    "</style></head><body><h1>Zigbee Hub</h1>";

static const char *err_text(int err)
{
    if (err == 1) return "That password did not work. Try again.";
    if (err == 2) return "Choose a network, or type its name.";
    if (err == 3) return "Password needs 8 characters, or leave it empty for an open network.";
    if (err == 4) return "Still busy from the last try. Wait, then refresh.";
    if (err == 5) return "Enter the server URL, like https://restaurant.abdollahpour.com.";
    return NULL;
}

static void trim_spaces(char *s)
{
    char *a = s;
    while (*a == ' ' || *a == '\t') a++;
    if (a != s) memmove(s, a, strlen(a) + 1);
    size_t n = strlen(s);
    while (n && (s[n - 1] == ' ' || s[n - 1] == '\t')) s[--n] = 0;
}

/* Keeps the URL as typed. It must already be http:// or https:// with a host. */
static bool normalize_server(char *s, size_t n)
{
    trim_spaces(s);
    if (!s[0] || strchr(s, ' ')) return false;
    char *sep = strstr(s, "://");
    if (!sep || sep == s || sep[3] == 0 || sep[3] == '/') return false;
    if (strstr(sep + 3, "://")) return false;
    for (char *p = s; p < sep; p++) {
        if (*p >= 'A' && *p <= 'Z') *p = (char)(*p - 'A' + 'a');
    }
    size_t scheme = (size_t)(sep - s);
    if (!((scheme == 4 && memcmp(s, "http", 4) == 0) ||
          (scheme == 5 && memcmp(s, "https", 5) == 0))) return false;
    return strlen(s) < n;
}

/* Phones drop the hotspot if the captive-portal check gets a chunked reply. */
static esp_err_t send_html(httpd_req_t *req, const char *html)
{
    httpd_resp_set_status(req, "200 OK");
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    httpd_resp_set_hdr(req, "Connection", "close");
    return httpd_resp_send(req, html, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t send_connecting(httpd_req_t *req, const char *ssid)
{
    char esc[160];
    char page[1200];
    html_escape(ssid && ssid[0] ? ssid : "the network", esc, sizeof(esc));
    snprintf(page, sizeof(page),
             "%s<p>Joining <b>%s</b>.</p>"
             "<p>This phone may drop off " PORTAL_SSID " while that happens. "
             "If that network disappears from the list, setup is done. "
             "If it is still there, reconnect and refresh to try again.</p>"
             "</body></html>",
             PAGE_HEAD, esc);
    return send_html(req, page);
}

static esp_err_t send_form(httpd_req_t *req, int err, bool rescan)
{
    ap_item_t local[MAX_NETS];
    int n = 0;
    xSemaphoreTake(s_mu, portMAX_DELAY);
    if (rescan || s_count == 0) scan_networks();
    n = s_count;
    if (n > MAX_NETS) n = MAX_NETS;
    memcpy(local, s_items, (size_t)n * sizeof(local[0]));
    xSemaphoreGive(s_mu);

    char *page = malloc(6144);
    if (!page) return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "busy");
    size_t used = 0;
    page[0] = 0;
#define PAGE_ADD(s) do { \
        const char *_s = (s); \
        size_t _n = strlen(_s); \
        if (used + _n + 1 < 6144) { memcpy(page + used, _s, _n); used += _n; page[used] = 0; } \
    } while (0)
    PAGE_ADD(PAGE_HEAD);
    const char *msg = err_text(err);
    if (msg) {
        PAGE_ADD("<p class=err>");
        PAGE_ADD(msg);
        PAGE_ADD("</p>");
    }
    PAGE_ADD("<p>Choose a 2.4 GHz network, its password, and the server that receives readings.</p>"
             "<form method=POST action=/connect>"
             "<select name=ssid><option value=\"\">Select a network</option>");
    for (int i = 0; i < n; i++) {
        char esc[180];
        char line[420];
        html_escape(local[i].ssid, esc, sizeof(esc));
        snprintf(line, sizeof(line),
                 "<option value=\"%s\">%s (%s, %d dBm)</option>",
                 esc, esc, wifi_auth_name((wifi_auth_mode_t)local[i].auth), (int)local[i].rssi);
        PAGE_ADD(line);
    }
    PAGE_ADD("</select>"
             "<input name=manual maxlength=31 placeholder=\"Or type the network name\">"
             "<input name=pass type=password maxlength=63 placeholder=\"Password\">"
             "<input name=server type=url required maxlength=180 "
             "placeholder=\"https://restaurant.abdollahpour.com\" "
             "autocapitalize=off autocomplete=url>"
             "<button type=submit>Connect</button></form>"
             "<p><a href=\"/?refresh=1\">Refresh networks</a></p></body></html>");
#undef PAGE_ADD
    esp_err_t sent = send_html(req, page);
    free(page);
    return sent;
}

static esp_err_t root_get(httpd_req_t *req)
{
    ESP_LOGI(TAG, "Page %s", req->uri);
    if (s_busy) return send_connecting(req, s_try_ssid);
    int err = s_err;
    bool rescan = false;
    if (strcmp(req->uri, "/") == 0) {
        char query[48];
        char val[8];
        if (httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK) {
            if (httpd_query_key_value(query, "err", val, sizeof(val)) == ESP_OK) err = atoi(val);
            if (httpd_query_key_value(query, "refresh", val, sizeof(val)) == ESP_OK) rescan = true;
        }
    }
    return send_form(req, err, rescan);
}

static esp_err_t connect_post(httpd_req_t *req)
{
    if (s_busy) return send_connecting(req, s_try_ssid);

    char body[1024];
    int total = req->content_len;
    if (total < 0 || total >= (int)sizeof(body)) {
        s_err = 2;
        httpd_resp_set_status(req, "303 See Other");
        httpd_resp_set_hdr(req, "Location", "/?err=2");
        httpd_resp_send(req, "Try again", HTTPD_RESP_USE_STRLEN);
        return ESP_OK;
    }
    int got = 0;
    while (got < total) {
        int r = httpd_req_recv(req, body + got, (size_t)(total - got));
        if (r == HTTPD_SOCK_ERR_TIMEOUT) continue;
        if (r <= 0) return ESP_FAIL;
        got += r;
    }
    body[got] = 0;

    char ssid[33], manual[33], pass[65], server[192];
    form_get(body, "ssid", ssid, sizeof(ssid));
    form_get(body, "manual", manual, sizeof(manual));
    form_get(body, "pass", pass, sizeof(pass));
    form_get(body, "server", server, sizeof(server));
    if (manual[0]) {
        strncpy(ssid, manual, sizeof(ssid) - 1);
        ssid[sizeof(ssid) - 1] = 0;
    }
    if (strlen(ssid) > 31) ssid[31] = 0;
    if (strlen(pass) > 63) pass[63] = 0;
    if (!ssid[0]) {
        s_err = 2;
        httpd_resp_set_status(req, "303 See Other");
        httpd_resp_set_hdr(req, "Location", "/?err=2");
        httpd_resp_send(req, "Pick a network", HTTPD_RESP_USE_STRLEN);
        return ESP_OK;
    }
    if (pass[0] && strlen(pass) < 8) {
        s_err = 3;
        httpd_resp_set_status(req, "303 See Other");
        httpd_resp_set_hdr(req, "Location", "/?err=3");
        httpd_resp_send(req, "Password too short", HTTPD_RESP_USE_STRLEN);
        return ESP_OK;
    }
    if (!normalize_server(server, sizeof(server))) {
        s_err = 5;
        httpd_resp_set_status(req, "303 See Other");
        httpd_resp_set_hdr(req, "Location", "/?err=5");
        httpd_resp_send(req, "Need a server", HTTPD_RESP_USE_STRLEN);
        return ESP_OK;
    }

    snprintf(s_try_ssid, sizeof(s_try_ssid), "%s", ssid);
    snprintf(s_try_pass, sizeof(s_try_pass), "%s", pass);
    snprintf(s_try_server, sizeof(s_try_server), "%s", server);
    s_err = 0;
    s_busy = true;
    esp_err_t sent = send_connecting(req, s_try_ssid);

    join_req_t job = {0};
    snprintf(job.ssid, sizeof(job.ssid), "%s", ssid);
    snprintf(job.pass, sizeof(job.pass), "%s", pass);
    snprintf(job.server, sizeof(job.server), "%s", server);
    if (xQueueSend(s_join_q, &job, 0) != pdTRUE) {
        s_busy = false;
        s_err = 4;
    }
    return sent;
}

static int dns_reply(uint8_t *buf, int len, int cap, uint32_t ip_nbo)
{
    if (len < 12) return -1;
    uint16_t flags = (uint16_t)((buf[2] << 8) | buf[3]);
    if (flags & 0x7800) return -1;
    if (((buf[4] << 8) | buf[5]) < 1) return -1;

    int i = 12;
    while (i < len) {
        if (buf[i] == 0) {
            i++;
            break;
        }
        if ((buf[i] & 0xC0) == 0xC0) return -1;
        i += (int)buf[i] + 1;
    }
    if (i + 4 > len) return -1;
    uint16_t qtype = (uint16_t)((buf[i] << 8) | buf[i + 1]);
    i += 4;

    buf[2] = (uint8_t)(0x84 | ((flags & 0x0100) ? 0x01 : 0x00));
    buf[3] = 0x00;
    buf[4] = 0x00;
    buf[5] = 0x01;
    buf[6] = 0x00;
    buf[7] = 0x00;
    buf[8] = 0x00;
    buf[9] = 0x00;
    buf[10] = 0x00;
    buf[11] = 0x00;
    if (qtype != 1) return i;
    if (i + 16 > cap) return -1;
    buf[7] = 0x01;
    uint8_t *a = buf + i;
    a[0] = 0xC0;
    a[1] = 0x0C;
    a[2] = 0x00;
    a[3] = 0x01;
    a[4] = 0x00;
    a[5] = 0x01;
    a[6] = 0x00;
    a[7] = 0x00;
    a[8] = 0x00;
    a[9] = 60;
    a[10] = 0x00;
    a[11] = 4;
    memcpy(a + 12, &ip_nbo, 4);
    return i + 16;
}

static void dns_task(void *arg)
{
    uint32_t ip = (uint32_t)(uintptr_t)arg;
    int sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);
    if (sock < 0) {
        ESP_LOGE(TAG, "DNS socket failed");
        s_dns_done = true;
        vTaskDelete(NULL);
        return;
    }
    int yes = 1;
    setsockopt(sock, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof(yes));
    struct sockaddr_in addr = {0};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(53);
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    if (bind(sock, (struct sockaddr *)&addr, sizeof(addr)) != 0) {
        ESP_LOGE(TAG, "DNS bind failed: errno %d", errno);
        close(sock);
        s_dns_done = true;
        vTaskDelete(NULL);
        return;
    }
    s_dns_sock = sock;
    ESP_LOGI(TAG, "Setup DNS on port 53");
    while (s_dns_run) {
        uint8_t buf[512];
        struct sockaddr_in from;
        socklen_t flen = sizeof(from);
        int len = recvfrom(sock, buf, sizeof(buf), 0, (struct sockaddr *)&from, &flen);
        if (len < 0) {
            if (!s_dns_run) break;
            continue;
        }
        int n = dns_reply(buf, len, (int)sizeof(buf), ip);
        if (n > 0) sendto(sock, buf, (size_t)n, 0, (struct sockaddr *)&from, flen);
    }
    close(sock);
    s_dns_sock = -1;
    s_dns_done = true;
    vTaskDelete(NULL);
}

static void dns_start(uint32_t ip)
{
    s_dns_run = true;
    s_dns_done = false;
    if (xTaskCreate(dns_task, "dns", 4096, (void *)(uintptr_t)ip, 4, NULL) != pdPASS) {
        s_dns_run = false;
        s_dns_done = true;
    }
}

static void dns_stop(void)
{
    s_dns_run = false;
    if (s_dns_sock >= 0) shutdown(s_dns_sock, SHUT_RDWR);
    for (int i = 0; i < 50 && !s_dns_done; i++) vTaskDelay(pdMS_TO_TICKS(20));
}

static void set_captive_dhcp(void)
{
    esp_netif_t *netif = esp_netif_get_handle_from_ifkey("WIFI_AP_DEF");
    if (!netif) return;
    static char uri[] = "http://192.168.4.1/";
    esp_netif_dhcps_stop(netif);
    esp_err_t err = esp_netif_dhcps_option(netif, ESP_NETIF_OP_SET,
                                           ESP_NETIF_CAPTIVEPORTAL_URI, uri, strlen(uri));
    if (err != ESP_OK) ESP_LOGW(TAG, "captive option: %s", esp_err_to_name(err));
    esp_netif_dhcps_start(netif);
}

static void leave_portal(const char *ssid, const char *pass, const char *server)
{
    strncpy(g_ssid, ssid, sizeof(g_ssid) - 1);
    g_ssid[sizeof(g_ssid) - 1] = 0;
    strncpy(g_pass, pass ? pass : "", sizeof(g_pass) - 1);
    g_pass[sizeof(g_pass) - 1] = 0;
    strncpy(g_server, server ? server : "", sizeof(g_server) - 1);
    g_server[sizeof(g_server) - 1] = 0;
    save_creds(g_ssid, g_pass, g_server);

    if (s_httpd) {
        httpd_stop(s_httpd);
        s_httpd = NULL;
    }
    dns_stop();

    g_joining = false;
    wifi_config_t wc;
    fill_sta(&wc, g_ssid, g_pass);
    /* Stay in portal mode across the stop so a disconnect does not redraw the screen. */
    esp_wifi_stop();
    g_have_creds = true;
    g_portal = false;
    xEventGroupClearBits(g_wifi_ev, WIFI_OK_BIT | WIFI_FAIL_BIT);
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wc));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_LOGI(TAG, "Setup done, joining \"%s\", server %s", g_ssid, g_server);
}

static esp_err_t redirect_root(httpd_req_t *req, httpd_err_code_t err)
{
    (void)err;
    httpd_resp_set_status(req, "302 Temporary Redirect");
    httpd_resp_set_hdr(req, "Location", "/");
    httpd_resp_send(req, "Open /", HTTPD_RESP_USE_STRLEN);
    return ESP_OK;
}

static void start_page(void)
{
    esp_log_level_set("httpd_uri", ESP_LOG_ERROR);
    esp_log_level_set("httpd_txrx", ESP_LOG_ERROR);
    esp_log_level_set("httpd_parse", ESP_LOG_ERROR);

    httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
    cfg.server_port = 80;
    cfg.stack_size = 8192;
    cfg.max_open_sockets = 4;
    cfg.lru_purge_enable = true;
    cfg.uri_match_fn = httpd_uri_match_wildcard;
    cfg.max_uri_handlers = 8;

    if (httpd_start(&s_httpd, &cfg) != ESP_OK) {
        ESP_LOGE(TAG, "Setup page failed to start");
        s_httpd = NULL;
        return;
    }
    httpd_uri_t post = {
        .uri = "/connect",
        .method = HTTP_POST,
        .handler = connect_post,
    };
    httpd_uri_t get = {
        .uri = "/*",
        .method = HTTP_GET,
        .handler = root_get,
    };
    httpd_register_uri_handler(s_httpd, &post);
    httpd_register_uri_handler(s_httpd, &get);
    httpd_register_err_handler(s_httpd, HTTPD_404_NOT_FOUND, redirect_root);
    httpd_register_err_handler(s_httpd, HTTPD_405_METHOD_NOT_ALLOWED, redirect_root);
}

/* A 40 MHz hotspot is what the phone joined last time, then left a second later. */
static void lock_ap_radio(void)
{
    esp_err_t err = esp_wifi_set_protocol(WIFI_IF_AP,
        WIFI_PROTOCOL_11B | WIFI_PROTOCOL_11G | WIFI_PROTOCOL_11N);
    if (err != ESP_OK) ESP_LOGW(TAG, "ap protocol: %s", esp_err_to_name(err));
    err = esp_wifi_set_bandwidth(WIFI_IF_AP, WIFI_BW_HT20);
    if (err != ESP_OK) ESP_LOGW(TAG, "ap bandwidth: %s", esp_err_to_name(err));
    err = esp_wifi_set_channel(6, WIFI_SECOND_CHAN_NONE);
    if (err != ESP_OK) ESP_LOGW(TAG, "ap channel: %s", esp_err_to_name(err));
    esp_wifi_set_ps(WIFI_PS_NONE);
    esp_coex_preference_set(ESP_COEX_PREFER_WIFI);
}

static void run_portal(void)
{
    wifi_config_t ap = {0};
    strncpy((char *)ap.ap.ssid, PORTAL_SSID, sizeof(ap.ap.ssid) - 1);
    ap.ap.ssid_len = strlen(PORTAL_SSID);
    ap.ap.channel = 6;
    ap.ap.max_connection = 4;
    ap.ap.authmode = WIFI_AUTH_OPEN;
    ap.ap.beacon_interval = 100;

    wifi_config_t sta;
    fill_sta(&sta, "", "");
    g_portal = true;
    g_have_creds = false;
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_APSTA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &ap));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &sta));
    ESP_ERROR_CHECK(esp_wifi_start());
    lock_ap_radio();
    set_captive_dhcp();

    for (int i = 0; i < 30 && !g_sta_up; i++) vTaskDelay(pdMS_TO_TICKS(100));
    /* Scan before the QR is on screen. A scan hops the radio and drops a phone. */
    xSemaphoreTake(s_mu, portMAX_DELAY);
    scan_networks();
    xSemaphoreGive(s_mu);
    lock_ap_radio();

    esp_netif_ip_info_t ip = {0};
    esp_netif_get_ip_info(esp_netif_get_handle_from_ifkey("WIFI_AP_DEF"), &ip);
    if (ip.ip.addr == 0) ip.ip.addr = esp_netif_htonl(ESP_IP4TOADDR(192, 168, 4, 1));
    ESP_LOGI(TAG, "Setup network \"" PORTAL_SSID "\" at " IPSTR, IP2STR(&ip.ip));

    dns_start(ip.ip.addr);
    start_page();
    if (!s_httpd) {
        dns_stop();
        return;
    }
    display_show_portal();

    for (;;) {
        forget_if_boot_held();
        if (s_try_ssid[0] && (xEventGroupGetBits(g_wifi_ev) & WIFI_OK_BIT) && !s_busy) {
            leave_portal(s_try_ssid, s_try_pass, s_try_server);
            return;
        }
        join_req_t job;
        if (xQueueReceive(s_join_q, &job, pdMS_TO_TICKS(100)) != pdTRUE) continue;
        vTaskDelay(pdMS_TO_TICKS(400));
        display_portal_note("JOINING");
        ESP_LOGI(TAG, "Joining \"%s\"", job.ssid);
        if (join_network(job.ssid, job.pass)) {
            leave_portal(job.ssid, job.pass, job.server);
            return;
        }
        ESP_LOGW(TAG, "Could not join \"%s\"", job.ssid);
        s_err = 1;
        s_busy = false;
        display_portal_note("TRY AGAIN");
    }
}

static void start_sta(void)
{
    wifi_config_t wc;
    fill_sta(&wc, g_ssid, g_pass);
    g_have_creds = true;
    g_portal = false;
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wc));
    ESP_ERROR_CHECK(esp_wifi_start());
}

void wifi_start(void)
{
    g_wifi_ev = xEventGroupCreate();
    s_join_q = xQueueCreate(1, sizeof(join_req_t));
    s_mu = xSemaphoreCreateMutex();
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();
    esp_netif_create_default_wifi_ap();
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_wifi_restore());
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    ESP_ERROR_CHECK(esp_coex_wifi_i154_enable());
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, wifi_evt, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, wifi_evt, NULL));

    boot_prepare();
    gpio_num_t boot = (gpio_num_t)hub_boot_gpio();
    if (gpio_get_level(boot) == 0) {
        ESP_LOGW(TAG, "Hold BOOT for 10 s to erase Wi-Fi and Zigbee");
        while (gpio_get_level(boot) == 0 && !boot_held_long()) vTaskDelay(pdMS_TO_TICKS(50));
        if (gpio_get_level(boot) == 0) hub_factory_reset();
    }

    if (load_creds()) {
        ESP_LOGI(TAG, "Saved network \"%s\", server %s", g_ssid,
                 g_server[0] ? g_server : "(none)");
        start_sta();
        return;
    }
    ESP_LOGW(TAG, "No saved network, starting setup");
    run_portal();
}
