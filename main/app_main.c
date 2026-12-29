#include <string.h>
#include <stdio.h>
#include <stdbool.h>
#include <stdlib.h>
#include <stdint.h>
#include <math.h>

#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/timers.h>
#include <freertos/event_groups.h>

#include "esp_system.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "nvs.h"

#include "esp_event.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "esp_http_server.h"
#include "esp_err.h"
#include "esp_timer.h"

#include "cJSON.h"

#include "lwip/inet.h"
#include "lwip/netdb.h"
#include "lwip/sockets.h"

#include "ping/ping_sock.h"

#include "ws2812_led.h"
#include "status_led.h"
/* removed iot_button/app_reset - we handle button ourselves */

#include "esp_radar.h"
#include "esp_ping.h"

#include "driver/gpio.h"

#ifdef CONFIG_IDF_TARGET_ESP32C3
#define BUTTON_GPIO                      GPIO_NUM_8
#else
#define BUTTON_GPIO                      GPIO_NUM_0
#endif

#define BUTTON_WIFI_RESET_TIMEOUT        3
#define BUTTON_FACTORY_RESET_TIMEOUT     5
#define AUTO_CALIBRATE_RAPORT_INTERVAL   5

#define RADAR_PING_DATA_INTERVAL         10
#define RADAR_DETECT_BUFF_MAX_SIZE       16

// NEW: Reconnect attempts interval
#define RECONNECT_INTERVAL_MS            10000 

static const char *TAG = "app_main";

/* NVS keys */
#define NVS_NAMESPACE          "wifi_radar"
#define NVS_KEY_DETECT_CONFIG  "detect_config"
#define NVS_KEY_WIFI_CFG       "wifi_cfg"
/* optional admin password key */
#define NVS_KEY_ADMIN_PASS     "admin_pass"
#define NVS_KEY_WS2812_PIN     "ws2812_pin"
#define NVS_KEY_SOMEONE_PIN    "someone_pin"
#define NVS_KEY_MOVE_PIN       "move_pin"
/* NEW: LED enable/disable key */
#define NVS_KEY_LED_ENABLE     "led_enable"

/* SoftAP - these defines are now used for a fallback config mode */
#define SOFTAP_SSID            "WaveSight"
#define SOFTAP_PASS            "configureme"
#define SOFTAP_CHANNEL         6
#define SOFTAP_MAX_CONN        4
#define SOFTAP_AUTHMODE        WIFI_AUTH_WPA2_PSK

/* Wi-Fi event bits */
static EventGroupHandle_t s_wifi_event_group;
const int WIFI_CONNECTED_BIT = BIT0;
// NEW: A new event bit to signal that the reconnection task should start
const int WIFI_DISCONNECTED_BIT = BIT1;

/* Radar config */
typedef struct {
    bool threshold_calibrate;
    uint8_t threshold_calibrate_timeout;
    float someone_timeout;
    float move_threshold;
    uint8_t filter_window;
    uint8_t filter_count;
} radar_detect_config_t;

static radar_detect_config_t g_detect_config = {
    .threshold_calibrate = false,
    .threshold_calibrate_timeout = 60,
    .someone_timeout = 3 * 60,
    .move_threshold      = 0.2000,
    .filter_window       = 5,
    .filter_count        = 2,
};

typedef struct {
    char ssid[33];
    char pass[65];
} wifi_cfg_t;

static nvs_handle_t g_nvs_handle = 0;

static TimerHandle_t g_auto_calibrate_timerhandle = NULL;
static TimerHandle_t g_calib_led_timerhandle = NULL; /* LED blink timer */
static int32_t g_auto_calibrate_timerleft = 0;

static float g_someone_threshold = 0.002f; /* used by radar_cb */

/* status for UI */
static bool g_someone_status = false;
static bool g_move_status = false;
static uint32_t g_last_report_ts = 0;

/* Last detected movement, for the status LED */
static volatile bool g_movement_seen = false;
static volatile uint32_t g_last_movement_ms = 0;

/* HTTP server handle */
static httpd_handle_t s_http_server = NULL;

/* NEW: No-config breathing LED timer */
static TimerHandle_t g_no_config_led_timerhandle = NULL;
static TimerHandle_t g_disconnected_led_timerhandle = NULL;  // New timer for disconnected state
// NEW FIX: A new timer for SoftAP/config mode LED (breathing blue)
static TimerHandle_t g_softap_led_timerhandle = NULL;
static TaskHandle_t s_reconnect_task_handle = NULL;

/* NEW: LED enabled flag */
static bool g_led_enabled = true;

/* Pin configurations */
static gpio_num_t g_ws2812_pin = GPIO_NUM_2; // Default WS2812 pin
static gpio_num_t g_someone_pin = GPIO_NUM_4; // Default someone detected pin
static gpio_num_t g_move_pin = GPIO_NUM_5; // Default movement detected pin

/* Button + SoftAP toggle helpers */
static QueueHandle_t g_button_evt_queue = NULL;
static TaskHandle_t g_button_task_handle = NULL;
static bool g_softap_mode = false; // current softap/config mode state

/* forward decls */
static esp_err_t radar_start(void);
static esp_err_t ping_router_start(uint32_t interval_ms);
static void start_softap(void); 
static esp_err_t wifi_sta_connect_from_nvs(void);
static void stop_softap_only(void); 
static void start_webserver(void);
static esp_err_t read_req_body(httpd_req_t *req, char **out_buf);
static void start_calib_led_timer(void);
static void stop_calib_led_timer_and_off(void);

static void schedule_restart_ms(int ms); // forward declare restart helper
static void wifi_reconnect_task(void *pvParameters);

/* New forward decls for button handling */
static void IRAM_ATTR gpio_button_isr(void *arg);
static void button_task(void *pvParameters);
static void enter_softap_mode(void);
static void exit_softap_mode(void);

/* NEW: Global session tokens for multiple sessions */
#define MAX_SESSIONS 10
static char g_session_tokens[MAX_SESSIONS][33] = {0};  // Array for multiple tokens
static int g_active_sessions = 0;

static float g_current_jitter = 0.0f;

/* LED helper: sets RGB only if LED enabled, otherwise off */
static void set_led_rgb_if_enabled(uint8_t r, uint8_t g, uint8_t b) {
    if (g_led_enabled) {
        ws2812_led_set_rgb(r, g, b);
    } else {
        ws2812_led_set_rgb(0, 0, 0);
    }
}

/* ============== Auth helpers ============== */
/* NEW: Generate random token */
static void generate_session_token(char *token_buf, size_t buf_size) {
    uint32_t r1 = esp_random();
    uint32_t r2 = esp_random();
    uint32_t r3 = esp_random();
    uint32_t r4 = esp_random();
    snprintf(token_buf, buf_size, "%08x%08x%08x%08x", r1, r2, r3, r4);
}

/* NEW: Add a new session token if space available */
static bool add_session_token(const char *token) {
    if (g_active_sessions < MAX_SESSIONS) {
        strncpy(g_session_tokens[g_active_sessions], token, 33);
        g_active_sessions++;
    } else {
        for (int i = 1; i < MAX_SESSIONS; i++) {
            strcpy(g_session_tokens[i-1], g_session_tokens[i]);
        }
        strncpy(g_session_tokens[MAX_SESSIONS-1], token, 33);
    }
    return true;
}

/* NEW: Remove a session token */
static void remove_session_token(const char *token) {
    for (int i = 0; i < g_active_sessions; i++) {
        if (strcmp(g_session_tokens[i], token) == 0) {
            // Shift remaining tokens
            for (int j = i; j < g_active_sessions - 1; j++) {
                strcpy(g_session_tokens[j], g_session_tokens[j + 1]);
            }
            memset(g_session_tokens[g_active_sessions - 1], 0, 33);
            g_active_sessions--;
            break;
        }
    }
}

/* NEW: Check session cookie against active tokens */
static bool check_session_cookie(httpd_req_t *req) {
    char cookie_hdr[128] = {0};
    if (httpd_req_get_hdr_value_str(req, "Cookie", cookie_hdr, sizeof(cookie_hdr)) != ESP_OK) {
        return false;
    }
    // Parse for "session=tokenvalue"
    char *session_start = strstr(cookie_hdr, "session=");
    if (!session_start) return false;
    session_start += strlen("session=");  // Skip to value
    char session_value[33] = {0};
    snprintf(session_value, sizeof(session_value), "%s", session_start);  // Crude parse (assumes no other cookies or ';')
    char *semicolon = strchr(session_value, ';');
    if (semicolon) *semicolon = '\0';  // Trim if needed

    for (int i = 0; i < g_active_sessions; i++) {
        if (strcmp(session_value, g_session_tokens[i]) == 0) {
            return true;
        }
    }
    return false;
}

/* send 401 unauthorized JSON and return false; otherwise true */
static bool require_auth_or_respond_401(httpd_req_t *req) {
    if (check_session_cookie(req)) return true;

    httpd_resp_set_status(req, "401 Unauthorized");
    httpd_resp_set_type(req, "application/json");
    cJSON *root = cJSON_CreateObject();
    cJSON_AddStringToObject(root, "error", "unauthorized");
    char *s = cJSON_PrintUnformatted(root);
    if (s) {
        httpd_resp_sendstr(req, s);
        free(s);
    } else {
        httpd_resp_sendstr(req, "{\"error\":\"unauthorized\"}");
    }
    cJSON_Delete(root);
    return false;
}

/* ============================================================================ */
/* Web UI (HTML, CSS, JS) – Apple Liquid Glass design                           */
/* ============================================================================ */
static const char* HTML_CONTENT = R"rawliteral(
<!DOCTYPE html>
<html lang="en">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <title>WaveSight</title>
  <style>
    :root {
      --bg: #07070e;
      --surface: rgba(255,255,255,0.03);
      --glass-bg: rgba(255,255,255,0.04);
      --glass-border: rgba(255,255,255,0.07);
      --glass-hover: rgba(255,255,255,0.08);
      --text-primary: #eef3ff;
      --text-secondary: #99aabb;
      --muted: #667788;
      --accent: #00c6ff;
      --accent-glow: rgba(0,198,255,0.3);
      --green: #2ecc71;
      --red: #e74c3c;
      --yellow: #f1c40f;
      --input-bg: rgba(0,0,0,0.4);
      --input-border: rgba(255,255,255,0.1);
      --radius-lg: 24px;
      --radius-md: 16px;
      --radius-sm: 10px;
      --shadow-card: 0 8px 32px rgba(0,0,0,0.5), inset 0 1px 0 rgba(255,255,255,0.03);
      --shadow-hover: 0 12px 40px rgba(0,0,0,0.7), inset 0 1px 0 rgba(255,255,255,0.05);
    }

    * { box-sizing: border-box; margin: 0; padding: 0; }

    body {
      min-height: 100vh;
      background: linear-gradient(-45deg, #07070e, #0e1a2e, #1e0e2e, #0a0a1a);
      background-size: 400% 400%;
      animation: gradientShift 20s ease infinite;
      font-family: 'Inter', system-ui, -apple-system, BlinkMacSystemFont, 'SF Pro Display', 'Segoe UI', Roboto, sans-serif;
      color: var(--text-primary);
      display: flex;
      flex-direction: column;
      align-items: center;
      -webkit-font-smoothing: antialiased;
      overflow-x: hidden;
      position: relative;
    }

    @keyframes gradientShift {
      0% { background-position: 0% 50%; }
      50% { background-position: 100% 50%; }
      100% { background-position: 0% 50%; }
    }

    .wrapper {
      width: 100%;
      max-width: 1000px;
      padding: 2rem 1rem;
      margin-top: 3rem;
      position: relative;
      z-index: 1;
    }

    .nav {
      position: relative;
      display: flex;
      flex-wrap: wrap;
      align-items: center;
      gap: 1rem;
      margin-bottom: 2rem;
      background: var(--surface);
      backdrop-filter: blur(24px);
      -webkit-backdrop-filter: blur(24px);
      border-radius: var(--radius-lg);
      padding: 0.8rem 1.5rem;
      border: 1px solid var(--glass-border);
      box-shadow: var(--shadow-card);
    }

    .nav-title {
      font-size: 1.6rem;
      font-weight: 700;
      background: linear-gradient(135deg, #58d9ff, #c084fc);
      -webkit-background-clip: text;
      -webkit-text-fill-color: transparent;
      background-clip: text;
      margin-right: auto;
      letter-spacing: -0.5px;
    }

    .nav-tabs {
      display: flex;
      gap: 0.5rem;
    }

    .nav-tab {
      padding: 0.6rem 1.4rem;
      border-radius: var(--radius-sm);
      font-weight: 600;
      font-size: 0.9rem;
      background: transparent;
      color: var(--text-secondary);
      border: 1px solid transparent;
      cursor: pointer;
      transition: all 0.2s ease;
      backdrop-filter: blur(8px);
      -webkit-backdrop-filter: blur(8px);
      white-space: nowrap;
      position: relative;
    }

    .nav-tab:hover {
      background: rgba(255,255,255,0.05);
      color: var(--text-primary);
    }

    .nav-tab.active {
      background: linear-gradient(135deg, rgba(0,198,255,0.15), rgba(168,85,247,0.15));
      border-color: rgba(255,255,255,0.15);
      color: #fff;
      box-shadow: 0 0 20px var(--accent-glow);
    }

    #logout-btn {
      position: absolute;
      top: -2.8rem;
      right: 0.5rem;
      z-index: 200;
      display: none;
      padding: 0.5rem 1.2rem;
      border-radius: var(--radius-sm);
      font-weight: 600;
      font-size: 0.9rem;
      background: rgba(255,255,255,0.04);
      backdrop-filter: blur(10px);
      -webkit-backdrop-filter: blur(10px);
      color: var(--text-secondary);
      border: 1px solid rgba(255,255,255,0.08);
      cursor: pointer;
      transition: all 0.2s ease;
      white-space: nowrap;
    }

    #logout-btn:hover {
      color: #fff;
      background: rgba(255,107,107,0.12);
      border-color: rgba(255,107,107,0.3);
    }

    .page {
      display: none;
      animation: fadeIn 0.3s ease;
    }
    .page.active { display: block; }

    @keyframes fadeIn { from { opacity: 0; transform: translateY(10px); } to { opacity: 1; transform: translateY(0); } }

    .glass-panel {
      background: var(--glass-bg);
      backdrop-filter: blur(20px);
      -webkit-backdrop-filter: blur(20px);
      border-radius: var(--radius-lg);
      padding: 2rem;
      border: 1px solid var(--glass-border);
      box-shadow: var(--shadow-card);
      margin-bottom: 2rem;
      transition: box-shadow 0.3s ease;
    }

    .glass-panel:hover { box-shadow: var(--shadow-hover); }

    .status-grid {
      display: grid;
      grid-template-columns: repeat(4, 1fr);
      gap: 1.2rem;
    }
    @media (max-width: 720px) { .status-grid { grid-template-columns: repeat(2, 1fr); } }

    .status-tile {
      background: rgba(255,255,255,0.02);
      backdrop-filter: blur(8px);
      -webkit-backdrop-filter: blur(8px);
      padding: 1.8rem 1rem;
      border-radius: var(--radius-md);
      text-align: center;
      border: 1px solid rgba(255,255,255,0.05);
      display: flex;
      flex-direction: column;
      align-items: center;
      justify-content: center;
      gap: 12px;
      min-height: 170px;
      transition: transform 0.3s ease, box-shadow 0.3s ease;
    }

    .status-tile:hover {
      transform: translateY(-4px);
      box-shadow: 0 12px 28px rgba(0,0,0,0.6);
      border-color: rgba(255,255,255,0.1);
    }

    .status-icon {
      font-size: 2rem;
      filter: drop-shadow(0 0 8px rgba(255,255,255,0.2));
    }

    .status-small {
      font-size: 0.75rem;
      text-transform: uppercase;
      letter-spacing: 0.8px;
      color: var(--muted);
      margin-bottom: 4px;
    }

    .status-big {
      font-size: 1.8rem;
      font-weight: 700;
      color: #cfdbe8;
    }

    .status-big.green { color: var(--green); }
    .status-big.red { color: var(--red); }

    .signal-bars {
      display: flex;
      align-items: flex-end;
      gap: 3px;
      height: 24px;
      margin-top: 8px;
    }

    .bar {
      width: 5px;
      border-radius: 3px;
      background: rgba(255,255,255,0.15);
      transition: all 0.3s ease;
      transform-origin: bottom;
    }

    .bar.active { background: var(--green); box-shadow: 0 0 10px var(--green); }
    .bar.medium.active { background: var(--yellow); box-shadow: 0 0 10px var(--yellow); }
    .bar.weak.active { background: var(--red); box-shadow: 0 0 10px var(--red); }

    .b1 { height: 5px; }
    .b2 { height: 10px; }
    .b3 { height: 15px; }
    .b4 { height: 20px; }
    .b5 { height: 24px; }

    .cols {
      display: grid;
      grid-template-columns: 1fr;
      gap: 2rem;
    }
    @media (min-width: 992px) { .cols { grid-template-columns: 1fr 1fr; } }

    .cols .full-width {
      grid-column: 1 / -1;
    }

    .section-title {
      font-size: 1.3rem;
      font-weight: 700;
      color: var(--text-primary);
      margin-bottom: 1.2rem;
      display: flex;
      align-items: center;
      gap: 8px;
    }

    .section-title::before {
      content: '';
      display: inline-block;
      width: 8px;
      height: 8px;
      border-radius: 50%;
      background: var(--accent);
      box-shadow: 0 0 14px var(--accent-glow);
    }

    .wifi-status-card {
      background: rgba(0,0,0,0.2);
      backdrop-filter: blur(16px);
      -webkit-backdrop-filter: blur(16px);
      border-radius: var(--radius-md);
      padding: 1.5rem;
      border: 1px solid rgba(255,255,255,0.06);
      display: flex;
      flex-direction: column;
      gap: 1.2rem;
      margin-bottom: 1.5rem;
    }

    .wifi-row {
      display: flex;
      align-items: center;
      gap: 0.8rem;
      border-bottom: 1px solid rgba(255,255,255,0.04);
      padding-bottom: 0.8rem;
    }

    .wifi-row:last-child {
      border-bottom: none;
      padding-bottom: 0;
    }

    .wifi-icon {
      font-size: 1.2rem;
      min-width: 24px;
      text-align: center;
    }

    .wifi-info {
      flex: 1;
      display: flex;
      flex-direction: column;
      gap: 2px;
    }

    .wifi-label {
      font-size: 0.65rem;
      text-transform: uppercase;
      letter-spacing: 0.8px;
      color: var(--muted);
      font-weight: 700;
    }

    .wifi-value {
      color: var(--text-primary);
      font-weight: 600;
      font-size: 1rem;
      word-break: break-all;
    }

    .wifi-signal-row {
      display: flex;
      align-items: center;
      gap: 10px;
    }

    .wifi-signal-row .signal-bars {
      margin-top: 0;
      height: 20px;
    }

    .wifi-signal-row .bar {
      width: 4px;
    }

    .wifi-signal-row .b1 { height: 4px; }
    .wifi-signal-row .b2 { height: 8px; }
    .wifi-signal-row .b3 { height: 12px; }
    .wifi-signal-row .b4 { height: 16px; }
    .wifi-signal-row .b5 { height: 20px; }

    .form-group {
      margin-bottom: 1.2rem;
    }

    label {
      display: block;
      font-size: 0.8rem;
      font-weight: 600;
      color: var(--text-secondary);
      margin-bottom: 6px;
      letter-spacing: 0.3px;
    }

    input[type="text"],
    input[type="password"],
    input[type="number"] {
      width: 100%;
      padding: 12px 16px;
      border-radius: var(--radius-sm);
      background: var(--input-bg);
      border: 1px solid var(--input-border);
      color: var(--text-primary);
      font-size: 0.95rem;
      backdrop-filter: blur(5px);
      -webkit-backdrop-filter: blur(5px);
      transition: border 0.2s, box-shadow 0.2s;
      outline: none;
    }

    input:focus {
      border-color: var(--accent);
      box-shadow: 0 0 0 3px rgba(0,198,255,0.15);
    }

    .flex-input { display: flex; gap: 10px; align-items: center; }
    .flex-input input { flex-grow: 1; }

    .btn {
      display: inline-flex;
      align-items: center;
      justify-content: center;
      gap: 6px;
      padding: 12px 20px;
      border-radius: var(--radius-sm);
      font-weight: 600;
      font-size: 0.9rem;
      letter-spacing: 0.2px;
      border: 1px solid rgba(255,255,255,0.08);
      cursor: pointer;
      transition: all 0.2s ease;
      background: rgba(255,255,255,0.06);
      color: var(--text-primary);
      backdrop-filter: blur(8px);
      -webkit-backdrop-filter: blur(8px);
    }

    .btn:hover {
      background: rgba(255,255,255,0.1);
      border-color: rgba(255,255,255,0.15);
      transform: translateY(-1px);
    }

    .btn:active { transform: translateY(0); }

    .btn.primary {
      background: linear-gradient(135deg, #0077ff, #6a11cb);
      border: none;
      box-shadow: 0 4px 18px rgba(0,119,255,0.3);
    }

    .btn.primary:hover { box-shadow: 0 6px 24px rgba(0,119,255,0.45); }

    .btn.scan { background: rgba(255,255,255,0.06); flex-shrink: 0; }

    .btn.calib-start { background: linear-gradient(135deg, #2ecc71, #27ae60); box-shadow: 0 4px 16px rgba(46,204,113,0.3); }
    .btn.calib-stop { background: linear-gradient(135deg, #e74c3c, #c0392b); box-shadow: 0 4px 16px rgba(231,76,60,0.3); }
    .btn.full-width { width: 100%; }

    .ssid-dropdown {
      max-height: 180px;
      overflow-y: auto;
      margin-top: 8px;
      padding: 8px;
      background: rgba(0,0,0,0.6);
      backdrop-filter: blur(12px);
      -webkit-backdrop-filter: blur(12px);
      border-radius: var(--radius-sm);
      border: 1px solid rgba(255,255,255,0.08);
    }

    .wifi-item {
      padding: 10px 14px;
      border-radius: 8px;
      background: rgba(255,255,255,0.02);
      color: var(--text-secondary);
      cursor: pointer;
      margin-bottom: 6px;
      transition: background 0.2s, transform 0.1s;
    }

    .wifi-item:hover { background: rgba(255,255,255,0.05); transform: translateX(4px); }

    #toast-container {
      position: fixed;
      top: 20px;
      right: 20px;
      z-index: 1100;
      display: flex;
      flex-direction: column;
      gap: 10px;
      pointer-events: none;
    }

    .toast {
      padding: 14px 22px;
      border-radius: 12px;
      backdrop-filter: blur(16px);
      -webkit-backdrop-filter: blur(16px);
      font-weight: 600;
      font-size: 0.9rem;
      box-shadow: 0 8px 20px rgba(0,0,0,0.4);
      pointer-events: auto;
      animation: slideIn 0.3s ease, fadeOut 0.3s 2.7s forwards;
      max-width: 380px;
      border: 1px solid rgba(255,255,255,0.15);
    }

    .toast.success { background: rgba(46,204,113,0.25); color: #2ecc71; border-color: rgba(46,204,113,0.3); }
    .toast.error { background: rgba(231,76,60,0.25); color: #e74c3c; border-color: rgba(231,76,60,0.3); }
    .toast.info { background: rgba(0,198,255,0.2); color: #00c6ff; border-color: rgba(0,198,255,0.3); }

    @keyframes slideIn { from { transform: translateX(100%); opacity: 0; } to { transform: translateX(0); opacity: 1; } }
    @keyframes fadeOut { to { opacity: 0; transform: translateY(-10px); } }

    .modal-overlay {
      position: fixed;
      inset: 0;
      background: rgba(0,0,0,0.8);
      backdrop-filter: blur(6px);
      -webkit-backdrop-filter: blur(6px);
      display: none;
      align-items: center;
      justify-content: center;
      z-index: 1000;
    }

    .modal-content {
      background: rgba(255,255,255,0.06);
      backdrop-filter: blur(24px);
      -webkit-backdrop-filter: blur(24px);
      padding: 2rem;
      border-radius: var(--radius-lg);
      border: 1px solid rgba(255,255,255,0.1);
      max-width: 420px;
      width: 90%;
      text-align: center;
      box-shadow: 0 30px 60px rgba(0,0,0,0.7);
    }

    .modal-buttons {
      display: flex;
      gap: 12px;
      justify-content: center;
      margin-top: 20px;
    }

    .device-btns { display: flex; gap: 12px; }
    .device-btns .btn { flex: 1; }

    #login-overlay {
      position: fixed;
      inset: 0;
      background: rgba(5,5,12,0.85);
      backdrop-filter: blur(16px);
      -webkit-backdrop-filter: blur(16px);
      display: flex;
      align-items: center;
      justify-content: center;
      z-index: 999;
    }

    #login-card {
      background: rgba(255,255,255,0.04);
      backdrop-filter: blur(30px);
      -webkit-backdrop-filter: blur(30px);
      padding: 2.5rem;
      border-radius: var(--radius-lg);
      border: 1px solid rgba(255,255,255,0.08);
      width: 360px;
      max-width: 90%;
      box-shadow: 0 25px 50px rgba(0,0,0,0.6);
      text-align: center;
      animation: floatUp 0.4s ease;
    }

    @keyframes floatUp { from { transform: translateY(30px); opacity: 0; } to { transform: translateY(0); opacity: 1; } }

    #login-card h3 {
      margin-bottom: 1.5rem;
      font-size: 1.8rem;
      background: linear-gradient(135deg, #58d9ff, #c084fc);
      -webkit-background-clip: text;
      -webkit-text-fill-color: transparent;
      background-clip: text;
    }

    .subtitle { color: var(--muted); font-size: 0.85rem; margin-top: 1rem; }

    .sep {
      height: 1px;
      background: linear-gradient(to right, transparent, rgba(255,255,255,0.08), transparent);
      margin: 24px 0;
    }

    #calibration-timer {
      font-size: 0.85rem;
      color: var(--text-secondary);
      margin-top: 8px;
    }

    /* --- Live Charts additions --- */
    .charts-grid {
      display: grid;
      grid-template-columns: 1fr 1fr;
      gap: 1.5rem;
      margin-bottom: 1.5rem;
    }
    @media (max-width: 720px) {
      .charts-grid { grid-template-columns: 1fr; }
    }
    .chart-box {
      background: rgba(0,0,0,0.3);
      border-radius: var(--radius-md);
      padding: 1rem;
      border: 1px solid rgba(255,255,255,0.05);
    }
    .chart-label {
      font-size: 0.8rem;
      font-weight: 600;
      color: var(--text-secondary);
      margin-bottom: 8px;
      display: flex;
      justify-content: space-between;
    }
    .chart-label span {
      color: var(--accent);
      font-weight: 500;
    }
    .chart-box canvas {
      width: 100%;
      height: auto;
      background: rgba(0,0,0,0.2);
      border-radius: 4px;
    }

    @media (max-width: 600px) {
      .glass-panel { padding: 1.5rem; }
    }
  </style>
</head>
<body>
  <!-- Toast container -->
  <div id="toast-container"></div>

  <!-- Login overlay -->
  <div id="login-overlay">
    <div id="login-card">
      <h3>WaveSight</h3>
      <div id="login-msg" style="color:var(--text-secondary);margin-bottom:1.5rem;">Please sign in</div>
      <form id="login-form">
        <div class="form-group">
          <input id="login-user" name="user" type="text" placeholder="Username" value="admin" required>
        </div>
        <div class="form-group">
          <input id="login-pass" name="pass" type="password" placeholder="Password" required>
        </div>
        <button type="submit" class="btn primary full-width">Sign in</button>
      </form>
      <div class="subtitle">Default: admin / admin</div>
    </div>
  </div>

  <!-- Confirm modal -->
  <div id="confirm-modal" class="modal-overlay">
    <div class="modal-content">
      <h3 id="modal-title" style="background:linear-gradient(135deg,#58d9ff,#c084fc);-webkit-background-clip:text;-webkit-text-fill-color:transparent;background-clip:text;margin-bottom:12px;"></h3>
      <p id="modal-message" style="color:var(--text-secondary);margin-bottom:24px;"></p>
      <div class="modal-buttons">
        <button id="modal-confirm-btn" class="btn primary">Confirm</button>
        <button id="modal-cancel-btn" class="btn">Cancel</button>
      </div>
    </div>
  </div>

  <!-- Main wrapper -->
  <div class="wrapper">
    <nav class="nav">
      <div class="nav-title">WaveSight</div>
      <div class="nav-tabs">
        <button class="nav-tab active" data-tab="dashboard">Dashboard</button>
        <button class="nav-tab" data-tab="settings">Settings</button>
      </div>
      <button id="logout-btn">Logout</button>
    </nav>

    <!-- Dashboard Page -->
    <div id="dashboard-page" class="page active">
      <div class="cols">
        <div class="glass-panel full-width" style="margin-bottom:0;">
          <div class="status-grid">
            <div class="status-tile">
              <div class="status-icon">🧑‍🤝‍🧑</div>
              <div class="status-small">Someone</div>
              <div id="someone-status" class="status-big">No</div>
            </div>
            <div class="status-tile">
              <div class="status-icon">🚶‍♂️</div>
              <div class="status-small">Movement</div>
              <div id="move-status" class="status-big">No</div>
            </div>
            <div class="status-tile">
              <div class="status-icon">📶</div>
              <div class="status-small">RSSI</div>
              <div id="rssi-status" class="status-big">-</div>
              <div class="signal-bars">
                <div class="bar b1"></div><div class="bar b2"></div><div class="bar b3"></div><div class="bar b4"></div><div class="bar b5"></div>
              </div>
            </div>
            <div class="status-tile">
              <div class="status-icon">⚙️</div>
              <div class="status-small">Calibration</div>
              <div id="calibration-status" class="status-big">Idle</div>
              <div id="calibration-timer" style="display:none;"></div>
              <button id="dashboard-calibrate-btn" class="btn calib-start" style="margin-top:10px; width:auto;">Start</button>
            </div>
          </div>
        </div>

        <!-- Live Charts Panel (without threshold) -->
        <div class="glass-panel full-width">
          <div class="section-title">📈 Live Charts</div>
          <div class="charts-grid">
            <div class="chart-box">
              <div class="chart-label">RSSI (dBm) <span id="rssi-chart-value">-</span></div>
              <canvas id="rssi-chart" width="400" height="150"></canvas>
            </div>
            <div class="chart-box">
              <div class="chart-label">Jitter <span id="jitter-value">0.000000</span></div>
              <canvas id="jitter-chart" width="400" height="150"></canvas>
            </div>
          </div>
        </div>
      </div>
    </div>

    <!-- Settings Page (unchanged) -->
    <div id="settings-page" class="page">
      <div class="cols">
        <!-- Left Column -->
        <div class="glass-panel">
          <div class="section-title">🌐 Wi‑Fi Status</div>
          <div class="wifi-status-card">
            <div class="wifi-row">
              <span class="wifi-icon">📡</span>
              <div class="wifi-info">
                <span class="wifi-label">Connected</span>
                <span class="wifi-value" id="current-connected">-</span>
              </div>
            </div>
            <div class="wifi-row">
              <span class="wifi-icon">🔤</span>
              <div class="wifi-info">
                <span class="wifi-label">SSID</span>
                <span class="wifi-value" id="current-ssid">-</span>
              </div>
            </div>
            <div class="wifi-row">
              <span class="wifi-icon">🌍</span>
              <div class="wifi-info">
                <span class="wifi-label">IP Address</span>
                <span class="wifi-value" id="current-ip">-</span>
              </div>
            </div>
            <div class="wifi-row">
              <span class="wifi-icon">🏠</span>
              <div class="wifi-info">
                <span class="wifi-label">Gateway</span>
                <span class="wifi-value" id="current-gw">-</span>
              </div>
            </div>
            <div class="wifi-row">
              <span class="wifi-icon">🆔</span>
              <div class="wifi-info">
                <span class="wifi-label">BSSID</span>
                <span class="wifi-value" id="current-bssid">-</span>
              </div>
            </div>
            <div class="wifi-row">
              <span class="wifi-icon">📶</span>
              <div class="wifi-info">
                <span class="wifi-label">Signal (RSSI)</span>
                <div class="wifi-signal-row">
                  <span class="wifi-value" id="current-rssi">0</span>
                  <div class="signal-bars">
                    <div class="bar b1"></div>
                    <div class="bar b2"></div>
                    <div class="bar b3"></div>
                    <div class="bar b4"></div>
                    <div class="bar b5"></div>
                  </div>
                </div>
              </div>
            </div>
            <div class="wifi-row">
              <span class="wifi-icon">💾</span>
              <div class="wifi-info">
                <span class="wifi-label">Stored SSID</span>
                <span class="wifi-value" id="stored-ssid">-</span>
              </div>
            </div>
            <div class="wifi-row">
              <span class="wifi-icon">🔒</span>
              <div class="wifi-info">
                <span class="wifi-label">Password set</span>
                <span class="wifi-value" id="stored-pass-set">No</span>
              </div>
            </div>
          </div>

          <form id="wifi-form">
            <div class="form-group">
              <label for="ssid">SSID</label>
              <div class="flex-input">
                <input id="ssid" name="ssid" type="text" placeholder="Network name" required>
                <button type="button" id="scan-button" class="btn scan">Scan</button>
              </div>
              <div id="ssid-dropdown-container" class="ssid-dropdown" style="display:none;"></div>
            </div>
            <div class="form-group">
              <label for="password">Password</label>
              <input id="password" name="pass" type="password" placeholder="Password">
            </div>
            <button type="submit" class="btn primary full-width">Connect to Wi‑Fi</button>
          </form>

          <div class="sep"></div>

          <div class="section-title">🔑 Admin Settings</div>
          <p style="color:var(--text-secondary);font-size:0.85rem;margin-bottom:1rem;">Change admin password for this interface.</p>
          <form id="password-form">
            <div class="form-group">
              <label for="current_password">Current Password</label>
              <input id="current_password" name="current_password" type="password" required>
            </div>
            <div class="form-group">
              <label for="new_password">New Password</label>
              <input id="new_password" name="new_password" type="password" required>
            </div>
            <div class="form-group">
              <label for="confirm_password">Confirm New Password</label>
              <input id="confirm_password" name="confirm_password" type="password" required>
            </div>
            <button type="submit" class="btn primary full-width">Change Password</button>
          </form>

          <div class="sep"></div>

          <div class="section-title">💡 LED Control</div>
          <p style="color:var(--text-secondary);font-size:0.85rem;margin-bottom:12px;">
            Toggle the status LED on the device.
          </p>
          <div style="display:flex; align-items:center; gap:12px; margin-bottom:1rem;">
            <span style="color:var(--text-primary); font-weight:600;">LED Status:</span>
            <span id="led-status-text" style="color:var(--accent); font-weight:600;">-</span>
            <button id="led-toggle-btn" class="btn" style="margin-left:auto;">Toggle</button>
          </div>
        </div>

        <!-- Right Column -->
        <div class="glass-panel">
          <div class="section-title">📡 Radar Settings</div>
          <form id="config-form">
            <div class="form-group">
              <label for="someone_timeout">Someone Timeout (s)</label>
              <input id="someone_timeout" name="someone_timeout" type="number" step="1" required>
            </div>
            <div class="form-group">
              <label for="move_threshold">Move Threshold</label>
              <input id="move_threshold" name="move_threshold" type="number" step="0.0001" required>
            </div>
            <div class="form-group">
              <label for="filter_window">Filter Window</label>
              <input id="filter_window" name="filter_window" type="number" required>
            </div>
            <div class="form-group">
              <label for="filter_count">Filter Count</label>
              <input id="filter_count" name="filter_count" type="number" required>
            </div>
            <button type="submit" class="btn primary full-width">Save Radar Settings</button>
          </form>

          <div class="sep"></div>

          <div class="section-title">🎯 Calibration</div>
          <p style="color:var(--text-secondary);font-size:0.85rem;margin-bottom:8px;">Room must be empty. Duration: <span id="cal-timeout">60</span>s.</p>
          <div style="display: flex; align-items: center; gap: 10px; margin-bottom: 12px;">
            <span style="color:var(--text-primary); font-weight:600;">Status:</span>
            <span id="calibration-status-settings">Idle</span>
            <span id="calibration-timer-settings" style="color:var(--accent); font-weight:600; display:none;"></span>
          </div>
          <button id="calibrate-button" class="btn calib-start full-width">Start Calibration</button>

          <div class="sep"></div>

          <div class="section-title">🔌 Pin Configuration</div>
          <form id="pins-form">
            <div class="form-group">
              <label for="ws2812_pin">WS2812 LED Pin</label>
              <input id="ws2812_pin" name="ws2812_pin" type="number" min="0" max="39" required>
            </div>
            <div class="form-group">
              <label for="someone_pin">Someone Detected Pin</label>
              <input id="someone_pin" name="someone_pin" type="number" min="0" max="39" required>
            </div>
            <div class="form-group">
              <label for="move_pin">Movement Detected Pin</label>
              <input id="move_pin" name="move_pin" type="number" min="0" max="39" required>
            </div>
            <button type="submit" class="btn primary full-width">Save Pins</button>
          </form>

          <div class="sep"></div>

          <div class="section-title">⚡ Device Management</div>
          <div class="device-btns">
            <button id="reboot-button" class="btn">Reboot</button>
            <button id="factory-reset-button" class="btn" style="background:linear-gradient(135deg,#e74c3c,#c0392b);border-color:rgba(255,255,255,0.1);">Factory Reset</button>
          </div>
        </div>
      </div>
    </div>
  </div>

  <script>
    (function(){
      try {
        if (window.location.search && window.location.search.indexOf('someone_timeout') !== -1) {
          try { history.replaceState({}, document.title, window.location.pathname); } catch(e){}
        }
      } catch(e) {}

      document.addEventListener('DOMContentLoaded', function() {
        var base = window.location.origin;
        var toastContainer = document.getElementById('toast-container');

        // --- Chart buffers & drawing ---
        var rssiHistory = [];
        var jitterHistory = [];
        var maxPoints = 30; // 30 samples * 2s interval = 60 seconds

        // Draw chart without threshold line
        function drawChart(canvasId, data, yMin, yMax, isIntegerLabels) {
          var canvas = document.getElementById(canvasId);
          if (!canvas) return;
          var ctx = canvas.getContext('2d');
          var width = canvas.width;
          var height = canvas.height;
          ctx.clearRect(0, 0, width, height);
          if (data.length === 0) return;

          // Auto-scale Y if yMax not provided
          if (yMax === null || yMax === undefined) {
            var maxVal = data[0];
            for (var i = 1; i < data.length; i++) {
              if (data[i] > maxVal) maxVal = data[i];
            }
            yMax = maxVal * 1.2;
            if (yMax === 0) yMax = 0.01;
          }

          // Grid & labels
          ctx.strokeStyle = 'rgba(255,255,255,0.1)';
          ctx.lineWidth = 0.5;
          ctx.fillStyle = '#667788';
          ctx.font = '10px Inter, sans-serif';
          var numTicks = 5;
          for (var i = 0; i <= numTicks; i++) {
            var y = (height * i) / numTicks;
            var val = yMin + (yMax - yMin) * (i / numTicks);
            var label = isIntegerLabels ? Math.round(val) : val.toFixed(3);
            ctx.fillText(label, 5, height - y - 2);
            ctx.beginPath();
            ctx.moveTo(30, height - y);
            ctx.lineTo(width, height - y);
            ctx.stroke();
          }

          // Data line
          ctx.strokeStyle = '#00c6ff';
          ctx.lineWidth = 1.5;
          ctx.beginPath();
          var stepX = (width - 35) / (maxPoints - 1);
          for (var i = 0; i < data.length; i++) {
            var x = 35 + i * stepX;
            var yVal = Math.min(Math.max(data[i], yMin), yMax);
            var y = height - ((yVal - yMin) / (yMax - yMin)) * height;
            if (i === 0) ctx.moveTo(x, y);
            else ctx.lineTo(x, y);
          }
          ctx.stroke();
        }

        // Toast function
        function showToast(msg, type) {
          if (!type) type = 'success';
          var toast = document.createElement('div');
          toast.className = 'toast ' + type;
          toast.textContent = msg;
          toastContainer.appendChild(toast);
          setTimeout(function(){ toast.remove(); }, 3000);
        }

        // Element references (unchanged)
        var wifiForm = document.getElementById('wifi-form');
        var configForm = document.getElementById('config-form');
        var calibrateButton = document.getElementById('calibrate-button');
        var someoneStatusElem = document.getElementById('someone-status');
        var moveStatusElem = document.getElementById('move-status');
        var rssiStatusElem = document.getElementById('rssi-status');
        var calibrationStatusElem = document.getElementById('calibration-status');
        var calibrationTimerElem = document.getElementById('calibration-timer');
        var dashboardCalibrateBtn = document.getElementById('dashboard-calibrate-btn');
        var calTimeoutElem = document.getElementById('cal-timeout');
        var scanButton = document.getElementById('scan-button');
        var ssidDropdownContainer = document.getElementById('ssid-dropdown-container');
        var ssidInput = document.getElementById('ssid');
        var loginOverlay = document.getElementById('login-overlay');
        var loginForm = document.getElementById('login-form');
        var logoutBtn = document.getElementById('logout-btn');
        var passwordForm = document.getElementById('password-form');
        var rebootButton = document.getElementById('reboot-button');
        var factoryResetButton = document.getElementById('factory-reset-button');
        var pinsForm = document.getElementById('pins-form');
        var confirmModal = document.getElementById('confirm-modal');
        var modalTitle = document.getElementById('modal-title');
        var modalMessage = document.getElementById('modal-message');
        var modalConfirmBtn = document.getElementById('modal-confirm-btn');
        var modalCancelBtn = document.getElementById('modal-cancel-btn');
        var calibrationTimerId = null;
        var calibrationTimeout = 60;
        var remainingTime = 0;

        var calibrationStatusSettingsElem = document.getElementById('calibration-status-settings');
        var calibrationTimerSettingsElem = document.getElementById('calibration-timer-settings');

        function showPage(pageName) {
          document.querySelectorAll('.page').forEach(function(p) { p.classList.remove('active'); });
          document.getElementById(pageName + '-page').classList.add('active');
          document.querySelectorAll('.nav-tab').forEach(function(tab) { tab.classList.remove('active'); });
          document.querySelector('.nav-tab[data-tab="' + pageName + '"]').classList.add('active');
        }

        document.querySelectorAll('.nav-tab').forEach(function(tab) {
          tab.addEventListener('click', function() { showPage(this.dataset.tab); });
        });

        async function fetchConfig(){
          try {
            var r = await fetch(base + '/config', { cache: 'no-store' });
            if (r.status === 401) { showLogin(); return; }
            var c = await r.json();
            document.getElementById('someone_timeout').value = c.someone_timeout.toFixed(0);
            document.getElementById('move_threshold').value = c.move_threshold.toFixed(4);
            document.getElementById('filter_window').value = c.filter_window;
            document.getElementById('filter_count').value = c.filter_count;
            calibrationTimeout = c.threshold_calibrate_timeout || calibrationTimeout;
            calTimeoutElem.innerText = calibrationTimeout;
            if (c.threshold_calibrate) startCalibrationTimer();
          } catch(e) { console.error('fetchConfig failed', e); showToast('Failed to fetch config.', 'error'); }
        }

        async function fetchPins(){
          try {
            var r = await fetch(base + '/pins', { cache: 'no-store' });
            if (r.status === 401) { showLogin(); return; }
            var c = await r.json();
            document.getElementById('ws2812_pin').value = c.ws2812_pin;
            document.getElementById('someone_pin').value = c.someone_pin;
            document.getElementById('move_pin').value = c.move_pin;
          } catch(e) { console.error('fetchPins failed', e); showToast('Failed to fetch pins.', 'error'); }
        }

        async function fetchLedState() {
            try {
                var r = await fetch(base + '/led', { cache: 'no-store' });
                if (r.status === 401) { showLogin(); return; }
                var data = await r.json();
                updateLedUI(data.led_enabled);
            } catch(e) { console.error('fetchLedState failed', e); }
        }

        function updateLedUI(enabled) {
            var textEl = document.getElementById('led-status-text');
            var btnEl = document.getElementById('led-toggle-btn');
            if (textEl) textEl.innerText = enabled ? 'ON' : 'OFF';
            if (btnEl) {
                btnEl.style.background = enabled 
                    ? 'linear-gradient(135deg, #2ecc71, #27ae60)' 
                    : 'linear-gradient(135deg, #e74c3c, #c0392b)';
            }
        }

        document.getElementById('led-toggle-btn').addEventListener('click', async function() {
            var textEl = document.getElementById('led-status-text');
            if (!textEl) return;
            var currentlyOn = (textEl.innerText === 'ON');
            try {
                var r = await fetch(base + '/led', {
                    method: 'POST',
                    headers: {'Content-Type':'application/json'},
                    body: JSON.stringify({ led_enabled: !currentlyOn })
                });
                if (r.status === 401) { showLogin(); return; }
                var data = await r.json();
                if (data.led_enabled !== undefined) {
                    updateLedUI(data.led_enabled);
                    showToast(data.led_enabled ? 'LED turned ON' : 'LED turned OFF', 'success');
                } else {
                    showToast('Error: ' + (data.error || 'Unknown error'), 'error');
                }
            } catch(e) {
                console.error('Toggle LED failed', e);
                showToast('Failed to toggle LED (network or parsing error)', 'error');
            }
        });

        function updateSignalBars(rssiVal, containerSelector) {
          var bars = document.querySelectorAll(containerSelector + ' .bar');
          if (!bars.length) return;
          var level = 0;
          if (rssiVal > -50) level = 5;
          else if (rssiVal > -60) level = 4;
          else if (rssiVal > -70) level = 3;
          else if (rssiVal > -80) level = 2;
          else if (rssiVal > -90) level = 1;
          else level = 0;
          bars.forEach(function(bar, index) {
            bar.classList.remove('active', 'good', 'medium', 'weak');
            if (index < level) {
              bar.classList.add('active');
              if (level >= 4) bar.classList.add('good');
              else if (level >= 2) bar.classList.add('medium');
              else bar.classList.add('weak');
            }
          });
        }

        function updateDashboardSignalBars(rssiVal) {
          updateSignalBars(rssiVal, '#dashboard-page .status-tile .signal-bars');
        }
        function updateWifiStatusSignalBars(rssiVal) {
          updateSignalBars(rssiVal, '.wifi-status-card .signal-bars');
        }

        async function fetchStatus(){
          try {
            var r = await fetch(base + '/status', { cache: 'no-store' });
            if (r.status === 401) { showLogin(); return; }
            var raw = await r.text();
            var s;
            try { s = JSON.parse(raw); } catch (pe) { console.error('Failed to parse /status JSON', pe); return; }

            someoneStatusElem.innerText = s.someone_status ? 'Yes' : 'No';
            someoneStatusElem.className = 'status-big ' + (s.someone_status ? 'green' : '');
            moveStatusElem.innerText = s.move_status ? 'Yes' : 'No';
            if (s.move_status) { moveStatusElem.className = 'status-big red'; } else { moveStatusElem.className = 'status-big'; }

            var rssiVal = (s.wifi_rssi !== undefined && s.wifi_rssi !== null) ? s.wifi_rssi : null;
            if (rssiStatusElem) {
              rssiStatusElem.innerText = rssiVal !== null ? rssiVal : '-';
            }
            updateDashboardSignalBars(rssiVal);

            // -- Live chart updates --
            if (rssiVal !== null) {
              rssiHistory.push(rssiVal);
              if (rssiHistory.length > maxPoints) rssiHistory.shift();
              var rssiChartValueEl = document.getElementById('rssi-chart-value');
              if (rssiChartValueEl) rssiChartValueEl.textContent = rssiVal;
            }
            if (s.wifi_jitter !== undefined && s.wifi_jitter !== null) {
              jitterHistory.push(s.wifi_jitter);
              if (jitterHistory.length > maxPoints) jitterHistory.shift();
              document.getElementById('jitter-value').textContent = s.wifi_jitter.toFixed(6);
            }

            // Draw charts (no threshold line)
            drawChart('rssi-chart', rssiHistory, -100, -20, true);
            drawChart('jitter-chart', jitterHistory, 0, null, false);

            // Update other UI elements
            var curConnected = document.getElementById('current-connected');
            var curSsid = document.getElementById('current-ssid');
            var curIp = document.getElementById('current-ip');
            var curGw = document.getElementById('current-gw');
            var curBssid = document.getElementById('current-bssid');
            var curRssi = document.getElementById('current-rssi');
            var storedSsidElem = document.getElementById('stored-ssid');
            var storedPassSetElem = document.getElementById('stored-pass-set');

            if (curConnected) curConnected.innerText = s.wifi_connected ? 'Yes' : 'No';
            if (curSsid) curSsid.innerText = (s.wifi_ssid && s.wifi_ssid.length) ? s.wifi_ssid : '-';
            if (curIp) curIp.innerText = (s.wifi_ip && s.wifi_ip.length) ? s.wifi_ip : '-';
            if (curGw) curGw.innerText = (s.wifi_gw && s.wifi_gw.length) ? s.wifi_gw : '-';
            if (curBssid) curBssid.innerText = (s.wifi_bssid && s.wifi_bssid.length) ? s.wifi_bssid : '-';
            if (curRssi) {
              curRssi.innerText = rssiVal !== null ? rssiVal : '-';
              updateWifiStatusSignalBars(rssiVal);
            }
            if (storedSsidElem) storedSsidElem.innerText = (s.stored_ssid && s.stored_ssid.length) ? s.stored_ssid : '-';
            if (storedPassSetElem) storedPassSetElem.innerText = s.stored_pass_set ? 'Yes' : 'No';

            if (s.stored_ssid && s.stored_ssid.length) {
              ssidInput.placeholder = 'Stored: ' + s.stored_ssid;
            } else {
              ssidInput.placeholder = 'Network name';
            }
          } catch(e) { console.error('fetchStatus error:', e); }
        }

        function startCalibrationTimer(){
          calibrationStatusElem.innerText = 'Running';
          if (calibrationStatusSettingsElem) calibrationStatusSettingsElem.innerText = 'Running';
          calibrateButton.classList.add('calib-stop');
          calibrateButton.classList.remove('calib-start');
          calibrateButton.innerText = 'Stop Calibration';
          dashboardCalibrateBtn.innerText = 'Stop';
          dashboardCalibrateBtn.classList.remove('calib-start');
          dashboardCalibrateBtn.classList.add('calib-stop');
          calibrationTimerElem.style.display = 'block';
          if (calibrationTimerSettingsElem) calibrationTimerSettingsElem.style.display = 'inline';
          remainingTime = calibrationTimeout;
          calibrationTimerElem.innerText = 'Time remaining: ' + remainingTime + 's';
          if (calibrationTimerSettingsElem) calibrationTimerSettingsElem.innerText = 'Time remaining: ' + remainingTime + 's';
          clearInterval(calibrationTimerId);
          calibrationTimerId = setInterval(function(){
            remainingTime--;
            calibrationTimerElem.innerText = 'Time remaining: ' + remainingTime + 's';
            if (calibrationTimerSettingsElem) calibrationTimerSettingsElem.innerText = 'Time remaining: ' + remainingTime + 's';
            if (remainingTime <= 0) { stopCalibrationTimer(); }
          }, 1000);
        }

        function stopCalibrationTimer(){
          calibrationStatusElem.innerText = 'Idle';
          if (calibrationStatusSettingsElem) calibrationStatusSettingsElem.innerText = 'Idle';
          calibrateButton.classList.remove('calib-stop');
          calibrateButton.classList.add('calib-start');
          calibrateButton.innerText = 'Start Calibration';
          dashboardCalibrateBtn.innerText = 'Start';
          dashboardCalibrateBtn.classList.remove('calib-stop');
          dashboardCalibrateBtn.classList.add('calib-start');
          calibrationTimerElem.style.display = 'none';
          if (calibrationTimerSettingsElem) calibrationTimerSettingsElem.style.display = 'none';
          clearInterval(calibrationTimerId);
        }

        function showLogin(){
          loginOverlay.style.display = 'flex';
          logoutBtn.style.display = 'none';
        }
        function hideLogin(){
          loginOverlay.style.display = 'none';
          logoutBtn.style.display = 'block';
          fetchLedState();
        }

        function showModal(title, message, onConfirm) {
          modalTitle.innerText = title;
          modalMessage.innerText = message;
          confirmModal.style.display = 'flex';
          modalConfirmBtn.onclick = function() {
            confirmModal.style.display = 'none';
            onConfirm();
          };
          modalCancelBtn.onclick = function() {
            confirmModal.style.display = 'none';
          };
        }

        async function scanNetworks(){
          scanButton.innerText = 'Scanning...';
          scanButton.disabled = true;
          ssidDropdownContainer.innerHTML = '';
          ssidDropdownContainer.style.display = 'block';
          try {
            var r = await fetch(base + '/scan', {cache: 'no-store'});
            if (r.status === 401) { showLogin(); return; }
            if (!r.ok) {
              var err = await r.json();
              ssidDropdownContainer.innerHTML = '<p style="color:var(--muted);padding:8px;">Scan failed: ' + (err.error || 'Unknown error') + '</p>';
              return;
            }
            var networks = await r.json();
            if (networks && networks.length > 0) {
              networks.forEach(function(net) {
                var div = document.createElement('div');
                div.className = 'wifi-item';
                div.textContent = net.ssid + ' (RSSI: ' + net.rssi + ') - ' + net.auth_mode;
                div.onclick = function(){ ssidInput.value = net.ssid; ssidDropdownContainer.style.display = 'none'; };
                ssidDropdownContainer.appendChild(div);
              });
            } else {
              ssidDropdownContainer.innerHTML = '<p style="color:var(--muted);padding:8px;">No networks found.</p>';
            }
          } catch(e) {
            console.error('Scan failed:', e);
            ssidDropdownContainer.innerHTML = '<p style="color:var(--muted);padding:8px;">Failed to scan networks.</p>';
            showToast('Failed to scan networks.', 'error');
          } finally {
            scanButton.innerText = 'Scan';
            scanButton.disabled = false;
          }
        }

        async function doCalibrateAction(action) {
          try {
            var headers = {'Content-Type':'application/json'};
            var r = await fetch(base + '/calibrate', { method: 'POST', headers: headers, body: JSON.stringify({ action: action }) });
            if (r.status === 401) { showLogin(); return; }
            var res = await r.json();
            if (res.result === 'ok') {
              if (action === 'start') startCalibrationTimer();
              else stopCalibrationTimer();
            } else {
              showToast('Calibration failed: ' + (res.error || ''), 'error');
            }
          } catch(e) {
            console.error(e);
            showToast('Failed to toggle calibration.', 'error');
          }
        }

        wifiForm.addEventListener('submit', async function(e){
          e.preventDefault();
          var data = Object.fromEntries(new FormData(wifiForm).entries());
          try {
            var headers = {'Content-Type':'application/json'};
            var r = await fetch(base + '/wifi', { method: 'POST', headers: headers, body: JSON.stringify(data) });
            if (r.status === 401) { showLogin(); return; }
            var res = await r.json();
            if (res.result === 'connecting') {
              showToast('Wi-Fi credentials saved. Device is rebooting...', 'info');
              setTimeout(function(){ window.location.reload(); }, 3000);
            } else {
              showToast('Wi-Fi: ' + res.result + (res.error ? (' (' + res.error + ')') : ''), 'error');
            }
          } catch(e) { console.error(e); showToast('Failed to send Wi-Fi data.', 'error'); }
        });

        configForm.addEventListener('submit', async function(e){
          e.preventDefault();
          var data = Object.fromEntries(new FormData(configForm).entries());
          data.someone_timeout = parseFloat(data.someone_timeout);
          data.move_threshold = parseFloat(data.move_threshold);
          data.filter_window = parseInt(data.filter_window);
          data.filter_count = parseInt(data.filter_count);
          data.threshold_calibrate = false;
          try {
            var headers = {'Content-Type':'application/json'};
            var r = await fetch(base + '/config', { method: 'POST', headers: headers, body: JSON.stringify(data) });
            if (r.status === 401) { showLogin(); return; }
            var res = await r.json();
            showToast('Saved: ' + res.result, 'success');
          } catch(e) { console.error(e); showToast('Failed to send config.', 'error'); }
        });

        calibrateButton.addEventListener('click', function() {
          var isRunning = calibrationStatusElem.innerText === 'Running';
          if (isRunning) {
            doCalibrateAction('stop');
          } else {
            showModal(
              'Start Calibration',
              'Are you sure you want to start calibration? Room must be empty. This will take ' + calibrationTimeout + ' seconds.',
              function() { doCalibrateAction('start'); }
            );
          }
        });

        dashboardCalibrateBtn.addEventListener('click', function() {
          var isRunning = calibrationStatusElem.innerText === 'Running';
          if (isRunning) {
            doCalibrateAction('stop');
          } else {
            showModal(
              'Start Calibration',
              'Are you sure you want to start calibration? Room must be empty. This will take ' + calibrationTimeout + ' seconds.',
              function() { doCalibrateAction('start'); }
            );
          }
        });

        scanButton.addEventListener('click', scanNetworks);

        passwordForm.addEventListener('submit', async function(ev){
          ev.preventDefault();
          const data = Object.fromEntries(new FormData(passwordForm).entries());
          if (data.new_password !== data.confirm_password) {
            showToast('New passwords do not match!', 'error');
            return;
          }
          try {
            var headers = {'Content-Type':'application/json'};
            const payload = { current_pass: data.current_password, new_pass: data.new_password };
            const r = await fetch(base + '/change_password', { method: 'POST', headers: headers, body: JSON.stringify(payload) });
            if (r.status === 401) { showLogin(); return; }
            const res = await r.json();
            if (res.result === 'ok') {
              showToast('Password changed. Please log in again.', 'success');
              setTimeout(() => location.reload(), 2000);
            } else {
              showToast('Failed: ' + (res.error || 'Unknown error'), 'error');
            }
          } catch (e) { console.error(e); showToast('Password change failed.', 'error'); }
        });

        pinsForm.addEventListener('submit', async function(e){
          e.preventDefault();
          var data = Object.fromEntries(new FormData(pinsForm).entries());
          try {
            var headers = {'Content-Type':'application/json'};
            var r = await fetch(base + '/pins', { method: 'POST', headers: headers, body: JSON.stringify(data) });
            if (r.status === 401) { showLogin(); return; }
            var res = await r.json();
            if (res.result === 'ok') {
              showToast('Pins saved. Reboot to apply.', 'success');
            } else {
              showToast('Failed: ' + (res.error || ''), 'error');
            }
          } catch(e) { console.error(e); showToast('Failed to save pins.', 'error'); }
        });

        loginForm.addEventListener('submit', async function(ev){
          ev.preventDefault();
          var user = document.getElementById('login-user').value;
          var pass = document.getElementById('login-pass').value;
          try {
            var headers = {'Content-Type':'application/json'};
            var r = await fetch(base + '/login', { method: 'POST', headers: headers, body: JSON.stringify({user:user, pass:pass}) });
            var res = await r.json();
            if (res.result === 'ok') {
              hideLogin();
              fetchConfig(); fetchStatus(); fetchPins();
              setInterval(fetchStatus, 2000);
            } else {
              document.getElementById('login-msg').innerText = 'Login failed';
            }
          } catch (e) { console.error('login failed', e); document.getElementById('login-msg').innerText = 'Login failed'; }
        });

        logoutBtn.addEventListener('click', async function() {
          await fetch(base + '/logout', { method: 'POST' });
          location.reload();
        });

        rebootButton.addEventListener('click', function(){
          showModal('Reboot Device', 'Are you sure you want to reboot?', async () => {
            try {
              var headers = {'Content-Type':'application/json'};
              var r = await fetch(base + '/reboot', { method: 'POST', headers: headers, body: JSON.stringify({}) });
              if (r.status === 401) { showLogin(); return; }
              var res = await r.json();
              if (res.result === 'ok') {
                showToast('Rebooting...', 'info');
                setTimeout(() => location.reload(), 5000);
              } else {
                showToast('Reboot failed: ' + (res.error || ''), 'error');
              }
            } catch(e) { console.error(e); showToast('Failed to reboot.', 'error'); }
          });
        });

        factoryResetButton.addEventListener('click', function(){
          showModal('Factory Reset', 'This will erase all settings. Proceed?', async () => {
            try {
              var headers = {'Content-Type':'application/json'};
              var r = await fetch(base + '/factory_reset', { method: 'POST', headers: headers, body: JSON.stringify({}) });
              if (r.status === 401) { showLogin(); return; }
              var res = await r.json();
              if (res.result === 'ok') {
                showToast('Factory resetting and rebooting...', 'info');
                setTimeout(() => location.reload(), 5000);
              } else {
                showToast('Factory reset failed: ' + (res.error || ''), 'error');
              }
            } catch(e) { console.error(e); showToast('Failed to factory reset.', 'error'); }
          });
        });

        (async function tryAutoLogin(){
          try {
            var r = await fetch(base + '/status', { cache: 'no-store' });
            if (r.status === 401) { showLogin(); return; }
            hideLogin();
            fetchConfig(); fetchStatus(); fetchPins(); fetchLedState();
            setInterval(fetchStatus, 2000);
          } catch (e) { console.error('auto-login failed', e); showLogin(); }
        })();
      });
    })();
  </script>
</body>
</html>
)rawliteral";

/* --------------------- helper: NVS load/save --------------------- */
static void save_detect_config_to_nvs(void) {
    if (!g_nvs_handle) return;
    nvs_set_blob(g_nvs_handle, NVS_KEY_DETECT_CONFIG, &g_detect_config, sizeof(g_detect_config));
    nvs_commit(g_nvs_handle);
}
static void load_detect_config_from_nvs(void) {
    if (!g_nvs_handle) return;
    size_t sz = sizeof(g_detect_config);
    if (nvs_get_blob(g_nvs_handle, NVS_KEY_DETECT_CONFIG, &g_detect_config, &sz) == ESP_OK) {
        ESP_LOGI(TAG, "Loaded detect_config from NVS");
    } else {
        ESP_LOGI(TAG, "Using default detect_config");
    }
}

static void load_pins_from_nvs(void) {
    if (!g_nvs_handle) return;
    int32_t pin;
    if (nvs_get_i32(g_nvs_handle, NVS_KEY_WS2812_PIN, &pin) == ESP_OK) g_ws2812_pin = (gpio_num_t)pin;
    if (nvs_get_i32(g_nvs_handle, NVS_KEY_SOMEONE_PIN, &pin) == ESP_OK) g_someone_pin = (gpio_num_t)pin;
    if (nvs_get_i32(g_nvs_handle, NVS_KEY_MOVE_PIN, &pin) == ESP_OK) g_move_pin = (gpio_num_t)pin;

#if CONFIG_STATUS_LED_GPIO >= 0
    /* The status LED owns its pin, so move clashing outputs back to their defaults */
    if (g_someone_pin == CONFIG_STATUS_LED_GPIO) {
        ESP_LOGW(TAG, "GPIO %d is the status LED; someone output uses GPIO 4", CONFIG_STATUS_LED_GPIO);
        g_someone_pin = GPIO_NUM_4;
    }
    if (g_move_pin == CONFIG_STATUS_LED_GPIO) {
        ESP_LOGW(TAG, "GPIO %d is the status LED; move output uses GPIO 5", CONFIG_STATUS_LED_GPIO);
        g_move_pin = GPIO_NUM_5;
    }
#endif
}

static esp_err_t load_wifi_cfg_from_nvs(wifi_cfg_t *cfg) {
    if (!g_nvs_handle) return ESP_FAIL;
    size_t sz = sizeof(wifi_cfg_t);
    if (nvs_get_blob(g_nvs_handle, NVS_KEY_WIFI_CFG, cfg, &sz) == ESP_OK) {
        return ESP_OK;
    }
    return ESP_FAIL;
}

static void save_wifi_cfg_to_nvs(const wifi_cfg_t *cfg) {
    if (!g_nvs_handle) return;
    nvs_set_blob(g_nvs_handle, NVS_KEY_WIFI_CFG, cfg, sizeof(wifi_cfg_t));
    nvs_commit(g_nvs_handle);
}

static esp_err_t wifi_connect_sta_now(const char *ssid, const char *pass) {
    wifi_config_t wifi_cfg = {0};
    strncpy((char*)wifi_cfg.sta.ssid, ssid, sizeof(wifi_cfg.sta.ssid)-1);
    strncpy((char*)wifi_cfg.sta.password, pass, sizeof(wifi_cfg.sta.password)-1);
    esp_err_t err = esp_wifi_set_config(WIFI_IF_STA, &wifi_cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_wifi_set_config failed: %s", esp_err_to_name(err));
        return err;
    }
    err = esp_wifi_connect();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_wifi_connect failed: %s", esp_err_to_name(err));
        return err;
    }
    return ESP_OK;
}

/* Robust request body read */
static esp_err_t read_req_body(httpd_req_t *req, char **out_buf){
    int total = req->content_len;
    if (total <= 0) return ESP_FAIL;
    char *buf = (char*)malloc(total + 1);
    if (!buf) return ESP_ERR_NO_MEM;
    int received = 0;
    while (received < total){
        int r = httpd_req_recv(req, buf + received, total - received);
        if (r <= 0){
            free(buf);
            return ESP_FAIL;
        }
        received += r;
    }
    buf[received] = '\0';
    *out_buf = buf;
    return ESP_OK;
}

/* --------------------- Restart helper --------------------- */
static void restart_task(void *arg)
{
    int ms = (int)(intptr_t)arg;
    if (ms > 0) vTaskDelay(pdMS_TO_TICKS(ms));
    ESP_LOGI(TAG, "Restarting now...");
    esp_restart();
    vTaskDelete(NULL);
}

static void schedule_restart_ms(int ms)
{
    BaseType_t r = xTaskCreate(restart_task, "restart_task", 2048, (void*)(intptr_t)ms, tskIDLE_PRIORITY + 1, NULL);
    if (r != pdPASS) {
        ESP_LOGW(TAG, "Failed to create restart task, restarting immediately");
        vTaskDelay(pdMS_TO_TICKS(200));
        esp_restart();
    }
}

/* --------------------- HTTP Handlers --------------------- */
static esp_err_t root_get_handler(httpd_req_t *req){
    httpd_resp_set_type(req, "text/html");
    httpd_resp_set_hdr(req, "Connection", "close"); // FIX: Explicitly close connection
    httpd_resp_send(req, HTML_CONTENT, HTTPD_RESP_USE_STRLEN);
    return ESP_OK;
}
static esp_err_t favicon_get_handler(httpd_req_t *req){
    httpd_resp_set_status(req, "204 No Content");
    httpd_resp_set_hdr(req, "Connection", "close"); // FIX: Explicitly close connection
    httpd_resp_send(req, NULL, 0);
    return ESP_OK;
}
static esp_err_t http_send_json(httpd_req_t *req, cJSON *obj){
    char *json = cJSON_PrintUnformatted(obj);
    if (!json) return ESP_FAIL;
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Connection", "close"); // FIX: Explicitly close connection
    httpd_resp_sendstr(req, json);
    free(json);
    return ESP_OK;
}

/* --------------------- AUTH login endpoint --------------------- */
static esp_err_t login_post_handler(httpd_req_t *req) {
    char *buf = NULL;
    if (read_req_body(req, &buf) != ESP_OK) { httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "read body"); return ESP_FAIL; }
    cJSON *root = cJSON_Parse(buf);
    free(buf);
    if (!root) { httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Bad JSON"); return ESP_FAIL; }

    cJSON *ju = cJSON_GetObjectItem(root, "user");
    cJSON *jp = cJSON_GetObjectItem(root, "pass");
    if (!cJSON_IsString(ju) || !cJSON_IsString(jp)) { cJSON_Delete(root); httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Bad fields"); return ESP_FAIL; }

    const char *user = ju->valuestring;
    const char *pass = jp->valuestring;

    bool ok = false;
    if (strcmp(user, "admin") == 0) {
        char stored_pass[65] = {0};
        size_t psz = sizeof(stored_pass);
        if (g_nvs_handle && nvs_get_str(g_nvs_handle, NVS_KEY_ADMIN_PASS, stored_pass, &psz) == ESP_OK) {
            if (strcmp(pass, stored_pass) == 0) ok = true;
        } else {
            if (strcmp(pass, "admin") == 0) ok = true;
        }
    }

    cJSON *resp = cJSON_CreateObject();
    if (ok) {
        char new_token[33] = {0};
        generate_session_token(new_token, sizeof(new_token));
        if (add_session_token(new_token)) {
            char cookie_str[64] = {0};
            snprintf(cookie_str, sizeof(cookie_str), "session=%s; Path=/; HttpOnly; SameSite=Strict; Max-Age=86400", new_token);  // 24-hour expiry
            httpd_resp_set_hdr(req, "Set-Cookie", cookie_str);
            cJSON_AddStringToObject(resp, "result", "ok");
        } else {
            cJSON_AddStringToObject(resp, "result", "error");
            cJSON_AddStringToObject(resp, "error", "Maximum sessions reached");
        }
    } else {
        cJSON_AddStringToObject(resp, "result", "error");
        cJSON_AddStringToObject(resp, "error", "unauthorized");
    }
    http_send_json(req, resp);
    cJSON_Delete(resp);
    cJSON_Delete(root);
    return ESP_OK;
}

/* --------------------- Logout endpoint --------------------- */
static esp_err_t logout_post_handler(httpd_req_t *req) {
    char cookie_hdr[128] = {0};
    if (httpd_req_get_hdr_value_str(req, "Cookie", cookie_hdr, sizeof(cookie_hdr)) == ESP_OK) {
        // Parse for "session=tokenvalue"
        char *session_start = strstr(cookie_hdr, "session=");
        if (session_start) {
            session_start += strlen("session=");  // Skip to value
            char session_value[33] = {0};
            snprintf(session_value, sizeof(session_value), "%s", session_start);  // Crude parse
            char *semicolon = strchr(session_value, ';');
            if (semicolon) *semicolon = '\0';  // Trim if needed
            remove_session_token(session_value);
        }
    }

    httpd_resp_set_hdr(req, "Set-Cookie", "session=; Path=/; Max-Age=0");  // Delete client cookie
    cJSON *resp = cJSON_CreateObject();
    cJSON_AddStringToObject(resp, "result", "ok");
    http_send_json(req, resp);
    cJSON_Delete(resp);
    return ESP_OK;
}

/* --------------------- NEW: Password change endpoint --------------------- */
static esp_err_t change_password_post_handler(httpd_req_t *req) {
    if (!require_auth_or_respond_401(req)) return ESP_OK;

    char *buf = NULL;
    if (read_req_body(req, &buf) != ESP_OK) { httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "read body"); return ESP_FAIL; }
    cJSON *root = cJSON_Parse(buf);
    free(buf);
    if (!root) { httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Bad JSON"); return ESP_FAIL; }

    cJSON *j_current = cJSON_GetObjectItem(root, "current_pass");
    cJSON *j_new = cJSON_GetObjectItem(root, "new_pass");

    if (!cJSON_IsString(j_current) || !cJSON_IsString(j_new)) {
        cJSON_Delete(root);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Bad fields");
        return ESP_FAIL;
    }

    const char *current_pass = j_current->valuestring;
    const char *new_pass = j_new->valuestring;

    char stored_pass[65] = {0};
    size_t psz = sizeof(stored_pass);
    bool current_pass_ok = false;

    if (g_nvs_handle && nvs_get_str(g_nvs_handle, NVS_KEY_ADMIN_PASS, stored_pass, &psz) == ESP_OK) {
        current_pass_ok = (strcmp(current_pass, stored_pass) == 0);
    } else {
        current_pass_ok = (strcmp(current_pass, "admin") == 0);
    }

    cJSON *resp = cJSON_CreateObject();
    if (!current_pass_ok) {
        cJSON_AddStringToObject(resp, "result", "error");
        cJSON_AddStringToObject(resp, "error", "Invalid current password.");
    } else {
        if (g_nvs_handle && nvs_set_str(g_nvs_handle, NVS_KEY_ADMIN_PASS, new_pass) == ESP_OK) {
            nvs_commit(g_nvs_handle);
            cJSON_AddStringToObject(resp, "result", "ok");
            ESP_LOGI(TAG, "Admin password changed successfully.");
            
            // Get the current session token from the cookie
            char cookie_hdr[128] = {0};
            if (httpd_req_get_hdr_value_str(req, "Cookie", cookie_hdr, sizeof(cookie_hdr)) == ESP_OK) {
                char *session_start = strstr(cookie_hdr, "session=");
                if (session_start) {
                    session_start += strlen("session=");
                    char session_value[33] = {0};
                    snprintf(session_value, sizeof(session_value), "%s", session_start);
                    char *semicolon = strchr(session_value, ';');
                    if (semicolon) *semicolon = '\0';
                    remove_session_token(session_value);
                }
            }
            // Invalidate the client-side cookie
            httpd_resp_set_hdr(req, "Set-Cookie", "session=; Path=/; Max-Age=0");
        } else {
            cJSON_AddStringToObject(resp, "result", "error");
            cJSON_AddStringToObject(resp, "error", "Failed to save new password.");
        }
    }

    http_send_json(req, resp);
    cJSON_Delete(resp);
    cJSON_Delete(root);
    return ESP_OK;
}

/* --------------------- config handlers (now require auth) --------------------- */
static esp_err_t config_get_handler(httpd_req_t *req){
    if (!require_auth_or_respond_401(req)) return ESP_OK;

    cJSON *root = cJSON_CreateObject();
    if (!root) return ESP_ERR_NO_MEM;
    cJSON_AddBoolToObject(root, "threshold_calibrate", g_detect_config.threshold_calibrate);
    cJSON_AddNumberToObject(root, "threshold_calibrate_timeout", g_detect_config.threshold_calibrate_timeout);
    int someone_timeout_int = (int)(g_detect_config.someone_timeout + 0.5f);
	cJSON_AddNumberToObject(root, "someone_timeout", someone_timeout_int);
    double move_threshold_rounded = round(g_detect_config.move_threshold * 10000.0) / 10000.0;
    cJSON_AddNumberToObject(root, "move_threshold", move_threshold_rounded);
    cJSON_AddNumberToObject(root, "filter_window", g_detect_config.filter_window);
    cJSON_AddNumberToObject(root, "filter_count", g_detect_config.filter_count);
    http_send_json(req, root);
    cJSON_Delete(root);
    return ESP_OK;
}

/* ... calibration LED helpers unchanged ... */
static void start_calib_led_timer(void){
    if (g_calib_led_timerhandle) {
        xTimerStart(g_calib_led_timerhandle, 0);
    }
}
static void stop_calib_led_timer_and_off(void){
    if (g_calib_led_timerhandle) {
        xTimerStop(g_calib_led_timerhandle, 0);
    }
    set_led_rgb_if_enabled(0,0,0); // use helper
}

/* Modified config_post_handler: enforce auth */
static esp_err_t config_post_handler(httpd_req_t *req){
    if (!require_auth_or_respond_401(req)) return ESP_OK;

    char *buf = NULL;
    if (read_req_body(req, &buf) != ESP_OK) { httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "read body"); return ESP_FAIL; }
    cJSON *root = cJSON_Parse(buf);
    free(buf);
    if (!root) { httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Bad JSON"); return ESP_FAIL; }

    cJSON *j;
    bool requested_calib = false;
    if ((j = cJSON_GetObjectItem(root, "threshold_calibrate")) && cJSON_IsBool(j)) {
        requested_calib = cJSON_IsTrue(j);
        g_detect_config.threshold_calibrate = requested_calib;
    }
    if ((j = cJSON_GetObjectItem(root, "threshold_calibrate_timeout")) && cJSON_IsNumber(j)) g_detect_config.threshold_calibrate_timeout = (uint8_t)j->valuedouble;
    if ((j = cJSON_GetObjectItem(root, "someone_timeout")) && cJSON_IsNumber(j)) g_detect_config.someone_timeout = j->valuedouble;
    if ((j = cJSON_GetObjectItem(root, "move_threshold")) && cJSON_IsNumber(j)) g_detect_config.move_threshold = j->valuedouble;
    if ((j = cJSON_GetObjectItem(root, "filter_window")) && cJSON_IsNumber(j)) g_detect_config.filter_window = (uint8_t)j->valuedouble;
    if ((j = cJSON_GetObjectItem(root, "filter_count")) && cJSON_IsNumber(j)) g_detect_config.filter_count = (uint8_t)j->valuedouble;

    if (requested_calib) {
        g_auto_calibrate_timerleft = g_detect_config.threshold_calibrate_timeout;
        xTimerStart(g_auto_calibrate_timerhandle, portMAX_DELAY);
        esp_radar_train_start();
        start_calib_led_timer();

    } else {
        xTimerStop(g_auto_calibrate_timerhandle, portMAX_DELAY);
        stop_calib_led_timer_and_off();
    }

    save_detect_config_to_nvs();

    cJSON *resp = cJSON_CreateObject();
    cJSON_AddStringToObject(resp, "result", "ok");
    http_send_json(req, resp);
    cJSON_Delete(resp);
    cJSON_Delete(root);
    return ESP_OK;
}

/* --------------------- status handler extended to include Wi-Fi info (requires auth) --------------------- */
static esp_err_t status_get_handler(httpd_req_t *req){
    if (!require_auth_or_respond_401(req)) return ESP_OK;

    ESP_LOGI(TAG, "status_get_handler called (URI=%s)", req->uri ? req->uri : "(null)");

    cJSON *root = cJSON_CreateObject();
    if (!root) {
        ESP_LOGE(TAG, "status_get_handler: cJSON_CreateObject failed");
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "json fail");
        return ESP_ERR_NO_MEM;
    }

    cJSON_AddBoolToObject(root, "someone_status", g_someone_status);
    cJSON_AddBoolToObject(root, "move_status", g_move_status);
    cJSON_AddNumberToObject(root, "last_report_ts_ms", g_last_report_ts);
	cJSON_AddNumberToObject(root, "wifi_jitter", g_current_jitter);

    EventBits_t bits = 0;
    if (s_wifi_event_group) bits = xEventGroupGetBits(s_wifi_event_group);
    else ESP_LOGW(TAG, "status_get_handler: s_wifi_event_group is NULL");
    bool wifi_connected = (bits & WIFI_CONNECTED_BIT) != 0;
    cJSON_AddBoolToObject(root, "wifi_connected", wifi_connected);

    char ssid[33] = "";
    char bssid[32] = "";
    char ip_str[16] = "";
    char gw_str[16] = "";
    int rssi = 0;

    if (wifi_connected) {
        wifi_ap_record_t ap_info;
        if (esp_wifi_sta_get_ap_info(&ap_info) == ESP_OK) {
            memcpy(ssid, ap_info.ssid, sizeof(ap_info.ssid));
            ssid[sizeof(ssid)-1] = '\0';
            snprintf(bssid, sizeof(bssid), "%02X:%02X:%02X:%02X:%02X:%02X",
                     ap_info.bssid[0], ap_info.bssid[1], ap_info.bssid[2],
                     ap_info.bssid[3], ap_info.bssid[4], ap_info.bssid[5]);
            rssi = ap_info.rssi;
            ESP_LOGI(TAG, "AP info: ssid='%s' bssid=%s rssi=%d", ssid, bssid, rssi);
        } else {
            ESP_LOGW(TAG, "esp_wifi_sta_get_ap_info() failed");
        }

        esp_netif_t *sta = esp_netif_get_handle_from_ifkey("WIFI_STA_DEF");
        if (!sta) {
            ESP_LOGW(TAG, "esp_netif_get_handle_from_ifkey(\"WIFI_STA_DEF\") returned NULL");
        } else {
            esp_netif_ip_info_t ip_info;
            if (esp_netif_get_ip_info(sta, &ip_info) == ESP_OK) {
                snprintf(ip_str, sizeof(ip_str), IPSTR, IP2STR(&ip_info.ip));
                snprintf(gw_str, sizeof(gw_str), IPSTR, IP2STR(&ip_info.gw));
                ESP_LOGI(TAG, "IP info: ip=%s gw=%s", ip_str, gw_str);
            } else {
                ESP_LOGW(TAG, "esp_netif_get_ip_info() failed");
            }
        }

        if (ssid[0] == '\0') {
            wifi_config_t cfg;
            if (esp_wifi_get_config(WIFI_IF_STA, &cfg) == ESP_OK) {
                memcpy(ssid, cfg.sta.ssid, sizeof(cfg.sta.ssid));
                ssid[sizeof(cfg.sta.ssid)-1] = '\0';
                ESP_LOGI(TAG, "Fallback: esp_wifi_get_config() ssid='%s'", ssid);
            } else {
                ESP_LOGW(TAG, "esp_wifi_get_config(WIFI_IF_STA) failed");
            }
        }
    } else {
        ESP_LOGI(TAG, "Not connected -- skipping AP/IP retrieval");
    }

    cJSON_AddStringToObject(root, "wifi_ssid", ssid);
    cJSON_AddStringToObject(root, "wifi_bssid", bssid);
    cJSON_AddStringToObject(root, "wifi_ip", ip_str);
    cJSON_AddStringToObject(root, "wifi_gw", gw_str);
    cJSON_AddNumberToObject(root, "wifi_rssi", rssi);

    wifi_cfg_t stored;
    if (load_wifi_cfg_from_nvs(&stored) == ESP_OK && stored.ssid[0] != '\0') {
        cJSON_AddStringToObject(root, "stored_ssid", stored.ssid);
        cJSON_AddBoolToObject(root, "stored_pass_set", (stored.pass[0] != '\0'));
    } else {
        cJSON_AddStringToObject(root, "stored_ssid", "");
        cJSON_AddBoolToObject(root, "stored_pass_set", false);
    }

    http_send_json(req, root);
    cJSON_Delete(root);
    return ESP_OK;
}

/* Modified calibrate_post_handler: enforce auth */
static esp_err_t calibrate_post_handler(httpd_req_t *req){
    if (!require_auth_or_respond_401(req)) return ESP_OK;

    char *buf = NULL;
    if (read_req_body(req, &buf) != ESP_OK) { httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "read body"); return ESP_FAIL; }
    cJSON *root = cJSON_Parse(buf);
    free(buf);
    if (!root) { httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Bad JSON"); return ESP_FAIL; }

    cJSON *action = cJSON_GetObjectItem(root, "action");
    if (!cJSON_IsString(action)) { cJSON_Delete(root); httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Missing action"); return ESP_FAIL; }

    if (strcmp(action->valuestring, "start") == 0) {
        g_detect_config.threshold_calibrate = true;
        g_auto_calibrate_timerleft = g_detect_config.threshold_calibrate_timeout;
        xTimerStart(g_auto_calibrate_timerhandle, portMAX_DELAY);
        esp_radar_train_start();
        start_calib_led_timer();

        save_detect_config_to_nvs();

    } else {
        g_detect_config.threshold_calibrate = false;
        xTimerStop(g_auto_calibrate_timerhandle, portMAX_DELAY);
        esp_radar_train_stop(&g_someone_threshold, &g_detect_config.move_threshold);
        stop_calib_led_timer_and_off();

        save_detect_config_to_nvs();

        cJSON *resp = cJSON_CreateObject();
        cJSON_AddStringToObject(resp, "result", "ok");
        http_send_json(req, resp);
        cJSON_Delete(resp);
        cJSON_Delete(root);

        ESP_LOGI(TAG, "Calibration stopped.");
        return ESP_OK;
    }

    cJSON *resp = cJSON_CreateObject();
    cJSON_AddStringToObject(resp, "result", "ok");
    http_send_json(req, resp);
    cJSON_Delete(resp);
    cJSON_Delete(root);
    return ESP_OK;
}

/* Enforce auth for wifi POST */
static esp_err_t wifi_post_handler(httpd_req_t *req){
    if (!require_auth_or_respond_401(req)) return ESP_OK;

    char *buf = NULL;
    if (read_req_body(req, &buf) != ESP_OK){ httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "read body"); return ESP_FAIL; }
    cJSON *root = cJSON_Parse(buf);
    free(buf);
    if (!root) { httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Bad JSON"); return ESP_FAIL; }

    cJSON *jssid = cJSON_GetObjectItem(root, "ssid");
    cJSON *jpass = cJSON_GetObjectItem(root, "pass");
    if (!cJSON_IsString(jssid) || !cJSON_IsString(jpass)) { cJSON_Delete(root); httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Bad fields"); return ESP_FAIL; }

    wifi_cfg_t newcfg = {0};
    strncpy(newcfg.ssid, jssid->valuestring, sizeof(newcfg.ssid)-1);
    newcfg.ssid[sizeof(newcfg.ssid)-1] = '\0';
    strncpy(newcfg.pass, jpass->valuestring, sizeof(newcfg.pass)-1);
    newcfg.pass[sizeof(newcfg.pass)-1] = '\0';

    save_wifi_cfg_to_nvs(&newcfg);

    esp_err_t err = wifi_connect_sta_now(newcfg.ssid, newcfg.pass);

    cJSON *resp = cJSON_CreateObject();
    if (err == ESP_OK) {
        cJSON_AddStringToObject(resp, "result", "connecting");
        http_send_json(req, resp);
        cJSON_Delete(resp);
        cJSON_Delete(root);
        // Reboot after saving new credentials to apply them
        ESP_LOGI(TAG, "New Wi-Fi credentials saved. Rebooting now...");
        vTaskDelay(pdMS_TO_TICKS(1000)); // Delay to ensure response is sent
        esp_restart();
    } else {
        cJSON_AddStringToObject(resp, "result", "error");
        cJSON_AddStringToObject(resp, "error", esp_err_to_name(err));
        http_send_json(req, resp);
        cJSON_Delete(resp);
        cJSON_Delete(root);
        // If connection fails, keep the breathing LED on (if enabled)
        xTimerStart(g_disconnected_led_timerhandle, 0);
    }
    return ESP_OK;
}

/* Wi-Fi scan handler: enforce auth */
static esp_err_t scan_get_handler(httpd_req_t *req) {
    if (!require_auth_or_respond_401(req)) return ESP_OK;

    ESP_LOGI(TAG, "Starting Wi-Fi scan...");

    // Stop any ongoing scan
    esp_wifi_scan_stop();

    // Configure scan to include hidden networks if desired
    wifi_scan_config_t scan_config = {
        .ssid = 0,
        .bssid = 0,
        .channel = 0,
        .show_hidden = true,  // Enable scanning for hidden SSIDs
        .scan_type = WIFI_SCAN_TYPE_ACTIVE,
        .scan_time.active.min = 100,
        .scan_time.active.max = 300
    };

    esp_err_t ret = esp_wifi_scan_start(&scan_config, true);  // Blocking scan
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "esp_wifi_scan_start failed: %s", esp_err_to_name(ret));
        cJSON *resp = cJSON_CreateObject();
        cJSON_AddStringToObject(resp, "error", esp_err_to_name(ret));
        httpd_resp_set_status(req, "500 Internal Server Error");
        httpd_resp_set_hdr(req, "Connection", "close"); // FIX: Explicitly close connection
        http_send_json(req, resp);
        cJSON_Delete(resp);
        return ESP_OK;
    }

    uint16_t ap_count = 0;
    ret = esp_wifi_scan_get_ap_num(&ap_count);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "esp_wifi_scan_get_ap_num failed: %s", esp_err_to_name(ret));
        cJSON *resp = cJSON_CreateObject();
        cJSON_AddStringToObject(resp, "error", esp_err_to_name(ret));
        httpd_resp_set_status(req, "500 Internal Server Error");
        httpd_resp_set_hdr(req, "Connection", "close"); // FIX: Explicitly close connection
        http_send_json(req, resp);
        cJSON_Delete(resp);
        return ESP_OK;
    }

    ESP_LOGI(TAG, "Found %d networks", ap_count);

    if (ap_count == 0) {
        // Send empty array if no networks found
        cJSON *root = cJSON_CreateArray();
        httpd_resp_set_hdr(req, "Connection", "close"); // FIX: Explicitly close connection
        http_send_json(req, root);
        cJSON_Delete(root);
        return ESP_OK;
    }

    wifi_ap_record_t *ap_list = (wifi_ap_record_t *)malloc(sizeof(wifi_ap_record_t) * ap_count);
    if (!ap_list) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "No memory");
        return ESP_ERR_NO_MEM;
    }

    ret = esp_wifi_scan_get_ap_records(&ap_count, ap_list);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "esp_wifi_scan_get_ap_records failed: %s", esp_err_to_name(ret));
        free(ap_list);
        cJSON *resp = cJSON_CreateObject();
        cJSON_AddStringToObject(resp, "error", esp_err_to_name(ret));
        httpd_resp_set_status(req, "500 Internal Server Error");
        httpd_resp_set_hdr(req, "Connection", "close"); // FIX: Explicitly close connection
        http_send_json(req, resp);
        cJSON_Delete(resp);
        return ESP_OK;
    }

    cJSON *root = cJSON_CreateArray();
    if (!root) { free(ap_list); return ESP_ERR_NO_MEM; }

    for (int i = 0; i < ap_count; i++) {
        cJSON *ap_obj = cJSON_CreateObject();
        cJSON_AddStringToObject(ap_obj, "ssid", (const char *)ap_list[i].ssid);
        cJSON_AddNumberToObject(ap_obj, "rssi", ap_list[i].rssi);
        char *authmode_str;
        switch(ap_list[i].authmode) {
            case WIFI_AUTH_OPEN: authmode_str = "OPEN"; break;
            case WIFI_AUTH_WEP: authmode_str = "WEP"; break;
            case WIFI_AUTH_WPA_PSK: authmode_str = "WPA_PSK"; break;
            case WIFI_AUTH_WPA2_PSK: authmode_str = "WPA2_PSK"; break;
            case WIFI_AUTH_WPA_WPA2_PSK: authmode_str = "WPA_WPA2_PSK"; break;
            case WIFI_AUTH_WPA2_ENTERPRISE: authmode_str = "WPA2_ENTERPRISE"; break;
            case WIFI_AUTH_WPA3_PSK: authmode_str = "WPA3_PSK"; break;
            default: authmode_str = "UNKNOWN"; break;
        }
        cJSON_AddStringToObject(ap_obj, "auth_mode", authmode_str);
        cJSON_AddItemToArray(root, ap_obj);
    }

    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Connection", "close"); // FIX: Explicitly close connection
    http_send_json(req, root);
    cJSON_Delete(root);
    free(ap_list);
    return ESP_OK;
}

/* Pins GET handler */
static esp_err_t pins_get_handler(httpd_req_t *req) {
    if (!require_auth_or_respond_401(req)) return ESP_OK;

    cJSON *root = cJSON_CreateObject();
    if (!root) return ESP_ERR_NO_MEM;
    cJSON_AddNumberToObject(root, "ws2812_pin", g_ws2812_pin);
    cJSON_AddNumberToObject(root, "someone_pin", g_someone_pin);
    cJSON_AddNumberToObject(root, "move_pin", g_move_pin);
    http_send_json(req, root);
    cJSON_Delete(root);
    return ESP_OK;
}

/* Pins POST handler */
static esp_err_t pins_post_handler(httpd_req_t *req) {
    if (!require_auth_or_respond_401(req)) return ESP_OK;

    char *buf = NULL;
    if (read_req_body(req, &buf) != ESP_OK) { httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "read body"); return ESP_FAIL; }
    cJSON *root = cJSON_Parse(buf);
    free(buf);
    if (!root) { httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Bad JSON"); return ESP_FAIL; }

    cJSON *j_ws = cJSON_GetObjectItem(root, "ws2812_pin");
    cJSON *j_some = cJSON_GetObjectItem(root, "someone_pin");
    cJSON *j_move = cJSON_GetObjectItem(root, "move_pin");

    bool updated = false;  // Track if any pin changed

    if (j_ws && cJSON_IsString(j_ws)) {
        char *endptr;
        long val = strtol(j_ws->valuestring, &endptr, 10);
        if (endptr != j_ws->valuestring && *endptr == '\0' && val >= 0 && val <= 39) {  // Validate 0-39
            g_ws2812_pin = (gpio_num_t)val;
            esp_err_t err = nvs_set_i32(g_nvs_handle, NVS_KEY_WS2812_PIN, g_ws2812_pin);
            if (err != ESP_OK) ESP_LOGE(TAG, "nvs_set_i32 WS2812 failed: %s", esp_err_to_name(err));
            else updated = true;
        } else {
            ESP_LOGW(TAG, "Invalid WS2812 pin value: %s", j_ws->valuestring);
        }
    }

    if (j_some && cJSON_IsString(j_some)) {
        char *endptr;
        long val = strtol(j_some->valuestring, &endptr, 10);
        if (endptr != j_some->valuestring && *endptr == '\0' && val >= 0 && val <= 39) {
            g_someone_pin = (gpio_num_t)val;
            esp_err_t err = nvs_set_i32(g_nvs_handle, NVS_KEY_SOMEONE_PIN, g_someone_pin);
            if (err != ESP_OK) ESP_LOGE(TAG, "nvs_set_i32 someone failed: %s", esp_err_to_name(err));
            else updated = true;
        } else {
            ESP_LOGW(TAG, "Invalid someone pin value: %s", j_some->valuestring);
        }
    }

    if (j_move && cJSON_IsString(j_move)) {
        char *endptr;
        long val = strtol(j_move->valuestring, &endptr, 10);
        if (endptr != j_move->valuestring && *endptr == '\0' && val >= 0 && val <= 39) {
            g_move_pin = (gpio_num_t)val;
            esp_err_t err = nvs_set_i32(g_nvs_handle, NVS_KEY_MOVE_PIN, g_move_pin);
            if (err != ESP_OK) ESP_LOGE(TAG, "nvs_set_i32 move failed: %s", esp_err_to_name(err));
            else updated = true;
        } else {
            ESP_LOGW(TAG, "Invalid move pin value: %s", j_move->valuestring);
        }
    }

    esp_err_t commit_err = nvs_commit(g_nvs_handle);
    if (commit_err != ESP_OK) ESP_LOGE(TAG, "nvs_commit failed: %s", esp_err_to_name(commit_err));

    cJSON *resp = cJSON_CreateObject();
    if (updated) {
        cJSON_AddStringToObject(resp, "result", "ok");
    } else {
        cJSON_AddStringToObject(resp, "result", "error");
        cJSON_AddStringToObject(resp, "error", "Invalid pin values");
    }
    http_send_json(req, resp);
    cJSON_Delete(resp);
    cJSON_Delete(root);
    return ESP_OK;
}

/* NEW: LED GET handler */
static esp_err_t led_get_handler(httpd_req_t *req) {
    if (!require_auth_or_respond_401(req)) return ESP_OK;
    cJSON *root = cJSON_CreateObject();
    cJSON_AddBoolToObject(root, "led_enabled", g_led_enabled);
    http_send_json(req, root);
    cJSON_Delete(root);
    return ESP_OK;
}

/* NEW: LED POST handler */
static esp_err_t led_post_handler(httpd_req_t *req) {
    if (!require_auth_or_respond_401(req)) return ESP_OK;

    char *buf = NULL;
    esp_err_t ret = read_req_body(req, &buf);
    cJSON *resp = cJSON_CreateObject();

    if (ret != ESP_OK) {
        cJSON_AddStringToObject(resp, "result", "error");
        cJSON_AddStringToObject(resp, "error", "Failed to read request body");
        http_send_json(req, resp);
        cJSON_Delete(resp);
        return ESP_OK;
    }

    cJSON *root = cJSON_Parse(buf);
    free(buf);

    if (!root) {
        cJSON_AddStringToObject(resp, "result", "error");
        cJSON_AddStringToObject(resp, "error", "Invalid JSON");
        http_send_json(req, resp);
        cJSON_Delete(resp);
        return ESP_OK;
    }

    cJSON *j_enable = cJSON_GetObjectItem(root, "led_enabled");
    if (!cJSON_IsBool(j_enable)) {
        cJSON_AddStringToObject(resp, "result", "error");
        cJSON_AddStringToObject(resp, "error", "Missing or invalid 'led_enabled' field");
        http_send_json(req, resp);
        cJSON_Delete(resp);
        cJSON_Delete(root);
        return ESP_OK;
    }

    g_led_enabled = cJSON_IsTrue(j_enable);
    if (g_nvs_handle) {
        nvs_set_u8(g_nvs_handle, NVS_KEY_LED_ENABLE, g_led_enabled ? 1 : 0);
        nvs_commit(g_nvs_handle);
    }
    if (!g_led_enabled) set_led_rgb_if_enabled(0, 0, 0);

    cJSON_AddBoolToObject(resp, "led_enabled", g_led_enabled);
    http_send_json(req, resp);
    cJSON_Delete(resp);
    cJSON_Delete(root);
    return ESP_OK;
}

/* Reboot endpoint */
static esp_err_t reboot_post_handler(httpd_req_t *req){
    if (!require_auth_or_respond_401(req)) return ESP_OK;

    cJSON *resp = cJSON_CreateObject();
    cJSON_AddStringToObject(resp, "result", "ok");
    httpd_resp_set_hdr(req, "Connection", "close"); // FIX: Explicitly close connection
    http_send_json(req, resp);
    cJSON_Delete(resp);

    schedule_restart_ms(1000);
    return ESP_OK;
}

/* Factory reset endpoint */
static esp_err_t factory_reset_post_handler(httpd_req_t *req){
    if (!require_auth_or_respond_401(req)) return ESP_OK;

    if (g_nvs_handle) {
        nvs_erase_all(g_nvs_handle);
        nvs_commit(g_nvs_handle);
    }

    cJSON *resp = cJSON_CreateObject();
    cJSON_AddStringToObject(resp, "result", "ok");
    httpd_resp_set_hdr(req, "Connection", "close"); // FIX: Explicitly close connection
    http_send_json(req, resp);
    cJSON_Delete(resp);

    schedule_restart_ms(1000);
    return ESP_OK;
}

static void start_webserver(void) {
    if (s_http_server) return;
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.max_uri_handlers = 20;
    config.server_port = 80;
    config.lru_purge_enable = true; // IMPORTANT FIX: Enable LRU to prevent socket leaks
    config.uri_match_fn = httpd_uri_match_wildcard;

    if (httpd_start(&s_http_server, &config) == ESP_OK) {
        httpd_uri_t root_get = { .uri = "/", .method = HTTP_GET, .handler = root_get_handler, .user_ctx = NULL };
        httpd_register_uri_handler(s_http_server, &root_get);
        httpd_uri_t favicon = { .uri = "/favicon.ico", .method = HTTP_GET, .handler = favicon_get_handler, .user_ctx = NULL };
        httpd_register_uri_handler(s_http_server, &favicon);

        httpd_uri_t login_post = { .uri = "/login", .method = HTTP_POST, .handler = login_post_handler, .user_ctx = NULL };
        httpd_register_uri_handler(s_http_server, &login_post);

        // New handler for logout
        httpd_uri_t logout_post = { .uri = "/logout", .method = HTTP_POST, .handler = logout_post_handler, .user_ctx = NULL };
        httpd_register_uri_handler(s_http_server, &logout_post);

        // New handler for password change
        httpd_uri_t change_pass_post = { .uri = "/change_password", .method = HTTP_POST, .handler = change_password_post_handler, .user_ctx = NULL };
        httpd_register_uri_handler(s_http_server, &change_pass_post);

        httpd_uri_t cfg_get = { .uri = "/config", .method = HTTP_GET, .handler = config_get_handler, .user_ctx = NULL };
        httpd_register_uri_handler(s_http_server, &cfg_get);
        httpd_uri_t cfg_post = { .uri = "/config", .method = HTTP_POST, .handler = config_post_handler, .user_ctx = NULL };
        httpd_register_uri_handler(s_http_server, &cfg_post);
        httpd_uri_t st_get = { .uri = "/status", .method = HTTP_GET, .handler = status_get_handler, .user_ctx = NULL };
        httpd_register_uri_handler(s_http_server, &st_get);
        httpd_uri_t cal_post = { .uri = "/calibrate", .method = HTTP_POST, .handler = calibrate_post_handler, .user_ctx = NULL };
        httpd_register_uri_handler(s_http_server, &cal_post);
        httpd_uri_t wifi_post_uri = { .uri = "/wifi", .method = HTTP_POST, .handler = wifi_post_handler, .user_ctx = NULL };
        httpd_register_uri_handler(s_http_server, &wifi_post_uri);
        /* Register Wi-Fi scan handler */
        httpd_uri_t scan_get = { .uri = "/scan", .method = HTTP_GET, .handler = scan_get_handler, .user_ctx = NULL };
        httpd_register_uri_handler(s_http_server, &scan_get);
        /* Register pins handlers */
        httpd_uri_t pins_get = { .uri = "/pins", .method = HTTP_GET, .handler = pins_get_handler, .user_ctx = NULL };
        httpd_register_uri_handler(s_http_server, &pins_get);
        httpd_uri_t pins_post = { .uri = "/pins", .method = HTTP_POST, .handler = pins_post_handler, .user_ctx = NULL };
        httpd_register_uri_handler(s_http_server, &pins_post);
        /* Register reboot handler */
        httpd_uri_t reboot_post = { .uri = "/reboot", .method = HTTP_POST, .handler = reboot_post_handler, .user_ctx = NULL };
        httpd_register_uri_handler(s_http_server, &reboot_post);
        /* Register factory reset handler */
        httpd_uri_t factory_reset_post = { .uri = "/factory_reset", .method = HTTP_POST, .handler = factory_reset_post_handler, .user_ctx = NULL };
        httpd_register_uri_handler(s_http_server, &factory_reset_post);
        /* Register LED handlers */
        httpd_uri_t led_get = { .uri = "/led", .method = HTTP_GET, .handler = led_get_handler, .user_ctx = NULL };
        httpd_register_uri_handler(s_http_server, &led_get);
        httpd_uri_t led_post = { .uri = "/led", .method = HTTP_POST, .handler = led_post_handler, .user_ctx = NULL };
        httpd_register_uri_handler(s_http_server, &led_post);
        ESP_LOGI(TAG, "HTTP server started");
    } else {
        ESP_LOGE(TAG, "Failed to start HTTP server");
    }
}

/* --------------------- SoftAP control - REMOVED --------------------- */
static void start_softap(void) {
    // Only run SoftAP for configuration
    ESP_ERROR_CHECK( esp_wifi_set_mode(WIFI_MODE_APSTA) );
    wifi_config_t ap_config = {0};
    strncpy((char*)ap_config.ap.ssid, SOFTAP_SSID, sizeof(ap_config.ap.ssid)-1);
    ap_config.ap.ssid[sizeof(ap_config.ap.ssid)-1] = '\0';
    ap_config.ap.ssid_len = strlen(SOFTAP_SSID);
    ap_config.ap.max_connection = SOFTAP_MAX_CONN;
    ap_config.ap.channel = SOFTAP_CHANNEL;
    if (strlen(SOFTAP_PASS) >= 8) {
        ap_config.ap.authmode = SOFTAP_AUTHMODE;
        strncpy((char*)ap_config.ap.password, SOFTAP_PASS, sizeof(ap_config.ap.password)-1);
        ap_config.ap.password[sizeof(ap_config.ap.password)-1] = '\0';
    } else {
        ap_config.ap.authmode = WIFI_AUTH_OPEN;
        ap_config.ap.password[0] = '\0';
    }

    ESP_ERROR_CHECK( esp_wifi_set_config(WIFI_IF_AP, &ap_config) );
    ESP_LOGI(TAG, "SoftAP '%s' started (pass: %s)", SOFTAP_SSID, (ap_config.ap.authmode == WIFI_AUTH_OPEN) ? "OPEN" : SOFTAP_PASS);
}

/* Disable SoftAP without touching STA (used when we previously started AP mode) - REMOVED */
static void stop_softap_only(void)
{
    wifi_mode_t mode;
    if (esp_wifi_get_mode(&mode) != ESP_OK) {
        ESP_LOGW(TAG, "stop_softap_only: esp_wifi_get_mode failed");
        return;
    }

    if (mode == WIFI_MODE_APSTA) {
        ESP_LOGI(TAG, "Disabling SoftAP (leaving STA active)");
        ESP_ERROR_CHECK( esp_wifi_set_mode(WIFI_MODE_STA) );
    } else {
        ESP_LOGI(TAG, "stop_softap_only: SoftAP not active (mode=%d)", mode);
    }
}

/* --------------------- Radar + calibration LED timer --------------------- */
static void auto_calibrate_timercb(TimerHandle_t timer) {
    g_auto_calibrate_timerleft -= AUTO_CALIBRATE_RAPORT_INTERVAL;
    if (g_auto_calibrate_timerleft <= 0) {
        g_auto_calibrate_timerleft = g_detect_config.threshold_calibrate_timeout;
        g_detect_config.threshold_calibrate = false;
        xTimerStop(g_auto_calibrate_timerhandle, portMAX_DELAY);
        // call train_stop and persist
        esp_radar_train_stop(&g_someone_threshold, &g_detect_config.move_threshold);
        save_detect_config_to_nvs();
        stop_calib_led_timer_and_off();

        ESP_LOGI(TAG, "Auto-calibrate finished.");
        return;
    }
    ESP_LOGI(TAG, "Auto-calibrate left: %d", g_auto_calibrate_timerleft);
}

/* LED toggle every 500ms */
static void calib_led_timer_cb(TimerHandle_t t) {
    static bool on = false;
    if (on) set_led_rgb_if_enabled(0,0,0);
    else    set_led_rgb_if_enabled(255,255,0);
    on = !on;
}

/* NEW FIX: Breathing/no-config LED effect - purple */
static void no_config_led_timer_cb(TimerHandle_t t) {
    static float phase = 0.0f;
    uint8_t brightness = (uint8_t)((sinf(phase) + 1.0f) * 127.5f);
    set_led_rgb_if_enabled(brightness, 0, brightness); // Purple color
    phase += 0.05f;
    if (phase > M_PI * 2.0f) {
        phase -= M_PI * 2.0f;
    }
}

/* Breathing/disconnected LED effect - red */
static void disconnected_led_timer_cb(TimerHandle_t t) {
    static float phase = 0.0f;
    uint8_t brightness = (uint8_t)((sinf(phase) + 1.0f) * 127.5f);
    set_led_rgb_if_enabled(brightness, 0, 0);
    phase += 0.05f;
    if (phase > M_PI * 2.0f) {
        phase -= M_PI * 2.0f;
    }
}

/* NEW FIX: Breathing/SoftAP LED effect - blue */
static void softap_led_timer_cb(TimerHandle_t t) {
    static float phase = 0.0f;
    uint8_t brightness = (uint8_t)((sinf(phase) + 1.0f) * 127.5f);
    set_led_rgb_if_enabled(0, 0, brightness); // Blue color
    phase += 0.05f;
    if (phase > M_PI * 2.0f) {
        phase -= M_PI * 2.0f;
    }
}

static void radar_cb(const wifi_radar_info_t *info, void *ctx) {
    /* If calibrating, skip detection. LED blink handled by timer. */
    if (g_detect_config.threshold_calibrate) {
        return;
    }

    bool someone_status=false, move_status=false;
    static uint32_t s_buff_count = 0;
    static float s_buff_jitter[RADAR_DETECT_BUFF_MAX_SIZE] = {0};
    uint32_t buff_max_size = g_detect_config.filter_window;
    uint32_t buff_outliers_num = g_detect_config.filter_count;

    s_buff_jitter[s_buff_count % buff_max_size] = info->waveform_jitter;
    if (++s_buff_count < buff_max_size) return;

    for (int i=0, move_count=0; i < (int)buff_max_size; i++) {
        if (s_buff_jitter[i] > g_detect_config.move_threshold) {
            if (++move_count >= buff_outliers_num) {
                move_status = true;
                break;
            }
        }
    }

    someone_status = (info->waveform_jitter > g_someone_threshold);

    static uint32_t s_last_move_time = 0;
    static bool s_last_move_status = false;

    if (esp_log_timestamp() - s_last_move_time < g_detect_config.someone_timeout * 1000) {
        someone_status = true;
    } else {
        someone_status = false;
    }

    if (move_status) {
        if (move_status != s_last_move_status) {
            set_led_rgb_if_enabled(0,255,0);  // GREEN for movement
            ESP_LOGI(TAG, "someone moves in the room");
        }
        s_last_move_time = esp_log_timestamp();
        g_last_movement_ms = s_last_move_time;
        g_movement_seen = true;
    } else if (move_status != s_last_move_status) {
        ESP_LOGI(TAG, "No one moves in the room");
    } else if (esp_log_timestamp() - s_last_move_time > 3 * 1000) {
        set_led_rgb_if_enabled(someone_status ? 255 : 0, someone_status ? 255 : 0, someone_status ? 255 : 0); // white if someone, else off
    }

    s_last_move_status = move_status;

    /* Update live data for the dashboard charts */
    g_current_jitter = info->waveform_jitter;

    gpio_set_level(g_someone_pin, someone_status);
    gpio_set_level(g_move_pin, move_status);

    /* throttle local report (UI) */
    uint32_t now = esp_log_timestamp();
    bool should_report = false;
    static bool s_report_someone_status = false;
    static bool s_report_move_status = false;
    static uint32_t s_report_move_timestamp = 0;

    if (s_report_someone_status != someone_status && !someone_status) {
        should_report = true;
        s_report_someone_status = someone_status;
    }

    if (move_status != s_report_move_status || (move_status && now - s_report_move_timestamp > 10*1000)) {
        should_report = true;
        s_report_move_status = move_status;
        s_report_move_timestamp = now;
    }

    if (should_report || now - g_last_report_ts > 10*1000) {
        g_someone_status = someone_status;
        g_move_status = move_status;
        g_last_report_ts = now;
    }
}

static esp_err_t radar_start(){
    esp_radar_init();
    wifi_radar_config_t radar_config = WIFI_RADAR_CONFIG_DEFAULT();
    radar_config.csi_config.lltf_en = true;
    radar_config.csi_config.htltf_en = false;
    radar_config.csi_config.stbc_htltf2_en = false;
    radar_config.wifi_radar_cb = radar_cb;

    wifi_ap_record_t ap_info = {0};
    if (esp_wifi_sta_get_ap_info(&ap_info) == ESP_OK) {
        memcpy(radar_config.filter_mac, ap_info.bssid, sizeof(ap_info.bssid));
    } else {
        ESP_LOGW(TAG, "No AP info, filter_mac not set");
    }

    esp_radar_set_config(&radar_config);
    esp_radar_start();
    ESP_LOGI(TAG, "Radar started");
    return ESP_OK;
}

static esp_err_t ping_router_start(uint32_t interval_ms){
    static esp_ping_handle_t ping_handle = NULL;
    esp_ping_config_t config = ESP_PING_DEFAULT_CONFIG();
    config.count = 0;
    config.timeout_ms = 1000;
    config.data_size = 1;
    config.interval_ms = interval_ms;

    esp_netif_t *sta = esp_netif_get_handle_from_ifkey("WIFI_STA_DEF");
    if (!sta) { ESP_LOGW(TAG, "No STA if"); return ESP_FAIL; }
    esp_netif_ip_info_t ip;
    esp_netif_get_ip_info(sta, &ip);
    ESP_LOGI(TAG, "Ping ip:" IPSTR ", gw:" IPSTR, IP2STR(&ip.ip), IP2STR(&ip.gw));
    config.target_addr.u_addr.ip4.addr = ip4_addr_get_u32(&ip.gw);
    config.target_addr.type = ESP_IPADDR_TYPE_V4;

    esp_ping_callbacks_t cbs = {0};
    esp_ping_new_session(&config, &cbs, &ping_handle);
    esp_ping_start(ping_handle);
    return ESP_OK;
}

/* ============== Wi-Fi event handler ============== */
static void wifi_event_handler(void* arg, esp_event_base_t event_base, int32_t event_id, void* event_data){
    if (event_base == WIFI_EVENT) {
        switch(event_id) {
            case WIFI_EVENT_STA_START:
                ESP_LOGI(TAG, "WIFI_EVENT_STA_START");
                break;
            case WIFI_EVENT_STA_CONNECTED:
                ESP_LOGI(TAG, "WIFI_EVENT_STA_CONNECTED");
                // The device is connected, clear the disconnected bit
                xEventGroupClearBits(s_wifi_event_group, WIFI_DISCONNECTED_BIT);
                break;
            case WIFI_EVENT_STA_DISCONNECTED:
                ESP_LOGW(TAG, "WIFI_EVENT_STA_DISCONNECTED -- setting reconnect bit");
                // A disconnection event occurred, set the bit to start the reconnect loop
                xEventGroupSetBits(s_wifi_event_group, WIFI_DISCONNECTED_BIT);
                xEventGroupClearBits(s_wifi_event_group, WIFI_CONNECTED_BIT);
                // Start red breathing if config exists
                wifi_cfg_t stored;
                if (load_wifi_cfg_from_nvs(&stored) == ESP_OK && stored.ssid[0] != '\0') {
                    xTimerStart(g_disconnected_led_timerhandle, 0);
                }
                // NEW FIX: Create the reconnection task here if it's not already running.
                if (s_reconnect_task_handle == NULL) {
                    xTaskCreate(wifi_reconnect_task, "reconnect_task", 4096, NULL, tskIDLE_PRIORITY + 2, &s_reconnect_task_handle);
                }
                break;
            case WIFI_EVENT_AP_STACONNECTED:
                ESP_LOGI(TAG, "Station joined SoftAP");
                break;
            case WIFI_EVENT_AP_STADISCONNECTED:
                ESP_LOGI(TAG, "Station left SoftAP");
                break;
            default:
                break;
        }

    } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t* event = (ip_event_got_ip_t*) event_data;
        ESP_LOGI(TAG, "Got IP:" IPSTR, IP2STR(&event->ip_info.ip));
        xEventGroupSetBits(s_wifi_event_group, WIFI_CONNECTED_BIT);
        
        // Stop the reconnect task if it's running
        if (s_reconnect_task_handle != NULL) {
            vTaskDelete(s_reconnect_task_handle);
            s_reconnect_task_handle = NULL;
        }

        // Stop the no-config LED timer and turn off the LED
        if (g_no_config_led_timerhandle) {
            xTimerStop(g_no_config_led_timerhandle, 0);
            set_led_rgb_if_enabled(0,0,0);
        }
        // NEW FIX: Stop the SoftAP LED timer and turn off the LED
        if (g_softap_led_timerhandle) {
            xTimerStop(g_softap_led_timerhandle, 0);
            set_led_rgb_if_enabled(0,0,0);
        }

        // Stop disconnected LED
        if (g_disconnected_led_timerhandle) {
            xTimerStop(g_disconnected_led_timerhandle, 0);
            set_led_rgb_if_enabled(0,0,0);
        }

        if (!s_http_server) start_webserver();
        stop_softap_only();

        radar_start();
        ping_router_start(RADAR_PING_DATA_INTERVAL);
    }
}

// A new task to handle periodic reconnection attempts
static void wifi_reconnect_task(void *pvParameters) {
    ESP_LOGI(TAG, "Wi-Fi reconnect task started");
    for(;;) {
        EventBits_t bits = xEventGroupWaitBits(s_wifi_event_group, WIFI_DISCONNECTED_BIT, pdFALSE, pdFALSE, portMAX_DELAY);
        
        // If the WIFI_DISCONNECTED_BIT is set, start trying to reconnect
        if (bits & WIFI_DISCONNECTED_BIT) {
            wifi_cfg_t stored;
            if (load_wifi_cfg_from_nvs(&stored) == ESP_OK && stored.ssid[0] != '\0') {
                ESP_LOGI(TAG, "Attempting to reconnect to '%s'...", stored.ssid);
                esp_wifi_connect();
            } else {
                ESP_LOGW(TAG, "No stored Wi-Fi credentials to reconnect to.");
            }
        }
        vTaskDelay(pdMS_TO_TICKS(RECONNECT_INTERVAL_MS)); // Wait for 10 seconds before the next attempt
    }
    vTaskDelete(NULL);
}

/* Try connect using stored creds */
static esp_err_t wifi_sta_connect_from_nvs(void){
    wifi_cfg_t stored;
    if (load_wifi_cfg_from_nvs(&stored) == ESP_OK && stored.ssid[0] != '\0'){
        ESP_LOGI(TAG, "Found Wi-Fi credentials, connecting to '%s'", stored.ssid);
       return wifi_connect_sta_now(stored.ssid, stored.pass);
    }
    ESP_LOGI(TAG, "No Wi-Fi credentials in NVS");
    return ESP_FAIL;
}

/* --------------------- Button/SoftAP handling (new) --------------------- */
/* IRAM-safe GPIO ISR: send current level (0/1) to queue */
static void IRAM_ATTR gpio_button_isr(void *arg)
{
    uint32_t gpio_num = (uint32_t)(uintptr_t)arg;
    int level = gpio_get_level((gpio_num_t)gpio_num);
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    if (g_button_evt_queue) {
        xQueueSendFromISR(g_button_evt_queue, &level, &xHigherPriorityTaskWoken);
    }
    if (xHigherPriorityTaskWoken) portYIELD_FROM_ISR();
}

/* Helpers to enter/exit SoftAP (use existing start_softap / stop_softap_only) */
static void enter_softap_mode(void)
{
    if (g_softap_mode) return;
    ESP_LOGI(TAG, "Entering SoftAP/config mode via button.");
    stop_calib_led_timer_and_off(); // Ensure other timers are stopped
    xTimerStop(g_disconnected_led_timerhandle, 0); // Stop disconnected LED
    // NEW FIX: Stop the reconnect task if it's running
    if (s_reconnect_task_handle != NULL) {
        vTaskDelete(s_reconnect_task_handle);
        s_reconnect_task_handle = NULL;
    }
    xTimerStop(g_no_config_led_timerhandle, 0); // Stop no-config LED
    start_softap();
    // NEW FIX: Start the new softap_led_timer
    if (g_softap_led_timerhandle) xTimerStart(g_softap_led_timerhandle, 0); // blue breathing
    // Ensure webserver is running so user can connect
    if (!s_http_server) start_webserver();
    g_softap_mode = true;
}

static void exit_softap_mode(void)
{
    if (!g_softap_mode) return;
    ESP_LOGI(TAG, "Exiting SoftAP/config mode via button.");
    stop_softap_only();
    if (g_softap_led_timerhandle) {
        xTimerStop(g_softap_led_timerhandle, 0);
        set_led_rgb_if_enabled(0,0,0);
    }
    g_softap_mode = false;

    // NEW FIX: Reboot device after exiting config mode
    schedule_restart_ms(100);
}

/* Button task: receives edges from ISR and measures press duration.
   Behavior:
     - short press (press+release < BUTTON_WIFI_RESET_TIMEOUT s) => toggle SoftAP on/off
     - long press >= BUTTON_WIFI_RESET_TIMEOUT s => Wi-Fi reset (same as previous)
     - very long press >= BUTTON_FACTORY_RESET_TIMEOUT s => Factory reset
*/
static void button_task(void *pvParameters)
{
    int level = 1;
    int prev_level = 1;
    int pressed = 0;
    int64_t press_time_us = 0;

    for (;;) {
        if (xQueueReceive(g_button_evt_queue, &level, portMAX_DELAY) == pdPASS) {
            // debounce: ignore repeated identical levels within small window
            if (level == prev_level) continue;
            prev_level = level;

            if (level == 0) {
                // pressed (active low)
                pressed = 1;
                press_time_us = esp_timer_get_time();
                // wait for release or timeouts; we'll handle by listening to queue for release
            } else {
                // released
                if (!pressed) continue; // ignore spurious release
                pressed = 0;
                int64_t now_us = esp_timer_get_time();
                int64_t duration_ms = (now_us - press_time_us) / 1000;

                ESP_LOGI(TAG, "Button released after %lld ms", (long long)duration_ms);

                if (duration_ms >= (BUTTON_FACTORY_RESET_TIMEOUT * 1000)) {
                    ESP_LOGI(TAG, "Factory reset triggered by long press.");
                    // replicate existing factory reset behavior
                    if (g_nvs_handle) {
                        nvs_erase_all(g_nvs_handle);
                        nvs_commit(g_nvs_handle);
                    }
                    // give user time to see LED change then restart
                    schedule_restart_ms(1000);
                } else if (duration_ms >= (BUTTON_WIFI_RESET_TIMEOUT * 1000)) {
                    ESP_LOGI(TAG, "Wi-Fi reset (clear stored wifi) triggered by long press.");
                    if (g_nvs_handle) {
                        nvs_erase_key(g_nvs_handle, NVS_KEY_WIFI_CFG);
                        nvs_commit(g_nvs_handle);
                    }
                    // Restart to apply
                    schedule_restart_ms(1000);
                } else {
                    // short press: toggle SoftAP mode
                    ESP_LOGI(TAG, "Short press -> toggling SoftAP mode (currently %s).", g_softap_mode ? "ON" : "OFF");
                    if (g_softap_mode) exit_softap_mode();
                    else enter_softap_mode();
                }
            }
        }
    }
    vTaskDelete(NULL);
}

/* --------------------- Radar main + rest of code unchanged --------------------- */

/* How long the LED keeps showing movement after the last detection */
#define STATUS_LED_MOVEMENT_HOLD_MS 3000

static status_led_state_t current_led_state(void)
{
    if (!g_led_enabled) return STATUS_LED_OFF;
    if (g_softap_mode) return STATUS_LED_SETUP;
    if (!(xEventGroupGetBits(s_wifi_event_group) & WIFI_CONNECTED_BIT)) return STATUS_LED_DISCONNECTED;
    if (g_detect_config.threshold_calibrate) return STATUS_LED_CALIBRATING;
    if (g_movement_seen) {
        uint32_t last_ms = g_last_movement_ms; /* read before the clock so it cannot be newer */
        uint32_t since_ms = esp_log_timestamp() - last_ms;
        if (since_ms < STATUS_LED_MOVEMENT_HOLD_MS) return STATUS_LED_MOVEMENT;
        if (since_ms < g_detect_config.someone_timeout * 1000) return STATUS_LED_SOMEONE;
    }
    return STATUS_LED_EMPTY;
}

void app_main(void) {
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);

    if (nvs_open(NVS_NAMESPACE, NVS_READWRITE, &g_nvs_handle) != ESP_OK) {
        ESP_LOGE(TAG, "Failed to open NVS namespace");
        abort();
    }

    load_detect_config_from_nvs();
    load_pins_from_nvs();

    // Load LED enabled state from NVS
    uint8_t led_enabled_u8 = 1;
    if (nvs_get_u8(g_nvs_handle, NVS_KEY_LED_ENABLE, &led_enabled_u8) == ESP_OK) {
        g_led_enabled = (led_enabled_u8 != 0);
    } else {
        g_led_enabled = true; // default
    }

    // Configure detection output pins
    gpio_config_t io_conf = {
        .intr_type = GPIO_INTR_DISABLE,
        .mode = GPIO_MODE_OUTPUT,
        .pin_bit_mask = (1ULL << g_someone_pin) | (1ULL << g_move_pin),
        .pull_down_en = 0,
        .pull_up_en = 0
    };
    gpio_config(&io_conf);
    gpio_set_level(g_someone_pin, 0);
    gpio_set_level(g_move_pin, 0);

    ws2812_led_init();
    ws2812_led_clear();

    // --- Replace iot_button usage with our own button ISR + task ---
    /* Configure BUTTON_GPIO as input with pull-up and interrupt */
    gpio_config_t btn_conf = {
        .intr_type = GPIO_INTR_ANYEDGE,
        .mode = GPIO_MODE_INPUT,
        .pin_bit_mask = (1ULL << BUTTON_GPIO),
        .pull_down_en = 0,
        .pull_up_en = 1
    };
    ESP_ERROR_CHECK(gpio_config(&btn_conf));

    /* Create queue and install ISR service */
    g_button_evt_queue = xQueueCreate(10, sizeof(int));
    if (!g_button_evt_queue) {
        ESP_LOGE(TAG, "Failed to create button event queue");
    } else {
        gpio_install_isr_service(0); // default flags = 0 (uses default CPU)
        gpio_isr_handler_add(BUTTON_GPIO, gpio_button_isr, (void*)(uintptr_t)BUTTON_GPIO);

        if (xTaskCreate(button_task, "button_task", 4096, NULL, tskIDLE_PRIORITY + 2, &g_button_task_handle) != pdPASS) {
            ESP_LOGE(TAG, "Failed to create button_task");
        }
    }

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();
    // NEW FIX: Create SoftAP netif for configuration mode
    esp_netif_create_default_wifi_ap();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK( esp_wifi_init(&cfg) );

    /* start driver as STA by default; start_webserver and start_softap will switch mode as needed */
    ESP_ERROR_CHECK( esp_wifi_set_mode(WIFI_MODE_STA) );
    ESP_ERROR_CHECK( esp_wifi_start() );

    s_wifi_event_group = xEventGroupCreate();
    status_led_start(current_led_state);
    ESP_ERROR_CHECK( esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL, NULL) );
    ESP_ERROR_CHECK( esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_event_handler, NULL, NULL) );

    g_auto_calibrate_timerhandle = xTimerCreate("auto_calibrate", pdMS_TO_TICKS(AUTO_CALIBRATE_RAPORT_INTERVAL * 1000), pdTRUE, NULL, auto_calibrate_timercb);
    g_calib_led_timerhandle = xTimerCreate("calib_led", pdMS_TO_TICKS(500), pdTRUE, NULL, calib_led_timer_cb);
    // NEW FIX: Create the timer for the no-config LED effect (purple)
    g_no_config_led_timerhandle = xTimerCreate("no_cfg_led", pdMS_TO_TICKS(20), pdTRUE, NULL, no_config_led_timer_cb);
    g_disconnected_led_timerhandle = xTimerCreate("disconn_led", pdMS_TO_TICKS(20), pdTRUE, NULL, disconnected_led_timer_cb);
    // NEW FIX: Create the new timer for the SoftAP LED effect (blue)
    g_softap_led_timerhandle = xTimerCreate("softap_led", pdMS_TO_TICKS(20), pdTRUE, NULL, softap_led_timer_cb);


    /* bring up web UI immediately */
    start_webserver();

    // The initial connection attempt.
    if (wifi_sta_connect_from_nvs() == ESP_OK) {
        // Wait up to 8 seconds for the connection to be established.
        EventBits_t bits = xEventGroupWaitBits(s_wifi_event_group, WIFI_CONNECTED_BIT, pdFALSE, pdFALSE, pdMS_TO_TICKS(8000));
        if (!(bits & WIFI_CONNECTED_BIT)) {
            // Connection failed within the timeout.
            ESP_LOGW(TAG, "Stored Wi-Fi didn't connect in time; starting reconnect task.");
            xTimerStart(g_disconnected_led_timerhandle, 0);
            xTaskCreate(wifi_reconnect_task, "reconnect_task", 4096, NULL, tskIDLE_PRIORITY + 2, &s_reconnect_task_handle);
        } else {
            // Connection was successful.
            /* GOT_IP handler will start radar/ping */
        }
    } else {
        // No saved credentials. Go straight to a no-config state.
        ESP_LOGI(TAG, "No stored Wi-Fi credentials. Starting SoftAP for configuration.");
        start_softap();
        // NEW FIX: Start the no-config LED timer
        xTimerStart(g_no_config_led_timerhandle, 0);
        g_softap_mode = true; // reflect that we are in softap mode now
    }

    /* if calibration was active in NVS, resume it (but only if not in SoftAP) */
    if (g_detect_config.threshold_calibrate) {
        g_auto_calibrate_timerleft = g_detect_config.threshold_calibrate_timeout;
        xTimerStart(g_auto_calibrate_timerhandle, portMAX_DELAY);
        esp_radar_train_start();
        start_calib_led_timer();
    }

    while (1) {
        vTaskDelay(pdMS_TO_TICKS(10000));
    }
}