
#include <Arduino.h>
#include <WiFi.h>
#include "esp_camera.h"
#include "esp_http_server.h"
#include "esp_timer.h"
#include "esp_idf_version.h"
#include "mqtt_client.h"
#include "cJSON.h"
// =====================================================================
// THƯ VIỆN NHẬN DIỆN HOA QUẢ EDGE IMPULSE
#include <fruit_inferencing.h>
#include "edge-impulse-sdk/dsp/image/image.hpp"
// =====================================================================
// ======================= THÔNG TIN WIFI ==============================
#define WIFI_SSID       "Longhoangtu"       // <--- ĐIỀN TÊN WIFI CỦA BẠN
#define WIFI_PASSWORD   "Longcongchua"     // <--- ĐIỀN MẬT KHẨU WIFI
//#define WIFI_SSID       "ROBOTIC"       // <--- ĐIỀN TÊN WIFI CỦA BẠN
//#define WIFI_PASSWORD   "KTRB&HTTM"     // <--- ĐIỀN MẬT KHẨU WIFI
// ======================= THÔNG TIN EMQX CLOUD ========================
#define MQTT_URI        "mqtts://s319e126.ala.asia-southeast1.emqxsl.com:8883"
#define MQTT_USERNAME   "Esp32s3No1"
#define MQTT_PASSWORD   "Phuongdz001" // <--- ĐIỀN MẬT KHẨU EMQX CỦA BẠN
#define MQTT_CLIENT_ID  "ESP32S3-MQTT-PUBLISHER"
#define MQTT_TOPIC      "factory/machine01/ack/position"
#define MQTT_QOS        1
#define MQTT_RETAIN     0
// Tần suất gửi dữ liệu lên Cloud (ms)
#define DETECTION_CLEAR_FRAMES 3
// Ngưỡng diện tích (pixel^2 trên khung 96x96) để phân loại sz: "1"=nhỏ, "2"=vừa, "3"=lớn
#define SIZE_SMALL_MAX_AREA   100.0f
#define SIZE_MEDIUM_MAX_AREA  300.0f
// Chứng chỉ CA của EMQX Cloud (DigiCert Global Root G2 - từ emqxsl-ca.crt)
static const char *EMQX_CA_CERT =
  "-----BEGIN CERTIFICATE-----\n"
  "MIIDjjCCAnagAwIBAgIQAzrx5qcRqaC7KGSxHQn65TANBgkqhkiG9w0BAQsFADBh\n"
  "MQswCQYDVQQGEwJVUzEVMBMGA1UEChMMRGlnaUNlcnQgSW5jMRkwFwYDVQQLExB3\n"
  "d3cuZGlnaWNlcnQuY29tMSAwHgYDVQQDExdEaWdpQ2VydCBHbG9iYWwgUm9vdCBH\n"
  "MjAeFw0xMzA4MDExMjAwMDBaFw0zODAxMTUxMjAwMDBaMGExCzAJBgNVBAYTAlVT\n"
  "MRUwEwYDVQQKEwxEaWdpQ2VydCBJbmMxGTAXBgNVBAsTEHd3dy5kaWdpY2VydC5j\n"
  "b20xIDAeBgNVBAMTF0RpZ2lDZXJ0IEdsb2JhbCBSb290IEcyMIIBIjANBgkqhkiG\n"
  "9w0BAQEFAAOCAQ8AMIIBCgKCAQEAuzfNNNx7a8myaJCtSnX/RrohCgiN9RlUyfuI\n"
  "2/Ou8jqJkTx65qsGGmvPrC3oXgkkRLpimn7Wo6h+4FR1IAWsULecYxpsMNzaHxmx\n"
  "1x7e/dfgy5SDN67sH0NO3Xss0r0upS/kqbitOtSZpLYl6ZtrAGCSYP9PIUkY92eQ\n"
  "q2EGnI/yuum06ZIya7XzV+hdG82MHauVBJVJ8zUtluNJbd134/tJS7SsVQepj5Wz\n"
  "tCO7TG1F8PapspUwtP1MVYwnSlcUfIKdzXOS0xZKBgyMUNGPHgm+F6HmIcr9g+UQ\n"
  "vIOlCsRnKPZzFBQ9RnbDhxSJITRNrw9FDKZJobq7nMWxM4MphQIDAQABo0IwQDAP\n"
  "BgNVHRMBAf8EBTADAQH/MA4GA1UdDwEB/wQEAwIBhjAdBgNVHQ4EFgQUTiJUIBiV\n"
  "5uNu5g/6+rkS7QYXjzkwDQYJKoZIhvcNAQELBQADggEBAGBnKJRvDkhj6zHd6mcY\n"
  "1Yl9PMWLSn/pvtsrF9+wX3N3KjITOYFnQoQj8kVnNeyIv/iPsGEMNKSuIEyExtv4\n"
  "NeF22d+mQrvHRAiGfzZ0JFrabA0UWTW98kndth/Jsw1HKj2ZL7tcu7XUIOGZX1NG\n"
  "Fdtom/DzMNU+MeKNhJ7jitralj41E6Vf8PlwUHBHQRFXGU7Aj64GxJUTFy8bJZ91\n"
  "8rGOmaFvE7FBcf6IKshPECBV1/MUReXgRPTqh5Uykw7+U0b6LJ3/iyK5S9kJRaTe\n"
  "pLiaWN0bfVKfjllDiIGknibVb63dDcY3fe0Dkhvld1927jyNxF1WW6LZZm6zNTfl\n"
  "MrY=\n"
  "-----END CERTIFICATE-----\n";
// =====================================================================
// PINOUT CHUẨN ESP32-S3 WROOM CAM
#define PWDN_GPIO_NUM   -1
#define RESET_GPIO_NUM  -1
#define XCLK_GPIO_NUM   15
#define SIOD_GPIO_NUM   4
#define SIOC_GPIO_NUM   5
#define Y9_GPIO_NUM     16
#define Y8_GPIO_NUM     17
#define Y7_GPIO_NUM     18
#define Y6_GPIO_NUM     12
#define Y5_GPIO_NUM     10
#define Y4_GPIO_NUM     8
#define Y3_GPIO_NUM     9
#define Y2_GPIO_NUM     11
#define VSYNC_GPIO_NUM  6
#define HREF_GPIO_NUM   7
#define PCLK_GPIO_NUM   13
// Bộ đệm ảnh JPEG trong PSRAM
#define JPEG_BUF_MAX (40 * 1024)
static uint8_t *stream_jpeg_buf = NULL;
static size_t   stream_jpeg_len = 0;
static SemaphoreHandle_t stream_mutex;
static uint8_t *ai_jpeg_buf = NULL;
static size_t   ai_jpeg_len = 0;
static bool     ai_frame_ready = false;
static SemaphoreHandle_t ai_mutex;
static uint8_t *local_jpeg   = NULL; // Buffer tạm cho Task AI trong PSRAM
static uint8_t *snapshot_rgb = NULL; // 320x240 RGB888 trong PSRAM
httpd_handle_t camera_httpd = NULL;
static httpd_handle_t camera_stream_httpd = NULL;
// Dashboard state; protected by ui_mutex when accessed from multiple tasks.
char ai_result_text[64] = "ĐANG QUÉT...";
static char ui_label_code[24] = "KHONG_RO";
static float ui_confidence = 0.0f;
static uint32_t count_tomato = 0; // class_id 1 (kept from original firmware)
static uint32_t count_lemon  = 0; // class_id 2
static uint32_t count_orange = 0; // class_id 3
static SemaphoreHandle_t ui_mutex = NULL;
// Biến toàn cục MQTT
static esp_mqtt_client_handle_t mqtt_client = NULL;
static volatile bool mqtt_connected = false;
static uint32_t event_counter = 0;
static SemaphoreHandle_t mqtt_publish_mutex = NULL;
#define PART_BOUNDARY "123456789000000000000987654321"
static const char* _STREAM_CONTENT_TYPE = "multipart/x-mixed-replace;boundary=" PART_BOUNDARY;
static const char* _STREAM_BOUNDARY     = "\r\n--" PART_BOUNDARY "\r\n";
static const char* _STREAM_PART         = "Content-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n";
// ===================== ÁNH XẠ CLASS ID (GIỮ NGUYÊN CODE CŨ) =====================
// Bộ điều khiển hiện tại: 1 = Cà chua, 2 = Chanh, 3 = Cam.
static const char* get_class_id_str(const char *label) {
    if (strcmp(label, "tomato") == 0 || strcmp(label, "cachua") == 0) return "1";
    if (strcmp(label, "lemon") == 0  || strcmp(label, "chanh") == 0)  return "2";
    if (strcmp(label, "orange") == 0 || strcmp(label, "cam") == 0)    return "3";
    return "1"; // Giữ fallback cũ; model cần có đúng 3 nhãn đã huấn luyện.
}

// sz: 1 = nhỏ, 2 = vừa, 3 = lớn.
static const char* get_size_id_str(float area) {
    if (area <= SIZE_SMALL_MAX_AREA)  return "1";
    if (area <= SIZE_MEDIUM_MAX_AREA) return "1";
    return "3";
}

static void increment_fruit_count(const char *class_id) {
    if (ui_mutex == NULL) return;
    if (xSemaphoreTake(ui_mutex, pdMS_TO_TICKS(50)) == pdTRUE) {
        if (strcmp(class_id, "1") == 0) count_tomato++;
        else if (strcmp(class_id, "2") == 0) count_lemon++;
        else if (strcmp(class_id, "3") == 0) count_orange++;
        xSemaphoreGive(ui_mutex);
    }
}

static void set_ui_detection(const char *label, float value) {
    if (ui_mutex == NULL) return;
    if (xSemaphoreTake(ui_mutex, pdMS_TO_TICKS(50)) != pdTRUE) return;

    ui_confidence = value * 100.0f;
    if (strcmp(label, "orange") == 0 || strcmp(label, "cam") == 0) {
        snprintf(ai_result_text, sizeof(ai_result_text), "QUẢ CAM");
        snprintf(ui_label_code, sizeof(ui_label_code), "CAM");
    } else if (strcmp(label, "lemon") == 0 || strcmp(label, "chanh") == 0) {
        snprintf(ai_result_text, sizeof(ai_result_text), "QUẢ CHANH");
        snprintf(ui_label_code, sizeof(ui_label_code), "CHANH");
    } else if (strcmp(label, "tomato") == 0 || strcmp(label, "cachua") == 0) {
        snprintf(ai_result_text, sizeof(ai_result_text), "CÀ CHUA");
        snprintf(ui_label_code, sizeof(ui_label_code), "CA_CHUA");
    } else {
        snprintf(ai_result_text, sizeof(ai_result_text), "KHÔNG RÕ");
        snprintf(ui_label_code, sizeof(ui_label_code), "KHONG_RO");
        ui_confidence = 0.0f;
    }

    xSemaphoreGive(ui_mutex);
}

static void set_ui_no_detection(void) {
    if (ui_mutex == NULL) return;
    if (xSemaphoreTake(ui_mutex, pdMS_TO_TICKS(50)) == pdTRUE) {
        snprintf(ai_result_text, sizeof(ai_result_text), "KHÔNG RÕ");
        snprintf(ui_label_code, sizeof(ui_label_code), "KHONG_RO");
        ui_confidence = 0.0f;
        xSemaphoreGive(ui_mutex);
    }
}

// ===================== MQTT PUBLISH & HANDLER ========================
static bool mqtt_publish_data(const char *class_id, const char *size_id) {
    if (!mqtt_connected || mqtt_client == NULL || mqtt_publish_mutex == NULL) return false;
    if (xSemaphoreTake(mqtt_publish_mutex, pdMS_TO_TICKS(1000)) != pdTRUE) return false;
    if (!mqtt_connected || mqtt_client == NULL) {
        xSemaphoreGive(mqtt_publish_mutex);
        return false;
    }

    cJSON *root = cJSON_CreateObject();
    if (root == NULL) {
        Serial.println("[MQTT] JSON allocation failed");
        xSemaphoreGive(mqtt_publish_mutex);
        return false;
    }

    const uint32_t next_track_id = event_counter + 1;
    cJSON_AddStringToObject(root, "event", "new_object");
    cJSON_AddNumberToObject(root, "track_id", next_track_id);
    cJSON_AddStringToObject(root, "class_id", class_id);
    cJSON_AddStringToObject(root, "sz", size_id);

    char *json_data = cJSON_PrintUnformatted(root);
    if (json_data == NULL) {
        Serial.println("[MQTT] JSON serialization failed");
        cJSON_Delete(root);
        xSemaphoreGive(mqtt_publish_mutex);
        return false;
    }

    // Giữ nguyên topic, QoS, retain và cấu trúc payload của firmware cũ.
    int message_id = esp_mqtt_client_publish(
        mqtt_client, MQTT_TOPIC, json_data, 0, MQTT_QOS, MQTT_RETAIN
    );
    const bool published = (message_id >= 0);
    if (published) {
        event_counter = next_track_id;
        Serial.printf("[MQTT] PUBLISH SUCCESS: ID=%d | JSON: %s\n", message_id, json_data);
    } else {
        Serial.println("[MQTT] PUBLISH FAILED");
    }

    cJSON_free(json_data);
    cJSON_Delete(root);
    xSemaphoreGive(mqtt_publish_mutex);
    return published;
}
static void mqtt_event_handler(
  void *handler_args,
  esp_event_base_t base,
  int32_t event_id,
  void *event_data
) {
  esp_mqtt_event_handle_t event = (esp_mqtt_event_handle_t)event_data;
  switch ((esp_mqtt_event_id_t)event_id) {
      case MQTT_EVENT_CONNECTED:
          mqtt_connected = true;
          Serial.printf("[MQTT] EMQX CONNECTED | Publish topic: %s\n", MQTT_TOPIC);
          break;
      case MQTT_EVENT_DISCONNECTED:
          mqtt_connected = false;
          Serial.println("[MQTT] EMQX DISCONNECTED");
          break;
      case MQTT_EVENT_PUBLISHED:
          Serial.printf("[MQTT] BROKER ACK: message_id=%d\n", event->msg_id);
          break;
      case MQTT_EVENT_ERROR:
          Serial.println("[MQTT] ERROR");
          if (event->error_handle != NULL) {
              Serial.printf("[MQTT] Error type: %d\n", event->error_handle->error_type);
          }
          break;
      default:
          break;
  }
}
static void mqtt_init(void) {
  if (mqtt_client != NULL) {
      return;
  }
  Serial.println("[MQTT] Initializing MQTT...");
  esp_mqtt_client_config_t config = {};
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
  config.broker.address.uri = MQTT_URI;
  config.broker.verification.certificate = EMQX_CA_CERT;
  config.credentials.username = MQTT_USERNAME;
  config.credentials.client_id = MQTT_CLIENT_ID;
  config.credentials.authentication.password = MQTT_PASSWORD;
  config.session.keepalive = 60;
  config.network.reconnect_timeout_ms = 2000;
  config.network.timeout_ms = 10000;
  config.buffer.size = 4096;
#else
  config.uri = MQTT_URI;
  config.cert_pem = EMQX_CA_CERT;
  config.username = MQTT_USERNAME;
  config.client_id = MQTT_CLIENT_ID;
  config.password = MQTT_PASSWORD;
  config.keepalive = 60;
  config.reconnect_timeout_ms = 2000;
  config.network_timeout_ms = 10000;
  config.buffer_size = 4096;
#endif
  mqtt_client = esp_mqtt_client_init(&config);
  if (mqtt_client == NULL) {
      Serial.println("[MQTT] Initialization failed");
      return;
  }
  esp_mqtt_client_register_event(
      mqtt_client,
      MQTT_EVENT_ANY,
      mqtt_event_handler,
      NULL
  );
  esp_err_t result = esp_mqtt_client_start(mqtt_client);
  if (result != ESP_OK) {
      Serial.printf("[MQTT] Start failed: %s\n", esp_err_to_name(result));
      esp_mqtt_client_destroy(mqtt_client);
      mqtt_client = NULL;
      return;
  }
  Serial.println("[MQTT] Client started");
}
// ===================== GIAO DIỆN WEB DASHBOARD =========================
static esp_err_t index_handler(httpd_req_t *req) {
    static const char html[] = R"rawliteral(
<!DOCTYPE html>
<html lang="vi">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width, initial-scale=1.0">
  <title>Hệ Thống Phân Loại Hoa Quả</title>
  <style>
    * { box-sizing: border-box; margin: 0; padding: 0; }
    body {
      font-family: "Segoe UI", system-ui, -apple-system, sans-serif;
      background: #eef2f6;
      color: #1e293b;
      min-height: 100vh;
      display: flex;
      flex-direction: column;
    }
    .topbar {
      background: #ffffff;
      border-bottom: 1px solid #dce3ec;
      padding: 12px 24px;
      display: flex;
      align-items: center;
      justify-content: space-between;
      flex-wrap: wrap;
      gap: 10px;
    }
    .brand {
      display: flex;
      align-items: center;
      gap: 12px;
    }
    .brand-icon {
      width: 38px;
      height: 38px;
      border-radius: 10px;
      background: #f1f5f9;
      border: 1px solid #cbd5e1;
      display: flex;
      align-items: center;
      justify-content: center;
      font-size: 20px;
    }
    .brand h1 {
      font-size: 18px;
      font-weight: 800;
      color: #0f172a;
      letter-spacing: 0.3px;
    }
    .brand p {
      font-size: 12px;
      color: #64748b;
      margin-top: 2px;
    }
    .conn-status {
      display: flex;
      align-items: center;
      gap: 14px;
      font-size: 12px;
      font-weight: 700;
    }
    .status-item {
      display: inline-flex;
      align-items: center;
      gap: 6px;
      color: #16a34a;
    }
    .status-item.offline { color: #dc2626; }
    .dot {
      width: 9px;
      height: 9px;
      border-radius: 50%;
      background: currentColor;
    }
    .workspace {
      flex: 1;
      padding: 16px 20px;
      display: grid;
      grid-template-columns: 1fr 360px;
      gap: 16px;
      max-width: 1440px;
      width: 100%;
      margin: 0 auto;
      align-items: start;
    }
    .card {
      background: #ffffff;
      border: 1px solid #dce3ec;
      border-radius: 10px;
      box-shadow: 0 2px 8px rgba(15, 23, 42, 0.04);
    }
    .cam-panel {
      padding: 16px 20px;
      display: flex;
      flex-direction: column;
      align-items: center;
    }
    .panel-title {
      font-size: 14px;
      font-weight: 700;
      color: #334155;
      letter-spacing: 0.4px;
      margin-bottom: 8px;
      text-align: center;
    }
    .scan-hint {
      font-size: 12px;
      color: #15803d;
      background: #f0fdf4;
      border: 1px solid #bbf7d0;
      padding: 4px 12px;
      border-radius: 999px;
      margin-bottom: 14px;
    }
    .cam-wrapper {
      position: relative;
      width: 480px;
      max-width: 100%;
      aspect-ratio: 4 / 3;
      background: #111827;
      border-radius: 6px;
      overflow: hidden;
      border: 2px solid #cbd5e1;
      display: flex;
      align-items: center;
      justify-content: center;
    }
    #stream {
      width: 100%;
      height: 100%;
      object-fit: cover;
      display: block;
    }
    #snapCanvas {
      display: none;
      width: 100%;
      height: 100%;
      object-fit: cover;
    }
    .guide-ring {
      position: absolute;
      width: 56%;
      aspect-ratio: 1 / 1;
      border-radius: 50%;
      border: 2px solid rgba(255, 255, 255, 0.85);
      box-shadow: 0 0 0 3px rgba(255, 255, 255, 0.2);
      pointer-events: none;
    }
    .cam-overlay-text {
      position: absolute;
      bottom: 10px;
      left: 50%;
      transform: translateX(-50%);
      text-align: center;
      color: #ffffff;
      text-shadow: 0 2px 6px rgba(0,0,0,0.9);
      pointer-events: none;
    }
    .cam-overlay-text .ov-label {
      font-size: 20px;
      font-weight: 800;
      letter-spacing: 0.5px;
    }
    .cam-overlay-text .ov-conf {
      font-size: 16px;
      font-weight: 700;
    }
    .btn-row {
      width: 100%;
      display: grid;
      grid-template-columns: repeat(3, 1fr);
      gap: 10px;
      margin-top: 16px;
    }
    .btn {
      border: none;
      border-radius: 5px;
      padding: 10px 12px;
      font-size: 12px;
      font-weight: 700;
      color: #ffffff;
      cursor: pointer;
      display: inline-flex;
      align-items: center;
      justify-content: center;
      gap: 6px;
      transition: opacity 0.15s;
    }
    .btn:hover { opacity: 0.9; }
    .btn:active { transform: scale(0.99); }
    .btn-blue   { background: #2980b9; }
    .btn-red    { background: #e74c3c; }
    .btn-purple { background: #8e44ad; }
    .btn-orange { background: #f39c12; }
    .btn-green  { background: #27ae60; }

    .sidebar {
      padding: 16px;
      display: flex;
      flex-direction: column;
      gap: 14px;
    }
    .sec-title {
      font-size: 12px;
      font-weight: 800;
      color: #334155;
      text-transform: uppercase;
      letter-spacing: 0.4px;
      margin-bottom: 6px;
    }
    .result-box {
      background: #f1f5f9;
      border: 1px solid #e2e8f0;
      border-radius: 6px;
      padding: 18px 12px;
      text-align: center;
      font-size: 24px;
      font-weight: 800;
      color: #64748b;
    }
    .result-box.orange { background: #fff7ed; border-color: #fdba74; color: #ea580c; }
    .result-box.lemon  { background: #fefce8; border-color: #fde047; color: #ca8a04; }
    .result-box.tomato { background: #fef2f2; border-color: #fca5a5; color: #dc2626; }
    .result-sub {
      font-size: 11px;
      color: #64748b;
      text-align: center;
      margin-top: 6px;
    }
    .progress-track {
      width: 100%;
      height: 12px;
      background: #e2e8f0;
      border-radius: 999px;
      overflow: hidden;
    }
    .progress-fill {
      height: 100%;
      width: 0%;
      background: #22c55e;
      transition: width 0.2s, background 0.2s;
    }
    .conf-text {
      font-size: 12px;
      color: #475569;
      text-align: center;
      margin-top: 4px;
      font-weight: 600;
    }
    .stat-table {
      width: 100%;
      border-collapse: collapse;
      border: 1px solid #cbd5e1;
      border-radius: 6px;
      overflow: hidden;
      font-size: 13px;
    }
    .stat-table th {
      background: #24477a;
      color: #ffffff;
      text-align: left;
      padding: 8px 10px;
      font-weight: 700;
    }
    .stat-table th:last-child,
    .stat-table td:last-child { text-align: center; font-weight: 700; }
    .stat-table td {
      padding: 7px 10px;
      border-top: 1px solid #e2e8f0;
      color: #334155;
    }
    .ip-row {
      display: flex;
      align-items: center;
      justify-content: space-between;
      gap: 8px;
      font-size: 12px;
      background: #f8fafc;
      border: 1px solid #e2e8f0;
      padding: 8px 10px;
      border-radius: 5px;
    }
    .ip-val {
      font-family: monospace;
      font-weight: 700;
      color: #0f172a;
    }
    .manual-grid {
      display: grid;
      gap: 6px;
    }
    .toast {
      font-size: 11px;
      text-align: center;
      color: #0284c7;
      min-height: 15px;
      margin-top: 4px;
    }
    @media (max-width: 920px) {
      .workspace { grid-template-columns: 1fr; }
    }
  </style>
</head>
<body>
  <header class="topbar">
    <div class="brand">
      <div class="brand-icon"></div>
      <div>
        <h1>HỆ THỐNG PHÂN LOẠI HOA QUẢ</h1>
        <p>Phân loại tự động: Cà Chua  · Chanh  · Cam  | Camera AI ESP32-S3</p>
      </div>
    </div>
    <div class="conn-status">
      <span class="status-item" id="espStatus"><span class="dot"></span> ESP32 ĐÃ KẾT NỐI</span>
      <span class="status-item offline" id="mqttStatus"><span class="dot"></span> MQTT CHƯA KẾT NỐI</span>
    </div>
  </header>

  <main class="workspace">
    <!-- Cột trái: Camera -->
    <section class="card cam-panel">
      <div class="panel-title"> CAMERA TRỰC TIẾP</div>
      <div class="scan-hint">✔ Đang phân tích - Đặt quả vào trong vòng tròn</div>

      <div class="cam-wrapper">
        <img id="stream" crossorigin="anonymous" alt="Camera Stream">
        <canvas id="snapCanvas"></canvas>
        <div class="guide-ring"></div>
        <div class="cam-overlay-text">
          <div class="ov-label" id="ovLabel">KHONG_RO</div>
          <div class="ov-conf" id="ovConf">0%</div>
        </div>
      </div>

      <div class="btn-row">
        <button class="btn btn-red" id="btnToggle" onclick="toggleStream()">⏸ DỪNG STREAM</button>
        <button class="btn btn-purple" onclick="takeSnapshot()"> CHỤP ẢNH</button>
        <button class="btn btn-orange" onclick="downloadSnapshot()">⬇ TẢI ẢNH</button>
      </div>
      <div class="toast" id="camToast"></div>
    </section>

    <!-- Cột phải: Kết quả, Thống kê, Kết nối, Thủ công -->
    <aside class="card sidebar">
      <div>
        <div class="sec-title">Kết quả phân loại</div>
        <div class="result-box" id="resultBox">KHÔNG RÕ</div>
        <div class="result-sub" id="resultSub">Đang chờ quả đi vào vùng nhận diện</div>
      </div>

      <div>
        <div class="sec-title">Độ tin cậy</div>
        <div class="progress-track">
          <div class="progress-fill" id="confBar"></div>
        </div>
        <div class="conf-text" id="confText">Độ tin cậy: 0.0%</div>
      </div>

      <div>
        <div class="sec-title"> Thống kê số lượng</div>
        <table class="stat-table">
          <thead>
            <tr><th>Loại quả</th><th>Số lượng</th></tr>
          </thead>
          <tbody>
            <tr><td> CÀ CHUA </td><td id="cntTomato">0</td></tr>
            <tr><td> QUẢ CHANH </td><td id="cntLemon">0</td></tr>
            <tr><td> QUẢ CAM </td><td id="cntOrange">0</td></tr>
          </tbody>
        </table>
        <button class="btn btn-orange" style="width:100%; margin-top:8px;" onclick="resetCounts()">↻ ĐẶT LẠI BỘ ĐẾM</button>
      </div>

      <div>
        <div class="sec-title"> Kết nối ESP32 & MQTT</div>
        <div class="ip-row">
          <span>IP ESP32:</span>
          <span class="ip-val" id="ipVal">---</span>
        </div>
      </div>

      <div>
        <div class="sec-title"> Gửi lệnh thủ công (MQTT)</div>
        <div class="manual-grid">
          <button class="btn btn-red" onclick="sendManual('1')"> GỬI CÀ CHUA (class_id: 1)</button>
          <button class="btn btn-green" onclick="sendManual('2')"> GỬI QUẢ CHANH (class_id: 2)</button>
          <button class="btn btn-orange" onclick="sendManual('3')"> GỬI QUẢ CAM (class_id: 3)</button>
        </div>
        <div class="toast" id="manualToast"></div>
      </div>
    </aside>
  </main>

  <script>
    const host = window.location.hostname;
    const streamUrl = `http://${host}:81/stream`;
    const streamImg = document.getElementById('stream');
    const snapCanvas = document.getElementById('snapCanvas');
    const camToast = document.getElementById('camToast');
    let paused = false;

    streamImg.src = streamUrl;
    document.getElementById('ipVal').innerText = host;

    function toggleStream() {
      const btn = document.getElementById('btnToggle');
      if (!paused) {
        captureToCanvas();
        streamImg.style.display = 'none';
        snapCanvas.style.display = 'block';
        streamImg.src = '';
        btn.innerText = '▶ TIẾP TỤC';
        btn.className = 'btn btn-blue';
        paused = true;
        camToast.innerText = 'Đã tạm dừng hiển thị video.';
      } else {
        snapCanvas.style.display = 'none';
        streamImg.style.display = 'block';
        streamImg.src = streamUrl;
        btn.innerText = '⏸ DỪNG STREAM';
        btn.className = 'btn btn-red';
        paused = false;
        camToast.innerText = '';
      }
    }

    function captureToCanvas() {
      const w = streamImg.naturalWidth || 320;
      const h = streamImg.naturalHeight || 240;
      snapCanvas.width = w;
      snapCanvas.height = h;
      const ctx = snapCanvas.getContext('2d');
      ctx.drawImage(streamImg, 0, 0, w, h);
    }

    function takeSnapshot() {
      try {
        if (!paused) captureToCanvas();
        camToast.innerText = 'Đã chụp khung hình hiện tại! Nhấn "Tải ảnh" để lưu.';
      } catch (e) {
        camToast.innerText = 'Không thể chụp ảnh (lỗi luồng video).';
      }
    }

    function downloadSnapshot() {
      try {
        if (!paused) captureToCanvas();
        const link = document.createElement('a');
        link.download = `fruit_${Date.now()}.jpg`;
        link.href = snapCanvas.toDataURL('image/jpeg', 0.92);
        link.click();
        camToast.innerText = 'Đang tải ảnh xuống...';
      } catch (e) {
        camToast.innerText = 'Không thể tải ảnh từ trình duyệt.';
      }
    }

    async function resetCounts() {
      await fetch('/reset', { method: 'POST', cache: 'no-store' });
      updateStatus();
    }

    async function sendManual(cid) {
      const toast = document.getElementById('manualToast');
      try {
        const r = await fetch(`/manual?class_id=${encodeURIComponent(cid)}`, { method: 'POST', cache: 'no-store' });
        toast.innerText = await r.text();
      } catch (e) {
        toast.innerText = 'Gửi lệnh thất bại!';
      }
    }

    async function updateStatus() {
      try {
        const r = await fetch('/status', { cache: 'no-store' });
        const data = await r.json();

        document.getElementById('espStatus').className = 'status-item';
        const mqttEl = document.getElementById('mqttStatus');
        if (data.mqtt) {
          mqttEl.className = 'status-item';
          mqttEl.innerHTML = '<span class="dot"></span> MQTT ĐÃ KẾT NỐI';
        } else {
          mqttEl.className = 'status-item offline';
          mqttEl.innerHTML = '<span class="dot"></span> MQTT CHƯA KẾT NỐI';
        }

        const box = document.getElementById('resultBox');
        const sub = document.getElementById('resultSub');
        box.innerText = data.text;
        box.className = 'result-box';
        if (data.code === 'CAM') { box.classList.add('orange'); sub.innerText = 'Đã nhận diện Quả Cam'; }
        else if (data.code === 'CHANH') { box.classList.add('lemon'); sub.innerText = 'Đã nhận diện Quả Chanh'; }
        else if (data.code === 'CA_CHUA') { box.classList.add('tomato'); sub.innerText = 'Đã nhận diện Cà Chua'; }
        else { sub.innerText = 'Độ tin cậy thấp - Hãy đặt quả vào giữa vòng tròn'; }

        document.getElementById('ovLabel').innerText = data.code;
        document.getElementById('ovConf').innerText = `${data.conf.toFixed(0)}%`;

        const bar = document.getElementById('confBar');
        bar.style.width = `${Math.min(100, Math.max(0, data.conf))}%`;
        bar.style.background = data.conf >= 50 ? '#22c55e' : (data.conf >= 15 ? '#f59e0b' : '#ef4444');
        document.getElementById('confText').innerText = `Độ tin cậy: ${data.conf.toFixed(1)}%`;

        document.getElementById('cntTomato').innerText = data.counts[0];
        document.getElementById('cntLemon').innerText  = data.counts[1];
        document.getElementById('cntOrange').innerText = data.counts[2];
      } catch (e) {
        document.getElementById('espStatus').className = 'status-item offline';
      }
    }

    setInterval(updateStatus, 500);
    updateStatus();
  </script>
</body>
</html>
)rawliteral";
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, html, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t result_handler(httpd_req_t *req) {
    char buf[64] = "ĐANG QUÉT...";
    if (ui_mutex != NULL && xSemaphoreTake(ui_mutex, pdMS_TO_TICKS(50)) == pdTRUE) {
        strncpy(buf, ai_result_text, sizeof(buf) - 1);
        buf[sizeof(buf) - 1] = '\0';
        xSemaphoreGive(ui_mutex);
    }
    httpd_resp_set_type(req, "text/plain; charset=utf-8");
    return httpd_resp_send(req, buf, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t status_handler(httpd_req_t *req) {
    char text_copy[64] = "KHÔNG RÕ";
    char code_copy[24] = "KHONG_RO";
    float conf_copy = 0.0f;
    uint32_t tomato = 0, lemon = 0, orange = 0;

    if (ui_mutex != NULL && xSemaphoreTake(ui_mutex, pdMS_TO_TICKS(50)) == pdTRUE) {
        strncpy(text_copy, ai_result_text, sizeof(text_copy) - 1);
        text_copy[sizeof(text_copy) - 1] = '\0';
        strncpy(code_copy, ui_label_code, sizeof(code_copy) - 1);
        code_copy[sizeof(code_copy) - 1] = '\0';
        conf_copy = ui_confidence;
        tomato = count_tomato;
        lemon = count_lemon;
        orange = count_orange;
        xSemaphoreGive(ui_mutex);
    }

    cJSON *root = cJSON_CreateObject();
    cJSON *counts = cJSON_CreateArray();
    if (root == NULL || counts == NULL) {
        if (root != NULL) cJSON_Delete(root);
        if (counts != NULL) cJSON_Delete(counts);
        return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "JSON allocation failed");
    }

    cJSON_AddStringToObject(root, "text", text_copy);
    cJSON_AddStringToObject(root, "code", code_copy);
    cJSON_AddNumberToObject(root, "conf", conf_copy);
    cJSON_AddBoolToObject(root, "mqtt", mqtt_connected);
    // Thứ tự khớp class_id cũ: 1 = tomato, 2 = lemon, 3 = orange.
    cJSON_AddItemToArray(counts, cJSON_CreateNumber(tomato));
    cJSON_AddItemToArray(counts, cJSON_CreateNumber(lemon));
    cJSON_AddItemToArray(counts, cJSON_CreateNumber(orange));
    cJSON_AddItemToObject(root, "counts", counts);

    char *json_data = cJSON_PrintUnformatted(root);
    if (json_data == NULL) {
        cJSON_Delete(root);
        return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "JSON serialization failed");
    }

    httpd_resp_set_type(req, "application/json; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    esp_err_t send_result = httpd_resp_send(req, json_data, HTTPD_RESP_USE_STRLEN);
    cJSON_free(json_data);
    cJSON_Delete(root);
    return send_result;
}

static esp_err_t reset_handler(httpd_req_t *req) {
    if (ui_mutex != NULL && xSemaphoreTake(ui_mutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        count_tomato = 0;
        count_lemon = 0;
        count_orange = 0;
        xSemaphoreGive(ui_mutex);
    } else {
        return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "UI busy");
    }
    httpd_resp_set_type(req, "text/plain; charset=utf-8");
    return httpd_resp_send(req, "OK", HTTPD_RESP_USE_STRLEN);
}

static esp_err_t manual_handler(httpd_req_t *req) {
    char query[64] = {0};
    char class_id[8] = {0};
    if (httpd_req_get_url_query_str(req, query, sizeof(query)) != ESP_OK ||
        httpd_query_key_value(query, "class_id", class_id, sizeof(class_id)) != ESP_OK) {
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Missing class_id");
    }

    if (strcmp(class_id, "1") != 0 && strcmp(class_id, "2") != 0 && strcmp(class_id, "3") != 0) {
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "class_id must be 1, 2, or 3");
    }

    httpd_resp_set_type(req, "text/plain; charset=utf-8");
    if (mqtt_publish_data(class_id, "1")) {
        increment_fruit_count(class_id);
        char message[80];
        snprintf(message, sizeof(message), "Đã gửi class_id=%s lên MQTT!", class_id);
        return httpd_resp_send(req, message, HTTPD_RESP_USE_STRLEN);
    }
    return httpd_resp_send(req, "MQTT chưa kết nối hoặc gửi thất bại!", HTTPD_RESP_USE_STRLEN);
}

// ===================== LUỒNG STREAM VIDEO =============================
static esp_err_t stream_handler(httpd_req_t *req) {
    esp_err_t res = ESP_OK;
    char part_buf[64];
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    res = httpd_resp_set_type(req, _STREAM_CONTENT_TYPE);
    if (res != ESP_OK) return res;

    while (true) {
        if (xSemaphoreTake(stream_mutex, pdMS_TO_TICKS(50)) == pdTRUE) {
            const size_t len = stream_jpeg_len;
            if (len > 0 && stream_jpeg_buf != NULL) {
                const size_t hlen = snprintf(part_buf, sizeof(part_buf), _STREAM_PART, (unsigned)len);
                res = httpd_resp_send_chunk(req, part_buf, hlen);
                if (res == ESP_OK) res = httpd_resp_send_chunk(req, (const char *)stream_jpeg_buf, len);
                if (res == ESP_OK) res = httpd_resp_send_chunk(req, _STREAM_BOUNDARY, strlen(_STREAM_BOUNDARY));
            }
            xSemaphoreGive(stream_mutex);
        }
        if (res != ESP_OK) break;
        vTaskDelay(pdMS_TO_TICKS(35));
    }
    return res;
}

void startCameraServer() {
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.server_port = 80;
    config.max_open_sockets = 6;
    config.max_uri_handlers = 8;
    config.stack_size = 8192;

    httpd_uri_t index_uri  = { .uri = "/",       .method = HTTP_GET,  .handler = index_handler,  .user_ctx = NULL };
    httpd_uri_t result_uri = { .uri = "/result", .method = HTTP_GET,  .handler = result_handler, .user_ctx = NULL };
    httpd_uri_t status_uri = { .uri = "/status", .method = HTTP_GET,  .handler = status_handler, .user_ctx = NULL };
    httpd_uri_t reset_uri  = { .uri = "/reset",  .method = HTTP_POST, .handler = reset_handler,  .user_ctx = NULL };
    httpd_uri_t manual_uri = { .uri = "/manual", .method = HTTP_POST, .handler = manual_handler, .user_ctx = NULL };

    if (httpd_start(&camera_httpd, &config) == ESP_OK) {
        httpd_register_uri_handler(camera_httpd, &index_uri);
        httpd_register_uri_handler(camera_httpd, &result_uri);
        httpd_register_uri_handler(camera_httpd, &status_uri);
        httpd_register_uri_handler(camera_httpd, &reset_uri);
        httpd_register_uri_handler(camera_httpd, &manual_uri);
    } else {
        Serial.println("[HTTP] Failed to start dashboard server");
        return;
    }

    httpd_config_t stream_config = HTTPD_DEFAULT_CONFIG();
    stream_config.server_port = 81;
    stream_config.ctrl_port = config.ctrl_port + 1;
    stream_config.max_open_sockets = 2;
    stream_config.stack_size = 8192;

    httpd_uri_t stream_uri = { .uri = "/stream", .method = HTTP_GET, .handler = stream_handler, .user_ctx = NULL };
    if (httpd_start(&camera_stream_httpd, &stream_config) == ESP_OK) {
        httpd_register_uri_handler(camera_stream_httpd, &stream_uri);
    } else {
        Serial.println("[HTTP] Failed to start camera stream server");
    }
}
// ===================== TÁC VỤ 1: CHỤP ẢNH TỪ CAMERA (CORE 0) =====================
void camera_capture_task(void *pvParameters) {
  while (1) {
      camera_fb_t *fb = esp_camera_fb_get();
      if (!fb) {
          vTaskDelay(15 / portTICK_PERIOD_MS);
          continue;
      }
      if (xSemaphoreTake(stream_mutex, pdMS_TO_TICKS(10)) == pdTRUE) {
          if (fb->len < JPEG_BUF_MAX) {
              memcpy(stream_jpeg_buf, fb->buf, fb->len);
              stream_jpeg_len = fb->len;
          }
          xSemaphoreGive(stream_mutex);
      }
      if (xSemaphoreTake(ai_mutex, 0) == pdTRUE) {
          if (!ai_frame_ready && fb->len < JPEG_BUF_MAX) {
              memcpy(ai_jpeg_buf, fb->buf, fb->len);
              ai_jpeg_len = fb->len;
              ai_frame_ready = true;
          }
          xSemaphoreGive(ai_mutex);
      }
      esp_camera_fb_return(fb);
      vTaskDelay(25 / portTICK_PERIOD_MS);
  }
}

// ===================== TÁC VỤ 2: XỬ LÝ AI & ĐẨY MQTT (CORE 1) =====================
void camera_ai_task(void *pvParameters) {
    Serial.println("[AI] Task AI đã khởi động trên Core 1!");
    size_t local_len = 0;
    bool detection_counted = false;
    bool detection_published = false;
    uint8_t no_detection_frames = 0;

    while (1) {
        bool has_frame = false;
        if (xSemaphoreTake(ai_mutex, pdMS_TO_TICKS(100)) == pdTRUE) {
            if (ai_frame_ready) {
                memcpy(local_jpeg, ai_jpeg_buf, ai_jpeg_len);
                local_len = ai_jpeg_len;
                ai_frame_ready = false;
                has_frame = true;
            }
            xSemaphoreGive(ai_mutex);
        }

        if (!has_frame) {
            vTaskDelay(pdMS_TO_TICKS(30));
            continue;
        }

        bool ok = fmt2rgb888(local_jpeg, local_len, PIXFORMAT_JPEG, snapshot_rgb);
        if (!ok) {
            vTaskDelay(pdMS_TO_TICKS(30));
            continue;
        }

        ei::image::processing::crop_and_interpolate_rgb888(
            snapshot_rgb, 320, 240, snapshot_rgb,
            EI_CLASSIFIER_INPUT_WIDTH, EI_CLASSIFIER_INPUT_HEIGHT
        );

        signal_t signal;
        signal.total_length = EI_CLASSIFIER_INPUT_WIDTH * EI_CLASSIFIER_INPUT_HEIGHT;
        signal.get_data = [](size_t offset, size_t length, float *out_ptr) -> int {
            size_t pixel_ix = offset * 3;
            for (size_t i = 0; i < length; i++) {
                out_ptr[i] = (float)((snapshot_rgb[pixel_ix + 2] << 16) |
                                     (snapshot_rgb[pixel_ix + 1] << 8)  |
                                      snapshot_rgb[pixel_ix]);
                pixel_ix += 3;
            }
            return 0;
        };

        ei_impulse_result_t result = {0};
        EI_IMPULSE_ERROR inference_result = run_classifier(&signal, &result, false);

        if (inference_result == EI_IMPULSE_OK) {
            bool found = false;
            const char *detected_class_id = NULL;
            const char *detected_size_id = "1";

            #if EI_CLASSIFIER_OBJECT_DETECTION == 1
                for (size_t ix = 0; ix < result.bounding_boxes_count; ix++) {
                    auto bb = result.bounding_boxes[ix];
                    if (bb.value >= 0.15f) {
                        Serial.printf("[AI] Phát hiện: %s | confidence: %.1f%% | x=%u y=%u\n",
                                      bb.label, bb.value * 100.0f, bb.x, bb.y);
                        set_ui_detection(bb.label, bb.value);
                        detected_class_id = get_class_id_str(bb.label);
                        const float area = (float)bb.width * (float)bb.height;
                        detected_size_id = get_size_id_str(area);
                        found = true;
                        break;
                    }
                }
            #else
                for (uint16_t i = 0; i < EI_CLASSIFIER_LABEL_COUNT; i++) {
                    if (result.classification[i].value > 0.25f) {
                        const char *label = result.classification[i].label;
                        const float confidence = result.classification[i].value;
                        Serial.printf("[AI] Phát hiện: %s (%.1f%%)\\n", label, confidence * 100.0f);
                        set_ui_detection(label, confidence);
                        detected_class_id = get_class_id_str(label);
                        detected_size_id = "1";
                        found = true;
                        break;
                    }
                }
            #endif

            if (found && detected_class_id != NULL) {
                no_detection_frames = 0;
                if (!detection_counted) {
                    increment_fruit_count(detected_class_id);
                    detection_counted = true;
                }
                // Nếu MQTT đang mất kết nối, giữ trạng thái để thử gửi lại khi kết nối phục hồi.
                if (!detection_published && mqtt_connected) {
                    detection_published = mqtt_publish_data(detected_class_id, detected_size_id);
                }
            } else {
                if (no_detection_frames < DETECTION_CLEAR_FRAMES) no_detection_frames++;
                if (no_detection_frames >= DETECTION_CLEAR_FRAMES) {
                    detection_counted = false;
                    detection_published = false;
                }
                set_ui_no_detection();
            }
        }

        vTaskDelay(pdMS_TO_TICKS(150));
    }
}
// ===================== KHỞI TẠO HỆ THỐNG =========================
void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("\n=== HỆ THỐNG PHÂN LOẠI HOA QUẢ ESP32-S3 + MQTT ===");
  if (ESP.getPsramSize() == 0) {
      Serial.println("LỖI: Chưa bật PSRAM! Hãy bật OPI PSRAM.");
      return;
  }
  stream_jpeg_buf = (uint8_t *)ps_malloc(JPEG_BUF_MAX);
  ai_jpeg_buf     = (uint8_t *)ps_malloc(JPEG_BUF_MAX);
  local_jpeg      = (uint8_t *)ps_malloc(JPEG_BUF_MAX);
  snapshot_rgb    = (uint8_t *)ps_malloc(256 * 1024);

  if (!stream_jpeg_buf || !ai_jpeg_buf || !local_jpeg || !snapshot_rgb) {
      Serial.println("LỖI: Cấp phát PSRAM thất bại!");
      return;
  }

  stream_mutex = xSemaphoreCreateMutex();
  ai_mutex     = xSemaphoreCreateMutex();
  ui_mutex     = xSemaphoreCreateMutex();
  mqtt_publish_mutex = xSemaphoreCreateMutex();
  if (stream_mutex == NULL || ai_mutex == NULL || ui_mutex == NULL || mqtt_publish_mutex == NULL) {
      Serial.println("LỖI: Tạo mutex thất bại!");
      return;
  }

  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  Serial.print("Đang kết nối WiFi");
  while (WiFi.status() != WL_CONNECTED) {
      delay(500);
      Serial.print(".");
  }
  Serial.printf("\nWiFi OK! IP Web: http://%s\n", WiFi.localIP().toString().c_str());

  mqtt_init();

  camera_config_t config = {};
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer   = LEDC_TIMER_0;
  config.pin_d0 = Y2_GPIO_NUM; config.pin_d1 = Y3_GPIO_NUM;
  config.pin_d2 = Y4_GPIO_NUM; config.pin_d3 = Y5_GPIO_NUM;
  config.pin_d4 = Y6_GPIO_NUM; config.pin_d5 = Y7_GPIO_NUM;
  config.pin_d6 = Y8_GPIO_NUM; config.pin_d7 = Y9_GPIO_NUM;
  config.pin_xclk = XCLK_GPIO_NUM; config.pin_pclk = PCLK_GPIO_NUM;
  config.pin_vsync = VSYNC_GPIO_NUM; config.pin_href = HREF_GPIO_NUM;
  config.pin_sccb_sda = SIOD_GPIO_NUM; config.pin_sccb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn = PWDN_GPIO_NUM; config.pin_reset = RESET_GPIO_NUM;
  config.xclk_freq_hz = 10000000;
  config.pixel_format = PIXFORMAT_JPEG;
  config.frame_size   = FRAMESIZE_QVGA;
  config.jpeg_quality = 10;
  config.fb_count     = 2;
  config.fb_location  = CAMERA_FB_IN_PSRAM;
  config.grab_mode    = CAMERA_GRAB_LATEST;

  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
      Serial.printf("LỖI KHỞI TẠO CAMERA: 0x%x\n", err);
      return;
  }
  sensor_t *s = esp_camera_sensor_get();
  if (s != NULL) {
      s->set_vflip(s, 1);
      s->set_brightness(s, 0);
      s->set_contrast(s, 1);
      s->set_saturation(s, 2);
      s->set_whitebal(s, 1);
      s->set_awb_gain(s, 1);
      s->set_exposure_ctrl(s, 1);
  }
  startCameraServer();

  BaseType_t capture_task_result = xTaskCreatePinnedToCore(
      camera_capture_task, "CamTask", 4096, NULL, 2, NULL, 0);
  BaseType_t ai_task_result = xTaskCreatePinnedToCore(
      camera_ai_task, "AI_Task", 32 * 1024, NULL, 1, NULL, 1);
  if (capture_task_result != pdPASS || ai_task_result != pdPASS) {
      Serial.println("LỖI: Không tạo được camera hoặc AI task!");
      return;
  }

  Serial.println(">>> HỆ THỐNG ĐÃ SẴN SÀNG!");
}
void loop() {
  if (WiFi.status() != WL_CONNECTED) {
      mqtt_connected = false;
      Serial.println("[WiFi] Mất kết nối, đang thử kết nối lại...");
      WiFi.reconnect();
  }
  vTaskDelay(pdMS_TO_TICKS(5000));
}



