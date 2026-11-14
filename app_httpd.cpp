
#include <esp32-hal-ledc.h>
#include "esp_http_server.h"
#include "esp_timer.h"
#include "esp_camera.h"
#include "img_converters.h"
#include "Arduino.h"
#include <LittleFS.h>
#include <WiFi.h>
#include "diagnostic_log.h"
#include <errno.h>
#include <stdlib.h>
#include <BobbyProtocol.h>
#include "app_httpd_internal.h"

extern int gpLed;
extern const bool useArduinoLED;
extern void sendRobotPacket(const uint8_t *data, size_t length);
extern bool setLcdDisplayMode(uint8_t mode);
extern bool sendLcdText(const char *text);
extern void setManualMotionLease(bool active);
extern uint32_t getFirmwareBootCount();
extern uint32_t getFirmwareResetReason();
extern void noteLcdUserText();
extern bool resumeLcdLogFeed();

// Stream pacing. The camera can produce frames far faster than the Wi-Fi link
// can carry them, and every extra frame costs CPU, airtime, and supply
// current. Capping the rate is the largest single power reduction available
// and directly reduces the coincident-peak load that triggers brownouts.
// The limits and the /control handler live in app_httpd_internal.h and
// control_handlers.cpp.
volatile uint8_t streamTargetFps = kDefaultStreamFps;

typedef struct
{
  httpd_req_t *req;
  size_t len;
} jpg_chunking_t;

#define PART_BOUNDARY "123456789000000000000987654321"
static const char *_STREAM_CONTENT_TYPE = "multipart/x-mixed-replace;boundary=" PART_BOUNDARY;
static const char *_STREAM_BOUNDARY = "\r\n--" PART_BOUNDARY "\r\n";
static const char *_STREAM_PART = "Content-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n";

httpd_handle_t stream_httpd = NULL;
httpd_handle_t camera_httpd = NULL;

static size_t jpg_encode_stream(void *arg, size_t index, const void *data, size_t len)
{
  jpg_chunking_t *j = (jpg_chunking_t *)arg;
  if (!index)
  {
    j->len = 0;
  }
  if (httpd_resp_send_chunk(j->req, (const char *)data, len) != ESP_OK)
  {
    return 0;
  }
  j->len += len;
  return len;
}

static esp_err_t capture_handler(httpd_req_t *req)
{
  camera_fb_t *fb = NULL;
  esp_err_t res = ESP_OK;
  int64_t fr_start = esp_timer_get_time();

  fb = esp_camera_fb_get();
  if (!fb)
  {
    bobbyLog("Camera capture failed");
    httpd_resp_send_500(req);
    return ESP_FAIL;
  }

  httpd_resp_set_type(req, "image/jpeg");
  httpd_resp_set_hdr(req, "Content-Disposition", "inline; filename=capture.jpg");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");

  size_t fb_len = 0;
  if (fb->format == PIXFORMAT_JPEG)
  {
    fb_len = fb->len;
    res = httpd_resp_send(req, (const char *)fb->buf, fb->len);
  }
  else
  {
    jpg_chunking_t jchunk = {req, 0};
    res = frame2jpg_cb(fb, 80, jpg_encode_stream, &jchunk) ? ESP_OK : ESP_FAIL;
    httpd_resp_send_chunk(req, NULL, 0);
    fb_len = jchunk.len;
  }
  esp_camera_fb_return(fb);

  int64_t fr_end = esp_timer_get_time();
  bobbyLogf("JPG: %uB %ums", (uint32_t)(fb_len), (uint32_t)((fr_end - fr_start) / 1000));
  return res;
}

static esp_err_t stream_handler(httpd_req_t *req)
{
  camera_fb_t *fb = NULL;
  esp_err_t res = ESP_OK;
  size_t _jpg_buf_len = 0;
  uint8_t *_jpg_buf = NULL;
  char part_buf[64];

  uint32_t framesServed = 0;
  bobbyLog("Stream client connected");

  res = httpd_resp_set_type(req, _STREAM_CONTENT_TYPE);
  if (res != ESP_OK)
  {
    return res;
  }
  httpd_resp_set_hdr(req, "Cache-Control", "no-store, no-cache, must-revalidate");
  httpd_resp_set_hdr(req, "Pragma", "no-cache");
  httpd_resp_set_hdr(req, "Expires", "0");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");

  const int64_t frameIntervalUs = 1000000LL / (streamTargetFps > 0 ? streamTargetFps : 1);
  int64_t nextFrameUs = esp_timer_get_time();

  while (true)
  {
    // Pace the stream instead of capturing back-to-back.
    const int64_t nowUs = esp_timer_get_time();
    if (nowUs < nextFrameUs)
    {
      TickType_t waitTicks = pdMS_TO_TICKS((uint32_t)((nextFrameUs - nowUs + 999) / 1000));
      if (waitTicks == 0)
      {
        waitTicks = 1;
      }
      vTaskDelay(waitTicks);
    }
    nextFrameUs += frameIntervalUs;
    if (nextFrameUs < esp_timer_get_time())
    {
      nextFrameUs = esp_timer_get_time();
    }

    fb = esp_camera_fb_get();
    if (!fb)
    {
      bobbyLog("Camera capture failed");
      res = ESP_FAIL;
    }
    else
    {
      {
        if (fb->format != PIXFORMAT_JPEG)
        {
          bool jpeg_converted = frame2jpg(fb, 80, &_jpg_buf, &_jpg_buf_len);
          esp_camera_fb_return(fb);
          fb = NULL;
          if (!jpeg_converted)
          {
            bobbyLog("JPEG compression failed");
            res = ESP_FAIL;
          }
        }
        else
        {
          _jpg_buf_len = fb->len;
          _jpg_buf = fb->buf;
        }
      }
    }
    if (res == ESP_OK)
    {
      size_t hlen = snprintf((char *)part_buf, 64, _STREAM_PART, _jpg_buf_len);
      res = httpd_resp_send_chunk(req, (const char *)part_buf, hlen);
    }
    if (res == ESP_OK)
    {
      res = httpd_resp_send_chunk(req, (const char *)_jpg_buf, _jpg_buf_len);
    }
    if (res == ESP_OK)
    {
      res = httpd_resp_send_chunk(req, _STREAM_BOUNDARY, strlen(_STREAM_BOUNDARY));
    }
    if (fb)
    {
      esp_camera_fb_return(fb);
      fb = NULL;
      _jpg_buf = NULL;
    }
    else if (_jpg_buf)
    {
      free(_jpg_buf);
      _jpg_buf = NULL;
    }
    if (res != ESP_OK)
    {
      break;
    }
    framesServed++;
  }

  bobbyLogf("Stream ended after %lu frames (res=%d)",
            (unsigned long)framesServed,
            (int)res);
  return res;
}

static bool parseLogCursor(httpd_req_t *req, uint32_t *cursor)
{
  *cursor = 0;
  size_t queryLength = httpd_req_get_url_query_len(req);
  if (queryLength == 0)
    return true;

  char query[64];
  if (queryLength >= sizeof(query) ||
      httpd_req_get_url_query_str(req, query, sizeof(query)) != ESP_OK)
    return false;

  char value[16];
  if (httpd_query_key_value(query, "after", value, sizeof(value)) != ESP_OK ||
      value[0] == '\0')
    return false;
  for (const char *digit = value; *digit != '\0'; digit++)
  {
    if (*digit < '0' || *digit > '9')
      return false;
  }

  errno = 0;
  char *end = nullptr;
  unsigned long long parsed = strtoull(value, &end, 10);
  if (errno == ERANGE || end == value || *end != '\0' || parsed > UINT32_MAX)
    return false;

  *cursor = (uint32_t)parsed;
  return true;
}

static esp_err_t sendLogEntry(httpd_req_t *req, const BobbyLogEntry &entry)
{
  char chunk[384];
  int prefixLength = snprintf(chunk, sizeof(chunk),
                              "{\"seq\":%lu,\"uptimeMs\":%lu,\"message\":\"",
                              (unsigned long)entry.sequence,
                              (unsigned long)entry.uptimeMs);
  if (prefixLength < 0 || (size_t)prefixLength >= sizeof(chunk))
    return ESP_FAIL;

  size_t length = (size_t)prefixLength;
  for (const unsigned char *character =
           (const unsigned char *)entry.message;
       *character != '\0';
       character++)
  {
    unsigned char value = *character < 0x20 ? ' ' : *character;
    if (value == '"' || value == '\\')
    {
      if (length + 2 >= sizeof(chunk))
        return ESP_FAIL;
      chunk[length++] = '\\';
    }
    else if (length + 1 >= sizeof(chunk))
    {
      return ESP_FAIL;
    }
    chunk[length++] = (char)value;
  }

  if (length + 3 >= sizeof(chunk))
    return ESP_FAIL;
  chunk[length++] = '"';
  chunk[length++] = '}';
  chunk[length++] = '\n';
  return httpd_resp_send_chunk(req, chunk, length);
}

static esp_err_t logs_handler(httpd_req_t *req)
{
  uint32_t after;
  if (!parseLogCursor(req, &after))
  {
    httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid log cursor");
    return ESP_OK;
  }

  httpd_resp_set_type(req, "application/x-ndjson");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  httpd_resp_set_hdr(req, "X-Content-Type-Options", "nosniff");
  // Match every other endpoint. Without this, a cross-origin dashboard can
  // read /status and /capture but silently fails on /logs, which is the one
  // endpoint you most want when debugging from another origin.
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");

  uint32_t oldest;
  uint32_t latest;
  bobbyGetLogBounds(&oldest, &latest);
  if (oldest != 0 && after < oldest && oldest - after > 1)
  {
    char gap[80];
    int gapLength = snprintf(gap, sizeof(gap),
                             "{\"type\":\"gap\",\"oldest\":%lu}\n",
                             (unsigned long)oldest);
    if (gapLength < 0 || (size_t)gapLength >= sizeof(gap))
      return ESP_FAIL;
    esp_err_t result = httpd_resp_send_chunk(req, gap, gapLength);
    if (result != ESP_OK)
      return result;
    after = oldest - 1;
  }

  while (after < latest)
  {
    BobbyLogEntry entry;
    uint32_t sequence = ++after;
    if (!bobbyGetLogEntry(sequence, &entry))
      continue;
    esp_err_t result = sendLogEntry(req, entry);
    if (result != ESP_OK)
      return result;
  }

  return httpd_resp_send_chunk(req, NULL, 0);
}

static esp_err_t send_littlefs_file(httpd_req_t *req, const char *path)
{
  File file = LittleFS.open(path, "r");
  if (!file || file.isDirectory())
  {
    httpd_resp_send_err(req, HTTPD_404_NOT_FOUND, "File not found");
    return ESP_OK;
  }

  const char *content_type = "application/octet-stream";
  const char *extension = strrchr(path, '.');

  if (extension && strcmp(extension, ".html") == 0)
  {
    content_type = "text/html";
  }
  else if (extension && strcmp(extension, ".css") == 0)
  {
    content_type = "text/css";
  }
  else if (extension && strcmp(extension, ".js") == 0)
  {
    content_type = "application/javascript";
  }

  httpd_resp_set_type(req, content_type);

  uint8_t buffer[1024];
  size_t bytes_read;

  while ((bytes_read = file.read(buffer, sizeof(buffer))) > 0)
  {
    esp_err_t result = httpd_resp_send_chunk(
        req, reinterpret_cast<const char *>(buffer), bytes_read);
    if (result != ESP_OK)
    {
      file.close();
      return result;
    }
  }

  file.close();
  return httpd_resp_send_chunk(req, nullptr, 0);
}

static esp_err_t index_handler(httpd_req_t *req)
{
  return send_littlefs_file(req, "/index.html");
}

static esp_err_t asset_handler(httpd_req_t *req)
{
  static const char prefix[] = "/assets/";
  char path[128];

  if (strncmp(req->uri, prefix, sizeof(prefix) - 1) != 0)
  {
    httpd_resp_send_err(req, HTTPD_404_NOT_FOUND, "File not found");
    return ESP_OK;
  }

  const char *file_path = req->uri + sizeof(prefix) - 1;
  size_t path_length = strlen(file_path);

  if (path_length == 0 || path_length >= sizeof(path) || strstr(file_path, "..") != nullptr || strchr(file_path, '\\') != nullptr)
  {
    httpd_resp_send_err(req, HTTPD_404_NOT_FOUND, "File not found");
    return ESP_OK;
  }

  snprintf(path, sizeof(path), "/%s", file_path);
  return send_littlefs_file(req, path);
}

void startCameraServer()
{
  httpd_config_t config = HTTPD_DEFAULT_CONFIG();
  // The camera and stream servers share the ESP32's limited lwIP socket table.
  config.max_open_sockets = 4;
  config.lru_purge_enable = true;
  config.uri_match_fn = httpd_uri_match_wildcard;

  httpd_uri_t assets_uri = {
      .uri = "/assets/*",
      .method = HTTP_GET,
      .handler = asset_handler,
      .user_ctx = NULL};

  httpd_uri_t index_uri = {
      .uri = "/",
      .method = HTTP_GET,
      .handler = index_handler,
      .user_ctx = NULL};

  httpd_uri_t status_uri = {
      .uri = "/status",
      .method = HTTP_GET,
      .handler = status_handler,
      .user_ctx = NULL};

  httpd_uri_t logs_uri = {
      .uri = "/logs",
      .method = HTTP_GET,
      .handler = logs_handler,
      .user_ctx = NULL};

  httpd_uri_t cmd_uri = {
      .uri = "/control",
      .method = HTTP_GET,
      .handler = cmd_handler,
      .user_ctx = NULL};

  httpd_uri_t capture_uri = {
      .uri = "/capture",
      .method = HTTP_GET,
      .handler = capture_handler,
      .user_ctx = NULL};

  httpd_uri_t stream_uri = {
      .uri = "/stream",
      .method = HTTP_GET,
      .handler = stream_handler,
      .user_ctx = NULL};

  bobbyLogf("Starting web server on port %d.", config.server_port);
  if (httpd_start(&camera_httpd, &config) == ESP_OK)
  {
    httpd_register_uri_handler(camera_httpd, &index_uri);
    httpd_register_uri_handler(camera_httpd, &cmd_uri);
    httpd_register_uri_handler(camera_httpd, &status_uri);
    httpd_register_uri_handler(camera_httpd, &logs_uri);
    httpd_register_uri_handler(camera_httpd, &capture_uri);
    httpd_register_uri_handler(camera_httpd, &assets_uri);
  }

  config.server_port += 1;
  config.ctrl_port += 1;
  config.max_open_sockets = 3;
  config.send_wait_timeout = 2;
  config.recv_wait_timeout = 2;
  bobbyLogf("Starting stream server on port %d.", config.server_port);
  if (httpd_start(&stream_httpd, &config) == ESP_OK)
  {
    httpd_register_uri_handler(stream_httpd, &stream_uri);
  }
}
