#include "teleop_wifi.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "board_pins.h"
#include "esp_event.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "rover_state.h"

static const char *TAG = "wifi_ws";
static httpd_handle_t s_server = NULL;

static const char INDEX_HTML[] =
"<!DOCTYPE html><html><head><meta charset='utf-8'>"
"<meta name='viewport' content='width=device-width,initial-scale=1,user-scalable=no'>"
"<title>MicroRover-4WD</title><style>"
"body{margin:0;background:#0b111b;color:#e6edf3;font-family:system-ui,sans-serif;display:flex;flex-direction:column;align-items:center;padding:16px}"
"h2{margin:4px 0 8px;font-size:1.25rem;color:#58a6ff}"
".card{background:#161b22;border:1px solid #30363d;border-radius:14px;padding:14px;width:min(360px,92vw);margin-bottom:12px}"
"#pad{width:240px;height:240px;margin:8px auto;border-radius:50%;background:#0d1117;border:2px solid #388bfd;position:relative;touch-action:none}"
"#knob{width:64px;height:64px;border-radius:50%;background:#388bfd;position:absolute;left:88px;top:88px;box-shadow:0 0 18px rgba(56,139,253,.6)}"
".row{display:flex;gap:10px;justify-content:space-between;align-items:center;margin-top:8px}"
"button{flex:1;padding:12px;border:none;border-radius:10px;font-weight:700;font-size:1rem;cursor:pointer}"
"#estop{background:#da3633;color:#fff}"
".mono{font-family:monospace;font-size:.86rem;color:#8b949e;line-height:1.5}"
"</style></head><body>"
"<h2>MicroRover-4WD Control</h2>"
"<div class='card'><div id='pad'><div id='knob'></div></div>"
"<div class='row'><label><input type='checkbox' id='hold' checked> MPU6050 Hold</label>"
"<button id='estop'>E-STOP</button></div></div>"
"<div class='card mono' id='tel'>Connecting WebSocket...</div>"
"<script>"
"const ws=new WebSocket('ws://'+location.host+'/ws');"
"const pad=document.getElementById('pad'),knob=document.getElementById('knob'),hold=document.getElementById('hold'),tel=document.getElementById('tel');"
"let active=false,v=0,w=0,R=88;"
"ws.onopen=()=>tel.textContent='Connected';"
"ws.onmessage=e=>{tel.textContent=e.data;};"
"function move(cx,cy){const r=pad.getBoundingClientRect();let dx=cx-(r.left+r.width/2),dy=cy-(r.top+r.height/2);"
"const d=Math.hypot(dx,dy);if(d>R){dx*=R/d;dy*=R/d;}"
"knob.style.left=(88+dx)+'px';knob.style.top=(88+dy)+'px';"
"v=+( (-dy/R)*0.18 ).toFixed(3); w=+( (-dx/R)*3.0 ).toFixed(2);}"
"function zero(){active=false;knob.style.left='88px';knob.style.top='88px';v=0;w=0;send();}"
"function send(){if(ws.readyState===1)ws.send(v.toFixed(3)+','+w.toFixed(2)+','+(hold.checked?1:0));}"
"pad.onpointerdown=e=>{active=true;pad.setPointerCapture(e.pointerId);move(e.clientX,e.clientY);};"
"pad.onpointermove=e=>{if(active)move(e.clientX,e.clientY);};"
"pad.onpointerup=zero;pad.onpointercancel=zero;"
"document.getElementById('estop').onclick=()=>{v=0;w=0;if(ws.readyState===1)ws.send('ESTOP');};"
"setInterval(()=>{if(active||ws.readyState===1)send();},80);"
"</script></body></html>";

static esp_err_t index_get_handler(httpd_req_t *req) {
  httpd_resp_set_type(req, "text/html");
  return httpd_resp_send(req, INDEX_HTML, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t ws_handler(httpd_req_t *req) {
  if (req->method == HTTP_GET) {
    return ESP_OK;  // WebSocket handshake
  }

  httpd_ws_frame_t pkt = {0};
  pkt.type = HTTPD_WS_TYPE_TEXT;
  esp_err_t err = httpd_ws_recv_frame(req, &pkt, 0);
  if (err != ESP_OK || pkt.len == 0 || pkt.len > 128) return err;

  char buf[129] = {0};
  pkt.payload = (uint8_t *)buf;
  err = httpd_ws_recv_frame(req, &pkt, pkt.len);
  if (err != ESP_OK) return err;

  if (strncmp(buf, "ESTOP", 5) == 0) {
    rover_state_set_estop(true);
  } else {
    float v = 0.0f, w = 0.0f;
    int hold = 1;
    if (sscanf(buf, "%f,%f,%d", &v, &w, &hold) >= 2) {
      rover_state_set_drive(v, w, hold != 0, CMD_SRC_WIFI);
    }
  }

  // Send compact telemetry string back
  rover_state_t st;
  rover_state_get_snapshot(&st);
  char reply[160];
  int n = snprintf(
      reply, sizeof(reply),
      "Src:%s | GyroZ:%+.2f | PWM FL:%+.2f FR:%+.2f RL:%+.2f RR:%+.2f%s",
      rover_source_name(st.active_source), st.gyro_rps[2],
      st.wheel_cmd[0], st.wheel_cmd[1], st.wheel_cmd[2], st.wheel_cmd[3],
      st.watchdog_tripped ? " [IDLE]" : "");
  httpd_ws_frame_t resp = {.type = HTTPD_WS_TYPE_TEXT, .payload = (uint8_t *)reply, .len = (size_t)n};
  return httpd_ws_send_frame(req, &resp);
}

esp_err_t teleop_wifi_init(void) {
  ESP_ERROR_CHECK(esp_netif_init());
  ESP_ERROR_CHECK(esp_event_loop_create_default());
  esp_netif_create_default_wifi_ap();
  esp_netif_create_default_wifi_sta();

  wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
  ESP_ERROR_CHECK(esp_wifi_init(&cfg));

  // APSTA keeps SoftAP WebJoystick active alongside ESP-NOW RX
  ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_APSTA));

  wifi_config_t ap_cfg = {
      .ap = {
          .ssid = ROVER_WIFI_SSID,
          .ssid_len = (uint8_t)strlen(ROVER_WIFI_SSID),
          .channel = ROVER_WIFI_CHANNEL,
          .password = ROVER_WIFI_PASS,
          .max_connection = 4,
          .authmode = WIFI_AUTH_WPA2_PSK,
      },
  };
  ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &ap_cfg));
  ESP_ERROR_CHECK(esp_wifi_start());

  httpd_config_t http_cfg = HTTPD_DEFAULT_CONFIG();
  http_cfg.lru_purge_enable = true;
  ESP_ERROR_CHECK(httpd_start(&s_server, &http_cfg));

  httpd_uri_t uri_root = {.uri = "/", .method = HTTP_GET, .handler = index_get_handler};
  httpd_uri_t uri_ws = {.uri = "/ws", .method = HTTP_GET, .handler = ws_handler, .is_websocket = true};
  httpd_register_uri_handler(s_server, &uri_root);
  httpd_register_uri_handler(s_server, &uri_ws);

  ESP_LOGI(TAG, "SoftAP '%s' pass '%s' -> open http://192.168.4.1/", ROVER_WIFI_SSID, ROVER_WIFI_PASS);
  return ESP_OK;
}
