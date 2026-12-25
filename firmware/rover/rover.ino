#include <Arduino.h>
#include <WiFi.h>
#include <esp_http_server.h>
#include <esp_random.h>
#include <esp_log.h>
#include "wifi_local.h"
#include "sensors.h"
#include "dashboard.h"

using namespace rover;
constexpr char network[]="Saye2Nafso";
httpd_handle_t server;
// The Raspberry Pi may be on USB or on its own two pins. RX0/TX0 are shared with USB, so leave those free.
constexpr int piRx=16, piTx=4;      // Pi pin 32 (TX) goes to 16, marked RX2. Pi pin 33 (RX) goes to 4, marked D4.
HardwareSerial *ports[2]={&Serial,&Serial2};
Frame lines[2];
uint32_t damaged[2]{};              // lines that arrived broken: USB, pins

int telemetry(char *out,size_t capacity,bool ok) {
  portENTER_CRITICAL(&stateLock);
  Drive d=drive;
  Readings v=live;
  uint32_t now=millis();
  portEXIT_CRITICAL(&stateLock);
  bool imu=v.imuValid && now-v.imuAt<250;
  bool range=v.rangeValid && now-v.rangeAt<350;
  char inertial[144]="null", mm[12]="null";
  if (imu) snprintf(inertial,sizeof(inertial),"[%.4f,%.4f,%.4f,%.2f,%.5f,%.5f,%.5f]",
    v.motion[0],v.motion[1],v.motion[2],v.motion[3],v.motion[4],v.motion[5],v.motion[6]);
  if (range) snprintf(mm,sizeof(mm),"%d",v.mm);
  int len=snprintf(out,capacity,
    "{\"v\":1,\"ok\":%s,\"ms\":%lu,\"epoch\":%lu,\"owner\":%d,\"client\":%lu,\"seq\":%lu,"
    "\"fault\":\"%s\",\"target\":[%d,%d],\"pwm\":[%d,%d],\"counts\":[%lld,%lld],"
    "\"rpm\":[%.2f,%.2f],\"bad\":[%lu,%lu],\"wheel_ms\":%lu,"
    "\"mm\":%s,\"range_status\":%d,\"range_ms\":%lu,\"imu\":%s,\"imu_ms\":%lu,\"damaged\":[%lu,%lu]}",
    ok?"true":"false",now,d.epoch,d.owner,d.client,d.seq,d.fault?d.fault:"",
    d.target[0],d.target[1],v.actual[0],v.actual[1],v.counts[0],v.counts[1],
    v.rpm[0],v.rpm[1],v.invalid[0],v.invalid[1],v.wheelsAt,mm,v.rangeStatus,v.rangeAt,inertial,v.imuAt,damaged[0],damaged[1]);
  return len>0 && size_t(len)<capacity ? len:0;
}

esp_err_t homePage(httpd_req_t *req) {
  httpd_resp_set_type(req,"text/html; charset=utf-8");
  httpd_resp_set_hdr(req,"Cache-Control","no-store");
  httpd_resp_set_hdr(req,"X-Frame-Options","DENY");
  return httpd_resp_send(req,page,sizeof(page)-1);
}

esp_err_t socketHandler(httpd_req_t *req) {
  if (req->method==HTTP_GET) {
    char origin[64]{};
    if (httpd_req_get_hdr_value_str(req,"Origin",origin,sizeof(origin))!=ESP_OK ||
        strcmp(origin,"http://192.168.4.1")) return ESP_FAIL;
    return ESP_OK;
  }
  uint8_t data[81]{};
  httpd_ws_frame_t frame{};
  frame.payload=data;
  if (httpd_ws_recv_frame(req,&frame,80)!=ESP_OK || frame.type!=HTTPD_WS_TYPE_TEXT ||
      !frame.final || frame.len==0 || frame.len>80 || memchr(data,0,frame.len)) {
    requestControl(phone,"INVALID");
    return ESP_FAIL;
  }
  bool ok=requestControl(phone,(char*)data);
  char buf[640];
  int n=telemetry(buf,sizeof(buf),ok);
  httpd_ws_frame_t response{};
  response.type=HTTPD_WS_TYPE_TEXT;
  response.payload=(uint8_t*)buf;
  response.len=n;
  return n ? httpd_ws_send_frame(req,&response) : ESP_FAIL;
}

bool startWeb() {
  WiFi.mode(WIFI_AP);
  WiFi.setSleep(false);
  if (!WiFi.softAP(network,wifiPassword,6,0,1)) return false;
  httpd_config_t config=HTTPD_DEFAULT_CONFIG();
  config.stack_size=8192;
  config.lru_purge_enable=true;
  config.recv_wait_timeout=2;
  config.send_wait_timeout=2;
  if (httpd_start(&server,&config)!=ESP_OK) return false;
  httpd_uri_t home{},stream{};
  home.uri="/"; home.method=HTTP_GET; home.handler=homePage;
  stream.uri="/link"; stream.method=HTTP_GET; stream.handler=socketHandler; stream.is_websocket=true;
  return httpd_register_uri_handler(server,&home)==ESP_OK &&
         httpd_register_uri_handler(server,&stream)==ESP_OK;
}

void setup() {
  drive.epoch=esp_random()|1u;
  // Motor inputs go LOW before anything else starts.
  if (!startMotion()) {
    drive.outputOK=false;
    drive.stop("Motor setup failed. Restart rover");
  }
  // Driver error text (such as a missing IMU) would land in the middle of the Pi's data.
  esp_log_level_set("*",ESP_LOG_NONE);
  for (auto *port:ports) port->setTxBufferSize(1536);
  Serial.begin(115200);
  Serial2.begin(115200,SERIAL_8N1,piRx,piTx);
  xTaskCreatePinnedToCore(rangeLoop,"range",6144,nullptr,1,nullptr,1);
  xTaskCreatePinnedToCore(imuLoop,"imu",4096,nullptr,1,nullptr,1);
  if (!startWeb()) Serial.println("WiFi setup failed");
}

void loop() {
  static uint32_t last=0;
  static bool accepted=true;
  uint32_t now=millis();
  for (int p=0;p<2;p++) {
    if (lines[p].expire(now)) {++damaged[p]; accepted=false;}
    for (int i=0;i<100 && ports[p]->available();i++) {
      int result=lines[p].feed(ports[p]->read(),millis());
      if (!result) continue;
      accepted=result>0 && requestControl(uart,lines[p].bytes);
      if (!accepted) ++damaged[p];
    }
  }
  if (now-last>=50) {
    last=now;
    char buf[640];
    int n=telemetry(buf,sizeof(buf)-1,accepted);
    if (n) buf[n++]='\n';
    for (auto *port:ports)
      if (n && port->availableForWrite()>n) port->write((uint8_t*)buf,n);
  }
  delay(1);
}
