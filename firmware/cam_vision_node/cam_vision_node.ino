/*
  cam_vision_node.ino  -  ESP32-CAM (AI Thinker) vision node, mounted on the gripper

  Job: find the RED target, work out where it is relative to the GRASP POINT
  (the image position where the target should sit when the gripper is ready to close),
  and send that to the ESP32-S3 over UART as one text line per frame. The S3 decides what the arm does.

  Line format (readable in any serial monitor; checksum = XOR of the text between $ and *):
    $R,found,ex,ey,area10,seq,locked,ratio*XX
      found   1 = red target tracked, 0 = none
      ex, ey  offset from the grasp point in thousandths of the half-width / half-height
              (ex > 0: target is to the RIGHT of the grasp point, ey > 0: BELOW it)
      area10  target area as percent of the frame x 10
      seq     counts 0..255 then wraps, so the S3 can spot dropped lines
      locked  1 = aligned at the right size for several frames in a row
      ratio   target area as percent of the area at the grasp point (100 = same size)

  The robot works WITHOUT WiFi. WiFi only serves a debug page (video + settings).
  Set WIFI_ENABLED to 0 for normal operation: less power, less heat, no channel issues.

  Status LED (small red LED on the board, GPIO 33):
    solid ON ............ camera failed to start
    fast blink .......... camera running, not on WiFi (or WiFi disabled)
    slow blink .......... camera running and connected to WiFi

  Wiring to the S3 (3 wires through the moving joints):
    5V  -> camera 5V        GND -> camera GND (common with the S3)
    S3 RX pin <- CAM GPIO 14 (TX)

  The six steps (same as the tracker test):
    1. Grab a frame.   2. Measure how red each sampled pixel is.   3. Count the red pixels.
    4. Centroid = average position of the red pixels, area = share of the frame.
    5. Compare with the grasp point and decide: found? left/right/up/down? far/ok/near? locked?
    6. Draw it, send the UART packet, drive the LED and pins, serve the debug page.

  Needs secrets.h next to this file (git-ignored) if WIFI_ENABLED is 1:
    #define WIFI_SSID "your-network"
    #define WIFI_PASS "your-password"
*/

#include "esp_camera.h"
#include "img_converters.h"
#include <WiFi.h>
#include <Preferences.h>
#include "esp_http_server.h"
#include "secrets.h"

// ---------- Mode ----------
#define WIFI_ENABLED   1      // 1 = debug page and stream, 0 = no WiFi at all

// ---------- Camera pins (AI Thinker ESP32-CAM) ----------
#define PWDN_GPIO_NUM  32
#define RESET_GPIO_NUM -1
#define XCLK_GPIO_NUM   0
#define SIOD_GPIO_NUM  26
#define SIOC_GPIO_NUM  27
#define Y9_GPIO_NUM    35
#define Y8_GPIO_NUM    34
#define Y7_GPIO_NUM    39
#define Y6_GPIO_NUM    36
#define Y5_GPIO_NUM    21
#define Y4_GPIO_NUM    19
#define Y3_GPIO_NUM    18
#define Y2_GPIO_NUM     5
#define VSYNC_GPIO_NUM 25
#define HREF_GPIO_NUM  23
#define PCLK_GPIO_NUM  22

// ---------- Other pins ----------
#define LED_PIN        33     // small red LED, ACTIVE LOW (LOW = on)
#define UART_TX        14     // to the S3 RX pin
#define UART_RX        15     // not connected, but a real pin must be named (never leave Serial2 on its default GPIO 16)
#define UART_BAUD  115200

// ---------- Image orientation (set after the axis check, see the guide) ----------
#define FLIP_V          0     // 1 = flip the image upside down
#define MIRROR_H        0     // 1 = mirror left and right

// ---------- Detection settings ----------
#define STEP            4     // sample every 4th pixel: 320x240 -> 80x60 samples
#define MIN_PIXELS     25     // fewer red samples than this = noise, not a target
#define RED_MIN        90     // the red channel must be at least this bright
#define FOUND_FRAMES    3     // frames in a row before a target counts as found
#define LOST_FRAMES     5     // frames in a row before it counts as lost
#define LOCK_FRAMES     3     // frames in a row inside the lock window before "locked"
#define SMOOTH       0.30f    // 0..1: higher reacts faster, lower is steadier
#define DEAD_X_PM      75     // thousandths of the half-width either side of the grasp point that count as aligned (75 = 12 px at 320 wide)
#define DEAD_Y_PM     100     // thousandths of the half-height (100 = 12 px at 240 high)
#define AREA_TOL     0.25f    // area within +-25% of the grasp area counts as the right distance

// ---------- Speed settings for the debug stream ----------
#define STREAM_EVERY    2     // convert and send every 2nd frame to the browser
#define JPEG_QUALITY   12     // 0-100: lower = faster and smaller
#define FRAME_SIZE FRAMESIZE_QVGA   // 320x240. For 160x120 use FRAMESIZE_QQVGA and set STEP 2
                                    // (set the grasp point again after changing the size)

// ---------- Values that can change at run time ----------
volatile int   redThr = 60;               // red must exceed the larger of green/blue by more than this
volatile int   jpegQ = JPEG_QUALITY;
volatile int   streamEvery = STREAM_EVERY;
volatile float targetX = -1, targetY = -1, targetArea = 8.0f;   // the grasp point (-1 = image center until set)
Preferences prefs;

// ---------- Results shared with the web handlers ----------
volatile int   g_clients = 0;
volatile bool  g_tracked = false, g_locked = false;
volatile float g_cx = 0, g_cy = 0, g_area = 0, g_fps = 0, g_sendFps = 0;
volatile float g_errX = 0, g_errY = 0;
const char *g_hState = "NONE";
const char *g_vState = "NONE";
const char *g_dState = "NONE";
volatile float g_tx = 0, g_ty = 0;        // grasp point actually in use, for the overlay
volatile int   g_w = 320, g_h = 240;      // size of the last frame
volatile float g_pmX = 0, g_pmY = 0, g_ratio = 0;   // offsets in thousandths, size as % of the grasp size
bool serversStarted = false;

// ---------- Latest JPEG, shared between the camera loop and the web server ----------
static uint8_t *latestJpg = NULL;
static size_t   latestLen = 0;
static uint32_t latestId  = 0;
static SemaphoreHandle_t jpgMutex;

// ---------- Colors (RGB565) ----------
#define C_GREEN  0x07E0
#define C_YELLOW 0xFFE0
#define C_WHITE  0xFFFF

// =====================================================================
// Steps 2-4: find the red blob
// =====================================================================
struct Blob {
  uint32_t n;          // red samples counted
  float cx, cy;        // centroid
  int x0, y0, x1, y1;  // bounding box
};

Blob findRed(camera_fb_t *fb) {
  Blob b = {0, 0, 0, (int)fb->width, (int)fb->height, -1, -1};
  uint32_t sx = 0, sy = 0;

  for (int y = 0; y < (int)fb->height; y += STEP) {
    for (int x = 0; x < (int)fb->width; x += STEP) {
      size_t i = ((size_t)y * fb->width + x) * 2;
      uint16_t p = ((uint16_t)fb->buf[i] << 8) | fb->buf[i + 1];   // one RGB565 pixel
      int r  = ((p >> 11) & 0x1F) << 3;                            // red   0..255
      int g  = ((p >> 5)  & 0x3F) << 2;                            // green 0..255
      int bl = (p & 0x1F) << 3;                                    // blue  0..255
      int redness = r - max(g, bl);                                // how far red stands above the other two

      if (r >= RED_MIN && redness > redThr) {                      // bright enough AND clearly red
        b.n++;
        sx += x;
        sy += y;
        if (x < b.x0) b.x0 = x;
        if (x > b.x1) b.x1 = x;
        if (y < b.y0) b.y0 = y;
        if (y > b.y1) b.y1 = y;
      }
    }
  }
  if (b.n) {
    b.cx = (float)sx / b.n;     // centroid = average position of the red pixels
    b.cy = (float)sy / b.n;
  }
  return b;
}

// =====================================================================
// Step 5: turn the blob into decisions
// =====================================================================
void updateTracking(const Blob &b, int w, int h) {
  static int seen = 0, missed = 0, inWindow = 0;
  static float cxS = 0, cyS = 0, areaS = 0;

  g_w = w; g_h = h;
  float tx = (targetX < 0) ? w / 2.0f : targetX;    // grasp point (image center until it is set)
  float ty = (targetY < 0) ? h / 2.0f : targetY;
  g_tx = tx; g_ty = ty;

  float samples = (float)((w + STEP - 1) / STEP) * ((h + STEP - 1) / STEP);
  float areaNow = 100.0f * b.n / samples;
  bool raw = (b.n >= MIN_PIXELS);

  if (raw) { seen++; missed = 0; } else { missed++; seen = 0; }

  if (!g_tracked && seen >= FOUND_FRAMES) {          // acquire: several good frames in a row
    g_tracked = true;
    cxS = b.cx; cyS = b.cy; areaS = areaNow;
  }
  if (g_tracked && missed >= LOST_FRAMES) {          // lose: several empty frames in a row
    g_tracked = false;
  }
  if (g_tracked && raw) {                            // smooth: move a fraction toward the new value
    cxS   += SMOOTH * (b.cx - cxS);
    cyS   += SMOOTH * (b.cy - cyS);
    areaS += SMOOTH * (areaNow - areaS);
  }

  if (!g_tracked) {
    g_hState = g_vState = g_dState = "NONE";
    g_locked = false; inWindow = 0;
    g_errX = g_errY = 0; g_cx = g_cy = g_area = 0;
    g_pmX = g_pmY = 0; g_ratio = 0;
    return;
  }

  float errX = cxS - tx;                             // negative = target is left of the grasp point
  float errY = cyS - ty;                             // negative = target is above the grasp point
  float ratio = areaS / targetArea;                  // 1.0 = same size as when the grasp point was set

  float pmX = errX * 1000.0f / (w / 2.0f);           // same offsets in thousandths of the half-frame
  float pmY = errY * 1000.0f / (h / 2.0f);
  g_pmX = pmX; g_pmY = pmY; g_ratio = ratio * 100.0f;

  bool alignedX = fabsf(pmX) <= DEAD_X_PM;
  bool alignedY = fabsf(pmY) <= DEAD_Y_PM;
  bool sizeOk   = (ratio >= 1.0f - AREA_TOL && ratio <= 1.0f + AREA_TOL);

  g_cx = cxS; g_cy = cyS; g_area = areaS; g_errX = errX; g_errY = errY;
  g_hState = alignedX ? "CENTERED" : (errX < 0 ? "LEFT" : "RIGHT");
  g_vState = alignedY ? "CENTERED" : (errY < 0 ? "UP" : "DOWN");
  g_dState = sizeOk ? "OK" : (ratio < 1.0f ? "FAR" : "NEAR");

  if (alignedX && alignedY && sizeOk) inWindow++; else inWindow = 0;
  g_locked = (inWindow >= LOCK_FRAMES);              // inside the window for several frames in a row
}

// =====================================================================
// Step 6a: draw the result on the frame
// =====================================================================
inline void putPx(camera_fb_t *fb, int x, int y, uint16_t c) {
  if (x < 0 || y < 0 || x >= (int)fb->width || y >= (int)fb->height) return;
  size_t i = ((size_t)y * fb->width + x) * 2;
  fb->buf[i] = c >> 8;
  fb->buf[i + 1] = c & 0xFF;
}
void hLine(camera_fb_t *fb, int x0, int x1, int y, uint16_t c) { for (int x = x0; x <= x1; x++) putPx(fb, x, y, c); }
void vLine(camera_fb_t *fb, int x, int y0, int y1, uint16_t c) { for (int y = y0; y <= y1; y++) putPx(fb, x, y, c); }
void rectOutline(camera_fb_t *fb, int x0, int y0, int x1, int y1, uint16_t c) {
  hLine(fb, x0, x1, y0, c); hLine(fb, x0, x1, y1, c);
  vLine(fb, x0, y0, y1, c); vLine(fb, x1, y0, y1, c);
}

void drawOverlay(camera_fb_t *fb, const Blob &b) {
  int tx = (int)g_tx, ty = (int)g_ty;

  // grasp point: white cross, with a yellow window showing how close counts as aligned
  hLine(fb, tx - 6, tx + 6, ty, C_WHITE);
  vLine(fb, tx, ty - 6, ty + 6, C_WHITE);
  int dx = DEAD_X_PM * ((int)fb->width / 2) / 1000, dy = DEAD_Y_PM * ((int)fb->height / 2) / 1000;
  rectOutline(fb, tx - dx, ty - dy, tx + dx, ty + dy, C_YELLOW);

  if (!g_tracked) return;

  uint16_t col = g_locked ? C_GREEN : C_YELLOW;
  rectOutline(fb, b.x0, b.y0, b.x1, b.y1, col);       // bounding box of the red blob
  int cx = (int)g_cx, cy = (int)g_cy;                 // crosshair on the centroid
  hLine(fb, cx - 8, cx + 8, cy, col);
  vLine(fb, cx, cy - 8, cy + 8, col);
}

// =====================================================================
// UART to the S3
// =====================================================================
void sendVision() {
  static uint8_t seq = 0;
  int found = g_tracked ? 1 : 0;
  int ex    = found ? (int)lroundf(g_pmX) : 0;
  int ey    = found ? (int)lroundf(g_pmY) : 0;
  int area  = found ? (int)lroundf(g_area * 10.0f) : 0;
  int ratio = found ? (int)lroundf(g_ratio) : 0;

  char body[72];
  snprintf(body, sizeof(body), "R,%d,%d,%d,%d,%d,%d,%d",
           found, ex, ey, area, (int)seq++, g_locked ? 1 : 0, ratio);

  uint8_t sum = 0;                                    // XOR of the text between $ and *
  for (const char *c = body; *c; c++) sum ^= (uint8_t)*c;
  Serial2.printf("$%s*%02X\n", body, sum);
}

// =====================================================================
// Status LED (non-blocking)
// =====================================================================
void updateLed() {
  static uint32_t last = 0;
  static bool on = false;
  bool wifiUp = (WIFI_ENABLED && WiFi.status() == WL_CONNECTED);
  uint32_t half = wifiUp ? 1000 : 150;               // slow blink on WiFi, fast blink without
  if (millis() - last >= half) {
    last = millis();
    on = !on;
    digitalWrite(LED_PIN, on ? LOW : HIGH);          // active LOW
  }
}

// =====================================================================
// Publishing JPEGs to the web server
// =====================================================================
void publishJpeg(uint8_t *jpg, size_t len) {            // takes ownership of jpg
  xSemaphoreTake(jpgMutex, portMAX_DELAY);
  if (latestJpg) free(latestJpg);
  latestJpg = jpg;
  latestLen = len;
  latestId++;
  xSemaphoreGive(jpgMutex);
}

uint8_t *copyLatest(size_t *len, uint32_t *lastId) {    // caller must free() the result
  uint8_t *buf = NULL;
  xSemaphoreTake(jpgMutex, portMAX_DELAY);
  if (latestJpg && latestId != *lastId) {
    buf = (uint8_t *)malloc(latestLen);
    if (buf) { memcpy(buf, latestJpg, latestLen); *len = latestLen; *lastId = latestId; }
  }
  xSemaphoreGive(jpgMutex);
  return buf;
}

// =====================================================================
// Debug web page and stream (only used when WIFI_ENABLED is 1)
// =====================================================================
#define PART_BOUNDARY "frame1234567890"
static const char *STREAM_TYPE = "multipart/x-mixed-replace;boundary=" PART_BOUNDARY;
static const char *STREAM_SEP  = "\r\n--" PART_BOUNDARY "\r\n";

httpd_handle_t ctrlHttpd = NULL;
httpd_handle_t streamHttpd = NULL;

static const char INDEX_HTML[] = R"rawliteral(
<!DOCTYPE html><html><head>
<meta name='viewport' content='width=device-width,initial-scale=1'>
<style>
body{margin:0;font-family:sans-serif;background:#111;color:#eee}
#wrap{position:relative;background:#000;width:100%}
#s{width:100%;display:block;background:#000}
#wrap:fullscreen,#wrap:-webkit-full-screen{width:100vw;height:100vh}
#wrap:fullscreen #s,#wrap:-webkit-full-screen #s{width:100%;height:100%;object-fit:contain}
#hud{position:absolute;left:0;right:0;bottom:0;padding:10px 14px;font-weight:bold;font-size:20px;background:rgba(60,60,60,.7)}
#fsb{position:absolute;top:8px;right:8px;padding:8px 12px;font-size:16px}
#ctl{padding:10px 14px;font-size:15px}
button{font-size:15px;padding:6px 10px;margin-right:6px}
a{color:#8cf}
</style></head><body>
<div id='wrap'>
  <img id='s'>
  <button id='fsb' onclick='fs()'>Fullscreen</button>
  <div id='hud'>waiting...</div>
</div>
<div id='ctl'>
  <div>Redness threshold: <input id='t' type='range' min='5' max='200' value='60' oninput='setT(this.value)' style='width:50%'> <span id='tv'>60</span></div>
  <div style='margin:8px 0'>Speed: <button onclick='preset(8,3)'>Fast</button><button onclick='preset(12,2)'>Balanced</button><button onclick='preset(25,1)'>Sharp</button></div>
  <div style='margin:8px 0'><button onclick='grasp()'>Set grasp point</button> <span id='msg' style='color:#fc6'></span></div>
  <div id='dt' style='color:#aaa;margin-bottom:6px'></div>
  <div><a id='raw' target='_blank'>open stream only</a> | <a href='/capture'>snapshot</a></div>
</div>
<script>
const img=document.getElementById('s'), wrap=document.getElementById('wrap'), hud=document.getElementById('hud');
img.src='http://'+location.hostname+':81/stream';
document.getElementById('raw').href=img.src;
function fs(){
  if(document.fullscreenElement||document.webkitFullscreenElement){
    (document.exitFullscreen||document.webkitExitFullscreen).call(document);
  } else {
    const rf=wrap.requestFullscreen||wrap.webkitRequestFullscreen;
    if(rf) rf.call(wrap); else alert('Fullscreen is not supported here. Use "open stream only" and rotate the phone.');
  }
}
img.ondblclick=fs;
function setT(v){document.getElementById('tv').textContent=v;fetch('/set?thr='+v);}
function preset(q,e){fetch('/set?q='+q+'&ev='+e);}
function grasp(){fetch('/grasp').then(r=>r.text()).then(t=>{document.getElementById('msg').textContent=t;});}
setInterval(async()=>{
  try{
    const r=await (await fetch('/status')).json();
    if(!r.tracked){hud.textContent='NO TARGET';hud.style.background='rgba(60,60,60,.7)';}
    else{
      hud.textContent=(r.locked?'LOCKED   ':'')+r.h+' | '+r.v+' | '+r.d+' | x '+r.ex+' y '+r.ey;
      hud.style.background=r.locked?'rgba(0,140,0,.75)':'rgba(190,120,0,.75)';
    }
    document.getElementById('dt').textContent='area '+r.area.toFixed(1)+'% (grasp '+r.ta.toFixed(1)+'%) | detect '+r.fps.toFixed(1)+' FPS | stream '+r.sf.toFixed(1)+' FPS | quality '+r.q+' | every '+r.ev;
  }catch(e){}
},300);
</script></body></html>
)rawliteral";

static esp_err_t indexHandler(httpd_req_t *req) {
  httpd_resp_set_type(req, "text/html");
  return httpd_resp_send(req, INDEX_HTML, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t statusHandler(httpd_req_t *req) {
  char buf[360];
  snprintf(buf, sizeof(buf),
           "{\"tracked\":%d,\"locked\":%d,\"h\":\"%s\",\"v\":\"%s\",\"d\":\"%s\",\"ex\":%d,\"ey\":%d,"
           "\"area\":%.1f,\"ta\":%.1f,\"fps\":%.1f,\"sf\":%.1f,\"q\":%d,\"ev\":%d}",
           g_tracked ? 1 : 0, g_locked ? 1 : 0, g_hState, g_vState, g_dState,
           (int)lroundf(g_errX), (int)lroundf(g_errY),
           (float)g_area, (float)targetArea, (float)g_fps, (float)g_sendFps, (int)jpegQ, (int)streamEvery);
  httpd_resp_set_type(req, "application/json");
  return httpd_resp_send(req, buf, strlen(buf));
}

static esp_err_t setHandler(httpd_req_t *req) {
  char q[48], v[8];
  if (httpd_req_get_url_query_str(req, q, sizeof(q)) == ESP_OK) {
    if (httpd_query_key_value(q, "thr", v, sizeof(v)) == ESP_OK) redThr = constrain(atoi(v), 5, 200);
    if (httpd_query_key_value(q, "q",   v, sizeof(v)) == ESP_OK) jpegQ = constrain(atoi(v), 5, 60);
    if (httpd_query_key_value(q, "ev",  v, sizeof(v)) == ESP_OK) streamEvery = constrain(atoi(v), 1, 6);
  }
  return statusHandler(req);
}

// Save the current target position and size as the grasp point (kept after a reboot)
static esp_err_t graspHandler(httpd_req_t *req) {
  char msg[96];
  if (!g_tracked) {
    snprintf(msg, sizeof(msg), "No target in view, grasp point not changed");
  } else {
    targetX = g_cx; targetY = g_cy; targetArea = g_area;
    prefs.putFloat("tx", targetX);
    prefs.putFloat("ty", targetY);
    prefs.putFloat("ta", targetArea);
    snprintf(msg, sizeof(msg), "Saved: x=%.0f y=%.0f area=%.1f%%", (float)targetX, (float)targetY, (float)targetArea);
  }
  httpd_resp_set_type(req, "text/plain");
  return httpd_resp_send(req, msg, strlen(msg));
}

static esp_err_t captureHandler(httpd_req_t *req) {
  uint32_t zero = 0;
  size_t len = 0;
  uint8_t *buf = copyLatest(&len, &zero);
  if (!buf) { httpd_resp_send_500(req); return ESP_FAIL; }
  httpd_resp_set_type(req, "image/jpeg");
  esp_err_t res = httpd_resp_send(req, (const char *)buf, len);
  free(buf);
  return res;
}

static esp_err_t streamHandler(httpd_req_t *req) {
  httpd_resp_set_type(req, STREAM_TYPE);
  char part[128];
  uint32_t lastId = 0;
  esp_err_t res = ESP_OK;
  g_clients++;

  while (res == ESP_OK) {
    size_t len = 0;
    uint8_t *buf = copyLatest(&len, &lastId);
    if (!buf) { vTaskDelay(10 / portTICK_PERIOD_MS); continue; }   // nothing new yet

    // boundary + part header go out as ONE chunk (fewer network packets), then the image
    size_t n = snprintf(part, sizeof(part), "%sContent-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n",
                        STREAM_SEP, (unsigned)len);
    res = httpd_resp_send_chunk(req, part, n);
    if (res == ESP_OK) res = httpd_resp_send_chunk(req, (const char *)buf, len);
    free(buf);
  }
  g_clients--;
  return res;
}

void startServers() {
  httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
  httpd_uri_t idx = {"/", HTTP_GET, indexHandler, NULL};
  httpd_uri_t cap = {"/capture", HTTP_GET, captureHandler, NULL};
  httpd_uri_t sta = {"/status", HTTP_GET, statusHandler, NULL};
  httpd_uri_t set = {"/set", HTTP_GET, setHandler, NULL};
  httpd_uri_t gra = {"/grasp", HTTP_GET, graspHandler, NULL};
  if (httpd_start(&ctrlHttpd, &cfg) == ESP_OK) {
    httpd_register_uri_handler(ctrlHttpd, &idx);
    httpd_register_uri_handler(ctrlHttpd, &cap);
    httpd_register_uri_handler(ctrlHttpd, &sta);
    httpd_register_uri_handler(ctrlHttpd, &set);
    httpd_register_uri_handler(ctrlHttpd, &gra);
  }
  cfg.server_port += 1;
  cfg.ctrl_port += 1;
  httpd_uri_t str = {"/stream", HTTP_GET, streamHandler, NULL};
  if (httpd_start(&streamHttpd, &cfg) == ESP_OK) {
    httpd_register_uri_handler(streamHttpd, &str);
  }
}

// =====================================================================
// Setup and main loop
// =====================================================================
void setup() {
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, HIGH);                       // LED off (active LOW)

  Serial.begin(115200);
  Serial2.begin(UART_BAUD, SERIAL_8N1, UART_RX, UART_TX);   // link to the S3
  delay(500);

  jpgMutex = xSemaphoreCreateMutex();

  prefs.begin("vision", false);                      // load the saved grasp point
  targetX    = prefs.getFloat("tx", -1);
  targetY    = prefs.getFloat("ty", -1);
  targetArea = prefs.getFloat("ta", 8.0f);

  camera_config_t c = {};
  c.ledc_channel = LEDC_CHANNEL_0;
  c.ledc_timer = LEDC_TIMER_0;
  c.pin_d0 = Y2_GPIO_NUM;  c.pin_d1 = Y3_GPIO_NUM;
  c.pin_d2 = Y4_GPIO_NUM;  c.pin_d3 = Y5_GPIO_NUM;
  c.pin_d4 = Y6_GPIO_NUM;  c.pin_d5 = Y7_GPIO_NUM;
  c.pin_d6 = Y8_GPIO_NUM;  c.pin_d7 = Y9_GPIO_NUM;
  c.pin_xclk = XCLK_GPIO_NUM;
  c.pin_pclk = PCLK_GPIO_NUM;
  c.pin_vsync = VSYNC_GPIO_NUM;
  c.pin_href = HREF_GPIO_NUM;
  c.pin_sccb_sda = SIOD_GPIO_NUM;
  c.pin_sccb_scl = SIOC_GPIO_NUM;
  c.pin_pwdn = PWDN_GPIO_NUM;
  c.pin_reset = RESET_GPIO_NUM;
  c.xclk_freq_hz = 10000000;                // slower clock worked on this sensor
  c.pixel_format = PIXFORMAT_RGB565;        // this sensor cannot output JPEG
  c.frame_size = FRAME_SIZE;
  c.fb_count = 2;
  c.fb_location = CAMERA_FB_IN_PSRAM;
  c.grab_mode = CAMERA_GRAB_LATEST;

  esp_err_t err = esp_camera_init(&c);
  if (err != ESP_OK) {
    Serial.printf("Camera init FAILED: 0x%x\n", err);
    digitalWrite(LED_PIN, LOW);             // solid ON = camera failed
    while (true) delay(1000);
  }

  sensor_t *s = esp_camera_sensor_get();
  s->set_vflip(s, FLIP_V);
  s->set_hmirror(s, MIRROR_H);
  // s->set_exposure_ctrl(s, 0);            // tuning option: stop auto-exposure
  // s->set_gain_ctrl(s, 0);                //   from washing out the red

#if WIFI_ENABLED
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);                     // modem sleep adds latency
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASS);         // does NOT wait: tracking and UART run while it connects
#endif
  Serial.println("Vision node running");
}

void loop() {
  static uint32_t frames = 0, t0 = millis(), lastPrint = 0, n = 0, sent = 0, tS = millis();

  updateLed();

#if WIFI_ENABLED
  if (!serversStarted && WiFi.status() == WL_CONNECTED) {      // start the debug servers once WiFi is up
    Serial.printf("Debug page: http://%s/\n", WiFi.localIP().toString().c_str());
    startServers();
    serversStarted = true;
  }
#endif

  camera_fb_t *fb = esp_camera_fb_get();                 // step 1: grab a frame
  if (!fb) { delay(20); return; }

  Blob b = findRed(fb);                                  // steps 2-4
  updateTracking(b, fb->width, fb->height);              // step 5
  drawOverlay(fb, b);                                    // step 6a

  // JPEG conversion is the slowest step: only when a browser is watching, and not every frame.
  bool wantJpeg = serversStarted && (g_clients > 0 || latestId == 0) && (++n % streamEvery == 0);
  uint8_t *jpg = NULL;
  size_t jlen = 0;
  bool ok = false;
  if (wantJpeg) ok = frame2jpg(fb, jpegQ, &jpg, &jlen);
  esp_camera_fb_return(fb);                              // give the frame buffer back right away
  if (ok) {
    publishJpeg(jpg, jlen);
    sent++;
    if (millis() - tS >= 2000) { g_sendFps = sent * 1000.0f / (millis() - tS); sent = 0; tS = millis(); }
  }

  sendVision();                                          // step 6b: tell the S3 (every frame, also as a heartbeat)

  if (++frames % 30 == 0) {
    g_fps = 30000.0f / (millis() - t0);
    t0 = millis();
  }
  if (millis() - lastPrint > 500) {
    lastPrint = millis();
    Serial.printf("tracked=%d %s/%s/%s | err=(%d,%d) px | area=%.1f%% (grasp %.1f%%) | %.1f FPS | %s\n",
                  g_tracked ? 1 : 0, g_hState, g_vState, g_dState,
                  (int)lroundf(g_errX), (int)lroundf(g_errY), (float)g_area, (float)targetArea,
                  (float)g_fps, g_locked ? "LOCKED" : "-");
  }
}
