/*
  cam_target_tracker.ino  -  ESP32-CAM (AI Thinker), RGB565 QVGA

  What it does, in one line:
    finds the RED object in view, works out WHERE it is (left / centered / right)
    and HOW BIG it looks (far / ok / too close), shows that on a web page with an
    overlay, and pulls GPIO 13 LOW when the target is centered and at a good distance.

  The six steps (everything below is one of these):
    1. Grab a frame (320x240, RGB565).
    2. Look at every STEP-th pixel and measure how red it is (red minus the larger of green and blue).
    3. Count the pixels redder than a threshold; add up their x and y positions.
    4. Centroid = (sum of x / count, sum of y / count). Area = count / total samples.
    5. Compare centroid with the image center, and area with two limits.
    6. Draw the result on the frame, publish it to the web page, drive the pin.

  Needs secrets.h next to this file (git-ignored):
    #define WIFI_SSID "your-network"
    #define WIFI_PASS "your-password"
*/

#include "esp_camera.h"
#include "img_converters.h"
#include <WiFi.h>
#include "esp_http_server.h"
#include "secrets.h"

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

// ---------- Settings you can tune ----------
#define TRIGGER_PIN   13      // LOW = target locked (the receiver reads this line)
#define STEP           4      // sample every 4th pixel: 320x240 -> 80x60 samples
#define MIN_PIXELS    25      // fewer red samples than this = noise, not a target
#define DEAD_X        20      // pixels from image center that still count as centered
#define AREA_FAR     3.0f     // % of frame below this = target too far
#define AREA_NEAR   25.0f     // % of frame above this = target too close
#define FOUND_FRAMES   3      // frames in a row before a target counts as found
#define LOST_FRAMES    5      // frames in a row before it counts as lost
#define SMOOTH       0.30f    // 0..1: higher reacts faster, lower is steadier

// ---------- Speed settings (use these if the video lags) ----------
#define STREAM_EVERY   2      // convert and send every 2nd frame to the browser (1 = every frame)
#define JPEG_QUALITY  12      // 0-100: lower = faster and smaller, picture looks rougher
#define FRAME_SIZE FRAMESIZE_QVGA   // 320x240. For 160x120 use FRAMESIZE_QQVGA and set STEP 2, DEAD_X 10

#define RED_MIN       90      // the red channel must be at least this bright (ignores dark maroon shadows)
volatile int jpegQ = JPEG_QUALITY;       // adjustable from the web page
volatile int streamEvery = STREAM_EVERY;  // adjustable from the web page
volatile float g_sendFps = 0;
volatile int redThr = 60;     // red must exceed the larger of green/blue by more than this (slider on the page)

// ---------- Results shared with the web handlers ----------
volatile int  g_clients = 0;      // browsers currently watching /stream
volatile bool g_tracked = false;
volatile bool g_locked  = false;
volatile float g_cx = 0, g_cy = 0, g_area = 0, g_fps = 0;
volatile int  g_err = 0;
const char *g_hState = "NONE";
const char *g_dState = "NONE";

// ---------- Latest JPEG, shared between the camera loop and the web server ----------
static uint8_t *latestJpg = NULL;
static size_t   latestLen = 0;
static uint32_t latestId  = 0;
static SemaphoreHandle_t jpgMutex;

// ---------- Colors (RGB565) ----------
#define C_RED    0xF800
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
// Step 5: turn the blob into decisions (found? left/right? far/near? locked?)
// =====================================================================
void updateTracking(const Blob &b, int w, int h) {
  static int seen = 0, missed = 0;
  static float cxS = 0, cyS = 0, areaS = 0;

  float samples = (float)((w + STEP - 1) / STEP) * ((h + STEP - 1) / STEP);
  float areaNow = 100.0f * b.n / samples;
  bool raw = (b.n >= MIN_PIXELS);

  if (raw) { seen++; missed = 0; } else { missed++; seen = 0; }

  if (!g_tracked && seen >= FOUND_FRAMES) {          // acquire: need several good frames
    g_tracked = true;
    cxS = b.cx; cyS = b.cy; areaS = areaNow;
  }
  if (g_tracked && missed >= LOST_FRAMES) {          // lose: need several empty frames
    g_tracked = false;
  }
  if (g_tracked && raw) {                            // smooth: move a fraction toward the new value
    cxS   += SMOOTH * (b.cx - cxS);
    cyS   += SMOOTH * (b.cy - cyS);
    areaS += SMOOTH * (areaNow - areaS);
  }

  if (!g_tracked) {
    g_hState = "NONE"; g_dState = "NONE"; g_locked = false;
    g_err = 0; g_cx = 0; g_cy = 0; g_area = 0;
    return;
  }

  int err = (int)(cxS - w / 2);                      // negative = target is left of center
  bool centered = abs(err) <= DEAD_X;
  bool distOk = (areaS >= AREA_FAR && areaS <= AREA_NEAR);

  g_cx = cxS; g_cy = cyS; g_area = areaS; g_err = err;
  g_hState = centered ? "CENTERED" : (err < 0 ? "LEFT" : "RIGHT");
  g_dState = (areaS < AREA_FAR) ? "FAR" : (areaS > AREA_NEAR ? "TOO CLOSE" : "OK");
  g_locked = centered && distOk;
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

void drawOverlay(camera_fb_t *fb, const Blob &b) {
  int w = fb->width, h = fb->height;

  // center marks: white ticks at image center, yellow ticks at the dead-zone edges
  vLine(fb, w / 2, 0, 8, C_WHITE);
  vLine(fb, w / 2, h - 9, h - 1, C_WHITE);
  vLine(fb, w / 2 - DEAD_X, 0, 5, C_YELLOW);
  vLine(fb, w / 2 + DEAD_X, 0, 5, C_YELLOW);

  if (!g_tracked) return;

  uint16_t col = g_locked ? C_GREEN : C_YELLOW;
  hLine(fb, b.x0, b.x1, b.y0, col);                  // bounding box
  hLine(fb, b.x0, b.x1, b.y1, col);
  vLine(fb, b.x0, b.y0, b.y1, col);
  vLine(fb, b.x1, b.y0, b.y1, col);

  int cx = (int)g_cx, cy = (int)g_cy;                // crosshair on the centroid
  hLine(fb, cx - 8, cx + 8, cy, C_WHITE);
  vLine(fb, cx, cy - 8, cy + 8, C_WHITE);
}

// =====================================================================
// Step 6b: publish the JPEG to the web server
// =====================================================================
void publishJpeg(uint8_t *jpg, size_t len) {            // takes ownership of jpg
  xSemaphoreTake(jpgMutex, portMAX_DELAY);
  if (latestJpg) free(latestJpg);
  latestJpg = jpg;
  latestLen = len;
  latestId++;
  xSemaphoreGive(jpgMutex);
}

// Copy the newest JPEG (if there is one newer than lastId). Caller must free() the result.
uint8_t *copyLatest(size_t *len, uint32_t *lastId) {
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
// Web server
// =====================================================================
#define PART_BOUNDARY "frame1234567890"
static const char *STREAM_TYPE = "multipart/x-mixed-replace;boundary=" PART_BOUNDARY;
static const char *STREAM_SEP  = "\r\n--" PART_BOUNDARY "\r\n";
static const char *STREAM_PART = "Content-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n";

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
setInterval(async()=>{
  try{
    const r=await (await fetch('/status')).json();
    if(!r.tracked){hud.textContent='NO TARGET';hud.style.background='rgba(60,60,60,.7)';}
    else{
      hud.textContent=(r.locked?'LOCKED   ':'')+r.h+'  |  '+r.d+'  |  offset '+r.err+' px';
      hud.style.background=r.locked?'rgba(0,140,0,.75)':'rgba(190,120,0,.75)';
    }
    document.getElementById('dt').textContent='area '+r.area.toFixed(1)+'% | detect '+r.fps.toFixed(1)+' FPS | stream '+r.sf.toFixed(1)+' FPS | quality '+r.q+' | every '+r.ev+' | trigger '+(r.locked?'LOW':'HIGH');
  }catch(e){}
},300);
</script></body></html>
)rawliteral";

static esp_err_t indexHandler(httpd_req_t *req) {
  httpd_resp_set_type(req, "text/html");
  return httpd_resp_send(req, INDEX_HTML, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t statusHandler(httpd_req_t *req) {
  char buf[280];
  snprintf(buf, sizeof(buf),
           "{\"tracked\":%d,\"locked\":%d,\"h\":\"%s\",\"d\":\"%s\",\"err\":%d,\"area\":%.1f,\"fps\":%.1f,\"sf\":%.1f,\"q\":%d,\"ev\":%d}",
           g_tracked ? 1 : 0, g_locked ? 1 : 0, g_hState, g_dState, (int)g_err, (float)g_area, (float)g_fps,
           (float)g_sendFps, (int)jpegQ, (int)streamEvery);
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
  if (httpd_start(&ctrlHttpd, &cfg) == ESP_OK) {
    httpd_register_uri_handler(ctrlHttpd, &idx);
    httpd_register_uri_handler(ctrlHttpd, &cap);
    httpd_register_uri_handler(ctrlHttpd, &sta);
    httpd_register_uri_handler(ctrlHttpd, &set);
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
  pinMode(TRIGGER_PIN, OUTPUT);
  digitalWrite(TRIGGER_PIN, HIGH);          // HIGH = no lock until proven otherwise
  Serial.begin(115200);
  delay(500);

  jpgMutex = xSemaphoreCreateMutex();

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
  c.frame_size = FRAME_SIZE;                // set at the top of the file
  c.fb_count = 2;
  c.fb_location = CAMERA_FB_IN_PSRAM;
  c.grab_mode = CAMERA_GRAB_LATEST;

  esp_err_t err = esp_camera_init(&c);
  if (err != ESP_OK) {
    Serial.printf("Camera init FAILED: 0x%x\n", err);
    while (true) delay(1000);               // stop here instead of running without a camera
  }

  sensor_t *s = esp_camera_sensor_get();
  // s->set_vflip(s, 1);                    // uncomment if the image is upside down
  // s->set_hmirror(s, 1);                  // uncomment if the image is mirrored
  // s->set_exposure_ctrl(s, 0);            // tuning option: stop auto-exposure
  // s->set_gain_ctrl(s, 0);                //   from washing out the red

  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);                     // modem sleep adds latency, keep the radio awake
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  Serial.print("Connecting");
  while (WiFi.status() != WL_CONNECTED) { delay(400); Serial.print("."); }
  Serial.printf("\nOpen: http://%s/\n", WiFi.localIP().toString().c_str());

  startServers();
}

void loop() {
  static uint32_t frames = 0, t0 = millis(), lastPrint = 0;

  camera_fb_t *fb = esp_camera_fb_get();                 // step 1: grab a frame
  if (!fb) { delay(20); return; }

  Blob b = findRed(fb);                                 // steps 2-4
  updateTracking(b, fb->width, fb->height);              // step 5
  drawOverlay(fb, b);                                    // step 6a

  // JPEG conversion is the slowest step, so only do it when someone is watching,
  // and only for every STREAM_EVERY-th frame. Detection above still runs on every frame.
  static uint32_t n = 0;
  bool wantJpeg = (g_clients > 0 || latestId == 0) && (++n % streamEvery == 0);
  uint8_t *jpg = NULL;
  size_t jlen = 0;
  bool ok = false;
  if (wantJpeg) ok = frame2jpg(fb, jpegQ, &jpg, &jlen);   // raw frame -> JPEG for the browser
  esp_camera_fb_return(fb);                              // give the frame buffer back right away
  if (ok) {
    publishJpeg(jpg, jlen);                              // step 6b (hands jpg to the server)
    static uint32_t sent = 0, tS = millis();
    sent++;
    if (millis() - tS >= 2000) { g_sendFps = sent * 1000.0f / (millis() - tS); sent = 0; tS = millis(); }
  }

  digitalWrite(TRIGGER_PIN, g_locked ? LOW : HIGH);      // step 6c: LOW = locked

  if (++frames % 30 == 0) {
    g_fps = 30000.0f / (millis() - t0);
    t0 = millis();
  }
  if (millis() - lastPrint > 500) {
    lastPrint = millis();
    Serial.printf("tracked=%d %s | %s | err=%d px | area=%.1f%% | thr=%d | %.1f FPS | pin=%s\n",
                  g_tracked ? 1 : 0, g_hState, g_dState, (int)g_err, (float)g_area,
                  (int)redThr, (float)g_fps, g_locked ? "LOW" : "HIGH");
  }
}