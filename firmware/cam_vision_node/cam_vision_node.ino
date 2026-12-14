/*
  cam_vision_node.ino  -  ESP32-CAM (AI Thinker) vision node, mounted on the gripper

  Job: find the RED target, work out where it is relative to the GRASP POINT
  (the image position where the target should sit when the gripper is ready to close),
  and send that to the ESP32-S3 over UART. The S3 decides what the arm does with it.

  CALIBRATED MODE (geometry.h): once the focal length is calibrated and the target width is set,
  errors are measured from the gripper MOUTH point (not from a hand-set grasp point), the distance
  is in millimetres, and the ratio sent to the S3 is based on that distance. Until you calibrate,
  everything works exactly as before (grasp-point method). Calibrate from the debug page
  (needs WIFI_ENABLED 1).

  The robot works WITHOUT WiFi. WiFi only serves a debug page (video + settings).
  Set WIFI_ENABLED to 0 for normal operation: less power, less heat, no channel issues.

  Status LED (small red LED on the board, GPIO 33):
    solid ON ............ camera failed to start
    fast blink .......... camera running, not on WiFi (or WiFi disabled)
    slow blink .......... camera running and connected to WiFi

  Wiring to the S3 (3 wires through the moving joints):
    5V  -> camera 5V        GND -> camera GND (common with the S3)
    S3 RX pin <- CAM GPIO 14 (TX)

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
#include "vision_protocol.h"
#include "geometry.h"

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
#define LOCK_PIN       13     // optional extra wire: LOW = locked (the UART flag carries the same info)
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
#define DEAD_X         12     // pixels either side of the grasp point that still count as aligned
#define DEAD_Y         12
#define AREA_TOL     0.25f    // area within +-25% of the grasp area counts as the right distance

// ---------- Geometry (camera-to-gripper calibration) ----------
#define GEO_EDGE_MARGIN_PX   25      // the mouth point must stay at least this far inside the frame
#define GEO_DIST_TOL_MM      10.0f   // "right distance" window around the stop distance (for the lock)
#define GEO_MAX_ERR_PX       400     // sent pixel errors are clamped to this

// ---------- Speed settings for the debug stream ----------
#define STREAM_EVERY    2     // convert and send every 2nd frame to the browser
#define JPEG_QUALITY   12     // 0-100: lower = faster and smaller
#define FRAME_SIZE FRAMESIZE_QVGA   // 320x240. For 160x120 use FRAMESIZE_QQVGA and set STEP 2, DEAD_X 6, DEAD_Y 6
                                    // (set the grasp point again after changing the size)

// ---------- Values that can change at run time ----------
volatile int   redThr = 60;               // red must exceed the larger of green/blue by more than this
volatile int   jpegQ = JPEG_QUALITY;
volatile int   streamEvery = STREAM_EVERY;
volatile float targetX = -1, targetY = -1, targetArea = 8.0f;   // the grasp point (-1 = image center until set)
Preferences prefs;

// ---------- Geometry values (saved in flash, set from the debug page) ----------
GeoParams geo = DEFAULT_GRIPPER_GEO;     // focalPx, targetWidthMm and the mouth offsets in mm
volatile bool  geoEnabled = true;        // false = ignore the calibration and use the old grasp point
volatile bool  g_geoValid = false;       // true while the geometry is being used on this frame
volatile float g_widthPx = 0;            // smoothed blob width, full-resolution pixels
volatile float g_distMm = 0, g_exMm = 0, g_eyMm = 0, g_ezMm = 0, g_stopMm = 0, g_visMm = 0, g_ratioPct = 0;

// ---------- Results shared with the web handlers ----------
volatile int   g_clients = 0;
volatile bool  g_tracked = false, g_locked = false;
volatile float g_cx = 0, g_cy = 0, g_area = 0, g_fps = 0, g_sendFps = 0;
volatile float g_errX = 0, g_errY = 0;
const char *g_hState = "NONE";
const char *g_vState = "NONE";
const char *g_dState = "NONE";
volatile float g_tx = 0, g_ty = 0;        // grasp point actually in use, for the overlay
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
#define C_MAGENTA 0xF81F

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
  static float cxS = 0, cyS = 0, areaS = 0, wS = 0;

  float tx = (targetX < 0) ? w / 2.0f : targetX;    // old grasp point (image center until it is set)
  float ty = (targetY < 0) ? h / 2.0f : targetY;
  g_tx = tx; g_ty = ty;

  float samples = (float)((w + STEP - 1) / STEP) * ((h + STEP - 1) / STEP);
  float areaNow = 100.0f * b.n / samples;
  float widthNow = (b.n > 0) ? (float)(b.x1 - b.x0 + STEP) : 0.0f;   // blob width in full-resolution pixels
  bool raw = (b.n >= MIN_PIXELS);

  if (raw) { seen++; missed = 0; } else { missed++; seen = 0; }

  if (!g_tracked && seen >= FOUND_FRAMES) {          // acquire: several good frames in a row
    g_tracked = true;
    cxS = b.cx; cyS = b.cy; areaS = areaNow; wS = widthNow;
  }
  if (g_tracked && missed >= LOST_FRAMES) {          // lose: several empty frames in a row
    g_tracked = false;
  }
  if (g_tracked && raw) {                            // smooth: move a fraction toward the new value
    cxS   += SMOOTH * (b.cx - cxS);
    cyS   += SMOOTH * (b.cy - cyS);
    areaS += SMOOTH * (areaNow - areaS);
    wS    += SMOOTH * (widthNow - wS);
  }

  if (!g_tracked) {
    g_hState = g_vState = g_dState = "NONE";
    g_locked = false; inWindow = 0;
    g_errX = g_errY = 0; g_cx = g_cy = g_area = 0;
    g_geoValid = false; g_widthPx = 0; g_ratioPct = 0;
    g_distMm = g_exMm = g_eyMm = g_ezMm = g_stopMm = g_visMm = 0;
    return;
  }
  g_widthPx = wS;

  // ---- old method: offsets from the saved grasp point, size relative to the saved grasp area ----
  float errX = cxS - tx;                             // negative = target is left of the reference point
  float errY = cyS - ty;                             // negative = target is above it
  float ratio = areaS / targetArea;                  // 1.0 = same size as when the grasp point was set
  bool sizeOk = (ratio >= 1.0f - AREA_TOL && ratio <= 1.0f + AREA_TOL);

  // ---- calibrated method: offsets from the gripper-mouth point, distance in mm ----
  GeoResult r = {};
  if (geoEnabled) r = computeGeometry(geo, cxS, cyS, wS, w, h);
  g_geoValid = r.valid;
  if (r.valid) {
    GraspPlan plan = computeGraspPlan(geo, w, h, GEO_EDGE_MARGIN_PX);
    tx = r.refPx; ty = r.refPy;                      // where the mouth appears at the target's depth
    g_tx = tx; g_ty = ty;
    errX = cxS - tx;
    errY = cyS - ty;
    ratio = ratioPctFromDistance(plan.stopMm, r.distMm) / 100.0f;
    sizeOk = fabsf(r.distMm - plan.stopMm) <= GEO_DIST_TOL_MM;
    g_distMm = r.distMm; g_exMm = r.exMm; g_eyMm = r.eyMm; g_ezMm = r.ezMm;
    g_stopMm = plan.stopMm; g_visMm = plan.visMm;
  } else {
    g_distMm = g_exMm = g_eyMm = g_ezMm = g_stopMm = g_visMm = 0;
  }

  bool alignedX = fabsf(errX) <= DEAD_X;
  bool alignedY = fabsf(errY) <= DEAD_Y;

  g_cx = cxS; g_cy = cyS; g_area = areaS; g_errX = errX; g_errY = errY;
  g_ratioPct = ratio * 100.0f;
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
  int w = (int)fb->width, h = (int)fb->height;

  // reference point (grasp point, or the gripper-mouth point when calibrated): white cross, with a yellow
  // window showing how close counts as aligned. If the mouth point is outside the frame the cross is
  // pinned to the edge and drawn MAGENTA.
  bool offFrame = (tx < 7 || tx > w - 8 || ty < 7 || ty > h - 8);
  int dx = constrain(tx, 7, w - 8), dy = constrain(ty, 7, h - 8);
  uint16_t refCol = offFrame ? C_MAGENTA : C_WHITE;
  hLine(fb, dx - 6, dx + 6, dy, refCol);
  vLine(fb, dx, dy - 6, dy + 6, refCol);
  if (!offFrame) rectOutline(fb, tx - DEAD_X, ty - DEAD_Y, tx + DEAD_X, ty + DEAD_Y, C_YELLOW);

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
  VisionPacket p;
  p.start = VISION_START;
  p.seq   = seq++;
  p.flags = (g_tracked ? VISION_FLAG_TRACKED : 0) | (g_locked ? VISION_FLAG_LOCKED : 0) |
            ((g_tracked && g_geoValid) ? VISION_FLAG_GEO : 0);
  p.errX  = g_tracked ? (int16_t)constrain((int)lroundf(g_errX), -GEO_MAX_ERR_PX, GEO_MAX_ERR_PX) : 0;
  p.errY  = g_tracked ? (int16_t)constrain((int)lroundf(g_errY), -GEO_MAX_ERR_PX, GEO_MAX_ERR_PX) : 0;
  p.area10 = g_tracked ? (uint16_t)lroundf(g_area * 10.0f) : 0;
  p.ratio  = g_tracked ? (uint16_t)constrain((int)lroundf(g_ratioPct), 0, 999) : 0;
  p.distMm = (g_tracked && g_geoValid) ? (uint16_t)constrain((int)lroundf(g_distMm), 0, 9999) : 0;
  p.crc   = visionCrc(p);
  Serial2.write((const uint8_t *)&p, sizeof(p));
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
#wrap{position:relative;background:#000;width:50vw;height:50vh}
#s{width:100%;height:100%;object-fit:contain;display:block;background:#000}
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
  <div style='margin:10px 0;padding:8px;border:1px solid #444'>
    <b>Camera-to-gripper calibration</b><br>
    <span style='line-height:2.2'>
    Target width (mm) <input id='gw' size='4'>
    Lens-to-target distance (mm) <input id='gd' size='4' value='300'>
    <button onclick='calib()'>Calibrate focal length</button><br>
    Mouth offset from lens (mm): X <input id='gx' size='4'> Y <input id='gy' size='4'> Z <input id='gz' size='4'>
    <button onclick='geoSave()'>Save offsets</button>
    <button onclick='geoToggle()'>Geometry on/off</button>
    </span>
    <div id='gmsg' style='color:#fc6'></div>
    <div id='gt' style='color:#aaa;margin-top:4px'></div>
  </div>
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
function gv(i){return document.getElementById(i).value;}
function say(t){document.getElementById('gmsg').textContent=t;}
function calib(){fetch('/calib?dist='+gv('gd')+'&w='+gv('gw')).then(r=>r.text()).then(say);}
function geoSave(){fetch('/geo?x='+gv('gx')+'&y='+gv('gy')+'&z='+gv('gz')+'&w='+gv('gw')).then(r=>r.text()).then(say);}
function geoToggle(){fetch('/geo?on=toggle').then(r=>r.text()).then(say);}
let filled=false;
function grasp(){fetch('/grasp').then(r=>r.text()).then(t=>{document.getElementById('msg').textContent=t;});}
setInterval(async()=>{
  try{
    const r=await (await fetch('/status')).json();
    if(!r.tracked){hud.textContent='NO TARGET';hud.style.background='rgba(60,60,60,.7)';}
    else{
      hud.textContent=(r.locked?'LOCKED   ':'')+r.h+' | '+r.v+' | '+r.d+' | x '+r.ex+' y '+r.ey;
      hud.style.background=r.locked?'rgba(0,140,0,.75)':'rgba(190,120,0,.75)';
    }
    if(!filled){filled=true;gw.value=r.tw;gx.value=r.mx;gy.value=r.my;gz.value=r.mz;}
    document.getElementById('gt').textContent = (r.foc>0)
      ? ('focal '+r.foc.toFixed(0)+' px | geometry '+(r.gon?'ON':'OFF')+' | '+(r.geo
          ? ('blob '+r.wpx.toFixed(0)+' px | dist '+r.dist+' mm | target minus mouth: x '+r.exmm+' y '+r.eymm+' z '+r.ezmm+' mm | stop at '+r.stop+' mm (mouth point visible down to '+r.vis+' mm)')
          : 'no target'))
      : 'NOT CALIBRATED - using the old grasp-point method';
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
  char buf[760];
  snprintf(buf, sizeof(buf),
           "{\"tracked\":%d,\"locked\":%d,\"h\":\"%s\",\"v\":\"%s\",\"d\":\"%s\",\"ex\":%d,\"ey\":%d,"
           "\"area\":%.1f,\"ta\":%.1f,\"fps\":%.1f,\"sf\":%.1f,\"q\":%d,\"ev\":%d,"
           "\"geo\":%d,\"gon\":%d,\"foc\":%.1f,\"tw\":%.1f,\"mx\":%.1f,\"my\":%.1f,\"mz\":%.1f,"
           "\"wpx\":%.1f,\"dist\":%.0f,\"exmm\":%.0f,\"eymm\":%.0f,\"ezmm\":%.0f,\"stop\":%.0f,\"vis\":%.0f}",
           g_tracked ? 1 : 0, g_locked ? 1 : 0, g_hState, g_vState, g_dState,
           (int)lroundf(g_errX), (int)lroundf(g_errY),
           (float)g_area, (float)targetArea, (float)g_fps, (float)g_sendFps, (int)jpegQ, (int)streamEvery,
           g_geoValid ? 1 : 0, geoEnabled ? 1 : 0, (float)geo.focalPx, (float)geo.targetWidthMm,
           (float)geo.mouthXmm, (float)geo.mouthYmm, (float)geo.mouthZmm,
           (float)g_widthPx, (float)g_distMm, (float)g_exMm, (float)g_eyMm, (float)g_ezMm,
           (float)g_stopMm, (float)g_visMm);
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

// One-point calibration: hold the target at a MEASURED distance in front of the lens, then call this.
//   /calib?dist=<mm from the lens to the target>&w=<real target width in mm>
static esp_err_t calibHandler(httpd_req_t *req) {
  char q[64], v[12], msg[160];
  float dist = 0;
  if (httpd_req_get_url_query_str(req, q, sizeof(q)) == ESP_OK) {
    if (httpd_query_key_value(q, "dist", v, sizeof(v)) == ESP_OK) dist = atof(v);
    if (httpd_query_key_value(q, "w", v, sizeof(v)) == ESP_OK) {
      float wmm = atof(v);
      if (wmm > 1.0f) { geo.targetWidthMm = wmm; prefs.putFloat("tw", wmm); }
    }
  }
  float widthPx = g_widthPx;
  if (!g_tracked || widthPx < 4.0f) {
    snprintf(msg, sizeof(msg), "No target in view - nothing calibrated");
  } else if (dist < 20.0f || geo.targetWidthMm <= 1.0f) {
    snprintf(msg, sizeof(msg), "Enter the target width (mm) and the lens-to-target distance (mm) first");
  } else {
    float f = focalFromKnown(widthPx, dist, geo.targetWidthMm);
    geo.focalPx = f;
    prefs.putFloat("foc", f);
    snprintf(msg, sizeof(msg), "Saved: focal = %.1f px (blob %.1f px wide, %.0f mm away, target %.1f mm wide)%s",
             f, widthPx, dist, (float)geo.targetWidthMm,
             (f < 150.0f || f > 600.0f) ? "  WARNING: unusual value, re-check the distance and width" : "");
  }
  httpd_resp_set_type(req, "text/plain");
  return httpd_resp_send(req, msg, strlen(msg));
}

// Mouth offsets (mm), target width (mm) and the on/off switch. Offsets may be negative if a sign is wrong.
//   /geo?x=110&y=35&z=75&w=40&on=1|0|toggle
static esp_err_t geoHandler(httpd_req_t *req) {
  char q[96], v[12], msg[160];
  if (httpd_req_get_url_query_str(req, q, sizeof(q)) == ESP_OK) {
    if (httpd_query_key_value(q, "x", v, sizeof(v)) == ESP_OK) { geo.mouthXmm = atof(v); prefs.putFloat("mx", geo.mouthXmm); }
    if (httpd_query_key_value(q, "y", v, sizeof(v)) == ESP_OK) { geo.mouthYmm = atof(v); prefs.putFloat("my", geo.mouthYmm); }
    if (httpd_query_key_value(q, "z", v, sizeof(v)) == ESP_OK) { geo.mouthZmm = atof(v); prefs.putFloat("mz", geo.mouthZmm); }
    if (httpd_query_key_value(q, "w", v, sizeof(v)) == ESP_OK) {
      float wmm = atof(v);
      if (wmm > 1.0f) { geo.targetWidthMm = wmm; prefs.putFloat("tw", wmm); }
    }
    if (httpd_query_key_value(q, "on", v, sizeof(v)) == ESP_OK) {
      geoEnabled = (v[0] == 't') ? !geoEnabled : (atoi(v) != 0);
      prefs.putBool("geo", geoEnabled);
    }
  }
  snprintf(msg, sizeof(msg), "Saved: mouth X=%.1f Y=%.1f Z=%.1f mm | target width %.1f mm | geometry %s%s",
           (float)geo.mouthXmm, (float)geo.mouthYmm, (float)geo.mouthZmm, (float)geo.targetWidthMm,
           geoEnabled ? "ON" : "OFF", (geo.focalPx > 1.0f) ? "" : " (focal not calibrated yet)");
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
  httpd_uri_t cal = {"/calib", HTTP_GET, calibHandler, NULL};
  httpd_uri_t geu = {"/geo", HTTP_GET, geoHandler, NULL};
  if (httpd_start(&ctrlHttpd, &cfg) == ESP_OK) {
    httpd_register_uri_handler(ctrlHttpd, &idx);
    httpd_register_uri_handler(ctrlHttpd, &cap);
    httpd_register_uri_handler(ctrlHttpd, &sta);
    httpd_register_uri_handler(ctrlHttpd, &set);
    httpd_register_uri_handler(ctrlHttpd, &gra);
    httpd_register_uri_handler(ctrlHttpd, &cal);
    httpd_register_uri_handler(ctrlHttpd, &geu);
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
  pinMode(LOCK_PIN, OUTPUT);
  digitalWrite(LOCK_PIN, HIGH);                      // HIGH = not locked

  Serial.begin(115200);
  Serial2.begin(UART_BAUD, SERIAL_8N1, UART_RX, UART_TX);   // link to the S3
  delay(500);

  jpgMutex = xSemaphoreCreateMutex();

  prefs.begin("vision", false);                      // load the saved grasp point
  targetX    = prefs.getFloat("tx", -1);
  targetY    = prefs.getFloat("ty", -1);
  targetArea = prefs.getFloat("ta", 8.0f);
  geo.focalPx       = prefs.getFloat("foc", 0.0f);                              // 0 = not calibrated yet
  geo.targetWidthMm = prefs.getFloat("tw", 0.0f);
  geo.mouthXmm      = prefs.getFloat("mx", DEFAULT_GRIPPER_GEO.mouthXmm);
  geo.mouthYmm      = prefs.getFloat("my", DEFAULT_GRIPPER_GEO.mouthYmm);
  geo.mouthZmm      = prefs.getFloat("mz", DEFAULT_GRIPPER_GEO.mouthZmm);
  geoEnabled        = prefs.getBool("geo", true);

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
  digitalWrite(LOCK_PIN, g_locked ? LOW : HIGH);         // step 6c: optional extra wire

  if (++frames % 30 == 0) {
    g_fps = 30000.0f / (millis() - t0);
    t0 = millis();
  }
  if (millis() - lastPrint > 500) {
    lastPrint = millis();
    Serial.printf("tracked=%d %s/%s/%s | err=(%d,%d) px | area=%.1f%% (grasp %.1f%%) | %s dist=%.0fmm stop=%.0fmm | %.1f FPS | %s\n",
                  g_tracked ? 1 : 0, g_hState, g_vState, g_dState,
                  (int)lroundf(g_errX), (int)lroundf(g_errY), (float)g_area, (float)targetArea,
                  g_geoValid ? "GEO" : "grasp-pt", (float)g_distMm, (float)g_stopMm,
                  (float)g_fps, g_locked ? "LOCKED" : "-");
  }
}