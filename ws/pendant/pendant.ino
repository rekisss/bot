// =====================================================================
//  機械手臂示教器 v7  —  ESP32-S3 (N16R8) + 4 吋 ST7796 觸控螢幕
//  分頁：3D / 相機 / 儀表 / 任務 / 示教 / 辨識 / 控制
//
//  v7.2（12/26 晚）：新增「控制」頁 = 電腦上「r005 控制台」的按鈕（控制台視窗要開著）
//
//  v7（12/22）：作者覺得只有 3D、相機常用 → 關節／末端／系統合併成「儀表」一頁；
//      新增 任務（快捷鍵）、示教（記錄＋重播）、辨識（步驟 12）三頁，一頁一頁做（還沒做的先顯示說明）。
//      舊的「移動」頁程式碼還留著，任務頁會用到。
//
//  v6：自動連線 —— 橋接程式廣播「D」找示教器，這裡回「H,三角形數」，
//      電腦就知道我的 IP、會自動連上並傳網格。插電幾秒就有畫面，不用改任何 IP。
//
//  3D 頁：零件配色、地面陰影、工作範圍、tool0 座標軸、接近極限變紅、
//         選取關節高亮、MoveIt 目標姿態殘影、實體 / 平滑 / 線框 三種畫法
//  移動頁：用 X±Y±Z± 移動目標點 → MoveIt 自動規劃 → 確認殘影 → 按「執行」才動
//
//  Arduino IDE 設定：
//    開發板        ESP32S3 Dev Module
//    Flash Size    16MB (128Mb)
//    PSRAM         OPI PSRAM
//    Partition     16M Flash (3MB APP/9.9MB FATFS)   ← 一定要改，不然程式放不下
//
//  需要的程式庫：LovyanGFX
// =====================================================================
#define LGFX_USE_V1
#include <LovyanGFX.hpp>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <algorithm>
#include <utility>

// ===================== 使用者設定（只要改這裡） =====================
const char* SSID = "你的WiFi名稱";   // 只能用 2.4 GHz
const char* PASS = "你的WiFi密碼";
uint16_t touchCal[8] = {235, 3931, 213, 250, 3854, 3956, 3865, 222};

// 零件顏色（順序 = 橋接程式的 LINKS：base_link, link1 ... link6, tool0）
const uint8_t LINK_RGB[][3] = {
  { 70,  72,  78},   // base_link：深灰底座
  {110, 112, 118},   // link1：灰
  {240, 140,  25},   // link2：工業橘
  {240, 140,  25},   // link3：工業橘
  {110, 112, 118},   // link4：灰
  {240, 140,  25},   // link5：工業橘
  {110, 112, 118},   // link6：灰
  {200, 200, 205},   // tool0
};
const float LIMIT_WARN_DEG = 10;     // 離極限幾度以內就變紅
const bool  FLIP_NORMALS   = false;  // 實體看起來像「掏空的殼」就改成 true
// ====================================================================

class LGFX : public lgfx::LGFX_Device {
  lgfx::Panel_ST7796  _panel;
  lgfx::Bus_SPI       _bus;
  lgfx::Touch_XPT2046 _touch;
public:
  LGFX() {
    { auto c = _bus.config();              // 螢幕：SPI2
      c.spi_host = SPI2_HOST; c.spi_mode = 0;
      c.freq_write = 27000000; c.freq_read = 16000000;
      c.pin_sclk = 12; c.pin_mosi = 11; c.pin_miso = -1; c.pin_dc = 8;
      _bus.config(c); _panel.setBus(&_bus); }
    { auto c = _panel.config();
      c.pin_cs = 10; c.pin_rst = 9; c.pin_busy = -1;
      c.panel_width = 320; c.panel_height = 480;
      c.bus_shared = false;
      _panel.config(c); }
    { auto c = _touch.config();            // 觸控：獨立的 SPI3
      c.x_min = 0; c.x_max = 4095; c.y_min = 0; c.y_max = 4095;
      c.bus_shared = false; c.spi_host = SPI3_HOST; c.freq = 1000000;
      c.pin_sclk = 15; c.pin_mosi = 16; c.pin_miso = 17;
      c.pin_cs = 18; c.pin_int = -1;
      _touch.config(c); _panel.setTouch(&_touch); }
    setPanel(&_panel);
  }
};

LGFX tft;
LGFX_Sprite view(&tft);                    // 右邊內容區的緩衝（放在 PSRAM）

// ===== 網路 =====
WiFiUDP udp;                               // port 5005：關節、位姿、極限、目標姿態、尋找（D）
WiFiServer bulkServer(5006);               // port 5006：網格、相機影像（大資料，用 TCP 才不會掉）
WiFiClient bulk;

// ===== 版面 =====
const int SIDE_W = 80, VIEW_W = 400, VIEW_H = 320;
enum { PG_3D, PG_CAM, PG_DASH, PG_TASK, PG_TEACH, PG_DETECT, PG_CTRL, PAGES,
       PG_MOVE, PG_JOINT, PG_TOOL, PG_SYS };   // PAGES 後面的是舊頁面：程式還在，但左邊欄不顯示
const char* pageName[PAGES] = {"3D", "相機", "儀表", "任務", "示教", "辨識", "控制"};
const char* FW_VERSION = "v7.2";           // 顯示在儀表頁標題，看得出有沒有燒到新版
int page = PG_DASH;                        // 開機先看儀表（連線狀態一眼就知道）
bool dirty = true;

// ===== 從 ROS 2 收到的資料 =====
const int MAX_LINKS = 12;
const int N_COLORS = sizeof(LINK_RGB) / 3;
float joints[6] = {0};                     int nJ = 0;
float jLo[6], jHi[6];                      bool hasLimit = false;
int   selJoint = -1;                       // 「關節」頁選取的關節（-1 = 沒選）
float linkPose[MAX_LINKS][7];              int nL = 0;   // 每個 link：x y z qx qy qz qw
float ghostPose[MAX_LINKS][7];             int nG = 0;   // 目標姿態（MoveIt 規劃的終點）
uint32_t ghostT = 0;
float ee[6] = {0};                         bool hasEE = false;
float*    meshV[MAX_LINKS] = {nullptr};    // 每個頂點：x y z nx ny nz（link 自己的座標系）
uint16_t* meshF[MAX_LINKS] = {nullptr};    // 每個三角形：3 個頂點編號
int meshNV[MAX_LINKS] = {0}, meshNF[MAX_LINKS] = {0};
const uint32_t RX_MAX = 160000;
uint8_t* rxBuf  = nullptr;                 // TCP 收資料用
uint8_t* jpgBuf = nullptr;                 // 最新一張相機影像
uint32_t jpgLen = 0;                       bool newJpg = false;
uint32_t lastPkt = 0, pktCount = 0, pktRate = 0, rateT = 0;
uint32_t camCount = 0, camFps = 0;
bool newData = false;

// ===== 3D 虛擬相機 =====
float yaw = 0.6, pitch = -0.35, dist = 1.8;
bool fitted = false;                       // 收到第一筆位姿時自動對焦
float target[3] = {0, 0, 0.25f};           // 相機繞著這個點轉
float reach = 0.5;                         // 手臂伸得到的距離（每幀自動算）
const float FOCAL = 330;                   // 焦距（像素）
int viewCY = 140;                          // 3D 畫面中心的 y（移動頁會往上移）
int sceneBottom = 284;                     // 3D 畫面的下緣（下面是按鈕）
float cyaw, syaw, cpit, spit;
const int BAR_Y = 284, BAR_H = 36, BAR_N = 7;
const char* barName[BAR_N] = {"+", "-", "前", "側", "上", "重置", "模式"};
enum { MODE_SOLID, MODE_SMOOTH, MODE_WIRE, MODE_COUNT };
const char* modeName[MODE_COUNT] = {"實體", "平滑", "線框"};
int renderMode = MODE_SOLID;

// 畫三角形用的暫存區
struct PV   { int16_t x, y, gx, gy; float X, D, Z, lum; bool ok, gok; };   // 頂點：螢幕、影子、相機座標、亮度
struct Face { float depth; int16_t x0, y0, x1, y1, x2, y2; float l0, l1, l2; uint8_t r, g, b; };
const int PV_MAX = 4096, FACE_MAX = 8000;
PV*   pv = nullptr;
Face* faceBuf = nullptr;

// ===== 移動頁（MoveIt）=====
IPAddress bridgeIP;                        // 從收到的封包得知橋接程式在哪，指令就回傳給它
uint16_t  bridgePort = 0;
float tgt[3] = {0, 0, 0};                  // 目標點（world 座標，公尺）
bool  tgtValid = false;
const float STEPS[3] = {0.005f, 0.01f, 0.05f};
const char* stepName[3] = {"5mm", "1cm", "5cm"};
int stepIdx = 1;
enum { PS_IDLE, PS_PLANNING, PS_OK, PS_FAIL, PS_EXEC, PS_DONE, PS_EXEC_FAIL, PS_NO_MOVEIT };   // 跟橋接程式一樣
int   planState = PS_IDLE;
float planVal = 0;                         // 規劃秒數或 error code
bool  planRelaxed = false;                 // 姿態有沒有放寬
float pathPts[32][3];                      // 規劃路徑（末端走過的點）
int   nPath = 0;
const int MOVE_ROW1 = 246, MOVE_ROW2 = 284, MOVE_BH = 34;
// 示教頁（v7）：點存在電腦上，這裡只拿來畫
const int TEACH_MAX = 10;
float teachPts[TEACH_MAX][3];
int teachN = 0, playI = 0, playN = 0;
// 辨識頁（v7，12/26）：影像是電腦畫好框的，這裡只顯示 + 座標 + 按鈕
const int DET_MAX = 8;                     // 12/26 晚：可以同時看到好幾個，用手指點要夾哪一個
int   detN = 0;                            // 現在看到幾個
float detXYZ[DET_MAX][3];                  // 每個物體頂面位置（base_link，mm）
int   detBox[DET_MAX][4];                  // 每個物體在影像上的框（u v w h，像素）
int   detWhy = 1;                          // 沒看到的原因：1 = 辨識程式沒送資料、2 = 畫面上沒有紅色
int   detSel = -1;                         // 選了第幾個（-1 = 還沒選）
float selXY[2] = {0, 0};                   // 選的那個的 x, y（mm）：下一筆資料進來時用它重新對上
bool  detOk = false;                       // 有沒有選到、而且還看得到
const int DET_IMG_Y = 26, DET_ROW = 270, DET_BH = 50;
const char* jogName[6] = {"X-", "X+", "Y-", "Y+", "Z-", "Z+"};

// =====================================================================
//  共用畫面元件
// =====================================================================
void drawSidebar() {
  tft.setFont(&fonts::efontTW_16);
  tft.setTextDatum(middle_center);
  int h = VIEW_H / PAGES;
  for (int i = 0; i < PAGES; i++) {
    uint16_t bg = (i == page) ? 0x01CF : TFT_BLACK;
    tft.fillRect(0, i * h, SIDE_W, h, bg);
    tft.drawRect(0, i * h, SIDE_W, h, TFT_DARKGREY);
    tft.setTextColor(TFT_WHITE, bg);
    tft.drawString(pageName[i], SIDE_W / 2, i * h + h / 2);
  }
}

void title(const char* s) {
  view.setFont(&fonts::efontTW_16);
  view.setTextSize(1);
  view.setTextDatum(top_left);
  view.setTextColor(TFT_CYAN);
  view.drawString(s, 8, 6);
  bool online = millis() - lastPkt < 1000;
  view.fillCircle(VIEW_W - 14, 14, 6, online ? TFT_GREEN : TFT_RED);
}

bool nearLimit(int j) {                    // 關節 j 是不是快到極限了
  if (!hasLimit || j < 0 || j >= nJ || jHi[j] - jLo[j] > 720) return false;
  return joints[j] < jLo[j] + LIMIT_WARN_DEG || joints[j] > jHi[j] - LIMIT_WARN_DEG;
}

int totalTris() {                          // 目前收到的網格總共幾個三角形（0 = 還沒有模型）
  int t = 0;
  for (int L = 0; L < MAX_LINKS; L++) t += meshNF[L];
  return t;
}

// =====================================================================
//  3D 數學  ⚠️ 有 🧠 的地方要自己推導得出來（口試會問）
// =====================================================================

// 🧠 用四元數旋轉向量：v' = v + 2w(q×v) + 2 q×(q×v)
void qrot(const float* q, const float* v, float* o) {
  float qx = q[0], qy = q[1], qz = q[2], qw = q[3];
  float tx = 2 * (qy * v[2] - qz * v[1]);    // t = 2 (q × v)
  float ty = 2 * (qz * v[0] - qx * v[2]);
  float tz = 2 * (qx * v[1] - qy * v[0]);
  o[0] = v[0] + qw * tx + (qy * tz - qz * ty);   // v + w t + q × t
  o[1] = v[1] + qw * ty + (qz * tx - qx * tz);
  o[2] = v[2] + qw * tz + (qx * ty - qy * tx);
}

void camSetup() {
  cyaw = cosf(yaw);   syaw = sinf(yaw);
  cpit = cosf(pitch); spit = sinf(pitch);
}

// 🧠 世界座標 → 相機座標（X 往右、D 往前＝深度、Z 往上）
//    平移到 target → 繞 z 轉 yaw → 繞相機右方軸轉 pitch → 相機往後退 dist
void toCam(const float* p, float& X, float& D, float& Z) {
  float x = p[0] - target[0], y = p[1] - target[1], z = p[2] - target[2];
  float x1 =  cyaw * x + syaw * y;
  float y1 = -syaw * x + cyaw * y;
  X = x1;
  D =  cpit * y1 + spit * z + dist;
  Z = -spit * y1 + cpit * z;
}

// 只旋轉、不平移（方向向量用）
void rotCam(const float* v, float* o) {
  float x1 =  cyaw * v[0] + syaw * v[1];
  float y1 = -syaw * v[0] + cyaw * v[1];
  o[0] = x1;
  o[1] =  cpit * y1 + spit * v[2];
  o[2] = -spit * y1 + cpit * v[2];
}

// 🧠 透視投影：除以深度 → 越遠的東西越小
bool project(const float* p, int& sx, int& sy, float& depth) {
  float X, Z;
  toCam(p, X, depth, Z);
  if (depth < 0.05f) return false;          // 在相機後面，不畫
  sx = VIEW_W / 2 + FOCAL * X / depth;
  sy = viewCY     - FOCAL * Z / depth;
  return true;
}

// 🧠 打光：光從左上前方照過來，面越正對光越亮（單位法向量和光線方向的內積 = cos θ）
float lightOf(float nx, float ny, float nz) {   // 輸入：相機座標的單位法向量，輸出 0~255
  float ndl = -0.40f * nx - 0.55f * ny + 0.73f * nz;
  return 255.0f * constrain(0.18f + 0.82f * max(ndl, 0.0f), 0.1f, 1.0f);
}

int depthCue(float d) {                     // 越遠越暗
  return constrain((int)(255 - (d - (dist - reach)) / (2 * reach) * 200), 50, 255);
}

// 自動對焦：用所有 link 的位置框出手臂，讓它置中、大約佔 220 像素
void autoFit() {
  if (nL == 0) return;
  float mn[3] = {1e9, 1e9, 1e9}, mx[3] = {-1e9, -1e9, -1e9};
  for (int L = 0; L < nL; L++)
    for (int k = 0; k < 3; k++) {
      mn[k] = min(mn[k], linkPose[L][k]);
      mx[k] = max(mx[k], linkPose[L][k]);
    }
  float ext = 0.1f;
  for (int k = 0; k < 3; k++) { target[k] = (mn[k] + mx[k]) / 2; ext = max(ext, mx[k] - mn[k] + 0.1f); }
  dist = FOCAL * ext / 220.0f;
  dirty = true;
}

// =====================================================================
//  平滑著色（Gouraud）：三個頂點各有亮度，三角形裡面的每個像素用內插
// =====================================================================
void fillGouraud(int x0, int y0, float l0, int x1, int y1, float l1, int x2, int y2, float l2,
                 uint8_t r, uint8_t g, uint8_t b) {
  if (y0 > y1) { std::swap(x0, x1); std::swap(y0, y1); std::swap(l0, l1); }   // 依 y 排序
  if (y1 > y2) { std::swap(x1, x2); std::swap(y1, y2); std::swap(l1, l2); }
  if (y0 > y1) { std::swap(x0, x1); std::swap(y0, y1); std::swap(l0, l1); }
  if (y2 == y0) return;
  int ys = max(y0, 0), ye = min(y2, sceneBottom - 1);
  for (int y = ys; y <= ye; y++) {
    float t  = (float)(y - y0) / (y2 - y0);                  // 長邊 0→2
    float xa = x0 + (x2 - x0) * t, la = l0 + (l2 - l0) * t;
    float xb, lb;
    if (y < y1) {                                            // 上半段 0→1
      float u = (float)(y - y0) / (y1 - y0);
      xb = x0 + (x1 - x0) * u; lb = l0 + (l1 - l0) * u;
    } else if (y2 != y1) {                                   // 下半段 1→2
      float u = (float)(y - y1) / (y2 - y1);
      xb = x1 + (x2 - x1) * u; lb = l1 + (l2 - l1) * u;
    } else { xb = x1; lb = l1; }
    if (xa > xb) { std::swap(xa, xb); std::swap(la, lb); }
    int xs = max((int)ceilf(xa), 0), xe = min((int)floorf(xb), VIEW_W - 1);
    float dl = (xb - xa) > 0.5f ? (lb - la) / (xb - xa) : 0;
    float l = la + (xs - xa) * dl;
    for (int x = xs; x <= xe; x++, l += dl) {
      int k = constrain((int)l, 0, 255);
      view.drawPixel(x, y, view.color565((r * k) >> 8, (g * k) >> 8, (b * k) >> 8));
    }
  }
}

// =====================================================================
//  分頁 1：3D
// =====================================================================
void drawGround() {
  int sx, sy, px = 0, py = 0; float d;
  float half = max(0.4f, reach * 1.2f), step = half / 6;
  float cx = nL ? linkPose[0][0] : 0, cyw = nL ? linkPose[0][1] : 0;
  for (float gx = -half; gx <= half + 1e-3f; gx += step)       // 地面格點
    for (float gy = -half; gy <= half + 1e-3f; gy += step) {
      float p[3] = {cx + gx, cyw + gy, 0};
      if (project(p, sx, sy, d)) view.fillRect(sx, sy, 2, 2, 0x3186);
    }
  bool have = false;                                           // 工作範圍：手臂伸得到的圓
  for (int i = 0; i <= 64; i++) {
    float a = i * 2 * M_PI / 64;
    float p[3] = {cx + reach * cosf(a), cyw + reach * sinf(a), 0};
    if (project(p, sx, sy, d)) {
      if (have && (i % 2 == 0)) view.drawLine(px, py, sx, sy, 0x2A69);   // 虛線
      px = sx; py = sy; have = true;
    } else have = false;
  }
  float o[3] = {0, 0, 0};                                      // world 座標軸：X 紅 Y 綠 Z 藍
  float ax[3][3] = {{0.12f, 0, 0}, {0, 0.12f, 0}, {0, 0, 0.12f}};
  uint16_t col[3] = {TFT_RED, TFT_GREEN, TFT_BLUE};
  int ox, oy;
  if (!project(o, ox, oy, d)) return;
  for (int i = 0; i < 3; i++)
    if (project(ax[i], sx, sy, d)) view.drawLine(ox, oy, sx, sy, col[i]);
}

bool ghostOn() { return nG > 0 && millis() - ghostT < 3000; }

int cmpFace(const void* a, const void* b) {          // 遠的排前面
  float da = ((const Face*)a)->depth, db = ((const Face*)b)->depth;
  return (da < db) - (da > db);
}

// 處理一個零件：頂點轉換 → (畫影子) → 三角形放進清單；ghost = true 時直接畫成青色線框
void processLink(int L, const float* pose, bool ghost, int& nf) {
  if (!meshV[L]) return;
  int nv = min(meshNV[L], PV_MAX);
  const float* V = meshV[L];
  bool smooth = (renderMode == MODE_SMOOTH) && !ghost;

  // ---- 1. 每個頂點：link 座標 → 世界座標 → 相機座標 → 螢幕 ----
  for (int i = 0; i < nv; i++) {
    float w[3];
    qrot(&pose[3], &V[i * 6], w);                          // 先旋轉
    w[0] += pose[0]; w[1] += pose[1]; w[2] += pose[2];     // 再平移
    PV& v = pv[i];
    toCam(w, v.X, v.D, v.Z);
    v.ok = v.D > 0.05f;
    if (v.ok) { v.x = VIEW_W / 2 + FOCAL * v.X / v.D; v.y = viewCY - FOCAL * v.Z / v.D; }
    if (!ghost) {                                          // 🧠 影子：z 設成 0 = 投影到地面
      float g[3] = {w[0], w[1], 0};
      int sx = 0, sy = 0; float d;
      v.gok = (w[2] > 0) && project(g, sx, sy, d);
      v.gx = sx; v.gy = sy;
    }
    if (smooth) {                                          // 平滑：每個頂點自己算亮度
      float nw[3], nc[3];
      qrot(&pose[3], &V[i * 6 + 3], nw);
      rotCam(nw, nc);
      if (FLIP_NORMALS) { nc[0] = -nc[0]; nc[1] = -nc[1]; nc[2] = -nc[2]; }
      v.lum = lightOf(nc[0], nc[1], nc[2]);
    }
  }

  // ---- 2. 這個零件的顏色 ----
  uint8_t r = LINK_RGB[L % N_COLORS][0], g = LINK_RGB[L % N_COLORS][1], b = LINK_RGB[L % N_COLORS][2];
  int j = L - 1;                                           // 關節 j 帶動 link L（link1 ← joint1）
  if (nearLimit(j))      { r = 255; g = 45;  b = 45;  }    // 快到極限：紅色
  else if (j >= 0 && j == selJoint) { r = 70; g = 220; b = 255; }   // 選取中：亮青色（底座 j = -1 不算）

  // ---- 3. 每個三角形 ----
  for (int f = 0; f < meshNF[L]; f++) {
    const uint16_t* t = &meshF[L][f * 3];
    if (t[0] >= nv || t[1] >= nv || t[2] >= nv) continue;
    PV &a = pv[t[0]], &bb = pv[t[1]], &c = pv[t[2]];

    if (!ghost && a.gok && bb.gok && c.gok)                // 影子先畫（所有東西的最底層）
      view.fillTriangle(a.gx, a.gy, bb.gx, bb.gy, c.gx, c.gy, 0x10A2);

    if (!a.ok || !bb.ok || !c.ok) continue;
    // 🧠 面的法向量 = 兩條邊的外積
    float e1x = bb.X - a.X, e1y = bb.D - a.D, e1z = bb.Z - a.Z;
    float e2x = c.X - a.X,  e2y = c.D - a.D,  e2z = c.Z - a.Z;
    float nx = e1y * e2z - e1z * e2y;
    float ny = e1z * e2x - e1x * e2z;
    float nz = e1x * e2y - e1y * e2x;
    if (FLIP_NORMALS) { nx = -nx; ny = -ny; nz = -nz; }
    float nl = sqrtf(nx * nx + ny * ny + nz * nz);
    float vl = sqrtf(a.X * a.X + a.D * a.D + a.Z * a.Z);
    if (nl < 1e-12f || vl < 1e-6f) continue;
    // 🧠 背面剔除：法向量和「點 → 相機」方向的內積 ≤ 0 → 這面背對你，看不到
    float facing = -(nx * a.X + ny * a.D + nz * a.Z) / (nl * vl);
    bool front = facing > 0;

    if (ghost) {                                           // 目標姿態：青色線框，直接畫在最上層
      if (front) view.drawTriangle(a.x, a.y, bb.x, bb.y, c.x, c.y, 0x0659);
      continue;
    }
    if (!front && renderMode != MODE_WIRE) continue;
    if (nf >= FACE_MAX) return;

    Face& F = faceBuf[nf++];
    F.depth = (a.D + bb.D + c.D) / 3;
    F.x0 = a.x;  F.y0 = a.y;  F.x1 = bb.x; F.y1 = bb.y; F.x2 = c.x; F.y2 = c.y;
    F.r = r; F.g = g; F.b = b;
    if (smooth) { F.l0 = a.lum; F.l1 = bb.lum; F.l2 = c.lum; }
    else if (renderMode == MODE_WIRE) { F.l0 = F.l1 = F.l2 = depthCue(F.depth); }
    else { F.l0 = F.l1 = F.l2 = lightOf(nx / nl, ny / nl, nz / nl); }
  }
}

void drawToolAxes() {                                      // tool0 的紅綠藍三軸（跟 RViz 的 TF 顯示一樣）
  if (nL == 0) return;
  const float* p = linkPose[nL - 1];
  float len = dist * 0.09f;
  float ax[3][3] = {{len, 0, 0}, {0, len, 0}, {0, 0, len}};
  uint16_t col[3] = {TFT_RED, TFT_GREEN, TFT_BLUE};
  int ox, oy, sx, sy; float d;
  if (!project(p, ox, oy, d)) return;
  for (int i = 0; i < 3; i++) {
    float w[3];
    qrot(&p[3], ax[i], w);                                 // 🧠 tool0 的軸 = 把 x/y/z 單位向量用它的四元數轉過去
    w[0] += p[0]; w[1] += p[1]; w[2] += p[2];
    if (project(w, sx, sy, d)) view.drawWideLine(ox, oy, sx, sy, 1.5f, col[i]);
  }
  view.fillCircle(ox, oy, 3, TFT_WHITE);
}

// 畫整個 3D 場景（3D 頁和移動頁共用），回傳畫了幾個三角形
int drawScene() {
  view.fillScreen(TFT_BLACK);
  camSetup();

  reach = 0;                                               // 工作範圍 ≈ 從 link1 到 tool0 每一節長度的總和
  for (int L = 2; L < nL; L++) {
    float dx = linkPose[L][0] - linkPose[L - 1][0];
    float dy = linkPose[L][1] - linkPose[L - 1][1];
    float dz = linkPose[L][2] - linkPose[L - 1][2];
    reach += sqrtf(dx * dx + dy * dy + dz * dz);
  }
  if (reach < 0.1f) reach = 0.5f;

  drawGround();

  // 手臂：每個零件 → 三角形清單（影子在這一步就畫了）
  int nf = 0;
  for (int L = 0; L < nL; L++) processLink(L, linkPose[L], false, nf);

  // 🧠 畫家演算法：由遠到近排序，近的最後畫，自然蓋住遠的
  qsort(faceBuf, nf, sizeof(Face), cmpFace);
  for (int i = 0; i < nf; i++) {
    Face& F = faceBuf[i];
    if (renderMode == MODE_SMOOTH) {
      fillGouraud(F.x0, F.y0, F.l0, F.x1, F.y1, F.l1, F.x2, F.y2, F.l2, F.r, F.g, F.b);
    } else {
      int k = (int)F.l0;
      uint16_t c = view.color565((F.r * k) >> 8, (F.g * k) >> 8, (F.b * k) >> 8);
      if (renderMode == MODE_WIRE) view.drawTriangle(F.x0, F.y0, F.x1, F.y1, F.x2, F.y2, c);
      else                         view.fillTriangle(F.x0, F.y0, F.x1, F.y1, F.x2, F.y2, c);
    }
  }

  // 目標姿態殘影（MoveIt 規劃的終點）：青色線框疊在最上面，再加上黃色路徑
  if (ghostOn()) {
    int dummy = 0;
    for (int L = 1; L < nG; L++) processLink(L, ghostPose[L], true, dummy);   // 底座不會動，不畫
    int px = 0, py = 0; bool have = false;
    for (int i = 0; i < nPath; i++) {
      int sx, sy; float d;
      if (!project(pathPts[i], sx, sy, d)) { have = false; continue; }
      if (have) view.drawLine(px, py, sx, sy, TFT_YELLOW);
      view.fillCircle(sx, sy, 2, TFT_YELLOW);
      px = sx; py = sy; have = true;
    }
  }

  // 沒有網格時：畫骨架
  if (nf == 0) {
    int px = 0, py = 0; bool havePrev = false;
    for (int L = 0; L < nL; L++) {
      int sx, sy; float d;
      if (!project(linkPose[L], sx, sy, d)) { havePrev = false; continue; }
      if (havePrev) view.drawLine(px, py, sx, sy, TFT_LIGHTGREY);
      view.fillCircle(sx, sy, 2, TFT_ORANGE);
      px = sx; py = sy; havePrev = true;
    }
  }
  if (nL > 0) drawToolAxes();
  else {
    view.setFont(&fonts::efontTW_16);
    view.setTextColor(TFT_RED);
    view.drawString("等待電腦連線...", 130, 120);
  }
  return nf;
}

void drawButton(int x, int y, int w, int h, const char* label, uint16_t bg, uint16_t fg = TFT_WHITE) {
  view.fillRect(x + 1, y, w - 2, h, bg);
  view.setFont(&fonts::efontTW_16);
  view.setTextDatum(middle_center);
  view.setTextColor(fg);
  view.drawString(label, x + w / 2, y + h / 2);
  view.setTextDatum(top_left);
}

void draw3DPage() {
  viewCY = 140; sceneBottom = BAR_Y;
  int nf = drawScene();

  int bw = VIEW_W / BAR_N;                                 // 下方按鈕列
  for (int i = 0; i < BAR_N; i++)
    drawButton(i * bw, BAR_Y, bw, BAR_H, barName[i], i == BAR_N - 1 ? 0x01CF : 0x2104);

  String t = String("3D ") + modeName[renderMode];
  if (selJoint >= 0) t = t + "  J" + String(selJoint + 1);
  if (ghostOn())     t = t + "  目標";
  if (nf == 0 && nL > 0) t = t + "（等待網格...）";
  title(t.c_str());
}

void barAction(int i) {
  switch (i) {
    case 0: dist *= 0.8f;  break;                                    // 放大
    case 1: dist *= 1.25f; break;                                    // 縮小
    case 2: yaw = 0;           pitch = 0;      break;                // 前：看 X-Z 平面
    case 3: yaw = M_PI / 2;    pitch = 0;      break;                // 側：看 Y-Z 平面
    case 4: yaw = 0;           pitch = -1.45f; break;                // 上：俯視 X-Y 平面
    case 5: yaw = 0.6f; pitch = -0.35f; autoFit(); break;            // 重置（重新自動對焦）
    case 6: renderMode = (renderMode + 1) % MODE_COUNT; break;       // 切換畫法
  }
  dist = constrain(dist, 0.1f, 20.0f);
  dirty = true;
}

// =====================================================================
//  分頁：移動（MoveIt）— 移動目標點 → 自動規劃 → 確認 → 執行
// =====================================================================
void sendCmd(const char* s) {                              // 指令回傳給橋接程式
  if (!bridgePort) return;
  udp.beginPacket(bridgeIP, bridgePort);
  udp.print(s);
  udp.endPacket();
}

void sendTarget() {
  char b[64];
  snprintf(b, sizeof(b), "T,%.4f,%.4f,%.4f", tgt[0], tgt[1], tgt[2]);
  sendCmd(b);
  planState = PS_PLANNING;                                 // 先顯示「規劃中」，結果等橋接程式回報
}

void resetTarget() {                                       // 目標點回到目前的末端位置
  if (nL == 0) return;
  for (int k = 0; k < 3; k++) tgt[k] = linkPose[nL - 1][k];
  tgtValid = true;
}

String planText() {
  switch (planState) {
    case PS_PLANNING:  return "規劃中...";
    case PS_OK:        return String("可執行 ") + String(planVal, 1) + "s" + (planRelaxed ? "（姿態放寬）" : "");
    case PS_FAIL: {
      int c = (int)planVal;
      if (c == -31)  return "搆不到（沒有 IK 解）";
      if (c == -12)  return "目標會碰撞";
      if (c == -6)   return "規劃逾時";
      if (c == -100) return "手臂動過了，請重新規劃";
      if (c == -200) return "沒看到物體（被手臂擋住？）";
      return String("規劃失敗 ") + String(c);
    }
    case PS_EXEC:      return "執行中...";
    case PS_DONE:      return "完成";
    case PS_EXEC_FAIL: return String("執行失敗 ") + String((int)planVal);
    case PS_NO_MOVEIT: return "MoveIt 沒開（start_all）";
    default:           return "用方向鍵移動黃色目標";
  }
}

void drawTargetMarker() {
  int sx, sy, gx, gy; float d;
  float g[3] = {tgt[0], tgt[1], 0};
  if (project(g, gx, gy, d) && project(tgt, sx, sy, d)) view.drawLine(sx, sy, gx, gy, 0x8400);   // 垂直線到地面，看高度
  if (!project(tgt, sx, sy, d)) return;
  float len = dist * 0.06f;
  float ax[3][3] = {{len, 0, 0}, {0, len, 0}, {0, 0, len}};
  uint16_t col[3] = {TFT_RED, TFT_GREEN, TFT_BLUE};        // 方向鍵的 X / Y / Z 就是這三個方向
  for (int i = 0; i < 3; i++) {
    float w[3] = {tgt[0] + ax[i][0], tgt[1] + ax[i][1], tgt[2] + ax[i][2]};
    int ex, ey;
    if (project(w, ex, ey, d)) view.drawLine(sx, sy, ex, ey, col[i]);
  }
  view.drawCircle(sx, sy, 7, TFT_YELLOW);
  view.drawCircle(sx, sy, 8, TFT_YELLOW);
}

void drawMovePage() {
  if (!tgtValid) resetTarget();
  viewCY = 118; sceneBottom = MOVE_ROW1;
  drawScene();
  if (tgtValid) drawTargetMarker();

  // 目標座標
  view.setFont(&fonts::Font0);
  view.setTextSize(1);
  view.setTextColor(TFT_YELLOW);
  view.setCursor(8, MOVE_ROW1 - 12);
  view.printf("target X%6.0f  Y%6.0f  Z%6.0f mm", tgt[0] * 1000, tgt[1] * 1000, tgt[2] * 1000);

  // 第 1 列：X- X+ Y- Y+ Z- Z+（顏色跟座標軸一樣）
  const uint16_t axisBg[3] = {0x6000, 0x0300, 0x000C};
  int bw = VIEW_W / 6;
  for (int i = 0; i < 6; i++) drawButton(i * bw, MOVE_ROW1, bw, MOVE_BH, jogName[i], axisBg[i / 2]);

  // 第 2 列：步距 / 回末端 / 取消 / 執行（執行中變成停止）
  String st = String("步距 ") + stepName[stepIdx];
  drawButton(0,   MOVE_ROW2, 100, BAR_H, st.c_str(), 0x2104);
  drawButton(100, MOVE_ROW2, 100, BAR_H, "回末端", 0x2104);
  drawButton(200, MOVE_ROW2, 100, BAR_H, "取消", 0x2104);
  if (planState == PS_EXEC)    drawButton(300, MOVE_ROW2, 100, BAR_H, "停止", TFT_RED);
  else if (planState == PS_OK) drawButton(300, MOVE_ROW2, 100, BAR_H, "執行", 0x0480);
  else                         drawButton(300, MOVE_ROW2, 100, BAR_H, "執行", 0x2104, 0x528A);   // 灰：還不能按

  String t = String("移動  ") + planText();
  title(t.c_str());
}

void moveTouch(int x, int y) {                             // x 已經扣掉左邊欄
  if (y >= MOVE_ROW2) {
    int b = constrain(x / 100, 0, 3);
    if (b == 0) stepIdx = (stepIdx + 1) % 3;
    if (b == 1) { resetTarget(); sendCmd("C"); planState = PS_IDLE; }
    if (b == 2) { sendCmd("C"); planState = PS_IDLE; nG = 0; nPath = 0; }
    if (b == 3) {
      if (planState == PS_EXEC)    sendCmd("C");           // 執行中 → 停止
      else if (planState == PS_OK) sendCmd("X");           // 確認過殘影 → 執行
    }
  } else {                                                 // 方向鍵：移動目標點
    int b = constrain(x / (VIEW_W / 6), 0, 5);
    if (!tgtValid) resetTarget();
    tgt[b / 2] += (b % 2 ? 1 : -1) * STEPS[stepIdx];
    sendTarget();
  }
  dirty = true;
}

// =====================================================================
//  分頁 2：相機
// =====================================================================
void drawCamPage() {
  view.fillScreen(TFT_BLACK);
  if (jpgLen) {
    view.drawJpg(jpgBuf, jpgLen, 0, 20, 400, 300);     // 12/26：電腦會把影像放大到剛好 400×300，填滿到底
  } else {
    view.setFont(&fonts::efontTW_16);
    view.setTextColor(TFT_RED);
    view.drawString("等待相機影像...", 130, 150);
  }
  title("相機");
  view.setTextColor(TFT_YELLOW);
  view.drawString(String(camFps) + " fps", 300, 6);
}

// =====================================================================
//  分頁 3：關節（點一下選取，3D 頁會高亮那一節）
// =====================================================================
const int JROW_Y = 36, JROW_H = 46;

void drawJointPage() {
  view.fillScreen(TFT_BLACK);
  title(selJoint >= 0 ? "關節角度（再點一次取消）" : "關節角度（點一下選取）");
  view.setFont(&fonts::Font0);
  view.setTextSize(2);
  const int bx = 135, bw = 250;                            // 長條的左邊、寬度
  for (int i = 0; i < nJ; i++) {
    int y = JROW_Y + i * JROW_H;
    bool sel = (i == selJoint), warn = nearLimit(i);
    if (sel) view.fillRect(0, y + 2, VIEW_W, JROW_H - 4, 0x0926);

    view.setTextColor(warn ? TFT_RED : TFT_WHITE);
    view.setCursor(8, y + 15);
    view.printf("J%d%7.1f", i + 1, joints[i]);

    float lo = -180, hi = 180;                             // 有極限就用極限當長條的兩端
    if (hasLimit && jHi[i] - jLo[i] <= 720 && jHi[i] > jLo[i]) { lo = jLo[i]; hi = jHi[i]; }
    auto toX = [&](float a) { return bx + (int)((constrain(a, lo, hi) - lo) / (hi - lo) * bw); };
    int x0 = toX(0), xv = toX(joints[i]);
    view.drawRect(bx - 1, y + 10, bw + 2, 26, TFT_DARKGREY);
    uint16_t col = warn ? TFT_RED : (sel ? TFT_CYAN : TFT_GREEN);
    view.fillRect(min(x0, xv), y + 11, abs(xv - x0) + 1, 24, col);
    view.drawFastVLine(x0, y + 7, 32, TFT_WHITE);          // 0° 的位置
    if (lo > -180 || hi < 180) {                           // 極限警戒區
      int wl = toX(lo + LIMIT_WARN_DEG), wh = toX(hi - LIMIT_WARN_DEG);
      view.drawFastVLine(wl, y + 10, 26, TFT_RED);
      view.drawFastVLine(wh, y + 10, 26, TFT_RED);
    }
  }
  view.setTextSize(1);
}

// =====================================================================
//  分頁 4：末端
// =====================================================================
void drawToolPage() {
  view.fillScreen(TFT_BLACK);
  title("末端位置（相對 world）");
  if (!hasEE) {
    view.setTextColor(TFT_RED);
    view.drawString("等待 tool0 資料...", 120, 150);
    return;
  }
  const char* lab[6]  = {"X", "Y", "Z", "Roll", "Pitch", "Yaw"};
  const char* unit[6] = {"mm", "mm", "mm", "deg", "deg", "deg"};
  view.setFont(&fonts::Font0);
  for (int i = 0; i < 6; i++) {
    int x = 12 + (i / 3) * 200, y = 45 + (i % 3) * 88;
    view.setTextSize(2); view.setTextColor(TFT_LIGHTGREY);
    view.setCursor(x, y); view.print(lab[i]);
    view.setTextSize(3); view.setTextColor(i < 3 ? TFT_GREEN : TFT_YELLOW);
    view.setCursor(x, y + 24); view.printf("%.1f", ee[i]);
    view.setTextSize(2); view.setTextColor(TFT_DARKGREY);
    view.print(" "); view.print(unit[i]);
  }
  view.setTextSize(1);
}



// =====================================================================
//  分頁：任務（v7）—— 大按鈕，一樣「先規劃 → 看青色殘影 → 按執行才動」
// =====================================================================
const int TASK_ROW1 = 204, TASK_ROW2 = 260, TASK_BH1 = 52, TASK_BH2 = 56;

void drawTaskPage() {
  viewCY = 100; sceneBottom = TASK_ROW1;
  drawScene();                                             // 上半部：3D + 目標殘影
  drawButton(0,   TASK_ROW1, 133, TASK_BH1, "回原點",   0x2104);
  drawButton(133, TASK_ROW1, 134, TASK_BH1, "夾爪朝下", 0x2104);
  drawButton(267, TASK_ROW1, 133, TASK_BH1, "辨識+走過去", 0x02B5);
  drawButton(0,   TASK_ROW2, 133, TASK_BH2, "停止", TFT_RED);
  if (planState == PS_OK)        drawButton(133, TASK_ROW2, 267, TASK_BH2, "執行（看過殘影再按）", 0x0480);
  else if (planState == PS_EXEC) drawButton(133, TASK_ROW2, 267, TASK_BH2, "執行中...", 0x2104, TFT_YELLOW);
  else                           drawButton(133, TASK_ROW2, 267, TASK_BH2, "執行", 0x2104, 0x528A);
  String t = String("任務  ") + planText();
  title(t.c_str());
}

void taskTouch(int x, int y) {                             // x 已經扣掉左邊欄
  if (y >= TASK_ROW2) {
    if (x < 133) { sendCmd("C"); planState = PS_IDLE; nG = 0; nPath = 0; }        // 停止 / 取消
    else if (planState == PS_OK) sendCmd("X");                                   // 執行
  } else if (y >= TASK_ROW1) {
    int b = constrain(x / 133, 0, 2);
    const char* k[3] = {"K,home", "K,ready", "K,goto"};
    sendCmd(k[b]);
    planState = PS_PLANNING;
  }
  dirty = true;
}

// =====================================================================
//  分頁：示教（v7）—— 記錄現在的姿勢 → 存好幾點 → 播放（依序走一遍）
//  點存在電腦上（~/pendant/teach_points.json），重開還在
// =====================================================================
void drawTeachPoints() {
  int px = 0, py = 0; bool have = false;
  for (int i = 0; i < teachN; i++) {
    int sx, sy; float d;
    if (!project(teachPts[i], sx, sy, d)) { have = false; continue; }
    if (have) view.drawLine(px, py, sx, sy, 0xF81F);       // 洋紅色：點跟點連線
    bool cur = playN > 0 && i == playI - 1;
    view.fillCircle(sx, sy, cur ? 7 : 5, cur ? TFT_YELLOW : 0xF81F);
    view.setFont(&fonts::Font0); view.setTextSize(1);
    view.setTextColor(TFT_WHITE);
    view.setCursor(sx + 7, sy - 4); view.print(i + 1);
    px = sx; py = sy; have = true;
  }
}

void drawTeachPage() {
  viewCY = 100; sceneBottom = TASK_ROW1;
  drawScene();
  drawTeachPoints();
  drawButton(0,   TASK_ROW1, 133, TASK_BH1, "記錄這點", 0x02B5);
  drawButton(133, TASK_ROW1, 134, TASK_BH1, "刪最後一點", 0x2104);
  drawButton(267, TASK_ROW1, 133, TASK_BH1, "全部清空", 0x2104);
  drawButton(0,   TASK_ROW2, 133, TASK_BH2, "停止", TFT_RED);
  if (playN > 0)        drawButton(133, TASK_ROW2, 267, TASK_BH2, (String("播放中 ") + playI + "/" + playN).c_str(), 0x2104, TFT_YELLOW);
  else if (teachN > 0)  drawButton(133, TASK_ROW2, 267, TASK_BH2, (String("播放 ") + teachN + " 點").c_str(), 0x0480);
  else                  drawButton(133, TASK_ROW2, 267, TASK_BH2, "播放（先記錄）", 0x2104, 0x528A);
  String t = String("示教 ") + teachN + " 點  " + (playN > 0 ? String("") : planText());
  title(t.c_str());
}

void teachTouch(int x, int y) {
  if (y >= TASK_ROW2) {
    if (x < 133) { sendCmd("C"); planState = PS_IDLE; playN = 0; }
    else if (teachN > 0 && playN == 0) { sendCmd("R,play"); planState = PS_PLANNING; }
  } else if (y >= TASK_ROW1) {
    int b = constrain(x / 133, 0, 2);
    const char* k[3] = {"R,add", "R,del", "R,clear"};
    sendCmd(k[b]);
  }
  dirty = true;
}

// =====================================================================
//  分頁：儀表（v7）—— 關節 + 末端 + 系統 合併成一頁
//  上：6 個關節（角度 + 長條，接近極限變紅，點一下選取 → 3D 頁高亮）
//  下：tool0 位置／姿態、連線燈號
// =====================================================================
const int DROW_Y = 30, DROW_H = 32;

void dot(int x, int y, bool ok) { view.fillCircle(x, y, 5, ok ? TFT_GREEN : TFT_RED); }

void drawDashPage() {
  view.fillScreen(TFT_BLACK);
  title((String("儀表 ") + FW_VERSION + (selJoint >= 0 ? "（再點一次取消選取）" : "")).c_str());
  view.setFont(&fonts::Font0);
  view.setTextSize(2);
  const int bx = 140, bw = 250;
  if (nJ == 0) {
    view.setFont(&fonts::efontTW_16); view.setTextColor(TFT_RED);
    view.drawString("等待電腦連線...", 130, 100);
  }
  for (int i = 0; i < nJ; i++) {
    int y = DROW_Y + i * DROW_H;
    bool sel = (i == selJoint), warn = nearLimit(i);
    if (sel) view.fillRect(0, y, VIEW_W, DROW_H - 2, 0x0926);
    view.setTextColor(warn ? TFT_RED : TFT_WHITE);
    view.setCursor(6, y + 8);
    view.printf("J%d%7.1f", i + 1, joints[i]);
    float lo = -180, hi = 180;
    if (hasLimit && jHi[i] - jLo[i] <= 720 && jHi[i] > jLo[i]) { lo = jLo[i]; hi = jHi[i]; }
    auto toX = [&](float a) { return bx + (int)((constrain(a, lo, hi) - lo) / (hi - lo) * bw); };
    int x0 = toX(0), xv = toX(joints[i]);
    view.drawRect(bx - 1, y + 5, bw + 2, 20, TFT_DARKGREY);
    view.fillRect(min(x0, xv), y + 6, abs(xv - x0) + 1, 18, warn ? TFT_RED : (sel ? TFT_CYAN : TFT_GREEN));
    view.drawFastVLine(x0, y + 2, 26, TFT_WHITE);
  }
  int y = DROW_Y + 6 * DROW_H + 4;                         // 下半部
  view.drawFastHLine(0, y - 3, VIEW_W, TFT_DARKGREY);
  view.setTextSize(2);
  view.setTextColor(TFT_GREEN);
  view.setCursor(6, y + 2);
  if (hasEE) view.printf("XYZ %5.0f %5.0f %5.0f mm", ee[0], ee[1], ee[2]);
  else       view.print("XYZ  --");
  view.setTextColor(TFT_YELLOW);
  view.setCursor(6, y + 22);
  if (hasEE) view.printf("RPY %5.0f %5.0f %5.0f deg", ee[3], ee[4], ee[5]);
  else       view.print("RPY  --");

  bool online = millis() - lastPkt < 1000, tcpOk = bulk && bulk.connected();
  view.setFont(&fonts::efontTW_16); view.setTextSize(1);
  int sy = y + 46;
  dot(12, sy + 8, online);  view.setTextColor(TFT_LIGHTGREY); view.drawString("ROS", 22, sy);
  dot(72, sy + 8, tcpOk);   view.drawString("網格/影像", 82, sy);
  dot(172, sy + 8, camFps > 0); view.drawString(String("相機 ") + camFps + " fps", 182, sy);
  view.setTextColor(TFT_DARKGREY);
  view.drawString(WiFi.localIP().toString(), 290, sy);
  view.setTextSize(1);
}

// 還沒做的頁面：先告訴自己這頁要做什麼
void drawTodoPage(const char* name, const char* l1, const char* l2, const char* l3) {
  view.fillScreen(TFT_BLACK);
  title(name);
  view.setFont(&fonts::efontTW_16);
  view.setTextColor(TFT_LIGHTGREY);
  view.drawString(l1, 12, 60);
  view.drawString(l2, 12, 90);
  view.drawString(l3, 12, 120);
  view.setTextColor(TFT_DARKGREY);
  view.drawString("（下一版韌體）", 12, 170);
}

// =====================================================================
//  分頁 5：系統
// =====================================================================
void drawSysPage() {
  view.fillScreen(TFT_BLACK);
  title("系統狀態");
  bool online = millis() - lastPkt < 1000;
  bool tcpOk  = bulk && bulk.connected();
  int y = 34;
  auto line = [&](const char* k, String v, uint16_t c) {
    view.setTextColor(TFT_LIGHTGREY); view.drawString(k, 12, y);
    view.setTextColor(c);             view.drawString(v, 170, y);
    y += 28;
  };
  line("電腦（橋接）",  bridgePort ? bridgeIP.toString() : "等待電腦來找...", bridgePort ? TFT_GREEN : TFT_YELLOW);
  line("ROS 2 資料",   online ? "有收到" : "沒有資料", online ? TFT_GREEN : TFT_RED);
  line("UDP 封包/秒",  String(pktRate), TFT_WHITE);
  line("網格/影像 TCP", tcpOk ? "已連線" : "未連線", tcpOk ? TFT_GREEN : TFT_RED);
  line("三角形數",     String(totalTris()) + "（" + String(nL) + " 個 link）", TFT_WHITE);
  line("關節極限",     hasLimit ? "已收到" : "還沒收到", hasLimit ? TFT_GREEN : TFT_YELLOW);
  line("相機 fps",     String(camFps), TFT_WHITE);
  line("本機 IP",      WiFi.localIP().toString(), TFT_YELLOW);
  line("Wi-Fi 訊號",   String(WiFi.RSSI()) + " dBm", TFT_WHITE);
  line("可用 PSRAM",   String(ESP.getFreePsram() / 1024) + " KB", TFT_WHITE);
}

// =====================================================================
//  分頁：辨識（v7）—— 電腦畫好框的 Gazebo 相機畫面 + 物體座標 + 走過去
//  走過去跟任務頁一樣：先規劃 → 按「執行」才動（想看殘影就切到任務頁）
// =====================================================================
void drawDetectPage() {
  view.fillScreen(TFT_BLACK);
  if (jpgLen) view.drawJpg(jpgBuf, jpgLen, 0, DET_IMG_Y, 320, 240);
  else {
    view.setFont(&fonts::efontTW_16); view.setTextColor(TFT_RED);
    view.drawString("等待辨識影像...", 90, 130);
  }
  if (detOk) {                                             // 選中的那個：黃色粗框
    int* b = detBox[detSel];
    for (int k = 0; k < 3; k++)
      view.drawRect(b[0] - 2 - k, DET_IMG_Y + b[1] - 2 - k, b[2] + 4 + 2 * k, b[3] + 4 + 2 * k, TFT_YELLOW);
  }
  view.setFont(&fonts::efontTW_16);                        // 右邊欄
  view.setTextDatum(top_left);
  int x = 326;
  view.setTextColor(detN ? TFT_GREEN : TFT_RED);
  view.drawString(String("看到 ") + detN + " 個", x, 30);
  if (detOk) {
    const char* ax[3] = {"x", "y", "z"};
    view.setTextColor(TFT_YELLOW);
    view.drawString(String("選第 ") + (detSel + 1) + " 個", x, 54);
    for (int k = 0; k < 3; k++) {
      view.setTextColor(TFT_LIGHTGREY); view.drawString(ax[k], x, 84 + k * 44);
      view.setTextColor(TFT_WHITE);     view.drawString(String(detXYZ[detSel][k] / 10, 1), x + 14, 84 + k * 44);
      view.setTextColor(TFT_DARKGREY);  view.drawString("cm", x + 14, 102 + k * 44);
    }
  } else if (detN) {
    view.setTextColor(TFT_YELLOW);
    view.drawString("點畫面", x, 60);
    view.drawString("選一個", x, 80);
  } else {
    view.setTextColor(TFT_DARKGREY);
    const char* why[2][3] = {{"辨識程", "式還沒", "開好"}, {"畫面上", "沒有紅", "色方塊"}};
    for (int k = 0; k < 3; k++) view.drawString(why[detWhy == 2 ? 1 : 0][k], x, 60 + k * 20);
  }
  drawButton(0,   DET_ROW, 133, DET_BH, "停止", TFT_RED);
  drawButton(133, DET_ROW, 134, DET_BH, "走過去", detOk ? 0x02B5 : 0x2104, detOk ? TFT_WHITE : 0x528A);
  if (planState == PS_OK)        drawButton(267, DET_ROW, 133, DET_BH, "執行", 0x0480);
  else if (planState == PS_EXEC) drawButton(267, DET_ROW, 133, DET_BH, "執行中", 0x2104, TFT_YELLOW);
  else                           drawButton(267, DET_ROW, 133, DET_BH, "執行", 0x2104, 0x528A);
  String t = String("辨識  ") + planText();
  title(t.c_str());
}

void selectAt(int px, int py) {                            // 點影像：選框框裡、或中心最近的那個
  int best = -1; long bestD = 45L * 45L;                   // 離中心 45 像素以內才算
  for (int i = 0; i < detN; i++) {
    int* b = detBox[i];
    if (px >= b[0] - 8 && px <= b[0] + b[2] + 8 && py >= b[1] - 8 && py <= b[1] + b[3] + 8) { best = i; break; }
    long dx = px - (b[0] + b[2] / 2), dy = py - (b[1] + b[3] / 2);
    if (dx * dx + dy * dy < bestD) { bestD = dx * dx + dy * dy; best = i; }
  }
  if (best >= 0) {
    detSel = best; detOk = true;
    selXY[0] = detXYZ[best][0]; selXY[1] = detXYZ[best][1];
    planState = PS_IDLE;                                   // 換目標：舊的規劃不算了
  }
}

void detectTouch(int x, int y) {                           // x 已經扣掉左邊欄
  if (y < DET_ROW) {
    if (x < 320 && y >= DET_IMG_Y && y < DET_IMG_Y + 240) selectAt(x, y - DET_IMG_Y);
    dirty = true;
    return;
  }
  if (x < 133)      { sendCmd("C"); planState = PS_IDLE; nG = 0; nPath = 0; }   // 停止 / 取消
  else if (x < 267) {
    if (detOk) {
      char b[48];
      snprintf(b, sizeof(b), "K,goto,%.0f,%.0f", selXY[0], selXY[1]);         // 告訴電腦選的是哪一個
      sendCmd(b); planState = PS_PLANNING;
    }
  }
  else if (planState == PS_OK) sendCmd("X");                                     // 規劃好了才能執行
  dirty = true;
}

// =====================================================================
//  分頁：控制（12/26）—— 電腦「r005 控制台」的按鈕搬過來
//  示教器只送按鈕名稱，真正的指令在電腦的 tools/launcher.py（PENDANT_ACTIONS）
//  控制台視窗要開著才有用；Gazebo 還沒開也能按（所以可以從這裡開機）
// =====================================================================
IPAddress hubIP;                           // 控制台的位址（它每秒廣播一次「U」）
uint16_t  hubPort = 0;
uint32_t  hubT = 0;                        // 上次收到控制台的時間
bool      hubSim = false;                  // Gazebo + MoveIt 有沒有在跑
char      hubMsg[96] = "";                 // 控制台回的話
uint32_t  cleanT = 0;                      // 「清理」要按兩次，記第一次的時間

struct CtrlBtn { const char* label; const char* action; uint16_t color; };
const CtrlBtn CTRL[12] = {
  {"開 Gazebo", "start_all", 0x0480}, {"清理(關全部)", "clean",     0x8000}, {"停止手臂", "",           0xF800},
  {"放 1 個",   "box1",      0x02B5}, {"放 3 個",      "box3",      0x02B5}, {"再多 1 個", "boxadd",   0x02B5},
  {"清掉方塊",  "box0",      0x2104}, {"夾爪打開",     "grip_open", 0x01CF}, {"夾爪合起", "grip_close", 0x01CF},
  {"開辨識",    "locate",    0x2104}, {"電腦看手腕",   "view_wrist",0x2104}, {"電腦看辨識", "view_det", 0x2104},
};
const int CTRL_Y = 30, CTRL_H = 62, CTRL_W = 133;

bool hubOnline() { return hubPort && millis() - hubT < 5000; }

void handleHub(char* buf) {                                // U,模擬有沒有在跑(0/1),文字（沒有新的話就是空的）
  hubT = millis();
  hubSim = buf[2] == '1';
  char* msg = strchr(buf + 2, ',');
  if (msg && msg[1]) { strncpy(hubMsg, msg + 1, sizeof(hubMsg) - 1); hubMsg[sizeof(hubMsg) - 1] = 0; }
  if (page == PG_CTRL) dirty = true;
}

void drawCtrlPage() {
  view.fillScreen(TFT_BLACK);
  bool on = hubOnline(), arm = millis() - cleanT < 3000 && cleanT;
  for (int i = 0; i < 12; i++) {
    bool stop = i == 2;                                    // 停止手臂走橋接，不用控制台
    const char* label = (i == 1 && arm) ? "再按一次" : CTRL[i].label;
    drawButton((i % 3) * CTRL_W, CTRL_Y + (i / 3) * CTRL_H, CTRL_W, CTRL_H - 4, label,
               (on || stop) ? CTRL[i].color : 0x2104, (on || stop) ? TFT_WHITE : 0x528A);
  }
  view.setFont(&fonts::efontTW_16);
  view.setTextDatum(top_left);
  view.setTextColor(on ? TFT_YELLOW : TFT_RED);
  view.drawString(on ? hubMsg : "請在電腦開「r005 控制台」", 8, 290);
  title(!on ? "控制  控制台沒開" : hubSim ? "控制  模擬在跑" : "控制  模擬沒開");
}

void ctrlTouch(int x, int y) {
  int row = (y - CTRL_Y) / CTRL_H, i = row * 3 + constrain(x / CTRL_W, 0, 2);
  if (y < CTRL_Y || row > 3) return;
  dirty = true;
  if (i == 2) { sendCmd("C"); planState = PS_IDLE; playN = 0; nG = 0; nPath = 0; return; }
  if (!hubOnline()) return;
  if (i == 1 && !(cleanT && millis() - cleanT < 3000)) { cleanT = millis(); return; }   // 清理會關掉全部：3 秒內按第二次才算
  cleanT = 0;
  char b[40];
  snprintf(b, sizeof(b), "B,%lu,%s", (unsigned long)millis(), CTRL[i].action);
  for (int k = 0; k < 3; k++) {                            // UDP 會掉 → 送三次，電腦看編號只做一次
    udp.beginPacket(hubIP, hubPort); udp.print(b); udp.endPacket();
    delay(5);
  }
  snprintf(hubMsg, sizeof(hubMsg), "送出：%s", CTRL[i].label);
}

void sendPage() {                                          // 告訴電腦我在哪一頁（辨識頁才送畫框影像）
  sendCmd(page == PG_DETECT ? "A,detect" : "A,other");
}

void render() {
  switch (page) {
    case PG_3D:    draw3DPage();    break;
    case PG_MOVE:  drawMovePage();  break;
    case PG_DASH:  drawDashPage();  break;
    case PG_TASK:  drawTaskPage();  break;
    case PG_TEACH: drawTeachPage(); break;
    case PG_DETECT:drawDetectPage(); break;
    case PG_CTRL:  drawCtrlPage();   break;
    case PG_CAM:   drawCamPage();   break;
    case PG_JOINT: drawJointPage(); break;
    case PG_TOOL:  drawToolPage();  break;
    default:       drawSysPage();   break;
  }
  view.pushSprite(SIDE_W, 0);
}

// =====================================================================
//  接收：UDP 小封包（J 關節、Q 位姿、E 末端、L 極限、G 目標姿態、W 路徑、S 規劃狀態、D 尋找）
// =====================================================================
void handlePacket(char* buf) {
  char type = buf[0];
  if (buf[1] != ',') return;
  static float v[96]; int n = 0;
  char* tok = strtok(buf + 2, ",");
  while (tok && n < 96) { v[n++] = atof(tok); tok = strtok(NULL, ","); }

  if (type == 'D') {                                       // 🧠 電腦在找示教器 → 回「我在這 + 我有幾個三角形」
    char b[24];                                            //    三角形 = 0 代表剛開機沒模型，電腦會自動重傳
    snprintf(b, sizeof(b), "H,%d", totalTris());
    sendCmd(b);
  } else if (type == 'J') {
    nJ = min(n, 6);
    for (int i = 0; i < nJ; i++) joints[i] = v[i];
  } else if (type == 'Q') {
    nL = min(n / 7, MAX_LINKS);
    for (int i = 0; i < nL; i++) for (int k = 0; k < 7; k++) linkPose[i][k] = v[i * 7 + k];
    if (!fitted && nL > 0) { autoFit(); fitted = true; }
  } else if (type == 'G') {
    nG = min(n / 7, MAX_LINKS);                            // 「G,0」→ nG = 0：清掉殘影
    for (int i = 0; i < nG; i++) for (int k = 0; k < 7; k++) ghostPose[i][k] = v[i * 7 + k];
    ghostT = millis();
  } else if (type == 'L') {
    int m = min(n / 2, 6);
    for (int i = 0; i < m; i++) { jLo[i] = v[i * 2]; jHi[i] = v[i * 2 + 1]; }
    hasLimit = m > 0;
  } else if (type == 'E' && n >= 6) {
    for (int i = 0; i < 6; i++) ee[i] = v[i];
    hasEE = true;
  } else if (type == 'S' && n >= 1) {                     // 規劃狀態
    planState = (int)v[0];
    planVal = n > 1 ? v[1] : 0;
    planRelaxed = n > 2 && v[2] > 0.5f;
    if (planState == PS_DONE) resetTarget();               // 到了 → 目標點跟著末端
  } else if (type == 'P' && n >= 1) {                     // 示教點（tool0 位置）
    teachN = constrain((int)v[0], 0, TEACH_MAX);
    for (int i = 0; i < teachN && 1 + i * 3 + 2 < n; i++)
      for (int k = 0; k < 3; k++) teachPts[i][k] = v[1 + i * 3 + k];
  } else if (type == 'V' && n >= 2) {                     // 播放進度
    playI = (int)v[0]; playN = (int)v[1];
  } else if (type == 'O' && n >= 1) {                     // 辨識結果：O,個數,每個 x y z（mm）u v w h（像素）
    detN = constrain((int)v[0], 0, DET_MAX);
    if (n < 1 + detN * 7) detN = (n - 1) / 7;
    for (int i = 0; i < detN; i++) {
      for (int k = 0; k < 3; k++) detXYZ[i][k] = v[1 + i * 7 + k];
      for (int k = 0; k < 4; k++) detBox[i][k] = (int)v[1 + i * 7 + 3 + k];
    }
    // 選過的那個：用 x, y 找回來（順序可能變），離 3 cm 以內才算同一個
    detOk = false;
    if (detSel >= 0) {
      int best = -1; float bd = 30;
      for (int i = 0; i < detN; i++) {
        float d = hypotf(detXYZ[i][0] - selXY[0], detXYZ[i][1] - selXY[1]);
        if (d < bd) { bd = d; best = i; }
      }
      if (best >= 0) { detSel = best; detOk = true; selXY[0] = detXYZ[best][0]; selXY[1] = detXYZ[best][1]; }
    }
    if (!detOk && detN == 1) {                             // 只有一個 → 直接選它
      detSel = 0; detOk = true; selXY[0] = detXYZ[0][0]; selXY[1] = detXYZ[0][1];
    }
  } else if (type == 'N' && n >= 1) {                     // 辨識沒看到的原因
    detWhy = (int)v[0];
  } else if (type == 'W') {                               // 規劃路徑；「W,0」→ 清掉
    nPath = min(n / 3, 32);
    for (int i = 0; i < nPath; i++) for (int k = 0; k < 3; k++) pathPts[i][k] = v[i * 3 + k];
  }
  lastPkt = millis(); pktCount++; newData = true;
}

// =====================================================================
//  接收：TCP 大資料（T 三角網格、I 影像）
//  格式：[種類 1 byte][長度 4 bytes][內容]
// =====================================================================
uint8_t hdr[5]; int hdrGot = 0;
uint32_t bodyLen = 0, bodyGot = 0; bool inBody = false;

void handleBulk(char type, uint8_t* d, uint32_t len) {
  if (type == 'I') {                                   // 相機影像（JPEG）
    memcpy(jpgBuf, d, len); jpgLen = len;
    newJpg = true; camCount++;
  } else if (type == 'T' && len >= 5) {               // 網格：[link][頂點數 u16][面數 u16][頂點 xyz nxnynz...][面 abc...]
    int L = d[0];
    if (L >= MAX_LINKS) return;
    uint16_t nv, nf;
    memcpy(&nv, d + 1, 2);
    memcpy(&nf, d + 3, 2);
    if (len < 5u + nv * 24u + nf * 6u) return;
    if (meshV[L]) free(meshV[L]);
    if (meshF[L]) free(meshF[L]);
    meshV[L] = (float*)ps_malloc(nv * 24);
    meshF[L] = (uint16_t*)ps_malloc(nf * 6);
    if (!meshV[L] || !meshF[L]) { meshNV[L] = meshNF[L] = 0; return; }
    memcpy(meshV[L], d + 5, nv * 24);
    memcpy(meshF[L], d + 5 + nv * 24, nf * 6);
    meshNV[L] = nv; meshNF[L] = nf;
    dirty = true;
  }
}

void pollBulk() {
  if (!bulk || !bulk.connected()) {
    WiFiClient c = bulkServer.accept();
    if (c) { bulk = c; bulk.setNoDelay(true); hdrGot = 0; inBody = false; }
    return;
  }
  WiFiClient c = bulkServer.accept();                  // 電腦重新連線（例如剛重開）→ 換成新的連線
  if (c) { bulk.stop(); bulk = c; bulk.setNoDelay(true); hdrGot = 0; inBody = false; }
  int budget = 20000;                                  // 每圈最多讀 20 KB，畫面才不會卡住
  while (budget > 0 && bulk.available() > 0) {
    if (!inBody) {
      hdr[hdrGot++] = bulk.read(); budget--;
      if (hdrGot == 5) {
        memcpy(&bodyLen, hdr + 1, 4);
        hdrGot = 0; bodyGot = 0;
        if (bodyLen == 0 || bodyLen > RX_MAX) { bulk.stop(); return; }
        inBody = true;
      }
    } else {
      int want = min((int)(bodyLen - bodyGot), budget);
      int n = bulk.read(rxBuf + bodyGot, want);
      if (n <= 0) break;
      bodyGot += n; budget -= n;
      if (bodyGot == bodyLen) { handleBulk((char)hdr[0], rxBuf, bodyLen); inBody = false; }
    }
  }
}

// =====================================================================
//  觸控：左邊換頁；3D 頁拖曳轉視角、下方按鈕；關節頁點選關節
// =====================================================================
void handleTouch() {
  static bool down = false, dragging = false;
  static int miss = 0;
  static int32_t lx, ly;
  int32_t x, y;
  bool t = tft.getTouch(&x, &y);
  if (!t) {                                            // 電阻式觸控偶爾會漏讀，連續 4 次沒讀到才算放開
    if (++miss > 3) { down = false; dragging = false; }
    return;
  }
  miss = 0;

  if (!down) {                                         // 剛按下去
    down = true; lx = x; ly = y;
    if (x < SIDE_W) {
      int p = constrain(y / (VIEW_H / PAGES), 0, PAGES - 1);
      if (p != page) { page = p; drawSidebar(); dirty = true; jpgLen = 0; sendPage(); }   // 換頁：舊影像不要留著
    } else if (page == PG_3D) {
      if (y >= BAR_Y) barAction(constrain((x - SIDE_W) / (VIEW_W / BAR_N), 0, BAR_N - 1));
      else dragging = true;
    } else if (page == PG_MOVE) {
      if (y >= MOVE_ROW1) moveTouch(x - SIDE_W, y);
      else dragging = true;
    } else if (page == PG_JOINT) {
      int row = (y - JROW_Y) / JROW_H;
      if (y >= JROW_Y && row < nJ) { selJoint = (selJoint == row) ? -1 : row; dirty = true; }
    } else if (page == PG_TASK) {
      if (y >= TASK_ROW1) taskTouch(x - SIDE_W, y);
      else dragging = true;                          // 上半部拖曳 = 轉 3D 視角
    } else if (page == PG_TEACH) {
      if (y >= TASK_ROW1) teachTouch(x - SIDE_W, y);
      else dragging = true;
    } else if (page == PG_DETECT) {
      detectTouch(x - SIDE_W, y);
    } else if (page == PG_CTRL) {
      ctrlTouch(x - SIDE_W, y);
    } else if (page == PG_DASH) {                     // 儀表：點關節那一列 → 選取
      int row = (y - DROW_Y) / DROW_H;
      if (y >= DROW_Y && row < nJ && row < 6) { selJoint = (selJoint == row) ? -1 : row; dirty = true; }
    }
    return;
  }

  if (dragging) {                                      // 拖曳中 → 轉視角
    int dx = x - lx, dy = y - ly;
    if (abs(dx) < 60 && abs(dy) < 60) {                // 跳太遠的是雜訊，丟掉
      yaw   -= dx * 0.012f;
      pitch -= dy * 0.012f;
      pitch = constrain(pitch, -1.5f, 1.5f);
      dirty = true;
    }
    lx = x; ly = y;
  }
}

// =====================================================================
void setup() {
  Serial.begin(115200);
  tft.init();
  tft.setRotation(1);
  tft.setTouchCalibrate(touchCal);
  tft.fillScreen(TFT_BLACK);
  tft.setFont(&fonts::efontTW_16);
  tft.drawString("連線 Wi-Fi 中...", 160, 150);

  view.setPsram(true);
  view.setColorDepth(16);
  view.createSprite(VIEW_W, VIEW_H);
  rxBuf   = (uint8_t*)ps_malloc(RX_MAX);
  jpgBuf  = (uint8_t*)ps_malloc(RX_MAX);
  pv      = (PV*)ps_malloc(PV_MAX * sizeof(PV));
  faceBuf = (Face*)ps_malloc(FACE_MAX * sizeof(Face));

  WiFi.begin(SSID, PASS);
  while (WiFi.status() != WL_CONNECTED) delay(300);
  WiFi.setSleep(false);                                // 關省電，避免螢幕閃
  WiFi.setTxPower(WIFI_POWER_8_5dBm);
  WiFi.setAutoReconnect(true);                         // Wi-Fi 斷了自己接回去
  udp.begin(5005);
  bulkServer.begin();
  Serial.println(WiFi.localIP());

  tft.fillScreen(TFT_BLACK);
  drawSidebar();
}

void loop() {
  // 1. 收 UDP（把排隊中的封包一次讀完）
  static char buf[1500];
  while (udp.parsePacket() > 0) {
    IPAddress fromIP = udp.remoteIP();
    uint16_t  fromPort = udp.remotePort();
    int n = udp.read(buf, sizeof(buf) - 1);
    if (n <= 0) break;
    buf[n] = 0;
    if (buf[0] == 'U' && buf[1] == ',') {              // 控制台來的（跟橋接是兩支不同的程式，位址要分開記）
      hubIP = fromIP; hubPort = fromPort;
      handleHub(buf);
      continue;
    }
    bridgeIP = fromIP; bridgePort = fromPort;          // 記住橋接程式的位址，指令要回傳給它
    handlePacket(buf);
  }

  // 2. 收 TCP（網格、影像）
  pollBulk();

  // 3. 每秒更新一次統計，順便刷新連線燈號
  if (millis() - rateT >= 1000) {
    pktRate = pktCount; pktCount = 0;
    camFps  = camCount; camCount = 0;
    rateT = millis();
    dirty = true;
    sendPage();                                        // 每秒報一次在哪頁（UDP 可能掉、電腦可能重開）
  }

  // 4. 觸控
  handleTouch();

  // 5. 重畫（最多每秒 15 次）
  static uint32_t lastDraw = 0;
  bool camLike = page == PG_CAM || page == PG_DETECT;  // 有 JPEG 的頁：等新影像才重畫（解 JPEG 很花時間）
  bool want = dirty || (newData && !camLike) || (newJpg && camLike);
  if (want && millis() - lastDraw > 66) {
    render();
    dirty = false; newData = false;
    if (camLike) newJpg = false;
    lastDraw = millis();
  }
}
