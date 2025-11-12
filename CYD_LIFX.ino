#include <Arduino.h>
#include <math.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <LovyanGFX.hpp>

// --==|| USER WIFI ||==--
const char* WIFI_SSID = "wifi";
const char* WIFI_PASS = "presharedkey";

// --==|| LIFX (LAN) ||==--
static const uint16_t LIFX_PORT = 56700;
static WiFiUDP udp;
static uint8_t lifx_seq = 1;

static IPAddress lanBroadcast() {
  IPAddress ip   = WiFi.localIP();
  IPAddress mask = WiFi.subnetMask();
  IPAddress bcast(
    (ip[0] & mask[0]) | (~mask[0]),
    (ip[1] & mask[1]) | (~mask[1]),
    (ip[2] & mask[2]) | (~mask[2]),
    (ip[3] & mask[3]) | (~mask[3])
  );
  return bcast;
}

static void lifx_begin_packet(IPAddress dest, uint16_t pkt_type, uint16_t payload_len, uint8_t seq) {
  const uint16_t size = 36 + payload_len;
  uint8_t hdr[36] = {0};

  // Frame
  hdr[0] = size & 0xFF; hdr[1] = (size >> 8) & 0xFF;
  uint16_t proto_field = 0x400 | (1 << 12) | (1 << 13);  // protocol=0x400, addressable=1, tagged=1
  hdr[2] = proto_field & 0xFF; hdr[3] = (proto_field >> 8) & 0xFF;
  hdr[4] = 0x02;                 // source (non-zero)

  // Frame address (broadcast implied because tagged=1)
  hdr[22] = 0x00;
  hdr[23] = seq;

  // Protocol header
  hdr[32] = pkt_type & 0xFF;
  hdr[33] = (pkt_type >> 8) & 0xFF;

  udp.beginPacket(dest, LIFX_PORT);
  udp.write(hdr, sizeof(hdr));
}
static void lifx_end_packet() { udp.endPacket(); lifx_seq++; }

static inline uint16_t pct_to_u16(float pct01) {
  if (pct01 < 0) pct01 = 0; if (pct01 > 1) pct01 = 1;
  return (uint16_t)lroundf(65535.0f * pct01);
}

static void lifx_set_power(bool on, uint32_t duration_ms = 120) {
  const uint16_t pkt_type = 117;      // SetLightPower
  const uint16_t level    = on ? 65535 : 0;
  uint8_t p[6];
  p[0] = level & 0xFF; p[1] = level >> 8;
  p[2] = (uint8_t)(duration_ms & 0xFF);
  p[3] = (uint8_t)((duration_ms >> 8) & 0xFF);
  p[4] = (uint8_t)((duration_ms >> 16) & 0xFF);
  p[5] = (uint8_t)((duration_ms >> 24) & 0xFF);

  IPAddress bcast = lanBroadcast();
  for (int i = 0; i < 2; ++i) {
    lifx_begin_packet(bcast, pkt_type, sizeof(p), lifx_seq);
    udp.write(p, sizeof(p));
    lifx_end_packet();
    delay(10);
  }
}

static void lifx_set_color_hsbk(uint16_t hue, uint16_t sat, float bri01, uint16_t kelvin, uint32_t duration_ms=100) {
  const uint16_t pkt_type = 102; // SetColor
  const uint16_t bri = pct_to_u16(bri01);
  uint8_t p[13];
  p[0]  = 0x00; // reserved
  p[1]  = hue & 0xFF;       p[2]  = hue >> 8;
  p[3]  = sat & 0xFF;       p[4]  = sat >> 8;
  p[5]  = bri & 0xFF;       p[6]  = bri >> 8;
  p[7]  = kelvin & 0xFF;    p[8]  = kelvin >> 8;
  p[9]  = (uint8_t)(duration_ms & 0xFF);
  p[10] = (uint8_t)((duration_ms >> 8) & 0xFF);
  p[11] = (uint8_t)((duration_ms >> 16) & 0xFF);
  p[12] = (uint8_t)((duration_ms >> 24) & 0xFF);

  IPAddress bcast = lanBroadcast();
  for (int i = 0; i < 2; ++i) {
    lifx_begin_packet(bcast, pkt_type, sizeof(p), lifx_seq);
    udp.write(p, sizeof(p));
    lifx_end_packet();
    delay(10);
  }
}

static void lifx_set_kelvin(uint16_t kelvin, float bri01, uint32_t duration_ms=100) {
  lifx_set_color_hsbk(0, 0, bri01, kelvin, duration_ms);  // white
}

// --==|| Wi-Fi ||==--
static void connectWifi() {
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.begin(WIFI_SSID, WIFI_PASS);

  Serial.printf("Connecting to %s", WIFI_SSID);
  uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED && (millis() - t0) < 20000) {
    Serial.print(".");
    delay(250);
  }
  Serial.println();
  if (WiFi.status() == WL_CONNECTED) {
    Serial.printf("WiFi OK  IP: %s  BCAST: %s\n",
                  WiFi.localIP().toString().c_str(),
                  lanBroadcast().toString().c_str());
  } else {
    Serial.println("WiFi NOT connected yet.");
  }
}

// --==|| LovyanGFX Panel ||==--
class LGFX_CYD : public lgfx::LGFX_Device {
  lgfx::Panel_ILI9341 _panel;
  lgfx::Bus_SPI       _bus_lcd;
  lgfx::Light_PWM     _light;
  lgfx::Touch_XPT2046 _touch;

public:
  LGFX_CYD() {
    { // LCD SPI (HSPI)
      auto cfg = _bus_lcd.config();
      cfg.spi_host   = SPI2_HOST;   // HSPI
      cfg.spi_mode   = 0;
      cfg.freq_write = 40000000;
      cfg.freq_read  = 16000000;
      cfg.use_lock   = true;
      cfg.dma_channel = 1;
      cfg.pin_sclk   = 14;
      cfg.pin_mosi   = 13;
      cfg.pin_miso   = 12;
      cfg.pin_dc     = 2;
      _bus_lcd.config(cfg);
      _panel.setBus(&_bus_lcd);
    }
    { // Panel
      auto pcfg = _panel.config();
      pcfg.pin_cs   = 15;
      pcfg.pin_rst  = -1;
      pcfg.pin_busy = -1;
      pcfg.memory_width  = 240;
      pcfg.memory_height = 320;
      pcfg.panel_width   = 240;
      pcfg.panel_height  = 320;
      pcfg.readable    = true;
      pcfg.invert      = false;
      pcfg.rgb_order   = false;
      pcfg.dlen_16bit  = false;
      pcfg.bus_shared  = false;
      _panel.config(pcfg);
    }
    { // Backlight (PWM)
      auto lcfg = _light.config();
      lcfg.pin_bl = 21;     // your board may use 4
      lcfg.invert = false;
      lcfg.freq   = 20000;
      _light.config(lcfg);
      _panel.setLight(&_light);
    }
    { // Touch XPT2046 on VSPI, POLLING
      auto tcfg   = _touch.config();
      tcfg.spi_host   = SPI3_HOST;   // VSPI
      tcfg.freq       = 2000000;     // 2 MHz
      tcfg.pin_sclk   = 25;
      tcfg.pin_mosi   = 32;
      tcfg.pin_miso   = 39;
      tcfg.pin_cs     = 33;
      tcfg.pin_int    = -1;          // poll only
      tcfg.x_min      = 200;  tcfg.x_max = 3900;
      tcfg.y_min      = 200;  tcfg.y_max = 3900;
      tcfg.bus_shared = false;
      _touch.config(tcfg);
      _panel.setTouch(&_touch);
    }
    setPanel(&_panel);
  }
};

static LGFX_CYD gfx;

// --==|| Touch mapping ||==--
static int16_t CAL_X_MIN = 5,   CAL_X_MAX = 294;
static int16_t CAL_Y_MIN = 23,  CAL_Y_MAX = 224;
static const bool TOUCH_SWAP_XY = false;
static const bool TOUCH_FLIP_X  = true;   // requested
static const bool TOUCH_FLIP_Y  = false;

static inline int16_t map_to_screen(int16_t v, int16_t in_min, int16_t in_max, int16_t out_max) {
  if (in_max <= in_min) return 0;
  long num = (long)(v - in_min) * (long)out_max;
  long den = (long)(in_max - in_min);
  long out = num / den;
  if (out < 0) out = 0;
  if (out > out_max) out = out_max;
  return (int16_t)out;
}

static bool readTouchMapped(int16_t& sx, int16_t& sy, bool &pressed) {
  lgfx::touch_point_t tp;
  pressed = gfx.getTouch(&tp);
  if (!pressed) return false;

  int16_t mx = map_to_screen(tp.x, CAL_X_MIN, CAL_X_MAX, gfx.width()  - 1);
  int16_t my = map_to_screen(tp.y, CAL_Y_MIN, CAL_Y_MAX, gfx.height() - 1);
  if (TOUCH_SWAP_XY) { int16_t t = mx; mx = my; my = t; }
  if (TOUCH_FLIP_X)  mx = (gfx.width()  - 1) - mx;
  if (TOUCH_FLIP_Y)  my = (gfx.height() - 1) - my;

  if (mx < 0) mx = 0; if (mx >= gfx.width())  mx = gfx.width()  - 1;
  if (my < 0) my = 0; if (my >= gfx.height()) my = gfx.height() - 1;

  sx = mx; sy = my; return true;
}

// --==|| UI Layout / Colors ||==--
static const int SCREEN_W = 320;
static const int SCREEN_H = 240;

static const int TOP_MARGIN = 6;

// Bottom slider geometry (lowered)
static const int SLIDER_H      = 64;
static const int SLIDER_Y      = SCREEN_H - SLIDER_H - 6;
static const int SLIDER_MARGIN = 22;
static const int TRACK_Y       = SLIDER_Y + SLIDER_H/2;

static const int SLIDER_TRACK_THICK = 18;
static const int SLIDER_FILL_THICK  = 18;
static const int SLIDER_TOUCH_PAD   = 10;

static const int SLIDER_STRIPE_Y = SLIDER_Y;
static const int SLIDER_STRIPE_H = SLIDER_H;

// TOP stripe (area above slider)
static const int TOP_STRIPE_Y = TOP_MARGIN;
static const int TOP_STRIPE_H = SLIDER_Y - TOP_STRIPE_Y;

// Left: POWER button (vertical capsule)
static const int LEFT_W   = 92;
static const int PBTN_W   = 48;
static const int PBTN_H   = TOP_STRIPE_H - 20;
static const int PBTN_X   = (LEFT_W - PBTN_W)/2;
static const int PBTN_Y   = TOP_STRIPE_Y + (TOP_STRIPE_H - PBTN_H)/2;
static const int PBTN_R   = PBTN_W/2;

// Right: 6 preset capsules, two rows of 3 (smaller capsules + label space)
static const int RG_X      = LEFT_W + 8;
static const int RG_W      = SCREEN_W - RG_X - 6;
static const int RG_COLS   = 3;
static const int RG_ROWS   = 2;
static const int RG_GAP    = 8;
static const int PRESET_LABEL_H = 12; // label space

// Colors (RGB565)
static const uint16_t COL_BG      = 0x0000;
static const uint16_t COL_TEXT    = 0xFFFF;
static const uint16_t COL_BLACK   = 0x0000;
static const uint16_t COL_DKGREY  = 0x39E7;
static const uint16_t COL_BLUE    = 0x001F;  // selected
static const uint16_t COL_AMBER   = 0xFD20;  // power OFF indicator
static const uint16_t COL_ICON_OFF= 0x7BEF;  // grey bar in preset
static const uint16_t COL_TRACK   = 0x2945;
static const uint16_t COL_FILL    = 0x07FF;
static const uint16_t COL_SELECT  = 0x07E0;  // green outline when selected

// --==|| Presets ||==--
struct preset_t {
  const char* label;
  bool   isWhite;
  uint16_t kelvin;
  uint16_t hue;
  uint16_t sat;
  uint8_t  bri_pct;
};

static uint16_t hue_deg_to16(float deg) {
  while (deg < 0) deg += 360.0f;
  while (deg >= 360.0f) deg -= 360.0f;
  return (uint16_t)lroundf((deg / 360.0f) * 65535.0f);
}

static const preset_t PRESETS[6] = {
  { "Sun",    true,  5600, 0,                 0,      100 },
  { "Moon",   true,  4100, 0,                 0,       30 },
  { "Warm",   true,  3000, 0,                 0,       80 },
  { "Candle", true,  2000, 0,                 0,       30 },
  { "Street", false, 3500, hue_deg_to16(54),  52000,   84 },  // ~yellow
  { "Red NV", false, 3500, hue_deg_to16(0),   65535,   48 }
};

// Sleep/wake touch guard
static bool g_blockTouch = false;   // true right after wake; ignore touches until release
static bool g_touchWasDown = false; // tracks if finger is/was down while blocking

// State flags
static bool  g_isOn            = false;           // no auto power at boot
static int   g_preset_selected = 1;               // default start
static bool  g_mode_white      = PRESETS[g_preset_selected].isWhite;
static uint16_t g_kelvin       = PRESETS[g_preset_selected].kelvin;
static uint16_t g_hue          = PRESETS[g_preset_selected].hue;
static uint16_t g_sat          = PRESETS[g_preset_selected].sat;
static float    g_brightness   = PRESETS[g_preset_selected].bri_pct / 100.0f;
static float    g_knobPos      = g_brightness;

// backlight off
static const uint32_t SLEEP_TIMEOUT_MS = 15000;
static bool     g_screenAwake = true;
static uint8_t  g_backlight_saved = 255;
static uint32_t g_lastInteractionMs = 0;

static uint8_t  last_sent_pct = 255;
static uint32_t last_send_ms  = 0;

enum : uint8_t { DIRTY_NONE=0, DIRTY_TOP=1, DIRTY_SLIDER=2 };
static uint8_t g_dirtyFlags = DIRTY_TOP | DIRTY_SLIDER;

static LGFX_Sprite stripeTop(&gfx);
static LGFX_Sprite stripeSlider(&gfx);

// --==|| Helpers ||==--
static void presetBtnRect(int idx, int &rx, int &ry, int &rw, int &rh) {
  int col = idx % RG_COLS;
  int row = idx / RG_COLS;

  // Full cell
  const int fullW = (RG_W - (RG_COLS - 1) * RG_GAP) / RG_COLS;
  const int fullH = (TOP_STRIPE_H - (RG_ROWS - 1) * RG_GAP) / RG_ROWS;

  // button label
  rw = fullW - 6;
  rh = fullH - PRESET_LABEL_H - 4;
  if (rh < 20) rh = 20;

  // centering indicator
  int cellX = RG_X + col * (fullW + RG_GAP);
  int cellY = TOP_STRIPE_Y + row * (fullH + RG_GAP);
  rx = cellX + (fullW - rw)/2;
  ry = cellY + (fullH - PRESET_LABEL_H - rh)/2;
}

static int presetLabelY(int idx) {
  int col = idx % RG_COLS;
  int row = idx / RG_COLS;
  const int fullH = (TOP_STRIPE_H - (RG_ROWS - 1) * RG_GAP) / RG_ROWS;
  int cellY = TOP_STRIPE_Y + row * (fullH + RG_GAP);
  int labelY = cellY + fullH - PRESET_LABEL_H + 2;
  if (labelY + PRESET_LABEL_H > TOP_STRIPE_Y + TOP_STRIPE_H) {
    labelY = TOP_STRIPE_Y + TOP_STRIPE_H - PRESET_LABEL_H;
  }
  return labelY;
}

// --==|| Sprite Drawing ||==--
static void drawPowerIndicatorSprite(bool on, int cx, int cy) {
  const int barW = 8, barH = 30, gap = 6, r = barW/2;
  const uint16_t col = on ? COL_BLUE : COL_AMBER;
  int lx = cx - (gap/2 + barW), ly = cy - barH/2;
  int rx = cx + (gap/2),       ry = cy - barH/2;
  stripeTop.fillRoundRect(lx, ly, barW, barH, r, col);
  stripeTop.fillRoundRect(rx, ry, barW, barH, r, col);
}

static void drawSingleIndicatorSprite(bool selected, int cx, int cy) {
  const int barW = 8, barH = 22, r = barW/2;
  const uint16_t col = selected ? COL_BLUE : COL_ICON_OFF;
  stripeTop.fillRoundRect(cx - barW/2, cy - barH/2, barW, barH, r, col);
}

static void drawPresetCapsuleSprite(int idx) {
  int rx, ry, rw, rh; presetBtnRect(idx, rx, ry, rw, rh);
  int r = min(rw, rh) / 2;
  int drawY = ry - TOP_STRIPE_Y;

  stripeTop.fillRoundRect(rx, drawY, rw, rh, r, COL_BLACK);
  stripeTop.drawRoundRect(rx,     drawY,     rw,     rh,     r,     COL_DKGREY);
  stripeTop.drawRoundRect(rx + 1, drawY + 1, rw - 2, rh - 2, max(r - 1, 0), COL_DKGREY);
  stripeTop.drawRoundRect(rx + 2, drawY + 2, rw - 4, rh - 4, max(r - 2, 0), COL_DKGREY);

  int cx = rx + rw/2;
  int cy = drawY + rh/2;
  drawSingleIndicatorSprite(g_preset_selected == idx, cx, cy);

  int labelY = presetLabelY(idx) - TOP_STRIPE_Y;
  stripeTop.setFont(&fonts::Font0);
  stripeTop.setTextColor(COL_TEXT);
  stripeTop.setTextDatum(textdatum_t::top_center);
  stripeTop.drawString(PRESETS[idx].label, rx + rw/2, labelY);

  if (g_preset_selected == idx) {
    stripeTop.drawRoundRect(rx - 2, drawY - 2, rw + 4, rh + 4, r + 2, COL_SELECT);
  }
}

static void redrawTopStripe() {
  stripeTop.fillScreen(COL_BG);

  // Power capsule
  int localY = PBTN_Y - TOP_STRIPE_Y;
  stripeTop.fillRoundRect(PBTN_X, localY, PBTN_W, PBTN_H, PBTN_R, COL_BLACK);
  stripeTop.drawRoundRect(PBTN_X,     localY,     PBTN_W,     PBTN_H,     PBTN_R,     COL_DKGREY);
  stripeTop.drawRoundRect(PBTN_X + 1, localY + 1, PBTN_W - 2, PBTN_H - 2, max(PBTN_R - 1, 0), COL_DKGREY);
  stripeTop.drawRoundRect(PBTN_X + 2, localY + 2, PBTN_W - 4, PBTN_H - 4, max(PBTN_R - 2, 0), COL_DKGREY);

  int cx = PBTN_X + PBTN_W/2;
  int cy = localY + PBTN_H/2;
  drawPowerIndicatorSprite(g_isOn, cx, cy);

  // Presets
  for (int i = 0; i < 6; ++i) drawPresetCapsuleSprite(i);

  stripeTop.pushSprite(0, TOP_STRIPE_Y);
}

static void redrawSliderStripe() {
  stripeSlider.fillScreen(COL_BG);

  const int trackY = (TRACK_Y - SLIDER_STRIPE_Y);
  const int x0     = SLIDER_MARGIN;
  const int xMax   = SCREEN_W - SLIDER_MARGIN;
  const int filled = x0 + (int)lroundf((xMax - x0) * g_knobPos);

  // Track capsule
  const int trackH = SLIDER_TRACK_THICK;
  const int trackR = trackH / 2;
  stripeSlider.fillRoundRect(
    x0, trackY - trackH/2,
    xMax - x0, trackH,
    trackR, COL_TRACK
  );

  // Filled portion
  const int fillH = SLIDER_FILL_THICK;
  const int fillR = fillH / 2;
  if (filled > x0) {
    stripeSlider.fillRoundRect(
      x0, trackY - fillH/2,
      filled - x0, fillH,
      fillR, COL_FILL
    );
  }

  // Labels
  stripeSlider.setFont(&fonts::Font2);
  stripeSlider.setTextColor(COL_TEXT);
  stripeSlider.setTextDatum(textdatum_t::top_left);
  stripeSlider.drawString("Brightness", 6, 6);
  stripeSlider.setTextDatum(textdatum_t::top_right);
  char pct[8]; snprintf(pct, sizeof(pct), "%d%%", (int)lroundf(g_knobPos*100));
  stripeSlider.drawString(pct, SCREEN_W - 6, 6);

  stripeSlider.pushSprite(0, SLIDER_STRIPE_Y);
}

static void pumpUI() {
  if (!g_screenAwake) return;
  if (g_dirtyFlags & DIRTY_TOP)     redrawTopStripe();
  if (g_dirtyFlags & DIRTY_SLIDER)  redrawSliderStripe();
  g_dirtyFlags = DIRTY_NONE;
}

// --==|| UI Logic ||==--
static void adoptPreset(int idx, bool sendNow) {
  g_preset_selected = idx;
  const preset_t &p = PRESETS[idx];
  g_mode_white  = p.isWhite;
  g_kelvin      = p.kelvin;
  g_hue         = p.hue;
  g_sat         = p.sat;
  g_brightness  = p.bri_pct / 100.0f;
  g_knobPos     = g_brightness;

  if (sendNow && g_isOn && WiFi.status()==WL_CONNECTED) {
    if (g_mode_white) lifx_set_kelvin(g_kelvin, g_brightness, 140);
    else              lifx_set_color_hsbk(g_hue, g_sat, g_brightness, 3500, 140);
  }
  g_dirtyFlags |= DIRTY_TOP | DIRTY_SLIDER;
}

static void sendPowerFromUI(bool on) {
  g_isOn = on;
  if (WiFi.status()==WL_CONNECTED) lifx_set_power(on);
  g_dirtyFlags |= DIRTY_TOP;
}

static void sendBrightnessFromUI(float pct01, bool forceNow=false) {
  uint8_t pctInt = (uint8_t)lroundf(pct01*100.0f);
  uint32_t now = millis();
  if (forceNow || pctInt != last_sent_pct || now - last_send_ms > 100) {
    if (WiFi.status()==WL_CONNECTED && g_isOn) {
      if (g_mode_white) lifx_set_kelvin(g_kelvin, pct01, 90);
      else              lifx_set_color_hsbk(g_hue, g_sat, pct01, 3500, 90);
    }
    last_sent_pct = pctInt;
    last_send_ms  = now;
  }
  g_dirtyFlags |= DIRTY_SLIDER;
}

// --==|| Sleep / Wake ||==--
static void markInteraction() {
  g_lastInteractionMs = millis();
  if (!g_screenAwake) {
    g_screenAwake = true;
    gfx.setBrightness(g_backlight_saved);
    g_dirtyFlags = DIRTY_TOP | DIRTY_SLIDER;
    pumpUI();
    g_blockTouch   = true;
    g_touchWasDown = false;
  }
}

static void screenSleepIfIdle() {
  if (!g_screenAwake) return; //preserve current presets
  if (millis() - g_lastInteractionMs > SLEEP_TIMEOUT_MS) {
    g_backlight_saved = 255;
    gfx.setBrightness(0);
    g_screenAwake = false;
  }
}

// --==|| Hit tests ||==--
static bool hitPowerBtn(int x, int y) {
  return (x >= PBTN_X && x < (PBTN_X + PBTN_W) &&
          y >= PBTN_Y && y < (PBTN_Y + PBTN_H));
}
static bool hitSlider(int x, int y) {
  if (y < SLIDER_STRIPE_Y || y >= SLIDER_STRIPE_Y + SLIDER_STRIPE_H) return false;
  const int barCenterY = TRACK_Y;
  const int halfBand   = (SLIDER_TRACK_THICK/2) + SLIDER_TOUCH_PAD;
  return (y >= barCenterY - halfBand) && (y <= barCenterY + halfBand);
}
static float sliderPosFromX(int x) {
  const int x0 = SLIDER_MARGIN;
  const int x1 = SCREEN_W - SLIDER_MARGIN;
  if (x < x0) x = x0;
  if (x > x1) x = x1;
  return float(x - x0) / float(x1 - x0);
}
static int8_t hitPreset(int x, int y) {
  for (int i = 0; i < 6; ++i) {
    int rx, ry, rw, rh;
    presetBtnRect(i, rx, ry, rw, rh);
    if (x >= rx && x < rx + rw && y >= ry && y < ry + rh) return (int8_t)i;
  }
  return -1;
}

// --==|| Serial cmd ||==--
static String rx;
static void handleCommand(const String& cmd) {
  if (cmd.equalsIgnoreCase("on"))       sendPowerFromUI(true);
  else if (cmd.equalsIgnoreCase("off")) sendPowerFromUI(false);
  else if (cmd.length() == 0) { /* ignore */ }
  else Serial.println("Unknown command. Type: on | off");
}

// --==|| Arduino ||==--
void setup() {
  Serial.begin(115200);
  delay(100);
  Serial.println("CYD LIFX (6 presets + sleep) — Serial: on/off");

  connectWifi();
  udp.begin(0);

  gfx.init();
  gfx.setRotation(1);        // 320x240
  gfx.setBrightness(255);

  stripeTop.setColorDepth(16);
  stripeSlider.setColorDepth(16);
  bool ok1 = stripeTop.createSprite(SCREEN_W, TOP_STRIPE_H);
  bool ok2 = stripeSlider.createSprite(SCREEN_W, SLIDER_STRIPE_H);
  if (!ok1 || !ok2) {
    Serial.println("[UI] Stripe sprite allocation FAILED");
  }

  gfx.fillScreen(COL_BG);
  g_dirtyFlags = DIRTY_TOP | DIRTY_SLIDER;
  pumpUI();

  g_lastInteractionMs = millis();   // start awake timer
}

void loop() {
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\r') continue;
    if (c == '\n') { rx.trim(); handleCommand(rx); rx = ""; g_dirtyFlags |= DIRTY_TOP; pumpUI(); markInteraction(); }
    else rx += c;
  }

 // Touch keep alive
int16_t x, y; bool pressed=false;
bool gotTouch = readTouchMapped(x, y, pressed);

if (gotTouch && pressed) {
  markInteraction();

  if (g_blockTouch) { // wake only on touch
    g_touchWasDown = true;
  } else {
    // --- Normal processing ---
    if (hitPowerBtn(x,y)) {
      g_isOn = !g_isOn;
      sendPowerFromUI(g_isOn);
      pumpUI();
      delay(120);
    } else if (hitSlider(x,y)) {
      float tgt = sliderPosFromX(x);
      g_brightness = tgt;
      g_knobPos    = tgt;
      sendBrightnessFromUI(g_brightness);
      pumpUI();
    } else {
      int8_t p = hitPreset(x,y);
      if (p >= 0) {
         if (!g_isOn) {
         g_isOn = true;
         sendPowerFromUI(true);
         delay(30);
      }
        adoptPreset(p, /*sendNow=*/true);
        pumpUI();
      }
    }
  }
} else {
  // No touch currently
  if (g_blockTouch && g_touchWasDown) { //touched on wake
    g_blockTouch   = false;
    g_touchWasDown = false;
  }
}

 
  screenSleepIfIdle(); //are you asleep?

  delay(4);
}
