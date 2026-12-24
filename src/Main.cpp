#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <DNSServer.h>
#include <ESPmDNS.h>
#include <Preferences.h>
#include <math.h>

// 1. Cua gio Damper (Dong co buoc 4 day)
#define PIN_DAMP_1       4
#define PIN_DAMP_2       5
#define PIN_DAMP_3       6
#define PIN_DAMP_4       7

// 2. 3 Cam bien NTC (ADC1 - Ap treo zin 3.2V)
#define PIN_CB_NGANLANH  8
#define PIN_CB_KHOANGDA  9
#define PIN_CB_XADA      10

// 3. 2 Cong tac cua
#define PIN_CT_LANH      11
#define PIN_CT_DONG      12

// 4. Giao tiep UART Opto xuong Bo Cong Suat Loc Inverter Samsung (1200bps, 8E1)
#define PIN_INV_TX       13
#define PIN_INV_RX       14

// 5. Giao tiep Bo Hien Thi & Phim Ngan Lanh (HD2015E / TM1650)
#define PIN_DISP_CLK     15
#define PIN_DISP_DIO     16

// 6. Cum Tai Dong Luc & Den (GPIO 38 - 42 sach PSRAM N16R8)
#define PIN_LED_LANH     38
#define PIN_LED_DONG     39
#define PIN_QUAT         40
#define PIN_XADA         41
#define PIN_BUZZER       42

int setTempDong = -19; // -15C den -23C
int setTempLanh = 3;   // 1C den 7C
bool cheDoVacation = false;
bool doorAlarmOn = true;

bool dangXaDa = false;
bool locDangChay = false;
int tocDoLocRPM = 0;
bool damperDangMo = false;
bool cuaLanhMo = false;
bool cuaDongMo = false;
uint8_t maPhimCuoi = 0;

float tNganLanh = 4.0, tKhoangDa = -18.0, tXaDa = -15.0;
String trangThaiHeThong = "HOAT DONG ON DINH";

unsigned long giayChayLoc = 0;
unsigned long lastSec = 0;
unsigned long batDauXaDa = 0;
unsigned long thoiDiemTatLoc = 0;
unsigned long thoiDiemBatLoc = 0;
unsigned long thoiDiemMoCua = 0;
unsigned long lastSensorRead = 0;
unsigned long lastInvSend = 0;
unsigned long lastDispUpdate = 0;

String wifiSSID = "";
String wifiPASS = "";

Preferences prefs;
WebServer server(80);
DNSServer dnsServer;
bool apMode = false;

void keuBip(int ms) {
  digitalWrite(PIN_BUZZER, HIGH);
  delay(ms);
  digitalWrite(PIN_BUZZER, LOW);
}

// --- CUA GIO DAMPER (DONG CO BUOC 4 PHA) ---
const uint8_t STEP_SEQ[4][4] = {
  {1, 1, 0, 0},
  {0, 1, 1, 0},
  {0, 0, 1, 1},
  {1, 0, 0, 1}
};

void chayDamper(bool moCua, bool epChay = false) {
  if (!epChay && damperDangMo == moCua) return;
  damperDangMo = moCua;
  for (int step = 0; step < 320; step++) {
    int idx = moCua ? (step % 4) : (3 - (step % 4));
    digitalWrite(PIN_DAMP_1, STEP_SEQ[idx][0]);
    digitalWrite(PIN_DAMP_2, STEP_SEQ[idx][1]);
    digitalWrite(PIN_DAMP_3, STEP_SEQ[idx][2]);
    digitalWrite(PIN_DAMP_4, STEP_SEQ[idx][3]);
    delay(4);
  }
  digitalWrite(PIN_DAMP_1, LOW);
  digitalWrite(PIN_DAMP_2, LOW);
  digitalWrite(PIN_DAMP_3, LOW);
  digitalWrite(PIN_DAMP_4, LOW);
}

// --- GIAO TIEP UART OPTO BO CONG SUAT SAMSUNG ---
void guiLenhCongSuat(int rpm) {
  uint8_t cmdSpeed = 0x00;
  if (rpm >= 3400)      cmdSpeed = 0x78;
  else if (rpm >= 2800) cmdSpeed = 0x60;
  else if (rpm >= 2200) cmdSpeed = 0x48;
  else if (rpm >= 1600) cmdSpeed = 0x30;
  else                  cmdSpeed = 0x00;

  uint8_t frame[8] = {0xAA, 0x55, 0x01, cmdSpeed, 0x00, 0x00, 0x00, 0x00};
  uint8_t sum = 0;
  for (int i = 0; i < 7; i++) sum += frame[i];
  frame[7] = sum;
  Serial1.write(frame, 8);
}

void datTocDoLoc(int rpm, bool epTat = false) {
  unsigned long now = millis();
  if (rpm > 0) {
    if (!locDangChay) {
      if (now - thoiDiemTatLoc < 240000) {
        long conLai = (240000 - (now - thoiDiemTatLoc)) / 1000;
        trangThaiHeThong = "TRE BAO VE LOC: " + String(conLai) + "S";
        tocDoLocRPM = 0;
        guiLenhCongSuat(0);
        return;
      }
      locDangChay = true;
      thoiDiemBatLoc = now;
    }
    tocDoLocRPM = rpm;
    guiLenhCongSuat(rpm);
    trangThaiHeThong = "DANG LAM LANH (" + String(rpm) + " RPM)";
  } else {
    if (locDangChay) {
      if (!dangXaDa && !epTat && (now - thoiDiemBatLoc < 480000)) return;
      locDangChay = false;
      thoiDiemTatLoc = now;
    }
    tocDoLocRPM = 0;
    guiLenhCongSuat(0);
    if (!dangXaDa) trangThaiHeThong = "DAT NHIET - LOC DANG NGHI";
  }
}

// --- DOC CAM BIEN NTC SAMSUNG (5kOhm @ 25C, Ap treo 3200mV) ---
float docNhietDoSamsung(int pin, float r25, float giaTriCu, bool khoiTao) {
  int mau[25];
  for (int i = 0; i < 25; i++) {
    mau[i] = analogReadMilliVolts(pin);
    delayMicroseconds(100);
  }
  for (int i = 0; i < 24; i++) {
    for (int j = i + 1; j < 25; j++) {
      if (mau[j] < mau[i]) {
        int t = mau[i];
        mau[i] = mau[j];
        mau[j] = t;
      }
    }
  }
  long tong = 0;
  for (int i = 8; i <= 16; i++) tong += mau[i];
  float mv = tong / 9.0;

  if (mv < 80.0 || mv > 3160.0) return -99.9;
  float rNTC = 5100.0 * (mv / (3200.0 - mv));
  float tMoi = (1.0 / (log(rNTC / r25) / 3435.0 + 1.0 / 298.15)) - 273.15;

  if (khoiTao || giaTriCu < -50.0) return tMoi;
  float chenh = tMoi - giaTriCu;
  if (chenh > 0.3)  tMoi = giaTriCu + 0.2;
  if (chenh < -0.3) tMoi = giaTriCu - 0.2;
  return (giaTriCu * 0.8) + (tMoi * 0.2);
}

// --- GIAO TIEP MAN HINH & PHIM HD2015E / TM1650 ---
void hdStart() {
  pinMode(PIN_DISP_DIO, OUTPUT);
  digitalWrite(PIN_DISP_DIO, HIGH);
  digitalWrite(PIN_DISP_CLK, HIGH);
  delayMicroseconds(10);
  digitalWrite(PIN_DISP_DIO, LOW);
  delayMicroseconds(10);
  digitalWrite(PIN_DISP_CLK, LOW);
}

void hdStop() {
  pinMode(PIN_DISP_DIO, OUTPUT);
  digitalWrite(PIN_DISP_CLK, LOW);
  digitalWrite(PIN_DISP_DIO, LOW);
  delayMicroseconds(10);
  digitalWrite(PIN_DISP_CLK, HIGH);
  delayMicroseconds(10);
  digitalWrite(PIN_DISP_DIO, HIGH);
}

void hdWriteByte(uint8_t data) {
  pinMode(PIN_DISP_DIO, OUTPUT);
  for (int i = 0; i < 8; i++) {
    digitalWrite(PIN_DISP_CLK, LOW);
    digitalWrite(PIN_DISP_DIO, (data & 0x80) ? HIGH : LOW);
    delayMicroseconds(10);
    digitalWrite(PIN_DISP_CLK, HIGH);
    delayMicroseconds(10);
    data <<= 1;
  }
  digitalWrite(PIN_DISP_CLK, LOW);
  pinMode(PIN_DISP_DIO, INPUT_PULLUP);
  delayMicroseconds(10);
  digitalWrite(PIN_DISP_CLK, HIGH);
  delayMicroseconds(10);
  digitalWrite(PIN_DISP_CLK, LOW);
  pinMode(PIN_DISP_DIO, OUTPUT);
}

uint8_t hdReadKey() {
  uint8_t key = 0;
  hdStart();
  hdWriteByte(0x49);
  pinMode(PIN_DISP_DIO, INPUT_PULLUP);
  for (int i = 0; i < 8; i++) {
    digitalWrite(PIN_DISP_CLK, LOW);
    delayMicroseconds(10);
    digitalWrite(PIN_DISP_CLK, HIGH);
    key <<= 1;
    if (digitalRead(PIN_DISP_DIO)) key |= 1;
    delayMicroseconds(10);
  }
  digitalWrite(PIN_DISP_CLK, LOW);
  pinMode(PIN_DISP_DIO, OUTPUT);
  hdStop();
  return key;
}

void capNhatManHinhHD2015E() {
  hdStart(); hdWriteByte(0x48); hdWriteByte(0x01); hdStop();
  uint8_t ledDong = (1 << abs(setTempDong + 15));
  uint8_t ledLanh = (1 << (setTempLanh - 1));
  if (cheDoVacation) ledLanh = 0x80;

  hdStart(); hdWriteByte(0x68); hdWriteByte(ledDong); hdStop();
  hdStart(); hdWriteByte(0x6A); hdWriteByte(ledLanh); hdStop();
  hdStart(); hdWriteByte(0x6C); hdWriteByte(doorAlarmOn ? 0x01 : 0x00); hdStop();
  hdStart(); hdWriteByte(0x6E); hdWriteByte(locDangChay ? 0x01 : 0x00); hdStop();
}

// --- WEB APP DIEU KHIEN TREN DIEN THOAI ---
void handleRoot() {
  String html = "<!DOCTYPE html><html lang='vi'><head><meta charset='UTF-8'>";
  html += "<meta name='viewport' content='width=device-width,initial-scale=1,maximum-scale=1'>";
  html += "<title>Samsung Side-by-Side V1.0</title><style>";
  html += "*{box-sizing:border-box;margin:0;padding:0;font-family:-apple-system,sans-serif}";
  html += "body{background:#090d16;color:#f1f5f9;padding:14px;max-width:480px;margin:auto}";
  html += ".hdr{text-align:center;padding:8px 0 12px}.hdr h1{font-size:18px;color:#38bdf8}";
  html += ".badge{display:inline-block;padding:5px 12px;border-radius:20px;font-size:12px;font-weight:700;margin-top:6px;background:#064e3b;color:#34d399}";
  html += ".grid{display:grid;grid-template-columns:1fr 1fr;gap:10px;margin-bottom:12px}";
  html += ".box{background:#1e293b;border:1px solid #334155;border-radius:14px;padding:12px;text-align:center}";
  html += ".lbl{font-size:11px;color:#94a3b8;text-transform:uppercase;margin-bottom:4px}";
  html += ".temp{font-size:24px;font-weight:800}.c-da{color:#38bdf8}.c-mat{color:#4ade80}.c-xd{color:#fb923c}";
  html += ".card{background:#1e293b;border:1px solid #334155;border-radius:14px;padding:12px;margin-bottom:12px}";
  html += ".row{display:flex;justify-content:space-between;padding:7px 0;border-bottom:1px solid #334155;font-size:13px}";
  html += ".row:last-child{border-bottom:none}.btns{display:grid;grid-template-columns:1fr 1fr;gap:8px;margin-top:8px}";
  html += "button{padding:12px;border:none;border-radius:10px;font-size:13px;font-weight:700;color:#fff;background:#0284c7;cursor:pointer}";
  html += ".b-warn{background:#d97706}.b-sec{background:#475569}.b-full{width:100%;margin-top:8px}";
  html += "input{width:100%;padding:10px;margin-top:8px;border-radius:8px;border:1px solid #475569;background:#0f172a;color:#fff}";
  html += "</style></head><body>";

  html += "<div class='hdr'><h1>SAMSUNG RS62R5001M9 V1.0</h1>";
  html += "<div id='st' class='badge'>" + trangThaiHeThong + "</div></div>";

  html += "<div class='grid'>";
  html += "<div class='box'><div class='lbl'>Khoang Dong (Cai " + String(setTempDong) + "&deg;C)</div><div class='temp c-da' id='t_dong'>" + String(tKhoangDa, 1) + "&deg;C</div></div>";
  html += "<div class='box'><div class='lbl'>Ngan Lanh (Cai " + String(setTempLanh) + "&deg;C)</div><div class='temp c-mat' id='t_lanh'>" + String(tNganLanh, 1) + "&deg;C</div></div>";
  html += "<div class='box'><div class='lbl'>Dan Xa Da</div><div class='temp c-xd' id='t_xd'>" + String(tXaDa, 1) + "&deg;C</div></div>";
  html += "<div class='box'><div class='lbl'>Loc Inverter</div><div class='temp' id='v_rpm'>" + String(tocDoLocRPM) + " RPM</div></div>";
  html += "</div>";

  html += "<div class='card'>";
  html += "<div class='row'><span>Quat Dan Lanh (G40)</span><b id='v_quat'>" + String(digitalRead(PIN_QUAT) ? "DANG QUAY" : "TAT") + "</b></div>";
  html += "<div class='row'><span>Cua Gio Damper (G4-7)</span><b id='v_damp'>" + String(damperDangMo ? "DANG MO" : "DANG DONG") + "</b></div>";
