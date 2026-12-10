#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <DNSServer.h>

// 1. Cua gio Damper (Dong co buoc 4 day)
#define PIN_DAMP_1       4
#define PIN_DAMP_2       5
#define PIN_DAMP_3       6
#define PIN_DAMP_4       7

// 2. 3 Cam bien NTC (ADC1)
#define PIN_CB_NGANLANH  8
#define PIN_CB_KHOANGDA  9
#define PIN_CB_XADA      10

// 3. 2 Cong tac cua
#define PIN_CT_LANH      11
#define PIN_CT_DONG      12

// 4. Giao tiep Bo Hien Thi & Phim Ngan Lanh (HD2015E / TM1650)
#define PIN_DISP_CLK     15
#define PIN_DISP_DIO     16

// 5. Cum Tai Dong Luc & Den (GPIO 38 - 42 sach PSRAM N16R8)
#define PIN_LED_LANH     38
#define PIN_LED_DONG     39
#define PIN_QUAT         40
#define PIN_XADA         41
#define PIN_BUZZER       42

WebServer server(80);
DNSServer dnsServer;

uint8_t buocDen = 0;
uint8_t maPhimCuoi = 0;
unsigned long lastStep = 0;
unsigned long lastKeyScan = 0;

void keuBip(int ms) {
  digitalWrite(PIN_BUZZER, HIGH);
  delay(ms);
  digitalWrite(PIN_BUZZER, LOW);
}

// --- GIAO TIEP 2 DAY HD2015E / TM1650 ---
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

void xuatMauLed(uint8_t mask) {
  hdStart(); hdWriteByte(0x48); hdWriteByte(0x01); hdStop();
  hdStart(); hdWriteByte(0x68); hdWriteByte(mask); hdStop();
  hdStart(); hdWriteByte(0x6A); hdWriteByte(mask); hdStop();
  hdStart(); hdWriteByte(0x6C); hdWriteByte(mask); hdStop();
  hdStart(); hdWriteByte(0x6E); hdWriteByte(mask); hdStop();
}

void handleRoot() {
  String html = "<!DOCTYPE html><html lang='vi'><head><meta charset='UTF-8'>";
  html += "<meta name='viewport' content='width=device-width,initial-scale=1'>";
  html += "<title>Test Samsung RS62R5001M9</title><style>";
  html += "body{background:#0f172a;color:#f8fafc;font-family:sans-serif;padding:16px;max-width:460px;margin:auto}";
  html += ".card{background:#1e293b;border:1px solid #334155;border-radius:12px;padding:14px;margin-bottom:12px}";
  html += "h2{color:#38bdf8;font-size:18px;text-align:center;margin-bottom:12px}";
  html += ".row{display:flex;justify-content:space-between;padding:8px 0;border-bottom:1px solid #334155;font-size:14px}";
  html += ".row:last-child{border-bottom:none}b{color:#4ade80;font-size:16px}";
  html += ".btns{display:grid;grid-template-columns:1fr 1fr;gap:8px;margin-top:8px}";
  html += "button{padding:12px;border:none;border-radius:10px;background:#0284c7;color:#fff;font-weight:700;cursor:pointer}";
  html += "</style></head><body>";
  html += "<h2>TEST BO SAMSUNG RS62R5001M9</h2>";
  html += "<div class='card'>";
  html += "<div class='row'><span>Buoc quet LED HD2015E:</span><b id='step'>0</b></div>";
  html += "<div class='row'><span>Ma Phim Bam (HEX):</span><b id='key'>0x00</b></div>";
  html += "<div class='row'><span>CB Ngan Lanh (G8):</span><b id='mv8'>0 mV</b></div>";
  html += "<div class='row'><span>CB Khoang Da (G9):</span><b id='mv9'>0 mV</b></div>";
  html += "<div class='row'><span>CB Xa Da (G10):</span><b id='mv10'>0 mV</b></div>";
  html += "<div class='row'><span>Cua Lanh (G11) / Dong (G12):</span><b id='door'>0 / 0</b></div>";
  html += "</div>";
  html += "<div class='card'><div class='btns'>";
  html += "<button onclick=\"fetch('/t?p=38',{method:'POST'})\">LED LANH (G38)</button>";
  html += "<button onclick=\"fetch('/t?p=39',{method:'POST'})\">LED DONG (G39)</button>";
  html += "<button onclick=\"fetch('/t?p=40',{method:'POST'})\">QUAT (G40)</button>";
  html += "<button onclick=\"fetch('/t?p=41',{method:'POST'})\">XA DA (G41)</button>";
  html += "</div><button style='width:100%;margin-top:8px;background:#d97706' onclick=\"fetch('/beep',{method:'POST'})\">TEST COI BIP (G42)</button></div>";
  html += "<script>setInterval(()=>{fetch('/data').then(r=>r.json()).then(d=>{";
  html += "document.getElementById('step').innerText=d.st;";
  html += "document.getElementById('key').innerText='0x'+d.k.toString(16).toUpperCase();";
  html += "document.getElementById('mv8').innerText=d.m8+' mV';";
  html += "document.getElementById('mv9').innerText=d.m9+' mV';";
  html += "document.getElementById('mv10').innerText=d.m10+' mV';";
  html += "document.getElementById('door').innerText=d.d1+' / '+d.d2;";
  html += "});},600);</script></body></html>";
  server.send(200, "text/html", html);
}

void handleData() {
  String json = "{\"st\":" + String(buocDen) +
                ",\"k\":" + String(maPhimCuoi) +
                ",\"m8\":" + String(analogReadMilliVolts(PIN_CB_NGANLANH)) +
                ",\"m9\":" + String(analogReadMilliVolts(PIN_CB_KHOANGDA)) +
                ",\"m10\":" + String(analogReadMilliVolts(PIN_CB_XADA)) +
                ",\"d1\":" + String(digitalRead(PIN_CT_LANH)) +
                ",\"d2\":" + String(digitalRead(PIN_CT_DONG)) + "}";
  server.send(200, "application/json", json);
}

void setup() {
  pinMode(PIN_DISP_CLK, OUTPUT);
  pinMode(PIN_DISP_DIO, OUTPUT);
  pinMode(PIN_BUZZER, OUTPUT);
  pinMode(PIN_LED_LANH, OUTPUT); digitalWrite(PIN_LED_LANH, LOW);
  pinMode(PIN_LED_DONG, OUTPUT); digitalWrite(PIN_LED_DONG, LOW);
  pinMode(PIN_QUAT, OUTPUT);     digitalWrite(PIN_QUAT, LOW);
  pinMode(PIN_XADA, OUTPUT);     digitalWrite(PIN_XADA, LOW);

  pinMode(PIN_CT_LANH, INPUT);
  pinMode(PIN_CT_DONG, INPUT);

  WiFi.mode(WIFI_AP);
  WiFi.softAP("SAMSUNG-TEST-BOARD");
  dnsServer.start(53, "*", WiFi.softAPIP());

  server.on("/", HTTP_GET, handleRoot);
  server.on("/data", HTTP_GET, handleData);
  server.on("/t", HTTP_POST, []() {
    int p = server.arg("p").toInt();
    digitalWrite(p, !digitalRead(p));
    keuBip(60);
    server.send(200, "text/plain", "OK");
  });
  server.on("/beep", HTTP_POST, []() { keuBip(150); server.send(200, "text/plain", "OK"); });
  server.onNotFound(handleRoot);
  server.begin();

  keuBip(120);
}

void loop() {
  dnsServer.processNextRequest();
  server.handleClient();

  if (millis() - lastStep >= 800) {
    lastStep = millis();
    if (buocDen < 8) {
      xuatMauLed(1 << buocDen);
    } else {
      xuatMauLed(0xFF);
    }
    buocDen = (buocDen + 1) % 9;
  }

  if (millis() - lastKeyScan >= 150) {
    lastKeyScan = millis();
    uint8_t k = hdReadKey();
    if (k != 0 && k != 0xFF && k != maPhimCuoi) {
      maPhimCuoi = k;
      keuBip(60);
    }
  }
}
