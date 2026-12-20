#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Update.h>
#include <Preferences.h>
#include <BLEDevice.h>
#include <BLEUtils.h>
#include <BLEScan.h>
#include <BLEAdvertisedDevice.h>
#include <Arduino_GFX_Library.h>

// ============================================================================
// KONFIGURACJA SPRZETOWA - WAVESHARE ESP32-S3-LCD-1.47 (172x320, ST7789)
// ============================================================================
#define TFT_CS   42
#define TFT_DC   41
#define TFT_RST  39
#define TFT_SCLK 40
#define TFT_MOSI 45
#define TFT_BL   48

Arduino_DataBus *bus = new Arduino_ESP32SPI(TFT_DC, TFT_CS, TFT_SCLK, TFT_MOSI, GFX_NOT_DEFINED);
Arduino_GFX *gfx = new Arduino_ST7789(bus, TFT_RST, 1 /* rotation */, true /* IPS */, 172, 320, 34, 0, 34, 0);

// ============================================================================
// SIEC WI-FI (PANEL WWW + OTA)
// ============================================================================
const char* AP_SSID = "VOLVO-DPF";
const char* AP_PASS = "volvo1234";
WebServer server(80);
Preferences prefs;

// Zmienne konfiguracyjne (zapisywane w pamieci NVS)
String cfgBleName     = "IOS-Vlink";
String cfgBleMac      = "";
int    cfgDpfTempProg = 550;
String cfgDpfPid      = "013C";
String cfgSootPid     = "22F449";
int    cfgRotation    = 1;

// ============================================================================
// ZMIENNE TELEMETRII I DPF
// ============================================================================
bool   polaczonoOBD       = false;
bool   trybWypalania      = false;
int    aktTempPlynu       = 0;
int    aktPredkosc        = 0;
int    aktObroty          = 0;
float  aktNapiecie        = 0.0;
int    aktTempDPF         = 0;
float  aktSadzaG          = 0.0;
String aktCisnOleju       = "OK";
unsigned long startWypalaniaMs   = 0;
unsigned long ostatniOdczytMs    = 0;
unsigned long ostatniaProbaBleMs = 0;

// ============================================================================
// ZMIENNE BLE (VGATE ICAR PRO BLE)
// ============================================================================
static BLEUUID serviceUUID("000018f0-0000-1000-8000-00805f9b34fb");
static BLEUUID charWriteUUID("00002af1-0000-1000-8000-00805f9b34fb");
static BLEUUID charNotifyUUID("00002af0-0000-1000-8000-00805f9b34fb");

static BLEAdvertisedDevice* myDevice = nullptr;
static BLEClient* pClient = nullptr;
static BLERemoteCharacteristic* pRemoteWrite = nullptr;
static BLERemoteCharacteristic* pRemoteNotify = nullptr;
static BLEScan* pBLEScan = nullptr;

String bleRxBuffer = "";
bool   bleNewData  = false;
bool   doConnect   = false;

static void notifyCallback(BLERemoteCharacteristic* pChar, uint8_t* pData, size_t length, bool isNotify) {
  for (size_t i = 0; i < length; i++) {
    char c = (char)pData[i];
    bleRxBuffer += c;
    if (c == '>') {
      bleNewData = true;
    }
  }
}

class MyAdvertisedDeviceCallbacks : public BLEAdvertisedDeviceCallbacks {
  void onResult(BLEAdvertisedDevice advertisedDevice) {
    bool match = false;
    if (cfgBleMac.length() > 5 && advertisedDevice.getAddress().toString().equalsIgnoreCase(cfgBleMac)) {
      match = true;
    } else if (advertisedDevice.haveName() && advertisedDevice.getName().indexOf(cfgBleName) >= 0) {
      match = true;
    } else if (advertisedDevice.haveServiceUUID() && advertisedDevice.isAdvertisingService(serviceUUID)) {
      match = true;
    }

    if (match) {
      pBLEScan->stop();
      myDevice = new BLEAdvertisedDevice(advertisedDevice);
      doConnect = true;
    }
  }
};

// ============================================================================
// KOMUNIKACJA OBD (ELM327 / CAN 11-BIT 500 KBPS DLA VOLVO P3)
// ============================================================================
String wyslijKomendeOBD(String cmd, uint32_t timeoutMs = 400) {
  if (!polaczonoOBD || pRemoteWrite == nullptr) return "";
  bleRxBuffer = "";
  bleNewData  = false;
  String msg = cmd + "\r";
  pRemoteWrite->writeValue((uint8_t*)msg.c_str(), msg.length(), false);

  unsigned long t0 = millis();
  while (!bleNewData && (millis() - t0 < timeoutMs)) {
    delay(5);
  }
  String resp = bleRxBuffer;
  resp.replace("\r", " ");
  resp.replace("\n", " ");
  resp.replace(">", "");
  resp.trim();
  return resp;
}

bool polaczDoOBD() {
  if (myDevice == nullptr) return false;
  if (pClient == nullptr) {
    pClient = BLEDevice::createClient();
  }
  if (!pClient->connect(myDevice)) {
    return false;
  }

  BLERemoteService* pRemoteService = pClient->getService(serviceUUID);
  if (pRemoteService == nullptr) {
    pClient->disconnect();
    return false;
  }

  pRemoteWrite  = pRemoteService->getCharacteristic(charWriteUUID);
  pRemoteNotify = pRemoteService->getCharacteristic(charNotifyUUID);
  if (pRemoteWrite == nullptr || pRemoteNotify == nullptr) {
    pClient->disconnect();
    return false;
  }

  if (pRemoteNotify->canNotify()) {
    pRemoteNotify->registerForNotify(notifyCallback);
  }

  polaczonoOBD = true;

  // Inicjalizacja kostki OBD pod Volvo V60 (P3)
  wyslijKomendeOBD("ATZ", 1000);
  delay(200);
  wyslijKomendeOBD("ATE0", 300);
  wyslijKomendeOBD("ATL0", 300);
  wyslijKomendeOBD("ATS0", 300);
  wyslijKomendeOBD("ATSP6", 300);      // ISO 15765-4 CAN (11 bit ID, 500 kbaud)
  wyslijKomendeOBD("ATSH7E0", 300);    // Naglowek ECM
  wyslijKomendeOBD("ATCRA7E8", 300);   // Filtr odpowiedzi ECM
  return true;
}

int parsujBajtHex(String s, String naglowek) {
  s.replace(" ", "");
  s.toUpperCase();
  int idx = s.indexOf(naglowek);
  if (idx < 0 || idx + naglowek.length() + 2 > s.length()) return -999;
  String hexByte = s.substring(idx + naglowek.length(), idx + naglowek.length() + 2);
  return (int)strtol(hexByte.c_str(), NULL, 16);
}

int parsuj2BajtyHex(String s, String naglowek) {
  s.replace(" ", "");
  s.toUpperCase();
  int idx = s.indexOf(naglowek);
  if (idx < 0 || idx + naglowek.length() + 4 > s.length()) return -999;
  String h = s.substring(idx + naglowek.length(), idx + naglowek.length() + 4);
  return (int)strtol(h.c_str(), NULL, 16);
}

// ============================================================================
// PAMIEC NVS (ZAPIS / ODCZYT USTAWIEN)
// ============================================================================
void wczytajUstawienia() {
  prefs.begin("volvodpf", true);
  cfgBleName     = prefs.getString("bleName", "IOS-Vlink");
  cfgBleMac      = prefs.getString("bleMac", "");
  cfgDpfTempProg = prefs.getInt("dpfTemp", 550);
  cfgDpfPid      = prefs.getString("dpfPid", "013C");
  cfgSootPid     = prefs.getString("sootPid", "22F449");
  cfgRotation    = prefs.getInt("rot", 1);
  prefs.end();
}

void zapiszUstawienia() {
  prefs.begin("volvodpf", false);
  prefs.putString("bleName", cfgBleName);
  prefs.putString("bleMac", cfgBleMac);
  prefs.putInt("dpfTemp", cfgDpfTempProg);
  prefs.putString("dpfPid", cfgDpfPid);
  prefs.putString("sootPid", cfgSootPid);
  prefs.putInt("rot", cfgRotation);
  prefs.end();
}

// ============================================================================
// RYSOWANIE INTERFEJSU (KOKPIT 3D + EKRAN DPF)
// ============================================================================
void rysujEkranStartowy() {
  gfx->fillScreen(BLACK);
  gfx->setTextColor(WHITE);
  gfx->setTextSize(3);
  gfx->setCursor(95, 55);
  gfx->println("VOLVO");
  gfx->setTextSize(1);
  gfx->setTextColor(0x07FF);
  gfx->setCursor(82, 95);
  gfx->println("V60 DPF TELEMETRY");
  gfx->setTextColor(0x8410);
  gfx->setCursor(70, 125);
  gfx->println("Szukam kostki OBD BLE...");
}

void rysujSzkieletKokpitu() {
  gfx->fillScreen(BLACK);
  // Ramki kafelkow
  gfx->drawRoundRect(4, 4, 154, 78, 8, 0x05FF);
  gfx->drawRoundRect(162, 4, 154, 78, 8, 0x05FF);
  gfx->drawRoundRect(4, 88, 154, 78, 8, 0x05FF);
  gfx->drawRoundRect(162, 88, 154, 78, 8, 0x05FF);

  gfx->setTextSize(1);
  gfx->setTextColor(0x07FF);
  gfx->setCursor(14, 12);  gfx->print("TEMP. PLYNU");
  gfx->setCursor(172, 12); gfx->print("PREDKOSC (km/h)");
  gfx->setCursor(14, 96);  gfx->print("LADOWANIE (V)");
  gfx->setCursor(172, 96); gfx->print("CISN. OLEJU");
}

void aktualizujKokpit() {
  // Temp. plynu
  gfx->fillRect(14, 30, 130, 40, BLACK);
  gfx->setTextSize(4);
  gfx->setTextColor(aktTempPlynu > 100 ? RED : (aktTempPlynu >= 85 ? GREEN : CYAN));
  gfx->setCursor(16, 36);
  if (polaczonoOBD) { gfx->print(aktTempPlynu); gfx->print("C"); } else { gfx->print("--"); }

  // Predkosc
  gfx->fillRect(172, 30, 130, 40, BLACK);
  gfx->setTextSize(4);
  gfx->setTextColor(WHITE);
  gfx->setCursor(174, 36);
  if (polaczonoOBD) { gfx->print(aktPredkosc); } else { gfx->print("--"); }

  // Ladowanie
  gfx->fillRect(14, 114, 130, 40, BLACK);
  gfx->setTextSize(4);
  gfx->setTextColor((aktNapiecie > 0 && aktNapiecie < 12.2) ? RED : YELLOW);
  gfx->setCursor(16, 120);
  if (polaczonoOBD && aktNapiecie > 0) { gfx->print(aktNapiecie, 1); } else { gfx->print("--"); }

  // Olej
  gfx->fillRect(172, 114, 130, 40, BLACK);
  gfx->setTextSize(3);
  gfx->setTextColor(GREEN);
  gfx->setCursor(174, 122);
  gfx->print(polaczonoOBD ? aktCisnOleju : "OLEJ");
}

void rysujSzkieletDPF() {
  gfx->fillScreen(0x4000); // ciemna czerwien alarmowa
  gfx->drawRoundRect(6, 6, 308, 160, 10, ORANGE);
  gfx->setTextSize(2);
  gfx->setTextColor(YELLOW);
  gfx->setCursor(32, 16);
  gfx->print("WYPALANIE DPF!");
}

void aktualizujDPF() {
  unsigned long sek = (millis() - startWypalaniaMs) / 1000;
  gfx->fillRect(16, 50, 288, 100, 0x4000);
  gfx->setTextSize(3);
  gfx->setTextColor(WHITE);
  gfx->setCursor(20, 56);
  gfx->print("TEMP: "); gfx->print(aktTempDPF); gfx->print(" C");

  gfx->setCursor(20, 92);
  gfx->print("SADZA: "); gfx->print(aktSadzaG, 1); gfx->print(" g");

  gfx->setTextSize(2);
  gfx->setTextColor(YELLOW);
  gfx->setCursor(20, 132);
  gfx->print("CZAS: "); gfx->print(sek / 60); gfx->print("m "); gfx->print(sek % 60); gfx->print("s");
}

// ============================================================================
// SERWER WWW (DHCP FIX + PRZYCISK TESTU SADZY + OTA)
// ============================================================================
void startWebServer() {
  WiFi.mode(WIFI_AP);
  IPAddress local_IP(192, 168, 4, 1);
  IPAddress gateway(192, 168, 4, 1);
  IPAddress subnet(255, 255, 255, 0);
  WiFi.softAPConfig(local_IP, gateway, subnet);
  WiFi.softAP(AP_SSID, AP_PASS);

  server.on("/", HTTP_GET, []() {
    String html = "<!DOCTYPE html><html><head><meta charset='utf-8'><meta name='viewport' content='width=device-width,initial-scale=1'>";
    html += "<style>body{background:#111;color:#fff;font-family:sans-serif;padding:16px;}input,select,button{width:100%;padding:10px;margin:6px 0;border-radius:6px;border:1px solid #444;background:#222;color:#fff;box-sizing:border-box;}button{background:#0284c7;border:none;font-weight:bold;cursor:pointer;}.btn-soot{background:#ea580c;}</style></head><body>";
    html += "<h2>Volvo V60 DPF Monitor</h2>";
    html += "<p>Status OBD: <b>" + String(polaczonoOBD ? "POLACZONO" : "SZUKAM...") + "</b></p>";
    html += "<p>Sadza: <b>" + String(aktSadzaG, 1) + " g</b> | Temp. DPF: <b>" + String(aktTempDPF) + " C</b></p>";

    // Przycisk szybkiego sprawdzenia sadzy
    html += "<form method='GET' action='/test_soot'><button type='submit' class='btn-soot'>Sprawdz sadze teraz (OBD)</button></form>";

    html += "<form method='POST' action='/save'>";
    html += "Nazwa BLE:<input name='bleName' value='" + cfgBleName + "'>";
    html += "Adres MAC BLE:<input name='bleMac' value='" + cfgBleMac + "'>";
    html += "Prog temp. wypalania DPF (C):<input type='number' name='dpfTemp' value='" + String(cfgDpfTempProg) + "'>";
    html += "PID temp. DPF:<input name='dpfPid' value='" + cfgDpfPid + "'>";
    html += "DID sadzy DPF:<input name='sootPid' value='" + cfgSootPid + "'>";
    html += "Obrot ekranu:<select name='rot'><option value='1'" + String(cfgRotation == 1 ? " selected" : "") + ">Poziomo</option><option value='3'" + String(cfgRotation == 3 ? " selected" : "") + ">Poziomo 180</option></select>";
    html += "<button type='submit'>Zapisz ustawienia</button></form>";
    html += "<hr><h3>Aktualizacja OTA (.bin)</h3>";
    html += "<form method='POST' action='/update' enctype='multipart/form-data'>";
    html += "<input type='file' name='update' accept='.bin'><button type='submit'>Wgraj nowy program</button></form>";
    html += "</body></html>";
    server.send(200, "text/html", html);
  });

  // Endpoint pod przycisk "Sprawdz sadze teraz"
  server.on("/test_soot", HTTP_GET, []() {
    String resp = polaczonoOBD ? wyslijKomendeOBD(cfgSootPid, 500) : "BRAK POLACZENIA Z OBD";
    String html = "<!DOCTYPE html><html><head><meta charset='utf-8'><meta name='viewport' content='width=device-width,initial-scale=1'>";
    html += "<style>body{background:#111;color:#fff;font-family:sans-serif;padding:16px;}pre{background:#222;padding:12px;border-radius:6px;border:1px solid #444;white-space:pre-wrap;}a{color:#38bdf8;}</style></head><body>";
    html += "<h3>Test odczytu sadzy</h3>";
    html += "<p>Wyslano: <b>" + cfgSootPid + "</b></p>";
    html += "<p>Odpowiedz ze sterownika:</p><pre>" + resp + "</pre>";
    html += "<br><a href='/'>&larr; Powrot do panelu</a></body></html>";
    server.send(200, "text/html", html);
  });

  server.on("/save", HTTP_POST, []() {
    if (server.hasArg("bleName")) cfgBleName = server.arg("bleName");
    if (server.hasArg("bleMac"))  cfgBleMac  = server.arg("bleMac");
    if (server.hasArg("dpfTemp")) cfgDpfTempProg = server.arg("dpfTemp").toInt();
    if (server.hasArg("dpfPid"))  cfgDpfPid = server.arg("dpfPid");
    if (server.hasArg("sootPid")) cfgSootPid = server.arg("sootPid");
    if (server.hasArg("rot")) {
      cfgRotation = server.arg("rot").toInt();
      gfx->setRotation(cfgRotation);
      if (trybWypalania) rysujSzkieletDPF(); else rysujSzkieletKokpitu();
    }
    zapiszUstawienia();
    server.send(200, "text/html", "<meta charset='utf-8'><h3>Zapisano! Mozesz wrocic.</h3><a href='/'>Powrot</a>");
  });

  server.on("/update", HTTP_POST, []() {
    server.sendHeader("Connection", "close");
    server.send(200, "text/plain", (Update.hasError()) ? "BLAD OTA" : "OK! Restartuje...");
    delay(500);
    ESP.restart();
  }, []() {
    HTTPUpload& upload = server.upload();
    if (upload.status == UPLOAD_FILE_START) {
      Update.begin(UPDATE_SIZE_UNKNOWN);
    } else if (upload.status == UPLOAD_FILE_WRITE) {
      Update.write(upload.buf, upload.currentSize);
    } else if (upload.status == UPLOAD_FILE_END) {
      Update.end(true);
    }
  });

  server.begin();
}

// ============================================================================
// SETUP & LOOP
// ============================================================================
void setup() {
  Serial.begin(115200);
  pinMode(TFT_BL, OUTPUT);
  digitalWrite(TFT_BL, HIGH);

  wczytajUstawienia();

  gfx->begin();
  gfx->setRotation(cfgRotation);
  rysujEkranStartowy();

  startWebServer();

  BLEDevice::init("VOLVO-DPF-ESP");
  pBLEScan = BLEDevice::getScan();
  pBLEScan->setAdvertisedDeviceCallbacks(new MyAdvertisedDeviceCallbacks());
  pBLEScan->setInterval(1349);
  pBLEScan->setWindow(449);
  pBLEScan->setActiveScan(true);

  delay(1500);
  rysujSzkieletKokpitu();
  aktualizujKokpit();
}

void loop() {
  server.handleClient();

  if (doConnect) {
    doConnect = false;
    polaczDoOBD();
  }

  // Nie skanuj BLE gdy ktos jest polaczony do panelu WWW (nie blokuje Wi-Fi/DHCP)
  if (!polaczonoOBD && WiFi.softAPgetStationNum() == 0 && (millis() - ostatniaProbaBleMs > 5000)) {
    ostatniaProbaBleMs = millis();
    pBLEScan->start(3, false);
    pBLEScan->clearResults();
  }

  if (polaczonoOBD && pClient != nullptr && !pClient->isConnected()) {
    polaczonoOBD = false;
  }

  // Odczyt parametrow co 1 sekunde
  if (polaczonoOBD && (millis() - ostatniOdczytMs > 1000)) {
    ostatniOdczytMs = millis();

    int t = parsujBajtHex(wyslijKomendeOBD("0105"), "4105");
    if (t != -999) aktTempPlynu = t - 40;

    int v = parsujBajtHex(wyslijKomendeOBD("010D"), "410D");
    if (v != -999) aktPredkosc = v;

    String rv = wyslijKomendeOBD("ATRV");
    rv.replace("V", "");
    float vf = rv.toFloat();
    if (vf > 5.0 && vf < 20.0) aktNapiecie = vf;

    int rawDpf = parsuj2BajtyHex(wyslijKomendeOBD(cfgDpfPid), "413C");
    if (rawDpf != -999) {
      aktTempDPF = (rawDpf / 10) - 40;
    }

    // Automatyczne przelaczanie ekranu przy wypalaniu DPF
    if (aktTempDPF >= cfgDpfTempProg && !trybWypalania) {
      trybWypalania = true;
      startWypalaniaMs = millis();
      rysujSzkieletDPF();
    } else if (aktTempDPF < (cfgDpfTempProg - 50) && trybWypalania) {
      trybWypalania = false;
      rysujSzkieletKokpitu();
    }

    if (trybWypalania) {
      aktualizujDPF();
    } else {
      aktualizujKokpit();
    }
  }
}

