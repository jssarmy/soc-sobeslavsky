#include <NimBLEDevice.h> //knih. pro operaci s BLE

#define SERVICE_UUID      "6E400001-B5A3-F393-E0A9-E50E24DCCA9E" //stejne jako server
#define CHARACTERISTIC_TX "6E400003-B5A3-F393-E0A9-E50E24DCCA9E" //stejne jako server

#define RGB_BRIGHTNESS 64 //nastaveni jasu LED (0-255)

NimBLEClient* pClient = nullptr;
NimBLERemoteCharacteristic* pRemoteTx = nullptr;
bool connected = false;

// buffer pro skladani ramce z BLE
static uint8_t rxBuf[1300];  // buffer pro skladani notifikace; musi byt >= max. ramec z esp1 (ESP1 = 1300)
static size_t rxPos = 0; // kolik je uz prijato; 
static volatile unsigned long lastRxMs = 0; // cas posledniho prijateho chuncu -> konec po chvili co neprijde nic

const unsigned long RX_FRAME_TIMEOUT_MS = 150; // frame timeout pro prichod dat
// FIX2: timeout uz nepouzivame jako "konec ramce" (ten je dan 2B LEN), ale nechavam to jako watchdog/debug

// FIX2: expectedLen = delka payloadu z prvnich 2B (big-endian) => cekame na presne 2 + expectedLen bajtu
static int expectedLen = -1;

// FIX2: callback zapisuje do rxBuf a loop z rxBuf cte/vyndava ramce => bez zamku vznikaji "nahodne bajty" uprostred
portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;

// debug tisk ramce v hex
void printFrameHex(const uint8_t* buf, size_t len) {  //nasteveni fce
  Serial.print("FRAME bytes = "); //pocet bytu -> musi sedet s debug na ESP1
  Serial.println(len);

  for (size_t i = 0; i < len; i++) {
    if (buf[i] < 16) Serial.print('0'); // doplneni nuly pro lepsi citelnost dvojic
    Serial.print(buf[i], HEX); //vypis v hexu
    if (i + 1 < len) Serial.print(' '); // udelej mezeru pokud je to mensi nez konec pole
  }
  Serial.print('\n');
}

// po prijeti dat, bez printu
void notifyCallback(NimBLERemoteCharacteristic* chr, uint8_t* data, size_t len, bool isNotify) { 
  //NimBLERemoteCharacteristic* chr -> ukazatel odkud data prisly; uint8_t* data -> pointer na prijate B, obsah Notify
  //size_t len -> delka chunku; bool isNotify -> kontrola zda se jedna o notifikace
  lastRxMs = millis(); // zapis casu posledniho prijateho B

  // ochrana proti přetečení bufferu
  portENTER_CRITICAL_ISR(&mux);
  if (rxPos + len > sizeof(rxBuf)) { // if overflow -> zahodíme rozpracovaný rámec
    rxPos = 0;
    expectedLen = -1; // FIX2: reset i delky
    portEXIT_CRITICAL_ISR(&mux);
    return;
  }

  memcpy(rxBuf + rxPos, data, len); //memcpy - fce c/c++, tvar fce: memcpy(cil, zdroj, pocet_bajtu); (automaticky k dispozici v arduino jinak: #include <cstring>)
  rxPos += len;
  portEXIT_CRITICAL_ISR(&mux);
}

// bool = vraci ano/ne podle uspesneho pripojeni nebo ne
bool connectToServer() {
  NimBLEScan* pScan = NimBLEDevice::getScan(); // ziskej BLE scanner objekt
  pScan->setActiveScan(true); //vetsi info o advertisingu / activni scan
  pScan->setInterval(100); // poslouchani
  pScan->setWindow(50); // pauza mezi poslouchanim

  // skenuju po dobu 10s
  NimBLEScanResults results = pScan->getResults(10000, false);

  const NimBLEAdvertisedDevice* targetDevice = nullptr; //ukazatel ktery rika ejstli jsem neco nasel, pokud ne

  for (int i = 0; i < results.getCount(); i++) {
    const NimBLEAdvertisedDevice* dev = results.getDevice(i); //do prom. dev ulozi zarizeni s cis. i

    bool hasService = dev->isAdvertisingService(NimBLEUUID(SERVICE_UUID)); //kontrola zda ma sluzbu kterou pozadujem
    if (hasService && targetDevice == nullptr) { //pokud ma service a nemam vzbrany zarizeni, tak do promene tar.Device = dev
      targetDevice = dev; 
    }
  }

  //pokud nic nenajdu mam false
  if (!targetDevice) return false;

  //pokud jeste neni client vztvoren vztvoriho
  if (!pClient) {
    pClient = NimBLEDevice::createClient();
  }

  //pokud nejsem pripojen k memu targetdevice -> return false
  if (!pClient->connect(targetDevice)) return false; 

  // kontrola zda ma server stejnou UUID pokud ne disconnect, pokud fce vrati nullptr
  NimBLERemoteService* pService = pClient->getService(SERVICE_UUID);
  if (!pService) {
    pClient->disconnect();
    return false;
  }

  // kontrola zda ma server stejnou charakteristiku pokud ne disconnect, pokud ne fce vrati nullptr
  pRemoteTx = pService->getCharacteristic(CHARACTERISTIC_TX);
  if (!pRemoteTx) {
    pClient->disconnect();
    return false;
  }

  //kontrola zda server umi notify
  if (!pRemoteTx->canNotify()) { 
    pClient->disconnect();
    return false;
  }

  // subscribe
  if (!pRemoteTx->subscribe(true, notifyCallback)) { // (!pRemoteTx->subscribe = chci odebirat notifikace s teto char.; true = zapnout noti.; notifyCallback = pokazde kdyz dojde zprava zavolej
    pClient->disconnect(); //pokud selze odpoj se
    return false; //vrat false
  }

  connected = true; //mam pripojene zarizeni

  // reset rozpracovaného rámce
  portENTER_CRITICAL(&mux);
  rxPos = 0;
  lastRxMs = 0;
  expectedLen = -1; // FIX2
  portEXIT_CRITICAL(&mux);

  // debug MTU (realne vyjednane)
  Serial.print("Connected, negotiated MTU = ");
  Serial.println(pClient->getMTU());

  return true;
}

//vypnuti vestavene LED, pomocna fce pro zobrazeni zda je zarizeni pripojene
static inline void ledOff() {
#ifdef RGB_BUILTIN
  rgbLedWrite(RGB_BUILTIN, 0, 0, 0);
#endif
}

//
static inline void ledBlinkConnected() {
#ifdef RGB_BUILTIN //preloz to jen kdyz je definovana rgbled
  rgbLedWrite(RGB_BUILTIN, 0, RGB_BRIGHTNESS, 0); //zelena blika
  delay(250);
  rgbLedWrite(RGB_BUILTIN, 0, 0, 0); //zelena zhaslo
  delay(250);
#else
  delay(500);
#endif
}

void setup() {
  Serial.begin(115200); //komunikace do notebooku
  delay(200); //pauza pro ustaleni na serialmonotoru

  NimBLEDevice::init("ESP_CLIENT"); //pojmenovani esp clientu

  // maximalni MTU
  // FIX2: davame rozumny kompromis (247). I kdyz nastavis 517, realne se muze dohodnout min.
  NimBLEDevice::setMTU(247);

  //dovolim mene zabepecene BLE spojeni
  NimBLEDevice::setSecurityAuth(false, false, false); // BLE security: (bonding = ukladani klicu, MITM = ochrana proti odposlechu, secure connections = nove BLE)

  connected = false; //nejsem pripojen
  ledOff(); //vypnu led

  connectToServer(); // chci se pripojit k serveru
}

void loop() {
  // logika znovupripojeni
  if (!pClient || !pClient->isConnected()) { // pokud nejsme pripojeni 
    connected = false; // nastav connected na false
    ledOff(); //vypni kontrolni led

    // reset rozpracovaného rámce (ať netiskneme polévku po reconnectu)
    portENTER_CRITICAL(&mux);
    rxPos = 0;
    lastRxMs = 0;
    expectedLen = -1; // FIX2
    portEXIT_CRITICAL(&mux);

    delay(3000);
    connectToServer();
  } else {
    connected = true;
  }

  // pokud jsme pripojeni a mame neco v bufferu, cekame na ticho a pak to vytiskneme jako celek
  // FIX2: necekame na ticho. Misto toho cekame na [2B LEN] a pak presne LEN bajtu payloadu.

  while (connected) {
    uint8_t frame[1300]; // kopie payloadu pro tisk (vypis mimo lock)
    size_t frameLen = 0;
    bool haveFrame = false;

    portENTER_CRITICAL(&mux);

    // 1) nacteme delku z prvnich 2B (pokud ji jeste nemame)
    if (expectedLen < 0) {
      if (rxPos >= 2) {
        expectedLen = ((int)rxBuf[0] << 8) | (int)rxBuf[1]; // big-endian LEN

        // sanity check: delka payloadu musi byt rozumna
        if (expectedLen <= 0 || expectedLen > (int)(sizeof(rxBuf) - 2)) {
          rxPos = 0;
          expectedLen = -1;
          portEXIT_CRITICAL(&mux);
          break;
        }
      } else {
        portEXIT_CRITICAL(&mux);
        break; // nemame ani header
      }
    }

    // 2) cekame na cely payload: 2B header + expectedLen bajtu
    if (expectedLen >= 0 && rxPos >= (size_t)(2 + expectedLen)) {
      frameLen = (size_t)expectedLen;
      memcpy(frame, rxBuf + 2, frameLen); // do frame kopiruju pouze payload (bez 2B LEN)

      // 3) odstran z bufferu zpracovany ramec (muzou tam byt data dalsiho ramce)
      size_t remaining = rxPos - (2 + (size_t)expectedLen);
      if (remaining > 0) {
        memmove(rxBuf, rxBuf + 2 + expectedLen, remaining);
      }
      rxPos = remaining;
      expectedLen = -1;

      haveFrame = true;
    }

    portEXIT_CRITICAL(&mux);

    if (!haveFrame) break;

    // tisk mimo lock
    printFrameHex(frame, frameLen);
  }

  // chovani led
  if (connected) {
    ledBlinkConnected();
  } else {
    delay(50);
  }
}
