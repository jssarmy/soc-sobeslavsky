#include <HardwareSerial.h> // pro vytvoreni druhého UARTU 
#include <NimBLEDevice.h> //komunikace přes BLE

// RS485 na druhém UARTu - data z elektromeru
HardwareSerial RS485(1);

// Nastavení pinů a rychlostí
//contexpr = dat. typ. použ. pro hodnoty, ktere se nemeni behem programu napr. ve fci, konstanta znama pri prekladu
//uint32/16_t - jednoznacne def. ruzne platformy ruzne velikosti int; nezap. c. o vel. 32/16 bit, presnost, rozsah hodnot, 
constexpr int RX_PIN = 4;
constexpr int TX_PIN = 5;                 // TX nezapojen -- knihovna pozaduje
constexpr uint16_t BAUD_RS485 = 9600;      // elektroměr -> RS485 -> ESP
constexpr uint32_t BAUD_USB   = 115200;    // Serial Monitor

// BLE sluzba UUID, charakteristika
#define SERVICE_UUID "6E400001-B5A3-F393-E0A9-E50E24DCCA9E" //jednoznacny nazev, navazujeme dle toho spojeni
#define CHARACTERISTIC_TX "6E400003-B5A3-F393-E0A9-E50E24DCCA9E" //definuje skutecnz BLE kanal, zpristupeni

NimBLECharacteristic* pTxCharacteristic = nullptr; //// Pointer na BLE TX
bool deviceConnected = false; //bool = dat. typ, pravda X nepravda

// Buffer pro rámec z elektromeru
//static = prom. existuje po celou dobu behu programu v tomto souboru
static uint8_t frameBuf[500]; //pole, teoreticky by melo stacit 443, unit_8 = presne 1 byte
static size_t framePos = 0; //pocitac kolik je savnutych B
static unsigned long lastByteTime = 0; //v ms, pro konec ramce

// pokud nic nedojde po dobu...konec ramce
const unsigned long FRAME_TIMEOUT_MS = 100; //typ pro cas

// Guard po notify (aby se buffer nepřepisoval uprostřed BLE odesílání) 
static volatile bool bleSending = false; //static = preziti mezi loopem, rika jestli je mozny psat do bufferu
const uint32_t BLE_SEND_GUARD_MS = 60; // ochrana bufferu?, cist vzdy z pameti

// FIX2: posilame [2B LEN][PAYLOAD...] => potrebujeme max payload pro notify (ATT payload = MTU - 3)
static uint16_t gConnMtu = 23; // realne se nastavi po pripojeni klienta
static inline uint16_t attPayloadMax() { //kolik bajtu max poslat v jednom notify
  if (gConnMtu < 23) return 20;
  return (uint16_t)(gConnMtu - 3);
}

// debug tisk ramce na serial monitor
//void = fce co jen neco provede
// frameBuf se predava jako buf, framePos jako len
void printFrameHex(const uint8_t* buf, size_t len) { //size_t - dat. typ pro velikosti na ESP32bit
  Serial.print("\nFRAME bytes = "); //tisk poctu bajtu
  Serial.println(len);

  // tisk v řádcích po 16 bajtech
  for (size_t i = 0; i < len; i++) {
    if (i % 16 == 0) {
      Serial.print(i);
      Serial.print(": ");
    }
    uint8_t b = buf[i]; //klasicky vypis z pole
    if (b < 16) Serial.print('0');
    Serial.print(b, HEX);
    Serial.print(' ');

    if (i % 16 == 15) Serial.println(); //mezera v radku
  }
  if (len % 16 != 0) Serial.println();
}

// BLE server callbacky
class ServerCallbacks : public NimBLEServerCallbacks { //trida ser.callbacks dedi z NimBleser.call.; popisuju onconnect a ondisconnect
  void onConnect(NimBLEServer* pServer, NimBLEConnInfo& connInfo) override { 
    //NimBLEServer* pServer -> poionter na server, spravuje knihovna, abych s nim mohl pracovat
    //NimBLEConnInfo& connInfo -> // Detaily o pripojenem klientovi; override = prepisuju fci z knihovny
    deviceConnected = true; //pripojeno -> vypisu debug 
    Serial.println("BLE: ESP32 connected");

    // FIX2: ulozim vyjednane MTU (nezajima me co "chci", ale co se realne dohodlo)
    gConnMtu = connInfo.getMTU();
    Serial.print("BLE: negotiated MTU = ");
    Serial.println(gConnMtu);
  }

  void onDisconnect(NimBLEServer* pServer, NimBLEConnInfo& connInfo, int reason) override { //viz. vyse; int reason -> kod odpojeni
    deviceConnected = false; //odpojeno -> debug plus duvod
    Serial.print("BLE: ESP disconnected, reason = ");
    Serial.println(reason);
    NimBLEDevice::startAdvertising(); //ynovu pustim advertising at jde zarizeni videt
  }
};

// FIX2 helper: posilani chunku pres BLE (vice notify za sebou)
static inline void notifyChunk(const uint8_t* data, size_t len) {
  // Odeslání přes BLE
  pTxCharacteristic->setValue(data, len); //nastavi co ja vlastne posilam 
  pTxCharacteristic->notify(); //posli zpravu klientum co maji zaple notifikace
  // mala pauza, aby to stack stihal (prakticky zlepsi stabilitu)
  vTaskDelay(pdMS_TO_TICKS(8));
}

//posilani ramce pres BLE
void sendFrameOverBle() {
  if (framePos == 0) return; //pokud je 0 B v bufferu ukonci se

  if (deviceConnected && pTxCharacteristic != nullptr) { //pokud je pripojeny zarizeni a existuje TX charakteristika
    bleSending = true; //prave se posilaji data

    // FIX2: [2B LEN][PAYLOAD...]
    // LEN = delka payloadu (framePos), big-endian
    uint8_t hdr[2];
    hdr[0] = (uint8_t)((framePos >> 8) & 0xFF);
    hdr[1] = (uint8_t)(framePos & 0xFF);

    // 1) posli delku
    notifyChunk(hdr, 2);

    // 2) posli payload po kouskach podle MTU
    const uint16_t maxChunk = attPayloadMax();
    size_t off = 0;
    while (off < framePos) {
      size_t n = framePos - off;
      if (n > maxChunk) n = maxChunk;
      notifyChunk(frameBuf + off, n);
      off += n;
    }

    Serial.print("BLE notify bytes = "); //bylo poslano xy B
    // FIX2: tady vypisuju velikost payloadu ramce (ne velikost jedne notifikace)
    Serial.println(framePos);

    // Guard, aby se frameBuf mezitím nepřepsal
    vTaskDelay(pdMS_TO_TICKS(BLE_SEND_GUARD_MS)); //cas. pojistka pro dokonceni BLE not.; pozastaveni tasku na dobu, pro odlehceni; dMS_TO_TICKS prevede ms->ticky

    bleSending = false; //data se jiz neposilaji
  }

  //po pokusu o odeslani buffer vzdy vycistime (ramec zahodime)
  framePos = 0;
}

// Nastavení BLE
void setupBle() {
  NimBLEDevice::init("ESP_METER"); //pojmenovani zarizeni

  // MTU 247 -- stabilní přenos dat
  NimBLEDevice::setMTU(247); //nastaveni vel. notifikace v B

  NimBLEServer* pServer = NimBLEDevice::createServer(); // rika zarizeni aby vytvorilo server
  pServer->setCallbacks(new ServerCallbacks()); //calbacky onconnect a ondisconnect, dle meho definovani

  NimBLEService* pService = pServer->createService(SERVICE_UUID); //vytvor sluzbu 

  //definovani sluzby
  pTxCharacteristic = pService->createCharacteristic( //vlasnostni sluzby a aby byla notify
    CHARACTERISTIC_TX, // jednoznacny identifikator
    NIMBLE_PROPERTY::NOTIFY //esp aktivne posila data
  );

  pService->start(); //zverejni sluzbu -> dostupna pro klientz

  NimBLEAdvertising* pAdvertising = NimBLEDevice::getAdvertising(); // Nastaveni BLE advertisingu
  pAdvertising->addServiceUUID(SERVICE_UUID); //v advertisingu je videt UUID
  pAdvertising->enableScanResponse(true); //pokud klient chce vice infa, poslu

  NimBLEDevice::startAdvertising(); //zacne skutecne advertising
  Serial.println("BLE ready as ESP_METER"); //debug hlaska
}

void setup() { //inicializace serial monitoru
  Serial.begin(BAUD_USB); // zacne komunikaci pro debug

  RS485.setRxBufferSize(500); // Rezerva pro UART RX buffer

  RS485.begin(BAUD_RS485, SERIAL_8N1, RX_PIN, TX_PIN); //nastaveni komunikace s elektromerem

  Serial.println("RS-485 + BLE (RX=GPIO4, 9600 Bd)."); //debug
  setupBle(); //nastaveni BLE
}

void loop() {
  // behem BLE odesilani necti RS485 do stejného bufferu
  if (!bleSending) {
    while (RS485.available() > 0) { //cti dokud je v bufferu neco
      int b = RS485.read();
      if (b >= 0) { //kontroluju ze se jedna o spravne B
        if (framePos < sizeof(frameBuf)) { //kontrola preteceni pameti v frameBuf
          frameBuf[framePos++] = (uint8_t)b; //zapis do pole
        }
        lastByteTime = millis(); //zapis si cas posledniho B
      }
    }

    // konec ramce podle timeoutu
    if (framePos > 0 && (millis() - lastByteTime) >= FRAME_TIMEOUT_MS) {
      //vytiskni celý rámec
      printFrameHex(frameBuf, framePos);

      //posli přes BLE
      sendFrameOverBle();
    }
  }
  delay(1);
}
