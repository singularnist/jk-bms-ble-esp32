
#include <Arduino.h>
#include <BLEDevice.h>
#include <BLEUtils.h>
#include <BLEScan.h>
#include <BLEAdvertisedDevice.h>
#include <BLEClient.h>
#include <BLERemoteCharacteristic.h>
#include <BLERemoteService.h>

static BLEUUID serviceUUID("0000ffe0-0000-1000-8000-00805f9b34fb");
static BLEUUID charUUID("0000ffe1-0000-1000-8000-00805f9b34fb");

#define COMMAND_CELL_INFO    0x96
#define COMMAND_DEVICE_INFO  0x97

#define FRAME_SIZE 300


BLEClient*                pClient               = nullptr;
BLERemoteService*         pRemoteService        = nullptr;
BLERemoteCharacteristic*  pRemoteCharacteristic = nullptr;
BLEScan*                  pScan                 = nullptr;

bool deviceFound     = false;
bool connected       = false;
String targetAddress = "";

uint8_t  frameBuf[FRAME_SIZE + 64];
uint16_t frameBufLen = 0;


enum ConnectionState {
    STATE_SCANNING,
    STATE_CONNECTING,
    STATE_CONNECTED,
    STATE_DISCONNECTED
};


ConnectionState currentState = STATE_SCANNING;
unsigned long lastScanStartMs = 0;
unsigned long scanDuration = 10000; 

struct BMSData {
    float    cellVoltage[24];
    int      activeCells;
    float    totalVoltage;
    float    mosTemp;
    float    remainingCap;
    float    nominalCap;
    uint16_t cycles;
    uint16_t soc;
    float charg_power;
    uint32_t lastUpdateMs;
    bool     hasData;
} bmsData;

uint8_t calculateCRC(const uint8_t* data, uint16_t len) {
    uint8_t crc = 0;
    for (uint16_t i = 0; i < len; i++) crc = (crc + data[i]) & 0xFF;
    return crc;
}

void buildCommand(uint8_t* frame, uint8_t command) {
    memset(frame, 0, 20);
    frame[0]  = 0xAA;
    frame[1]  = 0x55;
    frame[2]  = 0x90;
    frame[3]  = 0xEB;
    frame[4]  = command;
    frame[5]  = 0x00;
    frame[19] = calculateCRC(frame, 19);
}

void parseFullFrame(const uint8_t* data) {

    uint8_t calcCRC = calculateCRC(data, 299);
    if (calcCRC != data[299]) {
        Serial.printf("! CRC помилка: очікується 0x%02X, отримано 0x%02X\n",
                      calcCRC, data[299]);
    }

    uint8_t frameType = data[4];
    if (frameType != 0x02) {
        Serial.printf("! Тип фрейму 0x%02X - не cell info\n", frameType);
        return;
    }

    int active = 0;
    for (int i = 0; i < 24; i++) {
        uint16_t raw = (uint16_t)data[6 + i*2] | ((uint16_t)data[7 + i*2] << 8);
        bmsData.cellVoltage[i] = raw * 0.001f;
        if (bmsData.cellVoltage[i] > 0.5f) active++;
    }
    bmsData.activeCells = active;

    uint32_t rawTotal = (uint32_t)data[150]
                      | ((uint32_t)data[151] << 8)
                      | ((uint32_t)data[152] << 16)
                      | ((uint32_t)data[153] << 24);
    bmsData.totalVoltage = rawTotal * 0.001f;

    int16_t rawMos = (int16_t)((uint16_t)data[144] | ((uint16_t)data[145] << 8));
    bmsData.mosTemp = rawMos * 0.1f;
    uint32_t rawRem = (uint32_t)data[174]
                    | ((uint32_t)data[175] << 8)
                    | ((uint32_t)data[176] << 16)
                    | ((uint32_t)data[177] << 24);
    bmsData.remainingCap = rawRem * 0.001f;

    uint32_t rawNom = (uint32_t)data[178]
                    | ((uint32_t)data[179] << 8)
                    | ((uint32_t)data[180] << 16)
                    | ((uint32_t)data[181] << 24);
    bmsData.nominalCap = rawNom * 0.001f;
    bmsData.cycles = (uint16_t)data[182] | ((uint16_t)data[183] << 8);
    bmsData.soc = (uint16_t)data[190] | ((uint16_t)data[191] << 8);

    int32_t current_raw =
        (int32_t)data[158] |
        ((int32_t)data[159] << 8) |
        ((int32_t)data[160] << 16) |
        ((int32_t)data[161] << 24);

    bmsData.charg_power = current_raw * 0.001f;

    bmsData.lastUpdateMs = millis();
    bmsData.hasData      = true;

    Serial.println("Клітинки:");
    for (int i = 0; i < 24; i++) {
        if (bmsData.cellVoltage[i] > 0.5f) {
            Serial.printf("  [%2d] %.3f V\n", i + 1, bmsData.cellVoltage[i]);
        }
    }

    Serial.printf("\nЗагальна:  %.3f V\n",  bmsData.totalVoltage);
    Serial.printf("MOS temp:  %.1f C\n",    bmsData.mosTemp);
    Serial.printf("SOC:       %d%%\n",      bmsData.soc);
    Serial.printf("Залишок:   %.3f Ah\n",   bmsData.remainingCap);
    Serial.printf("Ємність:   %.3f Ah\n",   bmsData.nominalCap);
    Serial.printf("Потужність:%.3f Ah\n",   bmsData.charg_power);
    Serial.printf("Цикли:     %d\n",         bmsData.cycles);
    Serial.println("================================\n");
}

void notifyCallback(BLERemoteCharacteristic* pChar,
                    uint8_t* pData, size_t length, bool isNotify) {
    for (size_t i = 0; i < length && i < 32; i++) Serial.printf("%02X ", pData[i]);
    if (length > 32) Serial.print("...");
    Serial.println();

    const uint8_t MARKER[4] = {0x55, 0xAA, 0xEB, 0x90};
    bool startsNewFrame = (length >= 4 &&
                           pData[0] == MARKER[0] && pData[1] == MARKER[1] &&
                           pData[2] == MARKER[2] && pData[3] == MARKER[3]);

    if (startsNewFrame) {
        if (frameBufLen > 0 && frameBufLen < FRAME_SIZE) {
            Serial.printf("! Новий фрейм поки попередній неповний (%d байт)\n",
                          frameBufLen);
        }
        frameBufLen = 0;
    }

    if (frameBufLen + length <= sizeof(frameBuf)) {
        memcpy(frameBuf + frameBufLen, pData, length);
        frameBufLen += length;
    } else {
        Serial.println("! Переповнення буфера - скидаємо");
        frameBufLen = 0;
        return;
    }

    if (frameBufLen >= FRAME_SIZE) {
        if (frameBuf[0] == MARKER[0] && frameBuf[1] == MARKER[1] &&
            frameBuf[2] == MARKER[2] && frameBuf[3] == MARKER[3]) {
            Serial.printf(">> Фрейм зібрано (%d байт), парсимо...\n", FRAME_SIZE);
            parseFullFrame(frameBuf);
        } else {
            Serial.println("! Маркер не на початку буфера - скидаємо");
        }
        if (frameBufLen > FRAME_SIZE) {
            memmove(frameBuf, frameBuf + FRAME_SIZE, frameBufLen - FRAME_SIZE);
            frameBufLen -= FRAME_SIZE;
        } else {
            frameBufLen = 0;
        }
    } else {
        Serial.printf("   буфер: %d/%d байт\n", frameBufLen, FRAME_SIZE);
    }
}

bool isJKBMS(const String& name) {
    // Here you need to install the device name you are trying to find.
    // in my case the name is EVEREST
    if (name.length() == 0) return false;
    String upper = name;
    upper.toUpperCase();
    if (upper.indexOf("EVEREST")  >= 0)        return true;
    return false;
}

bool waitBeforeConnect = false;
unsigned long deviceFoundTime = 0;
const unsigned long connectDelay = 10000;

class MyAdvertisedDeviceCallbacks : public BLEAdvertisedDeviceCallbacks {
    void onResult(BLEAdvertisedDevice advertisedDevice) override {
        String name = advertisedDevice.getName().c_str();
        String addr = advertisedDevice.getAddress().toString().c_str();
        Serial.printf("  %-32s  [%s]\n", name.c_str(), addr.c_str());
        if (isJKBMS(name)) {
            Serial.printf("\n>> Знайдено JK BMS: %s (%s)\n", name.c_str(), addr.c_str());
            deviceFoundTime = millis();  
            waitBeforeConnect = true;
            targetAddress = addr;
            deviceFound   = true;
            advertisedDevice.getScan()->stop();
        }
    }
};

bool connectToBMS(const String& address) {
    Serial.printf(">> Підключення до %s...\n", address.c_str());

    pClient = BLEDevice::createClient();
    if (!pClient->connect(BLEAddress(address.c_str()))) {
        Serial.println("!! Не вдалося підключитися");
        return false;
    }
    Serial.println(">> Підключено!");
    Serial.println(">> Запит MTU 512...");
    pClient->setMTU(512);
    delay(1000);
    
    int actualMTU = pClient->getMTU();
    Serial.printf(">> Фактичний MTU=%d\n", actualMTU);

    pRemoteService = pClient->getService(serviceUUID);
    if (!pRemoteService) {
        Serial.println("!! Сервіс 0xFFE0 не знайдено");
        pClient->disconnect();
        return false;
    }

    pRemoteCharacteristic = pRemoteService->getCharacteristic(charUUID);
    if (!pRemoteCharacteristic) {
        Serial.println("!! Характеристика 0xFFE1 не знайдена");
        pClient->disconnect();
        return false;
    }

    if (pRemoteCharacteristic->canNotify()) {
        pRemoteCharacteristic->registerForNotify(notifyCallback);
        Serial.println(">> Підписано на нотифікації");
    } else {
        Serial.println("!! Notify не підтримується");
        return false;
    }

    return true;
}

void sendCommand(uint8_t command) {
    if (!pClient || !pClient->isConnected() || !pRemoteCharacteristic) {
        Serial.println("!! Не підключено");
        return;
    }
    uint8_t frame[20];
    buildCommand(frame, command);
    Serial.printf(">> TX 0x%02X\n", command);
    pRemoteCharacteristic->writeValue(frame, 20, false);
}

void startScanning() {
    if (pScan == nullptr) {
        Serial.println("!! pScan не ініціалізовано");
        return;
    }
    
    deviceFound = false;
    targetAddress = "";
    currentState = STATE_SCANNING;
    lastScanStartMs = millis();
    
    Serial.println("\n>> Початок сканування BLE...");
    pScan->start(scanDuration / 1000, false);
}


void setup() {
    Serial.begin(115200);
    delay(500);
    Serial.println("\n=== JK BMS ESP32 (Auto-reconnect) ===");
    memset(&bmsData, 0, sizeof(bmsData));
    BLEDevice::init("ESP32_BMS");
    pScan = BLEDevice::getScan();
    pScan->setAdvertisedDeviceCallbacks(new MyAdvertisedDeviceCallbacks());
    pScan->setActiveScan(true);
    pScan->setInterval(100);
    pScan->setWindow(99);
    startScanning();
}


unsigned long lastRequestMs = 0;
int requestStep = 0;

void loop() {
    unsigned long now = millis();
    
    switch (currentState) {
        
        case STATE_SCANNING:
            if (waitBeforeConnect) {
                if (now - deviceFoundTime >= connectDelay) {

                    Serial.println(">> 10 секунд пройшло, підключаємось...");

                    waitBeforeConnect = false;
                    currentState = STATE_CONNECTING;
                }
            }

            else if (now - lastScanStartMs > scanDuration + 1000) {
                Serial.println(">> Сканування завершено, пристрій не знайдено");
                Serial.println(">> Перезапуск сканування через 2 сек...");
                delay(2000);
                startScanning();
            }

            break;
            
        case STATE_CONNECTING:
            if (connectToBMS(targetAddress)) {
                Serial.println(">> Підключено успішно!");
                currentState = STATE_CONNECTED;
                delay(500);
                sendCommand(COMMAND_DEVICE_INFO);
                lastRequestMs = millis();
                requestStep = 0;
            } else {
                Serial.println("!! Не вдалося підключитися");
                Serial.println(">> Повернення до сканування через 3 сек...");
                delay(3000);
                startScanning();
            }
            break;
            
        case STATE_CONNECTED:
            if (!pClient || !pClient->isConnected()) {
                Serial.println("\n!! З'єднання втрачено!");
                currentState = STATE_DISCONNECTED;
                break;
            }
            
            if (requestStep == 0 && now - lastRequestMs > 10000) {
                sendCommand(COMMAND_CELL_INFO);
                lastRequestMs = now;
                requestStep = 1;
            } else if (requestStep == 1 && now - lastRequestMs > 10000) {
                sendCommand(COMMAND_CELL_INFO);
                lastRequestMs = now;
                requestStep = 2;
            } else if (requestStep >= 2 && now - lastRequestMs > 10000) {
                sendCommand(COMMAND_CELL_INFO);
                lastRequestMs = now;
            }
            break;
            
        case STATE_DISCONNECTED:
            Serial.println(">> Очищення ресурсів...");
            if (pClient) {
                pClient->disconnect();
            }
            pClient = nullptr;
            pRemoteService = nullptr;
            pRemoteCharacteristic = nullptr;
            deviceFound = false;
            targetAddress = "";
            frameBufLen = 0;
            requestStep = 0;
            Serial.println(">> Повернення до сканування через 2 сек...");
            delay(2000);
            startScanning();
            break;
    }
    
    delay(10);
}
