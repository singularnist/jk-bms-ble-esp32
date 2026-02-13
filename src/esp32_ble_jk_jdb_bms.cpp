#include <Arduino.h>
#include <BLEDevice.h>
#include <BLEUtils.h>
#include <BLEScan.h>
#include <BLEAdvertisedDevice.h>
#include <BLEClient.h>
#include <BLERemoteCharacteristic.h>
#include <BLERemoteService.h>
#include <ETH.h>
#include <HTTPClient.h>
#include <ArduinoJson.h>
#include <NetworkClient.h>

enum BMSType {
    BMS_TYPE_UNKNOWN = 0,
    BMS_TYPE_JK      = 1,
    BMS_TYPE_JBD     = 2
};

static BLEUUID jk_serviceUUID("0000ffe0-0000-1000-8000-00805f9b34fb");
static BLEUUID jk_charUUID("0000ffe1-0000-1000-8000-00805f9b34fb");

#define JK_COMMAND_CELL_INFO    0x96
#define JK_COMMAND_DEVICE_INFO  0x97
#define JK_FRAME_SIZE 300


static BLEUUID jbd_serviceUUID("0000ff00-0000-1000-8000-00805f9b34fb");
static BLEUUID jbd_charRxUUID("0000ff01-0000-1000-8000-00805f9b34fb");
static BLEUUID jbd_charTxUUID("0000ff02-0000-1000-8000-00805f9b34fb");  

const uint8_t JBD_CMD_GEN[7]   = {0xDD, 0xA5, 0x03, 0x00, 0xFF, 0xFD, 0x77}; 
const uint8_t JBD_CMD_CELLS[7] = {0xDD, 0xA5, 0x04, 0x00, 0xFF, 0xFC, 0x77};  

IPAddress local_IP(172, 16, 210, 10);
IPAddress gateway(172, 16, 210, 1);
IPAddress subnet(255, 255, 255, 0);

bool eth_connected = false;

const char* serverURL = "http://172.16.249.7:10000/";
unsigned long lastHttpSendMs = 0;
const unsigned long httpSendInterval = 60000;

BLEClient*                pClient               = nullptr;
BLERemoteService*         pRemoteService        = nullptr;
BLERemoteCharacteristic*  pRemoteCharacteristic = nullptr;
BLERemoteCharacteristic*  pRemoteCharTx         = nullptr;  // For JBD write
BLEScan*                  pScan                 = nullptr;

bool deviceFound     = false;
bool connected       = false;
String targetAddress = "";
String targetName    = "";
BMSType detectedBMSType = BMS_TYPE_UNKNOWN;

uint8_t  jk_frameBuf[JK_FRAME_SIZE + 64];
uint16_t jk_frameBufLen = 0;

uint8_t  jbd_frameBuf[128];
uint16_t jbd_frameBufLen = 0;
uint16_t jbd_expectedLen = 0;
bool     jbd_dataError = false;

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
    BMSType  bmsType;
    String   bmsName;
    float    cellVoltage[24];
    int      activeCells;
    float    totalVoltage;
    float    current;
    float    mosTemp;
    float    remainingCap;
    float    nominalCap;
    uint16_t cycles;
    uint16_t soc;
    float    power;
    uint32_t lastUpdateMs;
    bool     hasData;
    
    float    temperatures[3];
    int      tempSensorCount;
    
    void reset() {
        bmsType = BMS_TYPE_UNKNOWN;
        bmsName = "";
        activeCells = 0;
        totalVoltage = 0;
        current = 0;
        mosTemp = 0;
        remainingCap = 0;
        nominalCap = 0;
        cycles = 0;
        soc = 0;
        power = 0;
        hasData = false;
        tempSensorCount = 0;
        for (int i = 0; i < 24; i++) cellVoltage[i] = 0;
        for (int i = 0; i < 3; i++) temperatures[i] = 0;
    }
} bmsData;

void onEthEvent(arduino_event_id_t event) {
    Serial.printf("[ETH Event] ID: %d\n", event);
    
    switch (event) {
        case ARDUINO_EVENT_ETH_START:
            Serial.println(">> ETH Started");
            ETH.setHostname("ESP32-BMS");
            break;
            
        case ARDUINO_EVENT_ETH_CONNECTED:
            Serial.println(">> ETH Connected (кабель підключено)");
            break;
            
        case ARDUINO_EVENT_ETH_GOT_IP:
            Serial.println(">> ETH Got IP:");
            Serial.printf("   MAC: %s\n", ETH.macAddress().c_str());
            Serial.printf("   IP: %s\n", ETH.localIP().toString().c_str());
            Serial.printf("   Gateway: %s\n", ETH.gatewayIP().toString().c_str());
            Serial.printf("   Subnet: %s\n", ETH.subnetMask().toString().c_str());
            Serial.printf("   Speed: %d Mbps\n", ETH.linkSpeed());
            eth_connected = true;
            break;
            
        case ARDUINO_EVENT_ETH_DISCONNECTED:
            Serial.println(">> ETH Disconnected (кабель відключено)");
            eth_connected = false;
            break;
            
        case ARDUINO_EVENT_ETH_STOP:
            Serial.println(">> ETH Stopped");
            eth_connected = false;
            break;
            
        default:
            Serial.printf(">> ETH Unknown event: %d\n", event);
            break;
    }
}

void sendDataToServer() {
    Serial.println("\n========== HTTP ВІДПРАВКА ==========");
    Serial.printf("Ethernet стан: %s\n", eth_connected ? "ОК" : "ПОМИЛКА");
    
    if (!eth_connected) {
        Serial.println("!! Ethernet не підключено, пропускаємо відправку");
        Serial.println("====================================\n");
        return;
    }

    Serial.printf("IP адреса: %s\n", ETH.localIP().toString().c_str());
    Serial.printf("Сервер: %s\n", serverURL);

    HTTPClient http;
    
    Serial.println(">> Підключення до сервера...");
    if (!http.begin(serverURL)) {
        Serial.println("!! Помилка http.begin()");
        Serial.println("====================================\n");
        return;
    }
    
    http.addHeader("Content-Type", "application/json");

    StaticJsonDocument<1536> doc;
    
    bool bmsConnected = (currentState == STATE_CONNECTED && pClient && pClient->isConnected());
    doc["state"] = bmsConnected;
    doc["localIP"] = local_IP.toString();
    
    if (detectedBMSType == BMS_TYPE_JK) {
        doc["bmsType"] = "JK";
    } else if (detectedBMSType == BMS_TYPE_JBD) {
        doc["bmsType"] = "JBD";
    } else {
        doc["bmsType"] = "UNKNOWN";
    }
    doc["bmsName"] = targetName;
    
    Serial.printf("BMS Type: %s\n", doc["bmsType"].as<const char*>());
    Serial.printf("BMS Name: %s\n", targetName.c_str());
    Serial.printf("BMS стан: %s\n", bmsConnected ? "підключено" : "не підключено");
    
    if (bmsData.hasData) {
        Serial.println(">> Додаємо дані BMS до JSON...");
        doc["totalVoltage"] = bmsData.totalVoltage;
        doc["current"] = bmsData.current;
        doc["power"] = bmsData.power;
        doc["mosTemp"] = bmsData.mosTemp;
        doc["soc"] = bmsData.soc;
        doc["remainingCap"] = bmsData.remainingCap;
        doc["nominalCap"] = bmsData.nominalCap;
        doc["cycles"] = bmsData.cycles;
        doc["activeCells"] = bmsData.activeCells;
        
        JsonArray cells = doc.createNestedArray("cellVoltages");
        for (int i = 0; i < 24; i++) {
            if (bmsData.cellVoltage[i] > 0.5f) {
                cells.add(bmsData.cellVoltage[i]);
            }
        }
        
        if (bmsData.tempSensorCount > 0) {
            JsonArray temps = doc.createNestedArray("temperatures");
            for (int i = 0; i < bmsData.tempSensorCount; i++) {
                temps.add(bmsData.temperatures[i]);
            }
        }
    } else {
        Serial.println(">> BMS дані відсутні, відправляємо тільки state");
    }
    
    String jsonString;
    serializeJson(doc, jsonString);
    
    Serial.println(">> JSON:");
    Serial.println(jsonString);
    Serial.printf(">> Розмір JSON: %d байт\n", jsonString.length());
    
    Serial.println(">> Відправка POST запиту...");
    int httpResponseCode = http.POST(jsonString);
    
    Serial.printf(">> HTTP код відповіді: %d\n", httpResponseCode);
    
    if (httpResponseCode > 0) {
        String response = http.getString();
        Serial.printf(">> Відповідь сервера (%d байт):\n", response.length());
        Serial.println(response);
    } else {
        Serial.printf("!! HTTP помилка: %s\n", http.errorToString(httpResponseCode).c_str());
    }
    
    http.end();
    Serial.println("====================================\n");
}

uint8_t jk_calculateCRC(const uint8_t* data, uint16_t len) {
    uint8_t crc = 0;
    for (uint16_t i = 0; i < len; i++) crc = (crc + data[i]) & 0xFF;
    return crc;
}

void jk_buildCommand(uint8_t* frame, uint8_t command) {
    memset(frame, 0, 20);
    frame[0]  = 0xAA;
    frame[1]  = 0x55;
    frame[2]  = 0x90;
    frame[3]  = 0xEB;
    frame[4]  = command;
    frame[5]  = 0x00;
    frame[19] = jk_calculateCRC(frame, 19);
}

void jk_parseFullFrame(const uint8_t* data) {
    uint8_t calcCRC = jk_calculateCRC(data, 299);
    if (calcCRC != data[299]) {
        Serial.printf("! JK CRC помилка: очікується 0x%02X, отримано 0x%02X\n",
                      calcCRC, data[299]);
    }

    uint8_t frameType = data[4];
    if (frameType != 0x02) {
        Serial.printf("! Тип фрейму 0x%02X - не cell info\n", frameType);
        return;
    }

    bmsData.bmsType = BMS_TYPE_JK;
    bmsData.bmsName = targetName;
    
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

    bmsData.current = current_raw * 0.001f;
    bmsData.power = bmsData.totalVoltage * bmsData.current;

    bmsData.lastUpdateMs = millis();
    bmsData.hasData      = true;

    Serial.println("=== JK BMS DATA ===");
    Serial.println("Клітинки:");
    for (int i = 0; i < 24; i++) {
        if (bmsData.cellVoltage[i] > 0.5f) {
            Serial.printf("  [%2d] %.3f V\n", i + 1, bmsData.cellVoltage[i]);
        }
    }

    Serial.printf("\nЗагальна:  %.3f V\n",  bmsData.totalVoltage);
    Serial.printf("Струм:     %.3f A\n",    bmsData.current);
    Serial.printf("Потужність:%.3f W\n",    bmsData.power);
    Serial.printf("MOS temp:  %.1f C\n",    bmsData.mosTemp);
    Serial.printf("SOC:       %d%%\n",      bmsData.soc);
    Serial.printf("Залишок:   %.3f Ah\n",   bmsData.remainingCap);
    Serial.printf("Ємність:   %.3f Ah\n",   bmsData.nominalCap);
    Serial.printf("Цикли:     %d\n",        bmsData.cycles);
    Serial.println("================================\n");
}

void jk_notifyCallback(BLERemoteCharacteristic* pChar,
                       uint8_t* pData, size_t length, bool isNotify) {
    for (size_t i = 0; i < length && i < 32; i++) Serial.printf("%02X ", pData[i]);
    if (length > 32) Serial.print("...");
    Serial.println();

    const uint8_t MARKER[4] = {0x55, 0xAA, 0xEB, 0x90};
    bool startsNewFrame = (length >= 4 &&
                           pData[0] == MARKER[0] && pData[1] == MARKER[1] &&
                           pData[2] == MARKER[2] && pData[3] == MARKER[3]);

    if (startsNewFrame) {
        if (jk_frameBufLen > 0 && jk_frameBufLen < JK_FRAME_SIZE) {
            Serial.printf("! Новий фрейм поки попередній неповний (%d байт)\n",
                          jk_frameBufLen);
        }
        jk_frameBufLen = 0;
    }

    if (jk_frameBufLen + length <= sizeof(jk_frameBuf)) {
        memcpy(jk_frameBuf + jk_frameBufLen, pData, length);
        jk_frameBufLen += length;
    } else {
        Serial.println("! Переповнення буфера - скидаємо");
        jk_frameBufLen = 0;
        return;
    }

    if (jk_frameBufLen >= JK_FRAME_SIZE) {
        if (jk_frameBuf[0] == MARKER[0] && jk_frameBuf[1] == MARKER[1] &&
            jk_frameBuf[2] == MARKER[2] && jk_frameBuf[3] == MARKER[3]) {
            Serial.printf(">> JK Фрейм зібрано (%d байт), парсимо...\n", JK_FRAME_SIZE);
            jk_parseFullFrame(jk_frameBuf);
        } else {
            Serial.println("! Маркер не на початку буфера - скидаємо");
        }
        if (jk_frameBufLen > JK_FRAME_SIZE) {
            memmove(jk_frameBuf, jk_frameBuf + JK_FRAME_SIZE, jk_frameBufLen - JK_FRAME_SIZE);
            jk_frameBufLen -= JK_FRAME_SIZE;
        } else {
            jk_frameBufLen = 0;
        }
    } else {
        Serial.printf("   JK буфер: %d/%d байт\n", jk_frameBufLen, JK_FRAME_SIZE);
    }
}

uint16_t jbd_calculateChecksum(const uint8_t* data, uint16_t len) {
    uint16_t checksum = 0x10000;
    for (uint16_t i = 0; i < len; i++) {
        checksum -= data[i];
    }
    return checksum & 0xFFFF;
}

bool jbd_verifyChecksum(const uint8_t* data, uint16_t totalLen) {
    if (totalLen < 7) return false;
    
    uint8_t dataLen = data[3];
    uint16_t checksumIndex = 4 + dataLen;
    
    if (checksumIndex + 1 >= totalLen) return false;
    
    uint16_t receivedChecksum = (data[checksumIndex] << 8) | data[checksumIndex + 1];
    uint16_t calculatedChecksum = jbd_calculateChecksum(data + 3, dataLen + 1);
    
    return receivedChecksum == calculatedChecksum;
}

void jbd_parseGeneralInfo(const uint8_t* data) {
    Serial.println("\n=== JBD BMS ЗАГАЛЬНА ІНФОРМАЦІЯ (0x03) ===");
    
    bmsData.bmsType = BMS_TYPE_JBD;
    bmsData.bmsName = targetName;
    
    bmsData.totalVoltage = (((uint16_t)data[4] << 8) | data[5]) * 0.01f;
    Serial.printf("🔋 Загальна напруга: %.2f V\n", bmsData.totalVoltage);
    
    int16_t currentRaw = (int16_t)(((uint16_t)data[6] << 8) | data[7]);
    if (currentRaw > 32767) currentRaw = currentRaw - 65536;
    bmsData.current = currentRaw * 0.01f;
    Serial.printf("⚡ Струм: %.2f A\n", bmsData.current);
    
    bmsData.power = bmsData.totalVoltage * bmsData.current;
    Serial.printf("⚡ Потужність: %.2f W\n", bmsData.power);
    
    bmsData.remainingCap = (((uint16_t)data[8] << 8) | data[9]) * 0.01f;
    Serial.printf("📦 Залишкова ємність: %.2f Ah\n", bmsData.remainingCap);
    
    bmsData.nominalCap = (((uint16_t)data[10] << 8) | data[11]) * 0.01f;
    Serial.printf("📦 Номінальна ємність: %.2f Ah\n", bmsData.nominalCap);
    
    bmsData.cycles = ((uint16_t)data[12] << 8) | data[13];
    Serial.printf("🔄 Цикли: %d\n", bmsData.cycles);
    
    if (data[3] > 20) {
        bmsData.soc = data[23];
        Serial.printf("📊 SOC: %d%%\n", bmsData.soc);
        
        uint8_t cellCount = data[25];
        bmsData.activeCells = cellCount;
        Serial.printf("🔢 Кількість комірок: %d\n", cellCount);
        
        uint8_t tempSensors = data[26];
        bmsData.tempSensorCount = tempSensors;
        Serial.printf("🌡️ Температурні датчики: %d\n", tempSensors);
        
        for (int i = 0; i < tempSensors && i < 3; i++) {
            if (27 + i*2 + 1 < data[3] + 4) {
                uint16_t tempRaw = ((uint16_t)data[27 + i*2] << 8) | data[28 + i*2];
                bmsData.temperatures[i] = (tempRaw - 2731) / 10.0f;
                Serial.printf("  Датчик %d: %.1f°C\n", i+1, bmsData.temperatures[i]);
            }
        }
        
        if (tempSensors > 0) {
            bmsData.mosTemp = bmsData.temperatures[0];
        }
    }
    
    bmsData.lastUpdateMs = millis();
    bmsData.hasData = true;
    
    Serial.println("==========================================\n");
}

void jbd_parseCellVoltages(const uint8_t* data) {
    Serial.println("\n=== JBD BMS НАПРУГА КОМІРОК (0x04) ===");
    
    uint8_t cellCount = data[3] / 2;
    Serial.printf("🔢 Кількість комірок: %d\n", cellCount);
    
    for (int i = 0; i < cellCount && i < 24; i++) {
        uint16_t idx = 4 + i * 2;
        if (idx + 1 < data[3] + 4) {
            uint16_t millivolts = ((uint16_t)data[idx] << 8) | data[idx + 1];
            bmsData.cellVoltage[i] = millivolts / 1000.0f;
            Serial.printf("  Комірка %2d: %.3f V\n", i + 1, bmsData.cellVoltage[i]);
        }
    }
    
    Serial.println("=====================================\n");
}

void jbd_notifyCallback(BLERemoteCharacteristic* pChar,
                        uint8_t* pData, size_t length, bool isNotify) {
    Serial.printf("📥 JBD Отримано %d байтів: ", length);
    for (size_t i = 0; i < length && i < 32; i++) Serial.printf("%02X ", pData[i]);
    if (length > 32) Serial.print("...");
    Serial.println();
    
    if (jbd_dataError) {
        Serial.println("⚠️ Є помилка даних, пропускаємо");
        return;
    }
    
    if (jbd_frameBufLen == 0) {
        if (pData[0] == 0xDD) {
            if (length > 2) {
                jbd_dataError = (pData[2] != 0);
                if (pData[2] != 0) {
                    Serial.printf("⚠️ Статус помилки: 0x%02X\n", pData[2]);
                }
            }
            
            if (length > 3) {
                jbd_expectedLen = pData[3] + 7;
                Serial.printf("📏 Очікується %d байтів\n", jbd_expectedLen);
            }
            
            if (!jbd_dataError) {
                memcpy(jbd_frameBuf, pData, length);
                jbd_frameBufLen = length;
            }
        }
    } else {
        if (jbd_frameBufLen + length <= sizeof(jbd_frameBuf)) {
            memcpy(jbd_frameBuf + jbd_frameBufLen, pData, length);
            jbd_frameBufLen += length;
        } else {
            Serial.println("❌ Переповнення буфера JBD");
            jbd_frameBufLen = 0;
            jbd_dataError = true;
            return;
        }
    }
    
    if (!jbd_dataError && jbd_frameBufLen > 0 && jbd_frameBufLen >= jbd_expectedLen) {
        Serial.println("\n✅ ПОВНИЙ JBD ПАКЕТ ОТРИМАНО!");
        Serial.printf("📋 Дані (%d байтів): ", jbd_frameBufLen);
        for (int i = 0; i < jbd_frameBufLen; i++) {
            Serial.printf("%02X ", jbd_frameBuf[i]);
        }
        Serial.println();
        
        if (jbd_verifyChecksum(jbd_frameBuf, jbd_frameBufLen)) {
            Serial.println("✅ Контрольна сума збігається");
            
            uint8_t command = jbd_frameBuf[1];
            if (command == 0x03) {
                jbd_parseGeneralInfo(jbd_frameBuf);
            } else if (command == 0x04) {
                jbd_parseCellVoltages(jbd_frameBuf);
            }
        } else {
            Serial.println("❌ Помилка контрольної суми");
        }
        
        jbd_frameBufLen = 0;
        jbd_expectedLen = 0;
        jbd_dataError = false;
    }
}

BMSType detectBMSType(const String& name) {
    if (name.length() == 0) return BMS_TYPE_UNKNOWN;
    
    String upper = name;
    upper.toUpperCase();
    
    if (upper.indexOf("EVEREST") < 0) {
        return BMS_TYPE_UNKNOWN;
    }
    
    if (upper.indexOf("-JK-") >= 0 || upper.indexOf("JK-") >= 0) {
        return BMS_TYPE_JK;
    }
    
    if (upper.indexOf("-JBD-") >= 0 || upper.indexOf("JBD-") >= 0) {
        return BMS_TYPE_JBD;
    }
    
    if (upper.indexOf("XIAOXI") >= 0) {
        return BMS_TYPE_JBD;
    }
    
    return BMS_TYPE_UNKNOWN;
}

bool waitBeforeConnect = false;
unsigned long deviceFoundTime = 0;
const unsigned long connectDelay = 10000;

class MyAdvertisedDeviceCallbacks : public BLEAdvertisedDeviceCallbacks {
    void onResult(BLEAdvertisedDevice advertisedDevice) override {
        String name = advertisedDevice.getName().c_str();
        String addr = advertisedDevice.getAddress().toString().c_str();
        Serial.printf("  %-32s  [%s]\n", name.c_str(), addr.c_str());
        
        BMSType bmsType = detectBMSType(name);
        
        if (bmsType != BMS_TYPE_UNKNOWN) {
            const char* typeStr = (bmsType == BMS_TYPE_JK) ? "JK" : "JBD";
            Serial.printf("\n>> Знайдено BMS %s: %s (%s)\n", typeStr, name.c_str(), addr.c_str());
            deviceFoundTime = millis();
            waitBeforeConnect = true;
            targetAddress = addr;
            targetName = name;
            detectedBMSType = bmsType;
            deviceFound = true;
            advertisedDevice.getScan()->stop();
        }
    }
};

bool connectToBMS(const String& address, BMSType bmsType) {
    Serial.printf(">> Підключення до %s BMS %s...\n", 
                  (bmsType == BMS_TYPE_JK) ? "JK" : "JBD", address.c_str());

    pClient = BLEDevice::createClient();
    if (!pClient->connect(BLEAddress(address.c_str()))) {
        Serial.println("!! Не вдалося підключитися");
        return false;
    }
    Serial.println(">> Підключено!");
    
    if (bmsType == BMS_TYPE_JK) {
        Serial.println(">> Запит MTU 512 для JK...");
        pClient->setMTU(512);
        delay(1000);
        
        int actualMTU = pClient->getMTU();
        Serial.printf(">> Фактичний MTU=%d\n", actualMTU);

        pRemoteService = pClient->getService(jk_serviceUUID);
        if (!pRemoteService) {
            Serial.println("!! JK Сервіс 0xFFE0 не знайдено");
            pClient->disconnect();
            return false;
        }

        pRemoteCharacteristic = pRemoteService->getCharacteristic(jk_charUUID);
        if (!pRemoteCharacteristic) {
            Serial.println("!! JK Характеристика не знайдена");
            pClient->disconnect();
            return false;
        }

        if (pRemoteCharacteristic->canNotify()) {
            pRemoteCharacteristic->registerForNotify(jk_notifyCallback);
            Serial.println(">> JK Підписано на нотифікації");
        } else {
            Serial.println("!! JK Notify не підтримується");
            return false;
        }
        
    } else if (bmsType == BMS_TYPE_JBD) {
        Serial.println(">> Запит MTU 256 для JBD...");
        pClient->setMTU(256);
        delay(500);

        pRemoteService = pClient->getService(jbd_serviceUUID);
        if (!pRemoteService) {
            Serial.println("!! JBD Сервіс 0xFF00 не знайдено");
            pClient->disconnect();
            return false;
        }

        pRemoteCharacteristic = pRemoteService->getCharacteristic(jbd_charRxUUID);
        if (!pRemoteCharacteristic) {
            Serial.println("!! JBD RX Характеристика не знайдена");
            pClient->disconnect();
            return false;
        }

        pRemoteCharTx = pRemoteService->getCharacteristic(jbd_charTxUUID);
        if (!pRemoteCharTx) {
            Serial.println("!! JBD TX Характеристика не знайдена");
            pClient->disconnect();
            return false;
        }

        if (pRemoteCharacteristic->canNotify()) {
            pRemoteCharacteristic->registerForNotify(jbd_notifyCallback);
            Serial.println(">> JBD Підписано на нотифікації (RX)");
        } else {
            Serial.println("!! JBD Notify не підтримується");
            return false;
        }
    }

    return true;
}

void sendCommand_JK(uint8_t command) {
    if (!pClient || !pClient->isConnected() || !pRemoteCharacteristic) {
        Serial.println("!! JK не підключено");
        return;
    }
    uint8_t frame[20];
    jk_buildCommand(frame, command);
    Serial.printf(">> JK TX 0x%02X\n", command);
    pRemoteCharacteristic->writeValue(frame, 20, false);
}

void sendCommand_JBD(const uint8_t* command, size_t length) {
    if (!pClient || !pClient->isConnected() || !pRemoteCharTx) {
        Serial.println("!! JBD не підключено");
        return;
    }
    Serial.printf(">> JBD TX (%d байтів): ", length);
    for (size_t i = 0; i < length; i++) {
        Serial.printf("%02X ", command[i]);
    }
    Serial.println();
    pRemoteCharTx->writeValue((uint8_t*)command, length, false);
}

void startScanning() {
    if (pScan == nullptr) {
        Serial.println("!! pScan не ініціалізовано");
        return;
    }
    
    deviceFound = false;
    targetAddress = "";
    targetName = "";
    detectedBMSType = BMS_TYPE_UNKNOWN;
    currentState = STATE_SCANNING;
    lastScanStartMs = millis();
    
    Serial.println("\n>> Початок сканування BLE (шукаємо EVEREST-JK-* або EVEREST-JBD-*)...");
    pScan->start(scanDuration / 1000, false);
}

void setup() {
    Serial.begin(115200);
    delay(500);
    Serial.println("\n=== MULTI-VENDOR BMS ESP32 WT32-ETH01 ===");
    Serial.println("=== Підтримка: JK BMS + JBD/XiaoXiang BMS ===\n");
    
    bmsData.reset();

    Serial.println(">> Налаштування Ethernet...");
    Network.onEvent(onEthEvent);
    Serial.println(">> Запуск ETH.begin()...");
    ETH.begin(ETH_PHY_LAN8720, 1, 23, 18, 16, ETH_CLOCK_GPIO0_IN);
    
    Serial.println(">> Очікування підключення Ethernet (10 сек)...");
    for (int i = 0; i < 20; i++) {
        delay(500);
        if (ETH.linkUp()) {
            Serial.println(">> Ethernet link UP!");
            break;
        }
        Serial.print(".");
    }
    Serial.println();
    
    if (ETH.linkUp()) {
        Serial.println(">> Налаштування статичного IP...");
        ETH.config(local_IP, gateway, subnet);
        for (int i = 0; i < 20; i++) {
            delay(500);
            if (ETH.localIP() != IPAddress(0, 0, 0, 0)) {
                Serial.printf(">> IP отримано: %s\n", ETH.localIP().toString().c_str());
                eth_connected = true;
                break;
            }
            Serial.print(".");
        }
        Serial.println();
    } else {
        Serial.println("!! Ethernet link DOWN - перевірте кабель!");
    }
    
    Serial.println("\n=== Статус Ethernet ===");
    Serial.printf("Link: %s\n", ETH.linkUp() ? "UP" : "DOWN");
    Serial.printf("IP: %s\n", ETH.localIP().toString().c_str());
    Serial.printf("Gateway: %s\n", ETH.gatewayIP().toString().c_str());
    Serial.printf("Subnet: %s\n", ETH.subnetMask().toString().c_str());
    Serial.printf("MAC: %s\n", ETH.macAddress().c_str());
    Serial.printf("Speed: %d Mbps\n", ETH.linkSpeed());
    Serial.printf("Full Duplex: %s\n", ETH.fullDuplex() ? "YES" : "NO");
    Serial.println("=======================\n");
    
    BLEDevice::init("ESP32_BMS_MultiVendor");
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
    
    static unsigned long lastEthCheck = 0;
    if (now - lastEthCheck > 30000) {
        Serial.printf("\n=== Статус ===\n");
        Serial.printf("Ethernet: %s\n", eth_connected ? "підключено" : "НЕ підключено");
        if (eth_connected) {
            Serial.printf("IP: %s\n", ETH.localIP().toString().c_str());
        }
        Serial.printf("BMS Type: %s\n", 
                     detectedBMSType == BMS_TYPE_JK ? "JK" : 
                     detectedBMSType == BMS_TYPE_JBD ? "JBD" : "UNKNOWN");
        Serial.printf("BMS Name: %s\n", targetName.c_str());
        Serial.printf("BMS стан: %d (0=SCAN, 1=CONN, 2=CONNECTED, 3=DISC)\n", currentState);
        Serial.printf("BMS дані: %s\n", bmsData.hasData ? "є" : "немає");
        Serial.printf("Наступна HTTP відправка через: %lu сек\n", 
                     (httpSendInterval - (now - lastHttpSendMs)) / 1000);
        Serial.println("===============\n");
        lastEthCheck = now;
    }
    
    if (now - lastHttpSendMs >= httpSendInterval) {
        Serial.println("\n>> Час для HTTP відправки!");
        sendDataToServer();
        lastHttpSendMs = now;
    }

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
            if (connectToBMS(targetAddress, detectedBMSType)) {
                Serial.println(">> Підключено успішно!");
                currentState = STATE_CONNECTED;
                delay(500);
                
                if (detectedBMSType == BMS_TYPE_JK) {
                    sendCommand_JK(JK_COMMAND_DEVICE_INFO);
                } else if (detectedBMSType == BMS_TYPE_JBD) {
                    sendCommand_JBD(JBD_CMD_GEN, 7);
                }
                
                lastRequestMs = millis();
                requestStep = 0;
                
                Serial.println("\n>> Тестова HTTP відправка після підключення...");
                delay(2000);
                sendDataToServer();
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
            
            if (detectedBMSType == BMS_TYPE_JK) {
                if (requestStep == 0 && now - lastRequestMs > 10000) {
                    sendCommand_JK(JK_COMMAND_CELL_INFO);
                    lastRequestMs = now;
                    requestStep = 1;
                } else if (requestStep >= 1 && now - lastRequestMs > 10000) {
                    sendCommand_JK(JK_COMMAND_CELL_INFO);
                    lastRequestMs = now;
                }
            } else if (detectedBMSType == BMS_TYPE_JBD) {
                if (requestStep == 0 && now - lastRequestMs > 5000) {
                    sendCommand_JBD(JBD_CMD_GEN, 7);
                    lastRequestMs = now;
                    requestStep = 1;
                } else if (requestStep == 1 && now - lastRequestMs > 5000) {
                    sendCommand_JBD(JBD_CMD_CELLS, 7);
                    lastRequestMs = now;
                    requestStep = 0; 
                }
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
            pRemoteCharTx = nullptr;
            deviceFound = false;
            targetAddress = "";
            targetName = "";
            detectedBMSType = BMS_TYPE_UNKNOWN;
            jk_frameBufLen = 0;
            jbd_frameBufLen = 0;
            jbd_dataError = false;
            requestStep = 0;
            Serial.println(">> Повернення до сканування через 2 сек...");
            delay(2000);
            startScanning();
            break;
    }
    
    delay(10);
}
