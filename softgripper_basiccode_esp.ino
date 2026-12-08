#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#include "HX711.h"

#define SERVICE_UUID           "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
#define CHARACTERISTIC_UUID_RX "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"
#define CHARACTERISTIC_UUID_TX "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"

// --- LÁBKIOSZTÁS ---
const int PIN_MOTOR_PWM = 25;
const int PIN_MOTOR_DIR = 26;

const int PIN_HX1_DT  = 16;
const int PIN_HX1_SCK = 17;

const int PIN_HX2_DT  = 18;
const int PIN_HX2_SCK = 19;

const int PIN_BTN_KI  = 32;
const int PIN_BTN_BE  = 33;
const int PIN_POT     = 34;

BLEServer *pServer = nullptr;
BLECharacteristic *pTxCharacteristic = nullptr;
bool deviceConnected = false;
bool oldDeviceConnected = false;

HX711 scale1;
HX711 scale2;

float calibration_factor1 = 420.0;
float calibration_factor2 = 420.0;

int motorSpeed = 200;
unsigned long lastSendTime = 0;
const unsigned long sendInterval = 200;

void sendBLEMessage(const String &msg) {
  if (deviceConnected && pTxCharacteristic != nullptr) {
    pTxCharacteristic->setValue((uint8_t*)msg.c_str(), msg.length());
    pTxCharacteristic->notify();
  }
}

void motorOut() {
  digitalWrite(PIN_MOTOR_DIR, HIGH);
  analogWrite(PIN_MOTOR_PWM, motorSpeed);
  sendBLEMessage(">> Motor: KI\n");
}

void motorIn() {
  digitalWrite(PIN_MOTOR_DIR, LOW);
  analogWrite(PIN_MOTOR_PWM, motorSpeed);
  sendBLEMessage(">> Motor: BE\n");
}

void motorStop() {
  analogWrite(PIN_MOTOR_PWM, 0);
  sendBLEMessage(">> Motor: ALLJ\n");
}

void handleCommand(char cmd) {
  switch (cmd) {
    case '1': case 'k': case 'K': motorOut(); break;
    case '2': case 'b': case 'B': motorIn(); break;
    case '0': case 's': case 'S': motorStop(); break;
    case 't': case 'T':
      if (scale1.is_ready()) scale1.tare();
      if (scale2.is_ready()) scale2.tare();
      sendBLEMessage(">> Merlegek nullazva\n");
      break;
    case '+':
      motorSpeed = min(255, motorSpeed + 25);
      sendBLEMessage(">> Sebesseg: " + String(motorSpeed) + "\n");
      break;
    case '-':
      motorSpeed = max(50, motorSpeed - 25);
      sendBLEMessage(">> Sebesseg: " + String(motorSpeed) + "\n");
      break;
  }
}

class MyServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer* pServer) override {
    deviceConnected = true;
  }
  void onDisconnect(BLEServer* pServer) override {
    deviceConnected = false;
    motorStop();
  }
};

class MyCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *pCharacteristic) override {
    uint8_t* data = pCharacteristic->getData();
    size_t len = pCharacteristic->getLength();
    if (len > 0 && data != nullptr) {
      for (size_t i = 0; i < len; i++) {
        handleCommand((char)data[i]);
      }
    }
  }
};

void setup() {
  Serial.begin(115200);

  pinMode(PIN_MOTOR_PWM, OUTPUT);
  pinMode(PIN_MOTOR_DIR, OUTPUT);
  motorStop();

  pinMode(PIN_BTN_KI, INPUT_PULLUP);
  pinMode(PIN_BTN_BE, INPUT_PULLUP);
  pinMode(PIN_POT, INPUT);

  scale1.begin(PIN_HX1_DT, PIN_HX1_SCK);
  scale2.begin(PIN_HX2_DT, PIN_HX2_SCK);
  scale1.set_scale(calibration_factor1);
  scale2.set_scale(calibration_factor2);
  
  delay(200);
  if (scale1.is_ready()) scale1.tare();
  if (scale2.is_ready()) scale2.tare();

  BLEDevice::init("ESP32_Gripper");
  pServer = BLEDevice::createServer();
  pServer->setCallbacks(new MyServerCallbacks());

  BLEService *pService = pServer->createService(SERVICE_UUID);

  pTxCharacteristic = pService->createCharacteristic(
    CHARACTERISTIC_UUID_TX,
    BLECharacteristic::PROPERTY_NOTIFY
  );
  pTxCharacteristic->addDescriptor(new BLE2902());

  BLECharacteristic *pRxCharacteristic = pService->createCharacteristic(
    CHARACTERISTIC_UUID_RX,
    BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR
  );
  pRxCharacteristic->setCallbacks(new MyCallbacks());

  pService->start();
  pServer->getAdvertising()->start();
}

void loop() {
  if (!deviceConnected && oldDeviceConnected) {
    delay(500);
    pServer->startAdvertising();
    oldDeviceConnected = deviceConnected;
  }
  if (deviceConnected && !oldDeviceConnected) {
    oldDeviceConnected = deviceConnected;
  }

  if (digitalRead(PIN_BTN_KI) == LOW) {
    motorOut();
    while (digitalRead(PIN_BTN_KI) == LOW) { delay(10); }
    motorStop();
  } else if (digitalRead(PIN_BTN_BE) == LOW) {
    motorIn();
    while (digitalRead(PIN_BTN_BE) == LOW) { delay(10); }
    motorStop();
  }

  if (deviceConnected && (millis() - lastSendTime >= sendInterval)) {
    lastSendTime = millis();

    long raw1 = 0;
    float w1 = 0.0;
    if (scale1.is_ready()) {
      raw1 = scale1.read();
      w1 = (raw1 - scale1.get_offset()) / calibration_factor1;
    }

    long raw2 = 0;
    float w2 = 0.0;
    if (scale2.is_ready()) {
      raw2 = scale2.read();
      w2 = (raw2 - scale2.get_offset()) / calibration_factor2;
    }

    int potRaw = analogRead(PIN_POT);
    float pos = (potRaw / 4095.0) * 30.0;

    // Kiegészített adatcsomag RAW értékekkel és nyers potméterrel
    String payload = "M1:" + String(w1, 1) + "|R1:" + String(raw1) +
                     "|M2:" + String(w2, 1) + "|R2:" + String(raw2) +
                     "|P:" + String(pos, 1) + "|PR:" + String(potRaw) + "\n";
    sendBLEMessage(payload);
  }
}