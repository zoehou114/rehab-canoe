/*
  Canoe Paddle — M5StickC Plus 1.1 / M5Unified
  Prototype BLE sensor transmitter for rehab-canoe game-ble-v34.html.

  At startup, keep the device still until READY appears.
  Button A restarts gyro zero calibration. Do not move during calibration.
  This sketch sends raw accelerometer and bias-corrected gyroscope values;
  stroke direction and counting are determined by the paired game page.
*/
#include <M5Unified.h>
#include <BLEDevice.h>
#include <BLEUtils.h>
#include <BLEServer.h>
#include <BLE2902.h>
#include <math.h>

static const char* DEVICE_NAME = "Canoe-Paddle";
static const char* SERVICE_UUID = "9b8c0001-75a8-4b45-a6f5-38fce870bb10";
static const char* DATA_UUID    = "9b8c0002-75a8-4b45-a6f5-38fce870bb10";
static const uint32_t PERIOD_MS = 20; // 50 Hz
static const int CAL_SAMPLES = 100;

BLECharacteristic* imuCharacteristic = nullptr;
volatile bool connected = false;
volatile bool restartAdvert = false;
bool calibrated = false;
int stableSamples = 0;
float gyroSum[3] = {0, 0, 0};
float gyroBias[3] = {0, 0, 0};
float ax = 0, ay = 0, az = 0, gx = 0, gy = 0, gz = 0;
uint16_t seqNo = 0;
uint32_t lastSample = 0, lastScreen = 0, lastSerial = 0, calibrationStart = 0;

class PaddleServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer*) override { connected = true; }
  void onDisconnect(BLEServer*) override { connected = false; restartAdvert = true; }
};

void restartCalibration() {
  calibrated = false;
  stableSamples = 0;
  for (int i = 0; i < 3; ++i) { gyroSum[i] = 0; gyroBias[i] = 0; }
  calibrationStart = millis();
}

int16_t scaledI16(float value, float factor) {
  if (!isfinite(value)) return 0;
  float v = value * factor;
  if (v > 32767.0f) v = 32767.0f;
  if (v < -32768.0f) v = -32768.0f;
  return (int16_t)lroundf(v);
}

void write16(uint8_t* buf, int offset, int16_t value) {
  uint16_t u = (uint16_t)value;
  buf[offset] = (uint8_t)(u & 0xff);
  buf[offset + 1] = (uint8_t)(u >> 8);
}

void sendSample() {
  // Exact format expected by the existing v3.4 Web Bluetooth parser:
  // seq u16 LE; flags u8; version u8; reserved u16;
  // ax ay az int16 LE (milli-g); gx gy gz int16 LE (0.1 degrees/s).
  uint8_t p[18] = {};
  write16(p, 0, (int16_t)seqNo++);
  p[2] = calibrated ? 1 : 0;
  p[3] = 1;
  write16(p, 6,  scaledI16(ax, 1000.0f));
  write16(p, 8,  scaledI16(ay, 1000.0f));
  write16(p, 10, scaledI16(az, 1000.0f));
  write16(p, 12, scaledI16(gx - gyroBias[0], 10.0f));
  write16(p, 14, scaledI16(gy - gyroBias[1], 10.0f));
  write16(p, 16, scaledI16(gz - gyroBias[2], 10.0f));
  imuCharacteristic->setValue(p, sizeof(p));
  if (connected) imuCharacteristic->notify();
}

void setup() {
  auto cfg = M5.config();
  M5.begin(cfg);
  Serial.begin(115200);
  M5.Display.setRotation(1);
  M5.Display.setTextSize(2);
  M5.Display.setTextColor(TFT_WHITE, TFT_BLACK);
  M5.Display.fillScreen(TFT_BLACK);
  M5.Display.setCursor(4, 8);
  M5.Display.println("CANOE PADDLE");
  M5.Display.println("Keep still...");

  BLEDevice::init(DEVICE_NAME);
  BLEServer* server = BLEDevice::createServer();
  server->setCallbacks(new PaddleServerCallbacks());
  BLEService* service = server->createService(SERVICE_UUID);
  imuCharacteristic = service->createCharacteristic(
    DATA_UUID, BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY);
  imuCharacteristic->addDescriptor(new BLE2902());
  service->start();
  BLEAdvertising* advertising = BLEDevice::getAdvertising();
  advertising->addServiceUUID(SERVICE_UUID);
  advertising->setScanResponse(true);
  BLEDevice::startAdvertising();
  restartCalibration();
}

void loop() {
  M5.update();
  if (M5.BtnA.wasPressed()) restartCalibration();
  if (restartAdvert) {
    restartAdvert = false;
    BLEDevice::startAdvertising();
  }

  const uint32_t now = millis();
  if ((uint32_t)(now - lastSample) < PERIOD_MS) { delay(1); return; }
  lastSample = now;
  if (!M5.Imu.update()) {
    if ((uint32_t)(now - lastScreen) >= 500) {
      lastScreen = now;
      M5.Display.fillScreen(TFT_BLACK);
      M5.Display.setCursor(4, 8);
      M5.Display.println("IMU NO DATA");
      M5.Display.println("Check board/library");
    }
    return;
  }

  auto d = M5.Imu.getImuData();
  ax = d.accel.x; ay = d.accel.y; az = d.accel.z;
  gx = d.gyro.x; gy = d.gyro.y; gz = d.gyro.z;

  if (!calibrated) {
    const float ag = sqrtf(ax*ax + ay*ay + az*az);
    const float rate = sqrtf(gx*gx + gy*gy + gz*gz);
    const bool still = isfinite(ag) && isfinite(rate) &&
                       ag > 0.80f && ag < 1.20f && rate < 15.0f;
    if (!still) {
      stableSamples = 0;
      gyroSum[0] = gyroSum[1] = gyroSum[2] = 0;
    } else {
      gyroSum[0] += gx; gyroSum[1] += gy; gyroSum[2] += gz;
      if (++stableSamples >= CAL_SAMPLES) {
        for (int i = 0; i < 3; ++i) gyroBias[i] = gyroSum[i] / stableSamples;
        calibrated = true;
      }
    }
  }

  sendSample();
  if ((uint32_t)(now - lastScreen) >= 200) {
    lastScreen = now;
    M5.Display.fillScreen(TFT_BLACK);
    M5.Display.setCursor(4, 5);
    M5.Display.println("CANOE PADDLE");
    M5.Display.printf("BLE: %s\n", connected ? "CONNECTED" : "WAITING");
    if (!calibrated) {
      M5.Display.printf("CAL %d%%\n", stableSamples);
      M5.Display.println("Keep still!");
    } else {
      float speed = sqrtf((gx-gyroBias[0])*(gx-gyroBias[0]) +
                          (gy-gyroBias[1])*(gy-gyroBias[1]) +
                          (gz-gyroBias[2])*(gz-gyroBias[2]));
      M5.Display.println("READY");
      M5.Display.printf("Gyro %.0f d/s\n", speed);
      M5.Display.println("A: recalibrate");
    }
  }
  if ((uint32_t)(now - lastSerial) >= 200) {
    lastSerial = now;
    Serial.printf("ready=%d ax=%.3f ay=%.3f az=%.3f gx=%.1f gy=%.1f gz=%.1f\n",
      calibrated, ax, ay, az, gx-gyroBias[0], gy-gyroBias[1], gz-gyroBias[2]);
  }
}
