// M5StickC Plus (not Plus2) - Canoe BLE IMU v1
// Arduino IDE: M5StickCPlus board + M5StickCPlus library.
// A (front) recalibrates; B rotates the portrait screen.
// Data: 18 bytes little endian, 50 Hz nominal.
#include <M5StickCPlus.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#include <math.h>

#define SERVICE_UUID "9b8c0001-75a8-4b45-a6f5-38fce870bb10"
#define DATA_UUID    "9b8c0002-75a8-4b45-a6f5-38fce870bb10"

BLECharacteristic *imuChar = nullptr;
volatile bool connected = false;
volatile bool restartAdvertising = false;
uint16_t seq = 0;
float a[3] = {0}, g[3] = {0}, bias[3] = {0}, filtered[3] = {0};
float sum[3] = {0}, sumSq[3] = {0}, speed = 0, volts = 0;
bool calibrating = true, calibrated = false, calFailed = false;
uint32_t calStart = 0, nextSample = 0, lastScreen = 0, lastBattery = 0;
unsigned int samples = 0;
uint8_t rotation = 0;
const float alpha = 0.35f;

class ServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer*) override { connected = true; }
  void onDisconnect(BLEServer*) override {
    connected = false;
    restartAdvertising = true;
  }
};

void startCalibration() {
  calibrating = true;
  calibrated = false;
  calFailed = false;
  calStart = millis();
  samples = 0;
  speed = 0;
  for (int i = 0; i < 3; ++i) {
    sum[i] = 0;
    sumSq[i] = 0;
    filtered[i] = 0;
  }
  M5.Lcd.fillScreen(BLACK);
}

void put16(uint8_t* p, uint16_t v) {
  p[0] = v & 0xff;
  p[1] = v >> 8;
}
int16_t quant(float v, float scale) {
  if (!isfinite(v)) return 0;
  float n = v * scale;
  if (n > 32767) n = 32767;
  if (n < -32768) n = -32768;
  return (int16_t)lroundf(n);
}

void sendPacket() {
  // 0-1 sequence; 2 flags (ready=1, calibrating=2, failed=4);
  // 3 protocol version; 4-5 battery mV;
  // 6-11 acceleration mg; 12-17 filtered angular velocity 0.1 deg/s.
  uint8_t p[18] = {0};
  put16(p, seq++);
  p[2] = (calibrated ? 1 : 0) | (calibrating ? 2 : 0) | (calFailed ? 4 : 0);
  p[3] = 1;
  put16(p+4, (uint16_t)quant(volts, 1000));
  for (int i = 0; i < 3; ++i) {
    put16(p+6+i*2, (uint16_t)quant(a[i], 1000));
    put16(p+12+i*2, (uint16_t)quant(filtered[i], 10));
  }
  if (connected) {
    imuChar->setValue(p, sizeof(p));
    imuChar->notify();
  }
}

void drawScreen() {
  M5.Lcd.setCursor(5, 8);
  M5.Lcd.setTextColor(CYAN, BLACK);
  M5.Lcd.setTextSize(2);
  M5.Lcd.println("PADDLE");
  M5.Lcd.setCursor(5, 36);
  M5.Lcd.setTextColor(connected ? GREEN : YELLOW, BLACK);
  M5.Lcd.println(connected ? "BLE: ON   " : "BLE: WAIT ");
  M5.Lcd.setCursor(5, 64);
  M5.Lcd.setTextColor(WHITE, BLACK);
  if (calibrating) {
    M5.Lcd.println("KEEP STILL");
    M5.Lcd.printf("Cal: %3d%% \n", (int)min(100UL, (millis()-calStart)*100UL/4000UL));
    M5.Lcd.println("          ");
  } else if (calFailed) {
    M5.Lcd.setTextColor(RED, BLACK);
    M5.Lcd.println("CAL FAILED");
    M5.Lcd.println("Keep still");
    M5.Lcd.println("Press A   ");
  } else {
    M5.Lcd.println("IMU READY ");
    M5.Lcd.setTextColor(speed < 3 ? GREEN : WHITE, BLACK);
    M5.Lcd.printf("%6.1f    \n", speed < 3 ? 0 : speed);
    M5.Lcd.println("deg/s     ");
  }
  M5.Lcd.setTextColor(WHITE, BLACK);
  M5.Lcd.setCursor(5, 145);
  M5.Lcd.printf("BAT %.2fV \n", volts);
  M5.Lcd.setTextSize(1);
  M5.Lcd.setCursor(5, 184);
  M5.Lcd.println("A: Calibrate");
  M5.Lcd.println("B: Flip display");
}

void setup() {
  M5.begin();
  M5.IMU.Init();
  Serial.begin(115200);
  M5.Lcd.setRotation(rotation);
  M5.Lcd.fillScreen(BLACK);
  BLEDevice::init("Canoe-Paddle");
  BLEServer *server = BLEDevice::createServer();
  server->setCallbacks(new ServerCallbacks());
  BLEService *service = server->createService(SERVICE_UUID);
  imuChar = service->createCharacteristic(DATA_UUID,
      BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY);
  imuChar->addDescriptor(new BLE2902());
  service->start();
  BLEAdvertising *ads = BLEDevice::getAdvertising();
  ads->addServiceUUID(SERVICE_UUID);
  ads->setScanResponse(true);
  BLEDevice::startAdvertising();
  volts = M5.Axp.GetBatVoltage();
  startCalibration();
  nextSample = millis();
}

void loop() {
  M5.update();
  if (M5.BtnA.wasPressed()) startCalibration();
  if (M5.BtnB.wasPressed()) {
    rotation = rotation == 0 ? 2 : 0;
    M5.Lcd.setRotation(rotation);
    M5.Lcd.fillScreen(BLACK);
  }
  if (restartAdvertising) {
    restartAdvertising = false;
    if (!connected) BLEDevice::startAdvertising();
  }
  uint32_t now = millis();
  if (now - lastBattery >= 1000) {
    lastBattery = now;
    volts = M5.Axp.GetBatVoltage();
  }
  if ((int32_t)(now - nextSample) >= 0) {
    nextSample += 20;
    if ((int32_t)(now - nextSample) >= 20) nextSample = now + 20;
    M5.IMU.getAccelData(&a[0], &a[1], &a[2]);
    M5.IMU.getGyroData(&g[0], &g[1], &g[2]);
    if (calibrating) {
      if (now - calStart >= 1000) {
        ++samples;
        for (int i = 0; i < 3; ++i) {
          sum[i] += g[i];
          sumSq[i] += g[i] * g[i];
        }
      }
      if (now - calStart >= 4000 && samples > 0) {
        bool stable = samples >= 80;
        for (int i = 0; i < 3; ++i) {
          float average = sum[i]/samples;
          float variance = fmaxf(0, sumSq[i]/samples-average*average);
          if (variance > 25 || fabsf(average) > 60) stable = false;
          bias[i] = average;
        }
        calibrated = stable;
        calFailed = !stable;
        calibrating = false;
        M5.Lcd.fillScreen(BLACK);
      }
    } else if (calibrated) {
      speed = 0;
      for (int i=0; i<3; ++i) {
        filtered[i] += alpha * (g[i]-bias[i]-filtered[i]);
        speed += filtered[i]*filtered[i];
      }
      speed = sqrtf(speed);
    }
    sendPacket();
    Serial.printf("%.3f,%.3f,%.3f,%.1f,%.1f,%.1f,%.1f\n",
      a[0],a[1],a[2],filtered[0],filtered[1],filtered[2],speed < 3 ? 0 : speed);
  }
  if (now - lastScreen >= 250) {
    lastScreen = now;
    drawScreen();
  }
  delay(1);
}
