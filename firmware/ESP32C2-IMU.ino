#include <Arduino.h>
#include <Wire.h>
#include <MPU6050.h>
#include <QMC5883LCompass.h>
#include <BLEDevice.h>
#include <BLEAdvertising.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <esp_sleep.h>
#include <esp_timer.h>
#include <driver/adc.h>
#include <freertos/FreeRTOS.h>
#include <freertos/event_groups.h>
#include <freertos/task.h>
#include <math.h>

#include "AHRS.h"
#include "ui.h"

constexpr uint8_t kSensorI2cSclPin = 10;
constexpr uint8_t kSensorI2cSdaPin = 18;
constexpr uint8_t kOledI2cSclPin = 4;
constexpr uint8_t kOledI2cSdaPin = 5;
constexpr uint8_t kBuzzerPin = 1;
constexpr uint8_t kBatteryAdcPin = 0;

constexpr uint8_t kMpu6050Address = 0x69;
constexpr uint8_t kQmc5883Address = 0x0D;
constexpr uint8_t kOledAddress = 0x3C;
constexpr uint16_t kLowVoltageThresholdMv = 3300;
constexpr float kBatteryDividerRatio = 3.0f;
constexpr float kMpu6050LsbPerG = 16384.0f;
constexpr float kGravityMps2 = 9.80665f;

constexpr TickType_t kDcmPeriodTicks = pdMS_TO_TICKS(5);
constexpr TickType_t kOledDelayTicks = pdMS_TO_TICKS(250);
constexpr TickType_t kBatteryDelayTicks = pdMS_TO_TICKS(30000);
constexpr TickType_t kMonitorDelayTicks = pdMS_TO_TICKS(1000);

constexpr UBaseType_t kDcmTaskPriority = 4;
constexpr UBaseType_t kBleTaskPriority = 3;
constexpr UBaseType_t kOledTaskPriority = 2;
constexpr UBaseType_t kBatteryTaskPriority = 1;
constexpr UBaseType_t kMonitorTaskPriority = 1;
constexpr UBaseType_t kMonitorMaxTaskCount = 24;

constexpr EventBits_t kEventBleConnected = BIT0;
constexpr EventBits_t kEventFusionRequested = BIT1;
constexpr EventBits_t kEventShuttingDown = BIT2;
constexpr EventBits_t kDcmGateEvents =
    kEventBleConnected | kEventFusionRequested;

constexpr uint32_t kBleNotifyImu = BIT0;
constexpr uint32_t kBleNotifyBattery = BIT1;
constexpr uint32_t kBleNotifyControl = BIT2;
constexpr uint32_t kBleNotifyRestartAdvertising = BIT3;
constexpr uint32_t kBleNotifyShutdown = BIT4;

constexpr uint32_t kOledNotifyBleState = BIT0;
constexpr uint32_t kOledNotifyBattery = BIT1;
constexpr uint32_t kOledNotifyAttitude = BIT2;

constexpr char kDeviceName[] = "ESP32-IMU";
constexpr char kBatteryServiceUuid[] = "4fafc201-1fb5-459e-8fcc-c5c9c331914b";
constexpr char kBatteryCharacteristicUuid[] = "beb5483e-36e1-4688-b7f5-ea07361b26a8";
constexpr char kImuServiceUuid[] = "4fafc202-1fb5-459e-8fcc-c5c9c331914b";
constexpr char kImuCharacteristicUuid[] = "beb5483f-36e1-4688-b7f5-ea07361b26a8";
constexpr char kControlServiceUuid[] = "4fafc203-1fb5-459e-8fcc-c5c9c331914b";
constexpr char kControlCharacteristicUuid[] = "beb54840-36e1-4688-b7f5-ea07361b26a8";

struct TelemetrySnapshot {
  uint32_t sampleTimeUs;
  float rollDeg;
  float pitchDeg;
  float yawDeg;
  float axMps2;
  float ayMps2;
  float azMps2;
  uint16_t batteryMv;
  bool fusionActive;
};

struct __attribute__((packed)) ImuPayload {
  float rollDeg;
  float pitchDeg;
  float yawDeg;
  float axMps2;
  float ayMps2;
  float azMps2;
};

static_assert(sizeof(ImuPayload) == 24, "IMU BLE payload must remain 24 bytes");

MPU6050 mpu(kMpu6050Address);
QMC5883LCompass compass;

int16_t ax;
int16_t ay;
int16_t az;
int16_t gx;
int16_t gy;
int16_t gz;
int16_t mx;
int16_t my;
int16_t mz;

EventGroupHandle_t systemEvents;
TaskHandle_t dcmTaskHandle;
TaskHandle_t bleTaskHandle;
TaskHandle_t oledTaskHandle;
TaskHandle_t batteryTaskHandle;
TaskHandle_t monitorTaskHandle;

BLEServer *bleServer;
BLECharacteristic *batteryCharacteristic;
BLECharacteristic *imuCharacteristic;
BLECharacteristic *controlCharacteristic;

TelemetrySnapshot telemetryBuffers[2] = {};
uint8_t activeTelemetryBuffer = 0;
portMUX_TYPE telemetryMux = portMUX_INITIALIZER_UNLOCKED;

void notifyBleTask(uint32_t notification) {
  if (bleTaskHandle != nullptr) {
    xTaskNotify(bleTaskHandle, notification, eSetBits);
  }
}

void notifyOledTask(uint32_t notification) {
  if (oledTaskHandle != nullptr) {
    xTaskNotify(oledTaskHandle, notification, eSetBits);
  }
}

TelemetrySnapshot readTelemetrySnapshot() {
  TelemetrySnapshot snapshot;
  portENTER_CRITICAL(&telemetryMux);
  snapshot = telemetryBuffers[activeTelemetryBuffer];
  portEXIT_CRITICAL(&telemetryMux);
  return snapshot;
}

void publishTelemetry(const TelemetrySnapshot &snapshot) {
  portENTER_CRITICAL(&telemetryMux);
  const uint8_t nextBuffer = activeTelemetryBuffer ^ 1U;
  telemetryBuffers[nextBuffer] = snapshot;
  activeTelemetryBuffer = nextBuffer;
  portEXIT_CRITICAL(&telemetryMux);
}

void updateBatteryTelemetry(uint16_t batteryMv) {
  portENTER_CRITICAL(&telemetryMux);
  const uint8_t nextBuffer = activeTelemetryBuffer ^ 1U;
  telemetryBuffers[nextBuffer] = telemetryBuffers[activeTelemetryBuffer];
  telemetryBuffers[nextBuffer].batteryMv = batteryMv;
  activeTelemetryBuffer = nextBuffer;
  portEXIT_CRITICAL(&telemetryMux);
}

void setFusionInactive() {
  portENTER_CRITICAL(&telemetryMux);
  const uint8_t nextBuffer = activeTelemetryBuffer ^ 1U;
  telemetryBuffers[nextBuffer] = telemetryBuffers[activeTelemetryBuffer];
  telemetryBuffers[nextBuffer].fusionActive = false;
  activeTelemetryBuffer = nextBuffer;
  portEXIT_CRITICAL(&telemetryMux);
}

const char *taskStateName(eTaskState state) {
  switch (state) {
    case eRunning:
      return "RUN";
    case eReady:
      return "READY";
    case eBlocked:
      return "BLOCK";
    case eSuspended:
      return "SUSP";
    case eDeleted:
      return "DEL";
    default:
      return "UNKNOWN";
  }
}

uint32_t previousRunTimeForTask(const TaskStatus_t *previousTasks,
                                UBaseType_t previousTaskCount,
                                TaskHandle_t taskHandle) {
  for (UBaseType_t index = 0; index < previousTaskCount; ++index) {
    if (previousTasks[index].xHandle == taskHandle) {
      return previousTasks[index].ulRunTimeCounter;
    }
  }
  return 0;
}

bool isDcmEnabled() {
  const EventBits_t events = xEventGroupGetBits(systemEvents);
  return (events & kEventShuttingDown) == 0 &&
         (events & kDcmGateEvents) == kDcmGateEvents;
}

bool probeI2cDevice(uint8_t address) {
  Wire.beginTransmission(address);
  return Wire.endTransmission() == 0;
}

bool initializeSensors() {
  Wire.setPins(kSensorI2cSdaPin, kSensorI2cSclPin);
  Wire.begin();
  Wire.setClock(400000);

  if (!probeI2cDevice(kMpu6050Address) || !probeI2cDevice(kQmc5883Address)) {    
    return false;
  }

  mpu.initialize();
  compass.init();
  return true;
}

void readSensors() {
  mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);
  compass.read();
  mx = compass.getX();
  my = compass.getY();
  mz = compass.getZ();

  // Align the sensor frame with the DCM frame.
  accel[0] = ay;
  accel[1] = ax;
  accel[2] = az;
  gyro[0] = -gy;
  gyro[1] = -gx;
  gyro[2] = -gz;
  magnetom[0] = -my;
  magnetom[1] = -mx;
  magnetom[2] = -mz;
}

uint16_t readBatteryMillivolts() {
  uint32_t adcMillivoltsSum = 0;
  constexpr uint8_t kSamples = 8;

  for (uint8_t sample = 0; sample < kSamples; ++sample) {
    adcMillivoltsSum += analogReadMilliVolts(kBatteryAdcPin);
  }

  const float adcMillivolts = static_cast<float>(adcMillivoltsSum) / kSamples;
  return static_cast<uint16_t>(lroundf(adcMillivolts * kBatteryDividerRatio));
}

void buzzerAlert() {
  for (uint8_t beep = 0; beep < 2; ++beep) {
    ledcWrite(kBuzzerPin, 128);
    vTaskDelay(pdMS_TO_TICKS(250));
    ledcWrite(kBuzzerPin, 0);
    if (beep == 0) {
      vTaskDelay(pdMS_TO_TICKS(250));
    }
  }
}

void updateBleCharacteristics(uint32_t notifications) {
  if (batteryCharacteristic == nullptr || imuCharacteristic == nullptr ||
      controlCharacteristic == nullptr) {
    return;
  }

  const TelemetrySnapshot snapshot = readTelemetrySnapshot();

  if ((notifications & kBleNotifyBattery) != 0) {
    uint16_t batteryMv = snapshot.batteryMv;
    batteryCharacteristic->setValue(
        reinterpret_cast<uint8_t *>(&batteryMv), sizeof(batteryMv));
  }

  if ((notifications & kBleNotifyImu) != 0) {
    ImuPayload payload = {
        snapshot.rollDeg, snapshot.pitchDeg, snapshot.yawDeg,
        snapshot.axMps2, snapshot.ayMps2, snapshot.azMps2,
    };
    imuCharacteristic->setValue(reinterpret_cast<uint8_t *>(&payload),
                                sizeof(payload));
  }

  if ((notifications & kBleNotifyControl) != 0) {
    uint8_t control = (xEventGroupGetBits(systemEvents) &
                       kEventFusionRequested) != 0
                          ? 0x01
                          : 0x00;
    controlCharacteristic->setValue(&control, sizeof(control));
  }
}

class ServerCallbacks final : public BLEServerCallbacks {
 public:
  void onConnect(BLEServer *) override {
    xEventGroupClearBits(systemEvents, kEventFusionRequested);
    xEventGroupSetBits(systemEvents, kEventBleConnected);
    notifyBleTask(kBleNotifyControl);
    notifyOledTask(kOledNotifyBleState);
  }

  void onDisconnect(BLEServer *) override {
    xEventGroupClearBits(systemEvents,
                          kEventBleConnected | kEventFusionRequested);
    setFusionInactive();
    notifyBleTask(kBleNotifyControl | kBleNotifyImu |
                  kBleNotifyRestartAdvertising);
    notifyOledTask(kOledNotifyBleState);
  }
};

class ControlCallbacks final : public BLECharacteristicCallbacks {
 public:
  void onWrite(BLECharacteristic *characteristic) override {
    const String value = characteristic->getValue();
    const bool requested = value.length() == 1 &&
                           static_cast<uint8_t>(value[0]) == 0x01;
    const EventBits_t events = xEventGroupGetBits(systemEvents);
    const bool mayRun = (events & kEventShuttingDown) == 0 &&
                        (events & kEventBleConnected) != 0;

    if (requested && mayRun) {
      xEventGroupSetBits(systemEvents, kEventFusionRequested);
    } else {
      xEventGroupClearBits(systemEvents, kEventFusionRequested);
      setFusionInactive();
    }

    notifyBleTask(kBleNotifyControl | kBleNotifyImu);
    notifyOledTask(kOledNotifyBleState);
  }
};

ServerCallbacks serverCallbacks;
ControlCallbacks controlCallbacks;

void initializeBle() {
  BLEDevice::setMTU(64);
  BLEDevice::init(kDeviceName);

  bleServer = BLEDevice::createServer();
  bleServer->setCallbacks(&serverCallbacks);

  BLEService *batteryService = bleServer->createService(kBatteryServiceUuid);
  batteryCharacteristic = batteryService->createCharacteristic(
      kBatteryCharacteristicUuid, BLECharacteristic::PROPERTY_READ);
  batteryService->start();

  BLEService *imuService = bleServer->createService(kImuServiceUuid);
  imuCharacteristic = imuService->createCharacteristic(
      kImuCharacteristicUuid, BLECharacteristic::PROPERTY_READ);
  imuService->start();

  BLEService *controlService = bleServer->createService(kControlServiceUuid);
  controlCharacteristic = controlService->createCharacteristic(
      kControlCharacteristicUuid,
      BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_WRITE);
  controlCharacteristic->setCallbacks(&controlCallbacks);
  controlService->start();

  updateBleCharacteristics(kBleNotifyBattery | kBleNotifyImu |
                           kBleNotifyControl);

  BLEAdvertising *advertising = BLEDevice::getAdvertising();
  advertising->addServiceUUID(kImuServiceUuid);
  advertising->setScanResponse(true);
  BLEDevice::startAdvertising();
}

void DcmTask(void *) {
  for (;;) {
    xEventGroupWaitBits(systemEvents, kDcmGateEvents, pdFALSE, pdTRUE,
                        portMAX_DELAY);

    if ((xEventGroupGetBits(systemEvents) & kEventShuttingDown) != 0) {
      vTaskSuspend(nullptr);
      continue;
    }

    if (!isDcmEnabled()) {
      continue;
    }

    readSensors();
    AHRS_init();

    TickType_t lastWakeTime = xTaskGetTickCount();
    TickType_t lastOledNotifyTime = lastWakeTime;
    int64_t previousSampleTimeUs = esp_timer_get_time();

    while (isDcmEnabled()) {
      vTaskDelayUntil(&lastWakeTime, kDcmPeriodTicks);
      if (!isDcmEnabled()) {
        break;
      }

      const int64_t sampleTimeUs = esp_timer_get_time();
      const int64_t elapsedUs = sampleTimeUs - previousSampleTimeUs;
      previousSampleTimeUs = sampleTimeUs;
      G_Dt = elapsedUs > 0 ? static_cast<float>(elapsedUs) / 1000000.0f : 0.0f;

      readSensors();
      AHRS_run();

      TelemetrySnapshot snapshot = readTelemetrySnapshot();
      snapshot.sampleTimeUs = static_cast<uint32_t>(sampleTimeUs);
      snapshot.rollDeg = TO_DEG(roll);
      snapshot.pitchDeg = TO_DEG(pitch);
      snapshot.yawDeg = fmodf(TO_DEG(yaw) + 360.0f, 360.0f);
      snapshot.axMps2 = static_cast<float>(ay) / kMpu6050LsbPerG * kGravityMps2;
      snapshot.ayMps2 = static_cast<float>(ax) / kMpu6050LsbPerG * kGravityMps2;
      snapshot.azMps2 = static_cast<float>(az) / kMpu6050LsbPerG * kGravityMps2;
      snapshot.fusionActive = true;
      publishTelemetry(snapshot);

      notifyBleTask(kBleNotifyImu);
      if (xTaskGetTickCount() - lastOledNotifyTime >= kOledDelayTicks) {
        lastOledNotifyTime = xTaskGetTickCount();
        notifyOledTask(kOledNotifyAttitude);
      }
    }

    setFusionInactive();
    notifyBleTask(kBleNotifyImu);
    notifyOledTask(kOledNotifyBleState);
  }
}

void BleTask(void *) {
  initializeBle();

  for (;;) {
    uint32_t notifications = 0;
    xTaskNotifyWait(0, UINT32_MAX, &notifications, portMAX_DELAY);

    if ((notifications & kBleNotifyShutdown) != 0) {
      BLEDevice::getAdvertising()->stop();
      BLEDevice::deinit(true);
      if (batteryTaskHandle != nullptr) {
        xTaskNotifyGive(batteryTaskHandle);
      }
      vTaskSuspend(nullptr);
      continue;
    }

    updateBleCharacteristics(notifications);

    if ((notifications & kBleNotifyRestartAdvertising) != 0 &&
        (xEventGroupGetBits(systemEvents) & kEventShuttingDown) == 0) {
      BLEDevice::startAdvertising();
    }
  }
}

void OledTask(void *) {
  auto updateUiFromSystemState = [] {
    const EventBits_t events = xEventGroupGetBits(systemEvents);
    const TelemetrySnapshot snapshot = readTelemetrySnapshot();
    const UiStatus status = {
        (events & kEventBleConnected) != 0,
        snapshot.fusionActive,
        snapshot.batteryMv,
        snapshot.rollDeg,
        snapshot.pitchDeg,
        snapshot.yawDeg,
    };
    ui_update(status);
    ui_tick();
  };

  updateUiFromSystemState();
  for (;;) {
    uint32_t notifications = 0;
    xTaskNotifyWait(0, UINT32_MAX, &notifications, portMAX_DELAY);

    if ((xEventGroupGetBits(systemEvents) & kEventShuttingDown) != 0) {
      ui_blank();
      vTaskSuspend(nullptr);
      continue;
    }

    if (notifications != 0) {
      updateUiFromSystemState();
    }
  }
}

void requestLowVoltageShutdown() {
  xEventGroupSetBits(systemEvents, kEventShuttingDown);
  xEventGroupClearBits(systemEvents,
                        kEventBleConnected | kEventFusionRequested);
  setFusionInactive();

  notifyBleTask(kBleNotifyShutdown);
  if (bleTaskHandle != nullptr) {
    ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(500));
  }

  buzzerAlert();
  esp_deep_sleep_start();
}

void BatteryTask(void *) {
  for (;;) {
    if ((xEventGroupGetBits(systemEvents) & kEventShuttingDown) != 0) {
      vTaskSuspend(nullptr);
      continue;
    }

    const uint16_t batteryMv = readBatteryMillivolts();
    updateBatteryTelemetry(batteryMv);
    notifyBleTask(kBleNotifyBattery);
    notifyOledTask(kOledNotifyBattery);

    if (batteryMv < kLowVoltageThresholdMv) {
      requestLowVoltageShutdown();
    }

    vTaskDelay(kBatteryDelayTicks);
  }
}

void MonitorTask(void *) {
  TaskStatus_t currentTasks[kMonitorMaxTaskCount] = {};
  TaskStatus_t previousTasks[kMonitorMaxTaskCount] = {};
  UBaseType_t previousTaskCount = 0;
  uint32_t previousTotalRunTime = 0;

  for (;;) {
    uint32_t totalRunTime = 0;
    const UBaseType_t taskCount = uxTaskGetSystemState(
        currentTasks, kMonitorMaxTaskCount, &totalRunTime);
    const uint32_t intervalTotalRunTime = totalRunTime - previousTotalRunTime;

    Serial.println();
    Serial.println("===== FreeRTOS task monitor =====");
    Serial.printf("heap=%u min_heap=%u tasks=%u\n",
                  ESP.getFreeHeap(), ESP.getMinFreeHeap(), taskCount);

    for (UBaseType_t index = 0; index < taskCount; ++index) {
      const TaskStatus_t &task = currentTasks[index];
      const uint32_t previousTaskRunTime =
          previousRunTimeForTask(previousTasks, previousTaskCount, task.xHandle);
      const uint32_t intervalTaskRunTime =
          task.ulRunTimeCounter - previousTaskRunTime;
      const float cpuPercent = intervalTotalRunTime == 0
                                   ? 0.0f
                                   : 100.0f * intervalTaskRunTime / intervalTotalRunTime;

      // usStackHighWaterMark is the historical minimum remaining stack in words.
      Serial.printf("%-12s prio=%u state=%-5s cpu=%5.1f%% stack_free=%u words\n",
                    task.pcTaskName, task.uxCurrentPriority,
                    taskStateName(task.eCurrentState), cpuPercent,
                    task.usStackHighWaterMark);
    }

    const EventBits_t events = xEventGroupGetBits(systemEvents);
    const TelemetrySnapshot snapshot = readTelemetrySnapshot();
    Serial.printf("BLE=%d Fusion=%d Battery=%umV RPY=(%.1f, %.1f, %.1f)\n",
                  (events & kEventBleConnected) != 0,
                  (events & kEventFusionRequested) != 0,
                  snapshot.batteryMv, snapshot.rollDeg, snapshot.pitchDeg,
                  snapshot.yawDeg);

    memcpy(previousTasks, currentTasks, sizeof(currentTasks));
    previousTaskCount = taskCount;
    previousTotalRunTime = totalRunTime;

    vTaskDelay(kMonitorDelayTicks);
  }
}

void setup() {
  Serial.begin(115200);

  const uint16_t bootBatteryMv = readBatteryMillivolts();
  telemetryBuffers[0].batteryMv = bootBatteryMv;
  telemetryBuffers[1].batteryMv = bootBatteryMv;
  if (bootBatteryMv < kLowVoltageThresholdMv) {
    Serial.printf("Low battery at boot: %umV\n", bootBatteryMv);
    esp_deep_sleep_start();
  }

  analogReadResolution(12);
  analogSetPinAttenuation(kBatteryAdcPin, ADC_11db);
  ledcAttach(kBuzzerPin, 4000, 8);
  ledcWrite(kBuzzerPin, 0);

  if (!initializeSensors()) {
    Serial.println("Sensor initialization failed.");
    esp_deep_sleep_start();
  }

  if (!ui_init()) {
    Serial.println("UI initialization failed.");
    esp_deep_sleep_start();
  }

  systemEvents = xEventGroupCreate();

  xTaskCreatePinnedToCore(BleTask, "BLE", 2048, nullptr, kBleTaskPriority,
                          &bleTaskHandle, 0);
  xTaskCreatePinnedToCore(DcmTask, "DCM", 1024, nullptr, kDcmTaskPriority,
                          &dcmTaskHandle, 0);
  xTaskCreatePinnedToCore(OledTask, "OLED", 3072, nullptr, kOledTaskPriority, 
                          &oledTaskHandle, 0);
  xTaskCreatePinnedToCore(BatteryTask, "Battery", 1536, nullptr, kBatteryTaskPriority, 
                          &batteryTaskHandle, 0);
  // xTaskCreatePinnedToCore(MonitorTask, "Monitor", 4096, nullptr,
  //                         kMonitorTaskPriority, &monitorTaskHandle, 0);
}

void loop() {
  vTaskDelete(nullptr);
}
