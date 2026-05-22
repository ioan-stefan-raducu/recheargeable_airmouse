#include <Arduino.h>
#include <Wire.h>
#include <BLEDevice.h>
#include <BLEUtils.h>
#include <BLEServer.h>
#include <BLEHIDDevice.h>

#define DEVICE_NAME "AirMouse"
#define BAUD_RATE 115200
#define I2C_SPD_FAST 400000 // 400kHz fast I2C

#define ON_BATTERY true

/*
 * --- Hardware Pin Definitions ---
 * Physical connections between the ESP32 and the external components.
 */
#define PIN_MPU_INT       19  // Hardware interrupt pin from MPU-6050
#define PIN_WAKE_BTN      33  // Button to wake from deep sleep
#define PIN_L_CLICK       13  // Left click button
#define PIN_R_CLICK       14  // Right click button
#define PIN_UP_ARROW      25  // Up arrow / Scroll up button
#define PIN_DN_ARROW      26  // Down arrow / Scroll down button
#define PIN_CENTER        27  // Cursor center/calibration button
#define PIN_MODE          32  // Mode selector button (Normal -> Eco -> Paused)

#define PIN_LED_RED       15  // Battery indicator (low)
#define PIN_LED_YELLOW    16  // Battery indicator (medium-low)
#define PIN_LED_GREEN1    17  // Battery indicator (medium-high)
#define PIN_LED_GREEN2    18  // Battery indicator (full)
#define PIN_LED_BLUE_PWM  4   // Status LED (PWM controlled)

#define PIN_ADC_BATTERY   34  // Analog pin for reading battery voltage

/*
 * --- System Constants & Magic Numbers ---
 * Centralized configuration values to avoid hardcoded numbers in the logic.
 */
// Battery Logic
constexpr float ADC_MAX_RESOLUTION = 4095.0f;
constexpr float ADC_REF_VOLTAGE    = 3.3f;
constexpr float VOLTAGE_DIV_RATIO  = 2.0f;
constexpr float BATTERY_VOLT_MIN   = 0.36f;
constexpr float BATTERY_VOLT_MAX   = 3.72f;
constexpr unsigned long BATT_CHECK_INTERVAL_MS = 120000; // 2 minutes

// LED & PWM Logic
constexpr int   PWM_FREQ           = 5000;
constexpr int   PWM_RESOLUTION     = 8;
constexpr int   LED_PWM_MAX        = 255;
constexpr float LED_BREATH_CYCLE   = 2000.0f; // 2000ms for a full breath cycle
constexpr unsigned long BLINK_FAST_MS = 500;
constexpr unsigned long BLINK_SLOW_MS = 1000;

// IMU (MPU-6050) Registers & Configuration
constexpr uint8_t MPU_ADDR         = 0x68;
constexpr uint8_t REG_SMPLRT_DIV   = 0x19;
constexpr uint8_t REG_CONFIG       = 0x1A;
constexpr uint8_t REG_GYRO_CONFIG  = 0x1B;
constexpr uint8_t REG_ACCEL_CONFIG = 0x1C;
constexpr uint8_t REG_INT_PIN_CFG  = 0x37;
constexpr uint8_t REG_INT_ENABLE   = 0x38;
constexpr uint8_t REG_ACCEL_XOUT_H = 0x3B;
constexpr uint8_t REG_PWR_MGMT_1   = 0x6B;

// IMU Configuration Values
constexpr uint8_t MPU_AWAKE        = 0x00;
constexpr uint8_t MPU_SLEEP        = 0x40;
constexpr uint8_t DLPF_CFG_42HZ    = 0x03; // Digital Low Pass Filter at ~42Hz
constexpr uint8_t GYRO_FS_250      = 0x00; // Full scale range: +/- 250 deg/s
constexpr uint8_t ACCEL_FS_2G      = 0x00; // Full scale range: +/- 2g
constexpr uint8_t INT_PIN_ACTIVE_L = 0x80; // Active low, push-pull
constexpr uint8_t INT_DATA_READY   = 0x01; // Enable data ready interrupt
constexpr uint8_t SMPLRT_NORMAL    = 1;    // 1000Hz / (1 + 1) = 500Hz
constexpr uint8_t SMPLRT_ECO       = 199;  // 1000Hz / (1 + 199) = 5Hz
constexpr int     IMU_BURST_LENGTH = 14;   // Number of bytes to read per interrupt

// Sensor Calibration & Mapping
constexpr float ACCEL_SENSITIVITY  = 16384.0f; // LSB/g for +/- 2g
constexpr float GYRO_SENSITIVITY   = 131.0f;   // LSB/deg/s for +/- 250 deg/s
constexpr float ANGLE_LIMIT_MIN    = -45.0f;   // Physical tilt limit
constexpr float ANGLE_LIMIT_MAX    = 45.0f;
constexpr float HID_COORD_MIN      = 0.0f;
constexpr float HID_COORD_MAX      = 32767.0f; // Absolute HID max value

// Timing & Debounce
constexpr unsigned long BLE_INTERVAL_ECO_MS    = 200; // 5Hz update rate
constexpr unsigned long BLE_INTERVAL_NORMAL_MS = 10;  // 100Hz update rate
constexpr unsigned long DEBOUNCE_DELAY_MS      = 150;
constexpr unsigned long DEEPSLEEP_DELAY_MS     = 300;
constexpr float MICROS_IN_SECOND               = 1000000.0f;

/*
 * --- Data Structures ---
 */
struct IMUData {
    int16_t ax_raw, ay_raw, az_raw;
    int16_t gx_raw, gy_raw, gz_raw;
    float ax_unit, ay_unit, az_unit; 
    float gx_unit, gy_unit, gz_unit; 
};

struct AbsoluteAngles {
    float roll;
    float pitch;
    float yaw;
};

/*
 * Kalman Filter Implementation
 * Merges accelerometer and gyroscope data to provide stable angles,
 * effectively eliminating mechanical noise and sensor drift.
 */
struct KalmanFilter {
    float Q_angle = 0.001f;
    float Q_bias  = 0.003f;
    float R_measure = 0.03f;
    float angle = 0.0f;
    float bias = 0.0f;
    float P[2][2] = {{0,0},{0,0}};

    float update(float newAngle, float newRate, float dt) {
        float rate = newRate - bias;
        angle += dt * rate;
        P[0][0] += dt * (dt * P[1][1] - P[0][1] - P[1][0] + Q_angle);
        P[0][1] -= dt * P[1][1];
        P[1][0] -= dt * P[1][1];
        P[1][1] += Q_bias * dt;
        float S = P[0][0] + R_measure;
        float K[2] = { P[0][0] / S, P[1][0] / S };
        float y = newAngle - angle;
        angle += K[0] * y;
        bias  += K[1] * y;
        
        float P00_temp = P[0][0];
        float P01_temp = P[0][1];
        P[0][0] -= K[0] * P00_temp;
        P[0][1] -= K[0] * P01_temp;
        P[1][0] -= K[1] * P00_temp;
        P[1][1] -= K[1] * P01_temp;
        
        return angle;
    }
};

/*
 * --- Global State Variables ---
 */
enum SystemMode { MODE_NORMAL, MODE_ECO, MODE_PAUSED };
SystemMode currentMode = MODE_NORMAL;

IMUData g_imuData;
AbsoluteAngles g_angles;
KalmanFilter kalmanRoll;
KalmanFilter kalmanPitch;

BLEHIDDevice* hid;
BLECharacteristic* input;
bool bleConnected = false;
bool mpuRunning = true;
int currentBatteryLevel = 8;

float angleOffsetRoll = 0.0f;
float angleOffsetPitch = 0.0f;
float angleOffsetYaw = 0.0f;

uint8_t mouseButtonsState = 0;
int8_t scrollState = 0; 

volatile bool mpuDataReady = false; // Flag set by hardware interrupt

// Oversampling accumulators
float sumRoll = 0.0f;
float sumPitch = 0.0f;
float sumYaw = 0.0f;
int sampleCount = 0;

unsigned long lastBatteryCheck = 0;
unsigned long lastImuMicros = 0;
unsigned long lastBleSend = 0;

// Button state trackers for edge detection
bool lastLClick = HIGH, lastRClick = HIGH, lastUp = HIGH;
bool lastDn = HIGH, lastCenter = HIGH, lastMode = HIGH;

/*
 * --- BLE HID Report Map ---
 * Standardized byte array that tells the host OS (Windows/Mac/Linux) 
 * how to interpret our custom 6-byte data packet.
 * Features: Absolute X/Y pointer, standard buttons, and a scroll wheel.
 */
const uint8_t hidReportMap[] = {
  0x05, 0x01, 0x09, 0x02, 0xA1, 0x01, 0x09, 0x01, 0xA1, 0x00, 
  0x05, 0x09, 0x19, 0x01, 0x29, 0x03, 0x15, 0x00, 0x25, 0x01, 
  0x95, 0x03, 0x75, 0x01, 0x81, 0x02, 0x95, 0x01, 0x75, 0x05, 
  0x81, 0x03, 0x05, 0x01, 0x09, 0x30, 0x09, 0x31, 0x15, 0x00, 
  0x26, 0xFF, 0x7F, 0x75, 0x10, 0x95, 0x02, 0x81, 0x02, 
  0x09, 0x38, 0x15, 0x81, 0x25, 0x7F, 0x75, 0x08, 0x95, 0x01, 
  0x81, 0x06, 0xC0, 0xC0
};

/*
 * Hardware Interrupt Service Routine (ISR)
 * Triggers every time the IMU has fresh data available.
 */
void IRAM_ATTR mpuInterruptSR() {
    mpuDataReady = true;
}

/*
 * --- Battery Management ---
 */
float readRawADC() { 
    return (float)analogRead(PIN_ADC_BATTERY); 
}

float getBatteryVoltageX2() { 
    return (readRawADC() / ADC_MAX_RESOLUTION) * ADC_REF_VOLTAGE * VOLTAGE_DIV_RATIO; 
}

int getBatteryLevel() {
    float voltage = getBatteryVoltageX2();
    if (voltage >= BATTERY_VOLT_MAX) return 8;
    if (voltage <= BATTERY_VOLT_MIN) return 1;
    // Map voltage linearly to 8 discrete stages
    return constrain((int)(((voltage - BATTERY_VOLT_MIN) / (BATTERY_VOLT_MAX - BATTERY_VOLT_MIN)) * 7.0f) + 1, 1, 8);
}

void updateBatteryLEDs(int lvl) {
    digitalWrite(PIN_LED_RED, LOW); 
    digitalWrite(PIN_LED_YELLOW, LOW);
    digitalWrite(PIN_LED_GREEN1, LOW); 
    digitalWrite(PIN_LED_GREEN2, LOW);
    
    unsigned long ms = millis();

    // Trigger blinking patterns for critical thresholds (1, 3, 5, 7)
    if (lvl >= 1) digitalWrite(PIN_LED_RED, (lvl == 1) ? ((ms / BLINK_FAST_MS) % 2) : HIGH);
    if (lvl >= 3) digitalWrite(PIN_LED_YELLOW, (lvl == 3) ? ((ms / BLINK_SLOW_MS) % 2) : HIGH);
    if (lvl >= 5) digitalWrite(PIN_LED_GREEN1, (lvl == 5) ? ((ms / BLINK_SLOW_MS) % 2) : HIGH);
    if (lvl >= 7) digitalWrite(PIN_LED_GREEN2, (lvl == 7) ? ((ms / BLINK_SLOW_MS) % 2) : HIGH);
}

/*
 * --- IMU (MPU-6050) Management ---
 */
void setMPUPowerState(bool awake) {
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(REG_PWR_MGMT_1);
    Wire.write(awake ? MPU_AWAKE : MPU_SLEEP); 
    Wire.endTransmission();
    mpuRunning = awake;
}

void setMPUSampleRate(uint8_t divider) {
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(REG_SMPLRT_DIV);
    Wire.write(divider);
    Wire.endTransmission();
}

void configureMPUAccuracy() {
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(REG_CONFIG);
    Wire.write(DLPF_CFG_42HZ);
    Wire.endTransmission();
    
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(REG_GYRO_CONFIG);
    Wire.write(GYRO_FS_250);
    Wire.endTransmission();
    
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(REG_ACCEL_CONFIG);
    Wire.write(ACCEL_FS_2G);
    Wire.endTransmission();
    
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(REG_INT_PIN_CFG);
    Wire.write(INT_PIN_ACTIVE_L);
    Wire.endTransmission();
    
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(REG_INT_ENABLE);
    Wire.write(INT_DATA_READY);
    Wire.endTransmission();
    
    setMPUSampleRate(SMPLRT_NORMAL);
}

void readRawIMUToGlobal() {
    if (!mpuRunning) return;
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(REG_ACCEL_XOUT_H);
    Wire.endTransmission(false);
    Wire.requestFrom((uint16_t)MPU_ADDR, (uint8_t)IMU_BURST_LENGTH, true);

    g_imuData.ax_raw = Wire.read() << 8 | Wire.read();
    g_imuData.ay_raw = Wire.read() << 8 | Wire.read();
    g_imuData.az_raw = Wire.read() << 8 | Wire.read();
    Wire.read(); Wire.read(); // Discard temperature data
    g_imuData.gx_raw = Wire.read() << 8 | Wire.read();
    g_imuData.gy_raw = Wire.read() << 8 | Wire.read();
    g_imuData.gz_raw = Wire.read() << 8 | Wire.read();
}

void convertIMUToUnits() {
    if (!mpuRunning) return;
    g_imuData.ax_unit = (float)g_imuData.ax_raw / ACCEL_SENSITIVITY;
    g_imuData.ay_unit = (float)g_imuData.ay_raw / ACCEL_SENSITIVITY;
    g_imuData.az_unit = (float)g_imuData.az_raw / ACCEL_SENSITIVITY;
    g_imuData.gx_unit = (float)g_imuData.gx_raw / GYRO_SENSITIVITY;
    g_imuData.gy_unit = (float)g_imuData.gy_raw / GYRO_SENSITIVITY;
    g_imuData.gz_unit = (float)g_imuData.gz_raw / GYRO_SENSITIVITY;
}

void applySensorFusion(float dt) {
    if (!mpuRunning) return;
    
    float pitchAct = atan2(-g_imuData.ax_unit, sqrt(g_imuData.ay_unit * g_imuData.ay_unit + g_imuData.az_unit * g_imuData.az_unit)) * RAD_TO_DEG;
    float rollAct  = atan2(g_imuData.ay_unit, g_imuData.az_unit) * RAD_TO_DEG;
    
    g_angles.roll  = kalmanRoll.update(rollAct, g_imuData.gx_unit, dt);
    g_angles.pitch = kalmanPitch.update(pitchAct, g_imuData.gy_unit, dt);
    g_angles.yaw  += g_imuData.gz_unit * dt; 
}

AbsoluteAngles getAbsoluteAngles() {
    AbsoluteAngles calib;
    calib.roll  = g_angles.roll - angleOffsetRoll;
    calib.pitch = g_angles.pitch - angleOffsetPitch;
    calib.yaw   = g_angles.yaw - angleOffsetYaw;
    return calib;
}

/*
 * Helper map function using floating point mathematics
 * Prevents discrete integer jumping/stuttering associated with the native map()
 */
float mapFloat(float x, float in_min, float in_max, float out_min, float out_max) {
    return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}

/*
 * --- BLE Transmission Logic ---
 * Unified gateway for all BLE packets. Handles filtering based on current system mode.
 */
void transmitHIDReport(float rollToUse, float yawToUse) {
    // Suspend transmissions if disconnected or paused
    if (!bleConnected || currentMode == MODE_PAUSED) {
        return;
    }

    // Physical to Digital mapping (Inverted axes to match wrist movement)
    float target_X = -yawToUse;
    float target_Y = -rollToUse;   

    float x_val = mapFloat(target_X, ANGLE_LIMIT_MIN, ANGLE_LIMIT_MAX, HID_COORD_MIN, HID_COORD_MAX);
    float y_val = mapFloat(target_Y, ANGLE_LIMIT_MIN, ANGLE_LIMIT_MAX, HID_COORD_MIN, HID_COORD_MAX);

    uint16_t x_out = (uint16_t)constrain(x_val, HID_COORD_MIN, HID_COORD_MAX);
    uint16_t y_out = (uint16_t)constrain(y_val, HID_COORD_MIN, HID_COORD_MAX);

    // Assembly of the 6-byte HID report
    uint8_t msg[6] = {
        mouseButtonsState, 
        (uint8_t)(x_out & 0xFF), 
        (uint8_t)((x_out >> 8) & 0xFF), 
        (uint8_t)(y_out & 0xFF), 
        (uint8_t)((y_out >> 8) & 0xFF),
        (uint8_t)scrollState
    };
    
    input->setValue(msg, sizeof(msg));
    input->notify();
}

class ServerCallbacks : public BLEServerCallbacks {
    void onConnect(BLEServer* pServer) override { bleConnected = true; }
    void onDisconnect(BLEServer* pServer) override { 
        bleConnected = false; 
        pServer->getAdvertising()->start(); 
    }
};

/*
 * --- Main Setup ---
 */
void setup() {
    if (!ON_BATTERY) Serial.begin(BAUD_RATE);
    Wire.begin(21, 22);
    Wire.setClock(I2C_SPD_FAST); // 400kHz fast I2C

    // Initialize Inputs and Interrupts
    pinMode(PIN_MPU_INT, INPUT_PULLUP);
    attachInterrupt(digitalPinToInterrupt(PIN_MPU_INT), mpuInterruptSR, FALLING);

    pinMode(PIN_WAKE_BTN, INPUT_PULLUP);
    pinMode(PIN_L_CLICK,  INPUT_PULLUP);
    pinMode(PIN_R_CLICK,  INPUT_PULLUP);
    pinMode(PIN_UP_ARROW, INPUT_PULLUP);
    pinMode(PIN_DN_ARROW, INPUT_PULLUP);
    pinMode(PIN_CENTER,   INPUT_PULLUP);
    pinMode(PIN_MODE,     INPUT_PULLUP);

    // Initialize Outputs
    pinMode(PIN_LED_RED,    OUTPUT);
    pinMode(PIN_LED_YELLOW, OUTPUT);
    pinMode(PIN_LED_GREEN1, OUTPUT);
    pinMode(PIN_LED_GREEN2, OUTPUT);
    ledcAttach(PIN_LED_BLUE_PWM, PWM_FREQ, PWM_RESOLUTION); 

    analogReadResolution(12);
    
    // Boot and configure IMU
    setMPUPowerState(true);
    configureMPUAccuracy();

    // Initialize BLE Stack
    BLEDevice::init(DEVICE_NAME);
    BLEServer *pServer = BLEDevice::createServer();
    pServer->setCallbacks(new ServerCallbacks());
    hid = new BLEHIDDevice(pServer);
    input = hid->inputReport(1);
    hid->reportMap((uint8_t*)hidReportMap, sizeof(hidReportMap));
    hid->startServices();
    pServer->getAdvertising()->start();
    
    // Enable Deep Sleep wake-up on hardware button
    esp_sleep_enable_ext0_wakeup((gpio_num_t)PIN_WAKE_BTN, 0); 
    currentBatteryLevel = getBatteryLevel();
    
    if (!ON_BATTERY) Serial.println("System Initialized Successfully.");
}

/*
 * --- Main Loop ---
 */
void loop() {
    unsigned long currentMillis = millis();

    // 1. Battery Verification
    if (currentMillis - lastBatteryCheck >= BATT_CHECK_INTERVAL_MS || lastBatteryCheck == 0) {
        lastBatteryCheck = currentMillis;
        currentBatteryLevel = getBatteryLevel();
    }
    updateBatteryLEDs(currentBatteryLevel);

    // 2. Status LED Animation
    if (currentMode == MODE_NORMAL) {
        ledcWrite(PIN_LED_BLUE_PWM, LED_PWM_MAX); 
    } 
    else if (currentMode == MODE_ECO) {
        // Continuous sine wave breathing
        int pwmVal = (int)((sin(currentMillis * (2.0f * PI / LED_BREATH_CYCLE)) + 1.0f) * (LED_PWM_MAX / 2.0f));
        ledcWrite(PIN_LED_BLUE_PWM, pwmVal);
    } 
    else if (currentMode == MODE_PAUSED) {
        // Advanced animation: 500ms fade-in, 500ms fade-out, 1000ms idle
        unsigned long cycle = currentMillis % (unsigned long)LED_BREATH_CYCLE;
        if (cycle < 500) {
            ledcWrite(PIN_LED_BLUE_PWM, (cycle * LED_PWM_MAX) / 500);
        } else if (cycle < 1000) {
            ledcWrite(PIN_LED_BLUE_PWM, ((1000 - cycle) * LED_PWM_MAX) / 500);
        } else {
            ledcWrite(PIN_LED_BLUE_PWM, 0);
        }
    }

    // 3. Read Hardware Inputs
    bool readL    = digitalRead(PIN_L_CLICK);
    bool readR    = digitalRead(PIN_R_CLICK);
    bool readUp   = digitalRead(PIN_UP_ARROW);
    bool readDn   = digitalRead(PIN_DN_ARROW);
    bool readCent = digitalRead(PIN_CENTER);
    bool readMode = digitalRead(PIN_MODE);
    bool readWake = digitalRead(PIN_WAKE_BTN);

    if (readWake == LOW) {
        if (!ON_BATTERY)Serial.println("Entering Deep Sleep...");
        setMPUPowerState(false); 
        delay(DEEPSLEEP_DELAY_MS);
        esp_deep_sleep_start();
    }

    // Action Button Processing
    bool stateChanged = false;

    if (readL != lastLClick) {
        if (readL == LOW) { mouseButtonsState |= 0x01; }
        else              { mouseButtonsState &= ~0x01; }
        stateChanged = true;
        lastLClick = readL;
    }
    
    if (readR != lastRClick) {
        if (readR == LOW) { mouseButtonsState |= 0x02; }
        else              { mouseButtonsState &= ~0x02; }
        stateChanged = true;
        lastRClick = readR;
    }

    if (readUp != lastUp) {
        if (readUp == LOW)
            scrollState = 1;
        else
            scrollState = 0;
        stateChanged = true;
        lastUp = readUp;
    }

    if (readDn != lastDn) {
        if (readDn == LOW)
            scrollState = -1;
        else
            scrollState = 0;
        stateChanged = true;
        lastDn = readDn;
    }

    // Force an immediate BLE transmission to ensure responsive clicks
    if (stateChanged) {
        AbsoluteAngles current = getAbsoluteAngles();
        transmitHIDReport(current.roll, current.yaw);
    }

    // Center Cursor
    if (readCent == LOW && lastCenter == HIGH) {
        angleOffsetRoll  = g_angles.roll;
        angleOffsetPitch = g_angles.pitch;
        angleOffsetYaw   = g_angles.yaw;
    }
    lastCenter = readCent;

    // Toggle System Mode
    if (readMode == LOW && lastMode == HIGH) {
        if (currentMode == MODE_NORMAL) {
            currentMode = MODE_ECO;
            setMPUSampleRate(SMPLRT_ECO); 
            if (!ON_BATTERY) Serial.println("Mode: ECO");
        } else if (currentMode == MODE_ECO) {
            currentMode = MODE_PAUSED;
            setMPUSampleRate(SMPLRT_ECO); 
            if (!ON_BATTERY) Serial.println("Mode: PAUSED");
        } else {
            currentMode = MODE_NORMAL;
            setMPUSampleRate(SMPLRT_NORMAL);   
            if (!ON_BATTERY) Serial.println("Mode: NORMAL");
        }
        
        // Reset accumulation variables
        sumRoll = 0.0f; sumPitch = 0.0f; sumYaw = 0.0f; sampleCount = 0;
        delay(DEBOUNCE_DELAY_MS); 
    }
    lastMode = readMode;

    // 4. IMU Data Acquisition (Triggered exclusively by hardware interrupt)
    if (mpuDataReady) {
        mpuDataReady = false; 

        unsigned long currentMicros = micros();
        if (lastImuMicros == 0) lastImuMicros = currentMicros;
        
        float dt = (currentMicros - lastImuMicros) / MICROS_IN_SECOND; 
        lastImuMicros = currentMicros;

        if (mpuRunning) {
            readRawIMUToGlobal();
            convertIMUToUnits();
            applySensorFusion(dt);
            
            AbsoluteAngles current = getAbsoluteAngles();
            sumRoll  += current.roll;
            sumPitch += current.pitch;
            sumYaw   += current.yaw;
            sampleCount++;
        }
    }

    // 5. Periodic BLE Transmission (Sends averaged values)
    unsigned long dtBleMs = currentMillis - lastBleSend;
    unsigned long intervalMinta = (currentMode == MODE_ECO) ? BLE_INTERVAL_ECO_MS : BLE_INTERVAL_NORMAL_MS; 

    if (dtBleMs >= intervalMinta) {
        lastBleSend = currentMillis;
        
        if (sampleCount > 0) {
            float avgRoll  = sumRoll / sampleCount;
            float avgYaw   = sumYaw / sampleCount;
            
            transmitHIDReport(avgRoll, avgYaw);
        }
        
        // Reset accumulation for the next BLE window
        sumRoll  = 0.0f;
        sumPitch = 0.0f;
        sumYaw   = 0.0f;
        sampleCount = 0;
    }
}
