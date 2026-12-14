#ifndef HARDWARE_H
#define HARDWARE_H

#include <Arduino.h>
#include <Wire.h>

// Global I2C Mutex declarations (Wire = IMU/Touch, Wire1 = Magnetometer)
extern SemaphoreHandle_t i2cMutex;
extern SemaphoreHandle_t i2cMagMutex;

// ==========================================
// ESP32-C3 Round LCD
// ==========================================
#if defined(BOARD_C3_ROUND)
    #define TFT_BL          10
    #define TFT_MOSI        7
    #define TFT_SCLK        6
    #define TFT_CS          10
    #define TFT_DC          2
    #define TFT_RST         8

    #define I2C_SDA         4
    #define I2C_SCL         5

    #define GPS_RX          20
    #define GPS_TX          21
    #define BACKLIGHT_PIN   3

// ==========================================
// ESP32-S3-Touch-LCD-1.28
// ==========================================
#elif defined(BOARD_S3_TOUCH_128)
    #define TFT_BL          2
    #define TFT_CS          9   // LCD Chip Select
    #define TFT_DC          8   // LCD Data/Command
    #define TFT_RST         14  // LCD Reset
    #define TFT_SCLK        10  // LCD Clock
    #define TFT_MOSI        11  // LCD MOSI
    #define TFT_MISO        12  // LCD MISO
    #define BACKLIGHT_PIN   2
    #define I2C_SDA         6
    #define I2C_SCL         7

    #define GPS_RX          18
    #define GPS_TX          17
    #define IMU_I2C_ADDR    0x6B  // Standard address for QMI8658C
    #define MAG_SDA         15
    #define MAG_SCL         16
#endif

// --- I2C Bus Recovery (9 SCL pulses + STOP clears stuck slaves after EMI/brownout) ---
inline void recoverI2CBus(int sdaPin, int sclPin) {
    pinMode(sdaPin, INPUT_PULLUP);
    pinMode(sclPin, OUTPUT);
    digitalWrite(sclPin, HIGH);
    delayMicroseconds(10);
    for (int i = 0; i < 9; i++) {
        digitalWrite(sclPin, LOW);
        delayMicroseconds(10);
        digitalWrite(sclPin, HIGH);
        delayMicroseconds(10);
        if (digitalRead(sdaPin) == HIGH && i >= 2) break;
    }
    // Generate STOP condition
    pinMode(sdaPin, OUTPUT);
    digitalWrite(sdaPin, LOW);
    delayMicroseconds(10);
    digitalWrite(sclPin, HIGH);
    delayMicroseconds(10);
    digitalWrite(sdaPin, HIGH);
    delayMicroseconds(10);
    pinMode(sdaPin, INPUT_PULLUP);
    pinMode(sclPin, INPUT_PULLUP);
}

// --- Universal Initializers ---
inline void initI2C() {
    if (i2cMutex == NULL) {
        i2cMutex = xSemaphoreCreateMutex();
    }
    if (i2cMagMutex == NULL) {
        i2cMagMutex = xSemaphoreCreateMutex();
    }
    recoverI2CBus(I2C_SDA, I2C_SCL);
    Wire.begin(I2C_SDA, I2C_SCL, 400000); // 400 kHz Fast-Mode I2C for crisp 100 Hz burst IMU + Touch
    Wire.setTimeOut(25);
}

// --- Exception-Safe I2C Lock Guards (RAII Pattern) ---
class I2CLock {
public:
    I2CLock(TickType_t timeout = pdMS_TO_TICKS(50)) {
        if (i2cMutex != NULL) {
            _locked = (xSemaphoreTake(i2cMutex, timeout) == pdTRUE);
        } else {
            _locked = false;
        }
    }
    ~I2CLock() {
        if (_locked && i2cMutex != NULL) {
            xSemaphoreGive(i2cMutex);
        }
    }
    bool isLocked() const { return _locked; }
private:
    bool _locked;
};

class I2CMagLock {
public:
    I2CMagLock(TickType_t timeout = pdMS_TO_TICKS(50)) {
        if (i2cMagMutex != NULL) {
            _locked = (xSemaphoreTake(i2cMagMutex, timeout) == pdTRUE);
        } else {
            _locked = false;
        }
    }
    ~I2CMagLock() {
        if (_locked && i2cMagMutex != NULL) {
            xSemaphoreGive(i2cMagMutex);
        }
    }
    bool isLocked() const { return _locked; }
private:
    bool _locked;
};

#endif // HARDWARE_H
