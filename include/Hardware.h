#ifndef HARDWARE_H
#define HARDWARE_H

#include <Arduino.h>
#include <Wire.h>

// Global I2C Mutex declaration
extern SemaphoreHandle_t i2cMutex;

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

// --- Universal Initializers ---
inline void initI2C() {
    if (i2cMutex == NULL) {
        i2cMutex = xSemaphoreCreateMutex();
    }
    pinMode(I2C_SDA, INPUT_PULLUP);
    pinMode(I2C_SCL, INPUT_PULLUP);
    Wire.begin(I2C_SDA, I2C_SCL, 100000); // Set I2C speed to 100KHz
    Wire.setTimeOut(50);                 // Timeout 50ms
}

// --- Exception-Safe I2C Lock Guard (RAII Pattern) ---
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

#endif // HARDWARE_H