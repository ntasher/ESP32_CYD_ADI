#include <Wire.h>
#include "Hardware.h"
#include <LittleFS.h>
#include "Sensors.h"
#include "Display.h"
#include "Persistence.h"
#include "Config.h"
#include "Sim.h"
#include "Map.h"
#include "HSI.h"
#include "Clock.h"
#include "EIS.h"
#include "DebugIMU.h"
#include <time.h>
#include <nvs_flash.h>
#include <Preferences.h>
#include "soc/soc.h"
#include "soc/rtc_cntl_reg.h"

// --- Global State ---
DisplayMode currentMode = SCREEN_ADI;
SystemState currentState = SPLASH;
FlightData currentAttitude = {};
SensorState currentHardware = {};

#define ADCFACTOR 0.00265f
#define BAT_ADC   1

float pitchZoom = 5.0f;
float magDeclination = 0.0f;
bool simEnabled = false;
unsigned long lastUpdate = 0;
int timeoutSetting = 0;
int lastFPS = 0;

unsigned long lastActivityTime = 0;
unsigned long lastTouchTime = 0;
bool settingsChanged = false;
DisplayMode previousMode = SCREEN_ADI;

FlightClock myClock;
TaskHandle_t SensorTaskHandle = NULL;

void printFPS();
void runHardwareScheduler();

void onEnterMapScreen() {
    updateMapOffset(0.0f, 0.0f, true, false);
    FlightData snap = getFlightAttitude();
    if (!snap.gpsValid) {
        float savedLat = 0.0f, savedLon = 0.0f;
        if (loadLastGPSCoords(savedLat, savedLon)) {
            setBaselineCoordsIfNoFix(savedLat, savedLon);
            Serial.printf(">> Map opened without GPS fix: centered on saved NVS baseline (Lat: %.6f, Lon: %.6f)\n", savedLat, savedLon);
        } else {
            Serial.printf(">> Map opened without GPS fix: using default baseline (Lat: %.6f, Lon: %.6f)\n", snap.lat, snap.lon);
        }
    }
}

// Non-blocking line-buffered Serial Command Processor (zero loop stalls!)
void handleSerialCommands() {
    static char cmdBuf[96];
    static size_t cmdLen = 0;

    while (Serial.available() > 0) {
        char c = (char)Serial.read();
        if (c == '\r') continue;
        if (c != '\n') {
            if (cmdLen + 1 < sizeof(cmdBuf)) cmdBuf[cmdLen++] = c;
            continue;
        }
        cmdBuf[cmdLen] = '\0';
        cmdLen = 0;

        String cmd(cmdBuf);
        cmd.trim();
        cmd.toUpperCase();
        if (cmd.length() == 0) continue;

        if (cmd.startsWith("KP=")) {
            float val = cmd.substring(3).toFloat();
            for (int i = 0; i < 5; i++) {
                if (fabsf(kpValues[i] - val) < 0.02f) { kpIdx = i; break; }
            }
            saveAHRSDSettings(currentAHRSMode, kpIdx, kiIdx);
            Serial.printf(">> Kp set to: %.3f (idx %d)\n", kpValues[kpIdx], kpIdx);
        } else if (cmd.startsWith("KI=")) {
            float val = cmd.substring(3).toFloat();
            for (int i = 0; i < 5; i++) {
                if (fabsf(kiValues[i] - val) < 0.002f) { kiIdx = i; break; }
            }
            saveAHRSDSettings(currentAHRSMode, kpIdx, kiIdx);
            Serial.printf(">> Ki set to: %.4f (idx %d)\n", kiValues[kiIdx], kiIdx);
        } else if (cmd.startsWith("VIB=")) {
            int val = cmd.substring(4).toInt();
            vibFilterLevel = constrain(val, 0, 4);
            saveVibSettings(vibFilterLevel, vibSpeedIdx);
            Serial.printf(">> Vib Filter Level: %s (%d)\n", vibLevelNames[vibFilterLevel], vibFilterLevel);
        } else if (cmd.startsWith("VSPD=")) {
            int val = cmd.substring(5).toInt();
            for (int i = 0; i < 5; i++) {
                if (vibSpeedValues[i] == val) { vibSpeedIdx = i; break; }
            }
            saveVibSettings(vibFilterLevel, vibSpeedIdx);
            Serial.printf(">> Vib Speed Threshold: %d KT (idx %d)\n", vibSpeedValues[vibSpeedIdx], vibSpeedIdx);
        } else if (cmd.startsWith("MODE=")) {
            int val = cmd.substring(5).toInt();
            currentAHRSMode = constrain(val, 0, 2);
            resetAHRS();
            saveAHRSDSettings(currentAHRSMode, kpIdx, kiIdx);
            Serial.printf(">> AHRS Mode set to: %d (filter reset)\n", currentAHRSMode);
        } else if (cmd == "STATUS" || cmd == "STAT") {
            FlightData fd = getFlightAttitude();
            SensorState ss = getSensorState();
            const char *magNames[] = {"NONE", "HMC5883L", "QMC5883L", "MMC", "HP5883"};
            Serial.println("\n--- ADI SYSTEM STATUS ---");
            Serial.printf("Build   : %s | FPS: %d | Heap: %u B | Vbat: %.2f V\n",
                          BUILD_TIMESTAMP, lastFPS, (unsigned int)ESP.getFreeHeap(), fd.vbat);
            Serial.printf("Attitude: Pitch: %6.2f | Roll: %6.2f | Hdg: %5.1f | Slip: %5.2f\n",
                          fd.pitch, fd.roll, fd.heading, fd.slip);
            Serial.printf("Nav/GPS : GS: %5.1f KT (%s, %d sats, HDOP %.1f, %lu baud, chars %lu)\n",
                          fd.speed, fd.gpsValid ? "LOCKED" : "SEARCH", fd.sats,
                          getLastGpsHdop(), (unsigned long)getActiveGpsBaud(), gps.charsProcessed());
            Serial.printf("Alt/VSI : Alt: %6.1f FT | VSI: %+6.0f FPM | Track: %5.1f\n",
                          fd.alt, fd.filteredVSI, fd.track);
            Serial.printf("GPS Pos : Lat: %.6f | Lon: %.6f | Mock: %s\n",
                          fd.lat, fd.lon, mockGPS ? "YES (San Diego)" : "NO");
            float savedLat = 0.0f, savedLon = 0.0f;
            if (loadLastGPSCoords(savedLat, savedLon)) {
                float dist = calculateDistanceMiles(savedLat, savedLon, fd.lat, fd.lon);
                Serial.printf("NVS Base: Lat: %.6f | Lon: %.6f (Dist: %.1f mi)\n", savedLat, savedLon, dist);
            } else {
                Serial.println("NVS Base: None stored (using default coords)");
            }
            Serial.printf("IMU     : %s (errs=%lu) | Acc: X:%5.2f Y:%5.2f Z:%5.2f | Norm:%5.2f\n",
                          ss.imuHealthy ? "OK" : "FAULT", (unsigned long)ss.imuErrorCount,
                          ss.accX, ss.accY, ss.accZ,
                          sqrtf(ss.accX * ss.accX + ss.accY * ss.accY + ss.accZ * ss.accZ));
            Serial.printf("Gyro    : X:%6.2f Y:%6.2f Z:%6.2f DPS\n", ss.gyroX, ss.gyroY, ss.gyroZ);
            Serial.printf("Mag     : %s (%s, errs=%lu) | Raw: X:%.0f Y:%.0f Z:%.0f | NCorr:%+.1f Decl:%+.1f\n",
                          magNames[constrain((int)detectedMag, 0, 4)],
                          ss.magHealthy ? "OK" : "OFF/ERR", (unsigned long)ss.magErrorCount,
                          ss.magX, ss.magY, ss.magZ, fd.northCorrection, magDeclination);
            Serial.printf("AHRS    : Mode:%d | KP:%.2f (idx %d) | KI:%.3f (idx %d) | CentG:%+.3f\n",
                          currentAHRSMode, kpValues[kpIdx], kpIdx, kiValues[kiIdx], kiIdx, fd.centripetal_gf);
            Serial.printf("VibFilt : %s (lvl %d) | SpdThresh: %d KT | Active: %s\n",
                          vibLevelNames[vibFilterLevel], vibFilterLevel, vibSpeedValues[vibSpeedIdx],
                          (fd.speed >= (float)vibSpeedValues[vibSpeedIdx]) ? "YES" : "NO");
            Serial.println("-------------------------\n");
        } else if (cmd.startsWith("SETGPS=")) {
            String coords = cmd.substring(7);
            int commaIdx = coords.indexOf(',');
            if (commaIdx > 0) {
                float newLat = coords.substring(0, commaIdx).toFloat();
                float newLon = coords.substring(commaIdx + 1).toFloat();
                saveLastGPSCoords(newLat, newLon);
                initGPSPersistence();
                setBaselineCoordsIfNoFix(newLat, newLon);
                Serial.printf(">> Manual GPS baseline set: Lat=%.6f, Lon=%.6f\n", newLat, newLon);
            } else {
                Serial.println(">> Usage: SETGPS=<lat>,<lon> (e.g. SETGPS=32.7336,-117.1897)");
            }
        } else if (cmd == "CLEARGPS") {
            clearLastGPSCoords();
            initGPSPersistence();
            setBaselineCoordsIfNoFix(32.0f, 35.0f);
            Serial.println(">> Cleared GPS baseline in NVS. Reverted to default coordinates (32.0, 35.0)");
        } else if (cmd.startsWith("MOCK=")) {
            String val = cmd.substring(5);
            val.trim();
            if (val == "1" || val == "ON" || val == "TRUE") {
                mockGPS = true;
                Serial.println(">> Mock GPS: ENABLED (San Diego Orbit 1.5NM NE of KSAN @ 90KT)");
            } else {
                mockGPS = false;
                Serial.println(">> Mock GPS: DISABLED (Live GPS)");
            }
        } else if (cmd == "MAP") {
            currentMode = SCREEN_MAP;
            previousMode = currentMode;
            onEnterMapScreen();
            Serial.println(">> Display switched to MAP screen");
        } else if (cmd == "ADI") {
            currentMode = SCREEN_ADI;
            previousMode = currentMode;
            Serial.println(">> Display switched to ADI screen");
        } else if (cmd == "HSI") {
            currentMode = SCREEN_HSI;
            previousMode = currentMode;
            Serial.println(">> Display switched to HSI screen");
        } else if (cmd == "EIS") {
            currentMode = SCREEN_EIS;
            previousMode = currentMode;
            Serial.println(">> Display switched to EIS screen");
        } else if (cmd == "CALGYRO") {
            Serial.println("Calibrating stationary gyro biases...");
            calibrateGyro();
        } else if (cmd == "ZERONORTH") {
            currentAttitude.northCorrection = 0.0f;
            magDeclination = 0.0f;
            saveNorthOffset(0.0f);
            zeroMagSettings();
            Serial.println(">> Zeroed northCorrection and magDeclination in NVS");
        } else if (cmd == "RESETAHRS") {
            resetAHRS();
            Serial.println(">> AHRS state reset");
        } else if (cmd == "HELP") {
            Serial.println("Commands: STATUS, MOCK=<0|1>, ADI, HSI, EIS, MAP, VIB=<0..4>, VSPD=<20..40>, KP=<val>, KI=<val>, MODE=<0..2>, CALGYRO, RESETAHRS, SETGPS=<lat>,<lon>, CLEARGPS");
        }
    }
}

static void probeRegister(byte addr, byte reg, const char *label) {
    Wire1.beginTransmission(addr);
    Wire1.write(reg);
    if (Wire1.endTransmission() == 0) {
        Wire1.requestFrom(addr, (byte)1);
        if (Wire1.available()) {
            byte val = Wire1.read();
            Serial.printf("  [0x%02X] %-15s (Reg 0x%02X): 0x%02X\n", addr, label, reg, val);
        }
    }
}

void Iscan() {
    I2CMagLock lock;
    if (!lock.isLocked()) return;
    Serial.printf("\nScanning Wire1 (SDA=%d, SCL=%d)...\n", MAG_SDA, MAG_SCL);
    bool found = false;
    for (byte address = 1; address < 127; address++) {
        Wire1.beginTransmission(address);
        if (Wire1.endTransmission() == 0) {
            found = true;
            Serial.printf("\n>>> Found Device at 0x%02X <<<\n", address);
            probeRegister(address, 0x0F, "ST WHO_AM_I");
            probeRegister(address, 0x4F, "ST MAG_ID");
            probeRegister(address, 0x40, "Bosch CHIP_ID");
            probeRegister(address, 0x39, "Memsic ID");
            probeRegister(address, 0x0A, "HMC/QMC ID_A");
            probeRegister(address, 0x0B, "HMC/QMC ID_B");
            probeRegister(address, 0x0C, "HMC/QMC ID_C");
        }
    }
    if (!found) Serial.println("No I2C devices found on Wire1.");
    Serial.println("-----------------------------------");
}

// ============================================================================
// --- CORE 0 HIGH-PRECISION 100 Hz SENSOR & AHRS TASK ---
// ============================================================================
void SensorTask(void *pvParameters) {
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xFrequency = pdMS_TO_TICKS(10); // Exact 100 Hz
    SensorState hw = getSensorState();
    int magCounter = 0;

    for (;;) {
        // 1. Single 12-byte I2C burst read of Accel + Gyro (zero skew, 2x less bus traffic!)
        float ax, ay, az, gx, gy, gz;
        if (readImuBurst(ax, ay, az, gx, gy, gz, true)) {
            hw.accX = ax; hw.accY = ay; hw.accZ = az;
            hw.gyroX = gx; hw.gyroY = gy; hw.gyroZ = gz;
            hw.lastIMUUpdate = millis();
            hw.imuHealthy = true;
        } else {
            hw.imuErrorCount++;
            if (millis() - hw.lastIMUUpdate > 500) hw.imuHealthy = false;
        }

        // 2. Magnetometer @ 25 Hz
        if (++magCounter >= 4) {
            magCounter = 0;
            if (detectedMag != MAG_NONE) {
                float mx, my, mz;
                if (getRawMag(mx, my, mz)) {
                    hw.magX = mx; hw.magY = my; hw.magZ = mz;
                    hw.magHealthy = true;
                } else {
                    hw.magErrorCount++;
                    hw.magHealthy = false;
                }
            } else {
                hw.magHealthy = false;
            }
        }

        setSensorState(hw);

        // 3. Run AHRS at 100 Hz on a snapshot and write ONLY attitude fields back (zero GPS clobbering!)
        if (hw.imuHealthy) {
            FlightData att = getFlightAttitude();
            switch (currentAHRSMode) {
                case 0:
                    updateAHRSstd(att, hw, magDeclination, 0.98f);
                    break;
                case 1:
                    updateAHRSMahony(att, hw, magDeclination);
                    break;
                case 2:
                    updateAHRSMahony_ADA(att, hw, magDeclination);
                    break;
                default:
                    updateAHRSMahony(att, hw, magDeclination);
                    break;
            }
            updateAttitudeState(att.pitch, att.roll, att.slip, att.heading, att.normA, att.centripetal_gf);
        }

        vTaskDelayUntil(&xLastWakeTime, xFrequency);
    }
}

void setup() {
    initStateMutex();
#ifdef BOARD_S3_TOUCH_128
    WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0);
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);
#endif
    Serial.begin(115200);
    Serial.println("\n--- ESP32_CYD_ADI SYSTEM BOOT ---");
    Serial.printf("Build: %s | PSRAM: %d bytes\n", BUILD_TIMESTAMP, ESP.getPsramSize());

    // 1. Initialize I2C (with bus recovery & mutexes) + Auto-Baud GPS
    initI2C();
    initGPS();

    // 2. Filesystem & Settings
    if (LittleFS.begin(true)) {
        simEnabled = loadSimSetting();
        currentAttitude.simEnabled = simEnabled;
    }

    // 3. Initialize Display (Backlight-Safe)
    initDisplay();
    pinMode(BACKLIGHT_PIN, OUTPUT);
    digitalWrite(BACKLIGHT_PIN, LOW);

    // 4. Draw Splash
    drawSplash("/splash.bmp");
    digitalWrite(BACKLIGHT_PIN, HIGH);

    // 5. Initialize IMU & Magnetometer
    initSensors();

    float ox, oy, oz, sx, sy, sz;
    loadSettings(pitchZoom, magDeclination, ox, oy, oz, sx, sy, sz);
    loadNorthOffset(currentAttitude.northCorrection);
    Serial.printf("Heading Trim: NorthCorr=%+.1f deg | MagDecl=%+.1f deg\n",
                  currentAttitude.northCorrection, magDeclination);

    // 6. Boot Config Menu Entrance Window
    uint32_t startTime = millis();
    bool shouldEnterConfig = false;
    while (millis() - startTime < 1000) {
        uint16_t tx, ty;
        if (getCapTouch(&tx, &ty)) {
            shouldEnterConfig = true;
            break;
        }
        delay(10);
    }

    // Splash Serial Number & Build Timestamp (visuals preserved 100%)
    tft.setTextColor(0xFFFF);
    tft.setTextDatum(middle_center);
    int currentSN = getStoredSerial();
    tft.setFont(&fonts::FreeSans12pt7b);
    tft.drawString("SN:000" + String(currentSN), 120, 200);

    tft.setFont(&fonts::FreeSans9pt7b);
    tft.drawString(BUILD_TIMESTAMP, 120, 220);

    startTime = millis();
    while (!shouldEnterConfig && (millis() - startTime < 2000)) {
        uint16_t tx, ty;
        if (getCapTouch(&tx, &ty)) {
            shouldEnterConfig = true;
            break;
        }
        delay(10);
    }

    if (shouldEnterConfig) {
        runSetupMenu();
        simEnabled = loadSimSetting();
        currentAttitude.simEnabled = simEnabled;
    }

    // 7. Finalize Boot State
    lastUpdate = millis();
    struct timeval tv = {.tv_sec = 0, .tv_usec = 0};
    settimeofday(&tv, NULL);

    currentAttitude.GPSdebug = loadGPSDebug();
    currentAttitude.mapX = 0.0f;
    currentAttitude.mapY = 0.0f;
    currentAttitude.simProfile = loadSimProfile();
    currentAttitude.normA = 0.0f;
    currentAttitude.displayAHRSsetup = loadAHRSMode();
    timeoutSetting = loadClockTimeout();

    float savedLat = 0.0f, savedLon = 0.0f;
    if (loadLastGPSCoords(savedLat, savedLon)) {
        currentAttitude.lat = savedLat;
        currentAttitude.lon = savedLon;
        Serial.printf(">> Boot: Loaded saved GPS baseline: Lat=%.6f, Lon=%.6f\n", savedLat, savedLon);
    } else {
        Serial.printf(">> Boot: No saved GPS baseline in NVS; using default (Lat=%.6f, Lon=%.6f)\n",
                      currentAttitude.lat, currentAttitude.lon);
    }

    analogReadResolution(12);
    analogSetPinAttenuation(BAT_ADC, ADC_11db);
    currentAttitude.vbat = analogRead(BAT_ADC) * ADCFACTOR;

    myClock.begin();
    loadAHRSDSettings(currentAHRSMode, kpIdx, kiIdx);
    loadVibSettings(vibFilterLevel, vibSpeedIdx);

    xTaskCreatePinnedToCore(
        SensorTask,
        "SensorTask",
        4096,
        NULL,
        3,
        &SensorTaskHandle,
        0
    );

    startBLEConnextTask(currentAttitude);

    currentMode = SCREEN_ADI;
    previousMode = SCREEN_ADI;
    lastActivityTime = millis();
}

void loop() {
    runHardwareScheduler();

    if (simEnabled) {
        updateSimulation(currentAttitude, true);
    }

    // Auto-Clock Motion Wake / Timeout
    if (timeoutSetting > 0) {
        if (isMoving()) {
            lastActivityTime = millis();
            if (currentMode == SCREEN_CLOCK) {
                currentMode = previousMode;
                if (currentMode == SCREEN_MAP) onEnterMapScreen();
            }
        } else if (currentMode != SCREEN_CLOCK && (millis() - lastActivityTime > (unsigned long)timeoutSetting * 1000UL)) {
            previousMode = currentMode;
            currentMode = SCREEN_CLOCK;
        }
    }

    // Touch Input Handling
    uint16_t tx, ty;
    if (getCapTouch(&tx, &ty)) {
        lastActivityTime = millis();

        if (tx >= 70 && tx <= 170 && ty >= 70 && ty <= 170) {
            currentMode = (DisplayMode)((currentMode + 1) % 4);
            previousMode = currentMode;
            if (currentMode == SCREEN_MAP) onEnterMapScreen();

            delay(120);
            while (getCapTouch(&tx, &ty)) delay(15);
        } else if (currentMode == SCREEN_MAP) {
            float dx = 0.0f, dy = 0.0f;
            if (ty < 80)  dy = -20.0f;
            if (ty > 160) dy =  20.0f;
            if (tx < 80)  dx = -20.0f;
            if (tx > 160) dx =  20.0f;
            if (dx != 0.0f || dy != 0.0f) {
                updateMapOffset(dx, dy);
                lastTouchTime = millis();
            }
        } else if (currentMode == SCREEN_ADI) {
            lastTouchTime = millis();
            settingsChanged = true;
            FlightData snap = getFlightAttitude();
            if (ty < 80) {
                pitchZoom += (tx < 120) ? -0.05f : 0.05f;
                pitchZoom = constrain(pitchZoom, 3.0f, 12.0f);
            } else if (ty >= 175 && ty <= 205 && snap.displayAHRSsetup) {
                if (barPage == 0) {
                    if (tx < 98) {
                        currentAHRSMode = (currentAHRSMode + 1) % 3;
                        resetAHRS();
                    } else if (tx >= 98 && tx < 145) {
                        kpIdx = (kpIdx + 1) % 5;
                    } else if (tx >= 145 && tx < 190) {
                        kiIdx = (kiIdx + 1) % 5;
                    } else if (tx >= 190) {
                        barPage = 1;
                    }
                } else {
                    if (tx < 115) {
                        vibFilterLevel = (vibFilterLevel + 1) % 5;
                    } else if (tx >= 115 && tx < 180) {
                        vibSpeedIdx = (vibSpeedIdx + 1) % 5;
                    } else if (tx >= 180) {
                        barPage = 0;
                    }
                }
                // Debounce single tap on AHRS config bar so one tap doesn't cycle multiple modes
                delay(150);
            }
        }
    }

    if (settingsChanged && (millis() - lastTouchTime > 15000)) {
        saveSettings(pitchZoom, magDeclination);
        saveAHRSDSettings(currentAHRSMode, kpIdx, kiIdx);
        saveVibSettings(vibFilterLevel, vibSpeedIdx);
        settingsChanged = false;
    }

    // Thread-safe Render Snapshot (All Visuals Preserved 100%)
    FlightData renderData = getFlightAttitude();
    switch (currentMode) {
        case SCREEN_ADI:
            renderInstrument(renderData, pitchZoom);
            break;
        case SCREEN_HSI:
            renderHSI2(renderData.heading, renderData.heading, renderData.speed);
            break;
        case SCREEN_EIS:
            renderEIS(renderData);
            break;
        case SCREEN_MAP:
            renderMap(renderData);
            if ((millis() - lastTouchTime) > 10000) {
                updateMapOffset(0.0f, 0.0f, false, true);
            }
            break;
        case SCREEN_CLOCK:
            renderClock();
            break;
    }

    printFPS();
    handleSerialCommands();
    delay(5);
}

void printFPS() {
    static unsigned long lastMillis = 0;
    static int frames = 0;
    frames++;
    if (millis() - lastMillis >= 1000) {
        lastFPS = frames;
        frames = 0;
        lastMillis = millis();
    }
}

void runHardwareScheduler() {
    // 1. GPS - High Priority Non-Blocking UART Drain & Nav Update
    updateGPS(currentAttitude);
    FlightData snap = getFlightAttitude();
    if (snap.gpsValid) {
        myClock.updateFromGPS(snap.lat, snap.lon);
    }

    // 2. Smooth EMA Battery Voltage Sampling (eliminates ADC bar flicker)
    static float filteredVbat = 0.0f;
    static uint32_t lastBatMs = 0;
    uint32_t now = millis();
    if (filteredVbat == 0.0f || (now - lastBatMs >= 100)) {
        lastBatMs = now;
        float rawVbat = analogRead(BAT_ADC) * ADCFACTOR;
        if (filteredVbat == 0.0f) filteredVbat = rawVbat;
        else filteredVbat = (filteredVbat * 0.90f) + (rawVbat * 0.10f);
        updateBatteryVoltage(filteredVbat);
    }
}
