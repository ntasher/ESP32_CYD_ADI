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

extern Preferences prefs;

#define readTimems 20 // 20ms sample interval for sensors
#define touchSample 5 // sample every 5 times IMU sensors are read

// --- Global State ---
DisplayMode currentMode = SCREEN_ADI;
SystemState currentState = SPLASH;
FlightData currentAttitude = {};
SensorState currentHardware = {};

#define ADCFACTOR 0.00265
#define BAT_ADC 1

/*
const int BACKLIGHT_PIN = 3;
const int I2C_SDA = 4;
const int I2C_SCL = 5;
*/

float pitchZoom = 5.0f;
float magDeclination = 0.0f;
bool simEnabled = false;
bool MahonyAHRS = false;
unsigned long lastUpdate = 0;
int timeoutSetting;

// Function Prototypes
bool getCapTouch(uint16_t *x, uint16_t *y);
void printFPS();
void runHardwareScheduler();

unsigned long lastActivityTime = 0;
DisplayMode previousMode = SCREEN_ADI; // Use your actual enum type

static float lastMag = 1.0f;

FlightClock myClock;

void handleAutoClock()
{
    int timeoutSetting = loadClockTimeout();
    if (timeoutSetting == 0)
        return;

    if (isMoving())
    {
        lastActivityTime = millis();
        // If we are currently in clock mode, switch back to what we were viewing
        if (currentMode == SCREEN_CLOCK)
        {
            currentMode = previousMode;
        }
    }
    else
    {
        // If timed out and not already on the clock, switch to it
        if (currentMode != SCREEN_CLOCK && (millis() - lastActivityTime > (timeoutSetting * 1000)))
        {
            previousMode = currentMode;
            currentMode = SCREEN_CLOCK;
        }
    }
}

void onEnterMapScreen()
{
    currentAttitude.mapX = 0;
    currentAttitude.mapY = 0;
    if (!currentAttitude.gpsValid)
    {
        float savedLat = 0.0f, savedLon = 0.0f;
        if (loadLastGPSCoords(savedLat, savedLon))
        {
            if (stateMutex != NULL && xSemaphoreTake(stateMutex, pdMS_TO_TICKS(10)) == pdTRUE)
            {
                currentAttitude.lat = savedLat;
                currentAttitude.lon = savedLon;
                xSemaphoreGive(stateMutex);
            }
            else
            {
                currentAttitude.lat = savedLat;
                currentAttitude.lon = savedLon;
            }
            Serial.printf(">> Map opened without GPS fix: centered on saved NVS baseline (Lat: %.6f, Lon: %.6f)\n", savedLat, savedLon);
        }
        else
        {
            Serial.printf(">> Map opened without GPS fix: using default baseline (Lat: %.6f, Lon: %.6f)\n", currentAttitude.lat, currentAttitude.lon);
        }
    }
}

void handleSerialCommands()
{
    if (Serial.available() > 0)
    {
        Serial.setTimeout(25);
        String cmd = Serial.readStringUntil('\n');
        cmd.trim();
        cmd.toUpperCase();

        if (cmd.startsWith("KP="))
        {
            float val = cmd.substring(3).toFloat();
            for (int i = 0; i < 5; i++) {
                if (abs(kpValues[i] - val) < 0.02f) { kpIdx = i; break; }
            }
            saveAHRSDSettings(currentAHRSMode, kpIdx, kiIdx);
            Serial.printf(">> Kp set to: %f (idx %d)\n", kpValues[kpIdx], kpIdx);
        }
        else if (cmd.startsWith("KI="))
        {
            float val = cmd.substring(3).toFloat();
            for (int i = 0; i < 5; i++) {
                if (abs(kiValues[i] - val) < 0.002f) { kiIdx = i; break; }
            }
            saveAHRSDSettings(currentAHRSMode, kpIdx, kiIdx);
            Serial.printf(">> Ki set to: %f (idx %d)\n", kiValues[kiIdx], kiIdx);
        }
        else if (cmd.startsWith("VIB="))
        {
            int val = cmd.substring(4).toInt();
            vibFilterLevel = constrain(val, 0, 4);
            saveVibSettings(vibFilterLevel, vibSpeedIdx);
            Serial.printf(">> Vib Filter Level: %s (%d)\n", vibLevelNames[vibFilterLevel], vibFilterLevel);
        }
        else if (cmd.startsWith("VSPD="))
        {
            int val = cmd.substring(5).toInt();
            for (int i = 0; i < 5; i++) {
                if (vibSpeedValues[i] == val) { vibSpeedIdx = i; break; }
            }
            saveVibSettings(vibFilterLevel, vibSpeedIdx);
            Serial.printf(">> Vib Speed Threshold: %d KT (idx %d)\n", vibSpeedValues[vibSpeedIdx], vibSpeedIdx);
        }
        else if (cmd.startsWith("MODE="))
        {
            int val = cmd.substring(5).toInt();
            currentAHRSMode = constrain(val, 0, 2);
            saveAHRSDSettings(currentAHRSMode, kpIdx, kiIdx);
            Serial.printf(">> AHRS Mode set to: %d\n", currentAHRSMode);
        }
        else if (cmd == "STATUS" || cmd == "STAT")
        {
            FlightData fd = getFlightAttitude();
            SensorState ss = getSensorState();
            Serial.println("\n--- ADI SYSTEM STATUS ---");
            Serial.printf("Attitude: Pitch: %6.2f | Roll: %6.2f | Hdg: %5.1f | Slip: %5.2f\n", fd.pitch, fd.roll, fd.heading, fd.slip);
            Serial.printf("Airspeed/GS: %5.1f KT (GPS %s) | Alt: %6.1f FT | Track: %5.1f\n", fd.speed, fd.gpsValid ? "LOCKED" : "SEARCH", fd.alt, fd.track);
            Serial.printf("GPS Pos: Lat: %.6f | Lon: %.6f | Mock: %s\n", fd.lat, fd.lon, mockGPS ? "YES (San Diego)" : "NO");
            float savedLat = 0.0f, savedLon = 0.0f;
            if (loadLastGPSCoords(savedLat, savedLon))
            {
                float dist = calculateDistanceMiles(savedLat, savedLon, fd.lat, fd.lon);
                Serial.printf("NVS Baseline: Lat: %.6f | Lon: %.6f (Dist: %.1f mi)\n", savedLat, savedLon, dist);
            }
            else
            {
                Serial.println("NVS Baseline: None stored (using default coords)");
            }
            Serial.printf("Sensors Accel: X: %5.2f Y: %5.2f Z: %5.2f | Norm: %5.2f\n", ss.accX, ss.accY, ss.accZ, sqrt(ss.accX*ss.accX+ss.accY*ss.accY+ss.accZ*ss.accZ));
            Serial.printf("Sensors Gyro : X: %6.2f Y: %6.2f Z: %6.2f DPS\n", ss.gyroX, ss.gyroY, ss.gyroZ);
            Serial.printf("AHRS Config  : Mode: %d | KP: %.2f (idx %d) | KI: %.3f (idx %d)\n", currentAHRSMode, kpValues[kpIdx], kpIdx, kiValues[kiIdx], kiIdx);
            Serial.printf("Vib Filter   : %s (lvl %d) | Speed Thresh: %d KT | In-Flight Active: %s\n",
                          vibLevelNames[vibFilterLevel], vibFilterLevel, vibSpeedValues[vibSpeedIdx],
                          (fd.speed >= (float)vibSpeedValues[vibSpeedIdx]) ? "YES" : "NO");
            Serial.println("-------------------------\n");
        }
        else if (cmd.startsWith("SETGPS="))
        {
            String coords = cmd.substring(7);
            int commaIdx = coords.indexOf(',');
            if (commaIdx > 0)
            {
                float newLat = coords.substring(0, commaIdx).toFloat();
                float newLon = coords.substring(commaIdx + 1).toFloat();
                saveLastGPSCoords(newLat, newLon);
                initGPSPersistence();
                if (!currentAttitude.gpsValid)
                {
                    if (stateMutex != NULL && xSemaphoreTake(stateMutex, pdMS_TO_TICKS(10)) == pdTRUE)
                    {
                        currentAttitude.lat = newLat;
                        currentAttitude.lon = newLon;
                        xSemaphoreGive(stateMutex);
                    }
                    else
                    {
                        currentAttitude.lat = newLat;
                        currentAttitude.lon = newLon;
                    }
                }
                Serial.printf(">> Manual GPS baseline set: Lat=%.6f, Lon=%.6f\n", newLat, newLon);
            }
            else
            {
                Serial.println(">> Usage: SETGPS=<lat>,<lon> (e.g. SETGPS=32.7336,-117.1897)");
            }
        }
        else if (cmd == "CLEARGPS")
        {
            clearLastGPSCoords();
            initGPSPersistence();
            if (!currentAttitude.gpsValid)
            {
                if (stateMutex != NULL && xSemaphoreTake(stateMutex, pdMS_TO_TICKS(10)) == pdTRUE)
                {
                    currentAttitude.lat = 32.0f;
                    currentAttitude.lon = 35.0f;
                    xSemaphoreGive(stateMutex);
                }
                else
                {
                    currentAttitude.lat = 32.0f;
                    currentAttitude.lon = 35.0f;
                }
            }
            Serial.println(">> Cleared GPS baseline in NVS. Reverted to default coordinates (32.0, 35.0)");
        }
        else if (cmd.startsWith("MOCK="))
        {
            String val = cmd.substring(5);
            val.trim();
            if (val == "1" || val == "ON" || val == "TRUE")
            {
                mockGPS = true;
                Serial.println(">> Mock GPS: ENABLED (San Diego Orbit 1.5NM NE of KSAN @ 90KT)");
            }
            else
            {
                mockGPS = false;
                Serial.println(">> Mock GPS: DISABLED (Live GPS)");
            }
        }
        else if (cmd == "MAP")
        {
            currentMode = SCREEN_MAP;
            previousMode = currentMode;
            onEnterMapScreen();
            Serial.println(">> Display switched to MAP screen");
        }
        else if (cmd == "ADI")
        {
            currentMode = SCREEN_ADI;
            previousMode = currentMode;
            Serial.println(">> Display switched to ADI screen");
        }
        else if (cmd == "CALGYRO")
        {
            Serial.println("Calibrating stationary gyro biases...");
            calibrateGyro();
        }
        else if (cmd == "HELP")
        {
            Serial.println("Commands: STATUS, MOCK=<0|1>, MAP, ADI, VIB=<0..4>, VSPD=<20|25|30|35|40>, KP=<val>, KI=<val>, MODE=<0..2>, CALGYRO");
        }
    }
}

void probeRegister(byte addr, byte reg, const char *label)
{
    Wire1.beginTransmission(addr);
    Wire1.write(reg);
    if (Wire1.endTransmission() == 0)
    {
        Wire1.requestFrom(addr, (byte)1);
        if (Wire1.available())
        {
            byte val = Wire1.read();
            Serial.printf("  [0x%02X] %-15s (Reg 0x%02X): 0x%02X\n", addr, label, reg, val);
        }
    }
}

void Iscan()
{
    Serial.println("\nScanning Wire1 (4, 5)...");
    bool found = false;

    for (byte address = 1; address < 127; address++)
    {
        Wire1.beginTransmission(address);
        byte error = Wire1.endTransmission();

        if (error == 0)
        {
            found = true;
            Serial.printf("\n>>> Found Device at 0x%02X <<<\n", address);

            // 1. Check if it's an ST Sensor (LSM303 / LIS3MDL style)
            // Common ID Register: 0x0F (WHO_AM_I)
            probeRegister(address, 0x0F, "ST WHO_AM_I");
            // Some ST Mags use 0x4F
            probeRegister(address, 0x4F, "ST MAG_ID");

            // 2. Check if it's a Bosch Sensor (BMM150 style)
            // Common ID Register: 0x40
            probeRegister(address, 0x40, "Bosch CHIP_ID");

            // 3. Check if it's a Memsic Sensor (MMC5603 / 5883 style)
            // Common ID Register: 0x39 or 0x20
            probeRegister(address, 0x39, "Memsic PRODUCT_ID");

            // 4. Check if it's a Honeywell / QMC Clone
            // Identification registers A, B, C (10, 11, 12)
            probeRegister(address, 0x0A, "HMC/QMC ID_A");
            probeRegister(address, 0x0B, "HMC/QMC ID_B");
            probeRegister(address, 0x0C, "HMC/QMC ID_C");

            // 5. Try the 0x2C 'Mystery' offset you saw earlier
            probeRegister(address, 0x67, "LSM303 STATUS");
        }
    }

    if (!found)
        Serial.println("No I2C devices found on Wire1.");

    Serial.println("-----------------------------------");
}

// Task handle for Core 0
TaskHandle_t SensorTaskHandle;

void SensorTask(void *pvParameters)
{
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xFrequency = pdMS_TO_TICKS(10); // 10ms = 100Hz

    for (;;)
    {
        // 1. Read High-Speed Sensors safely
        SensorState hw = getSensorState();
        getRawAccel(hw.accX, hw.accY, hw.accZ);
        getRawGyro(hw.gyroX, hw.gyroY, hw.gyroZ, true);
        hw.lastIMUUpdate = millis();

        // 2. Lower speed sensors (Magnetometer @ 25Hz)
        static int magCounter = 0;
        if (++magCounter % 4 == 0)
        {
            getRawMag(hw.magX, hw.magY, hw.magZ);
        }

        setSensorState(hw);

        // 3. Run the AHRS Math at exactly 100Hz
        FlightData att = getFlightAttitude();
        switch(currentAHRSMode)
        {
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
                att.pitch = 45;
                att.roll = 45;
        }

        setFlightAttitude(att);

        // Wait for the next 10ms cycle
        vTaskDelayUntil(&xLastWakeTime, xFrequency);
    }
}

void setup()
{
    initStateMutex();
#ifdef BOARD_S3_TOUCH_128
    WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0);
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND)
    {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);
    prefs.begin("flight-inst", false);
#endif
    Serial.begin(115200);

    Serial.println("\n--- SYSTEM BOOT ---");
    Serial.printf("PSRAM size: %d bytes\n", ESP.getPsramSize());

    // 1. Initialize I2C with Mutex protection
    initI2C();
    initGPS();
    // 2. Filesystem & Settings
    if (LittleFS.begin(true))
    {
        currentAttitude.simEnabled = loadSimSetting();
    }

    // 3. Initialize Display (Backlight-Safe)
    initDisplay();
    pinMode(BACKLIGHT_PIN, OUTPUT);
    digitalWrite(BACKLIGHT_PIN, LOW);

    // 4. Draw Splash (Using your Config.cpp function)
    drawSplash("/splash.bmp");

    // 5. Backlight ON
    digitalWrite(BACKLIGHT_PIN, HIGH);
    initSensors();

    float ox, oy, oz, sx, sy, sz;
    loadSettings(pitchZoom, magDeclination, ox, oy, oz, sx, sy, sz);
    loadNorthOffset(currentAttitude.northCorrection);
    // setMagOffsets(ox, oy, oz, sx, sy, sz);

    // 6. Config Entrance
    uint32_t startTime = millis();
    bool shouldEnterConfig = false;
    while (millis() - startTime < 1000)
    {
        uint16_t tx, ty;
        if (getCapTouch(&tx, &ty))
        {
            shouldEnterConfig = true;
            break;
        }
        delay(10);
    }

    // now print serial number
    tft.setTextColor(0xFFFF);
    tft.setTextDatum(middle_center);
    int currentSN = getStoredSerial();
    tft.setFont(&fonts::FreeSans12pt7b);
    tft.drawString("SN:000" + String(currentSN), 120, 200);

    tft.setFont(&fonts::FreeSans9pt7b);
    tft.drawString( BUILD_TIMESTAMP, 120, 220);

    startTime = millis();

    while (millis() - startTime < 2000)
    {
        uint16_t tx, ty;
        if (getCapTouch(&tx, &ty))
        {
            shouldEnterConfig = true;
            break;
        }
        delay(10);
    }

    if (shouldEnterConfig)
    {
        runSetupMenu();
        simEnabled = loadSimSetting(); // Reload in case it changed
    }

    // Finalize Setup
    // initMap();
    lastUpdate = millis();
    // Initialize RTC to 0 (uninitialized) until valid GPS time sync
    struct timeval tv = {.tv_sec = 0, .tv_usec = 0};
    settimeofday(&tv, NULL);

    currentAttitude.GPSdebug = loadGPSDebug();
    currentAttitude.mapX = 0;
    currentAttitude.mapY = 0;
    currentAttitude.simProfile = loadSimProfile();
    currentAttitude.normA=0.0f;
    currentAttitude.displayAHRSsetup = loadAHRSMode();
    timeoutSetting = loadClockTimeout();

    float savedLat = 0.0f, savedLon = 0.0f;
    if (loadLastGPSCoords(savedLat, savedLon))
    {
        currentAttitude.lat = savedLat;
        currentAttitude.lon = savedLon;
        Serial.printf(">> Boot: Loaded saved GPS baseline: Lat=%.6f, Lon=%.6f\n", savedLat, savedLon);
    }
    else
    {
        Serial.printf(">> Boot: No saved GPS baseline in NVS; using default (Lat=%.6f, Lon=%.6f)\n", currentAttitude.lat, currentAttitude.lon);
    }

    // loadMahonyGains(MAHONY_KP,MAHONY_KI)

    // MAHONY_KI=0.01f;
    // MAHONY_KP=0.5f;
    analogReadResolution(12);
    analogSetPinAttenuation(1, ADC_11db); // GPIO1
    myClock.begin();
    loadAHRSDSettings(currentAHRSMode,kpIdx,kiIdx);
    loadVibSettings(vibFilterLevel, vibSpeedIdx);


    xTaskCreatePinnedToCore(
        SensorTask,        // Function to implement the task 
        "SensorTask",      // Name of the task 
        4096,              // Stack size in words 
        NULL,              // Task input parameter 
        3,                 // Priority (High) 
        &SensorTaskHandle, // Task handle 
        0                  // Core 0 
    );

    //startGDL90Task(currentAttitude);
    startBLEConnextTask(currentAttitude);

    currentMode = SCREEN_ADI;
    previousMode = SCREEN_ADI;
    lastActivityTime = millis();
}

unsigned long lastTouchTime = 0;
bool settingsChanged = false;

void loop()
{
    // Iscan();
    runHardwareScheduler();
    if (currentAttitude.simEnabled)
    {
        updateSimulation(currentAttitude, true);
        // Serial.println("SIM UPD");
    }
    else
    {
    }
    /*
        if (MahonyAHRS)
            updateAHRSMahony(currentAttitude, magDeclination);
        else
            updateAHRSstd(currentAttitude, magDeclination, 0.88);
    */
    if (isMoving() && (timeoutSetting != 0))
    {
        lastActivityTime = millis();
        // If we were in Auto-Clock, return to the previous flight screen
        if (currentMode == SCREEN_CLOCK)
        {
            currentMode = previousMode;
            if (currentMode == SCREEN_MAP)
            {
                onEnterMapScreen();
            }
        }
    }

    // 2. Check for Auto-Clock timeout

    if (timeoutSetting > 0 && currentMode != SCREEN_CLOCK)
    {
        if (millis() - lastActivityTime > (timeoutSetting * 1000))
        {
            previousMode = currentMode; // Remember what we were doing
            currentMode = SCREEN_CLOCK;
        }
    }

    // updateGPS(currentAttitude); // Keep the NMEA buffer clear
    // debugRawGPS(); // Temporary debug call

    // --- 1. DATA UPDATE BLOCK ---
    // This ensures currentAttitude is updated BEFORE rendering

    // --- 2. INPUT HANDLING ---
    uint16_t tx, ty;
    if (getCapTouch(&tx, &ty))
    {
        // Generous center tap hitbox: X: 70..170, Y: 70..170
        if (tx >= 70 && tx <= 170 && ty >= 70 && ty <= 170)
        {
            currentMode = (DisplayMode)((currentMode + 1) % 4);
            previousMode = currentMode;
            if (currentMode == SCREEN_MAP)
            {
                onEnterMapScreen();
            }

            delay(120);
            while (getCapTouch(&tx, &ty))
                delay(15);
        }
        else if (currentMode == SCREEN_MAP)
        {
            if (ty < 80)
                currentAttitude.mapY -= 20;
            if (ty > 160)
                currentAttitude.mapY += 20;
            if (tx < 80)
                currentAttitude.mapX -= 20;
            if (tx > 160)
                currentAttitude.mapX += 20;
            lastTouchTime = millis(); // timeout map movement to 10 seconds
        }
        else if (currentMode == SCREEN_ADI)
        {
            lastTouchTime = millis();
            settingsChanged = true;
            if (ty < 80)
            {
                pitchZoom += (tx < 120) ? -0.05 : 0.05;
                pitchZoom = constrain(pitchZoom, 3.0, 12.0);
            }
            // Hit box for the 20px bar (Y: 175 to 205)
            else if (ty >= 175 && ty <= 205 && currentAttitude.displayAHRSsetup) // only if AHRS config bar is showing
            {
                if (barPage == 0)
                {
                    if (tx < 98)
                    {
                        // Touch Mode area (Left)
                        currentAHRSMode = (currentAHRSMode + 1) % 3;
                    }
                    else if (tx >= 98 && tx < 145)
                    {
                        // Touch KP area (Center-Left)
                        kpIdx = (kpIdx + 1) % 5;
                    }
                    else if (tx >= 145 && tx < 190)
                    {
                        // Touch KI area (Center-Right)
                        kiIdx = (kiIdx + 1) % 5;
                    }
                    else if (tx >= 190)
                    {
                        // Switch to Vib / Speed page (Right)
                        barPage = 1;
                    }
                }
                else
                {
                    if (tx < 115)
                    {
                        // Touch Vib Filter Level area (OFF..ULT)
                        vibFilterLevel = (vibFilterLevel + 1) % 5;
                    }
                    else if (tx >= 115 && tx < 180)
                    {
                        // Touch Flight Speed Threshold area (20..40 KT)
                        vibSpeedIdx = (vibSpeedIdx + 1) % 5;
                    }
                    else if (tx >= 180)
                    {
                        // Switch back to AHRS gains page (Right)
                        barPage = 0;
                    }
                }
            }
        }
    }

    if (settingsChanged && (millis() - lastTouchTime > 15000))
    {
        saveSettings(pitchZoom, magDeclination);
        saveAHRSDSettings(currentAHRSMode, kpIdx, kiIdx);
        saveVibSettings(vibFilterLevel, vibSpeedIdx);
        settingsChanged = false;
    }

    // --- 3. RENDERING BLOCK ---
    // Fetch thread-safe attitude snapshot
    FlightData renderData = getFlightAttitude();
    switch (currentMode)
    {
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
        // renderDebugIMU();
        if ((millis() - lastTouchTime) > 10000)
        {
            currentAttitude.mapX = (9 * currentAttitude.mapX) / 10;
            currentAttitude.mapY = (9 * currentAttitude.mapY) / 10;
        }
        break;
    case SCREEN_CLOCK:
        renderClock();
        break;
    }

    // Draw SIM label on top of the canvas if needed (before pushing)

    printFPS();
    handleSerialCommands();
    delay(5);
}

int lastFPS;

void printFPS()
{
    static unsigned long lastMillis = 0;
    static int frames = 0;
    frames++;
    if (millis() - lastMillis >= 1000)
    {
        // Serial.printf("FPS: %d | SIM: %s | Heap: %u  \n",
        //              frames, simEnabled ? "YES" : "NO", (unsigned int)ESP.getFreeHeap());
        lastFPS = frames;
        frames = 0;
        lastMillis = millis();
    }
}

void runHardwareScheduler()
{
    static uint32_t tick = 0;
    uint32_t now = millis();

    // 1. GPS - High Priority Serial Buffer Reading
    // We poll this EVERY loop to prevent the Serial buffer from overflowing
    updateGPS(currentAttitude);
    if (currentAttitude.gpsValid)
        myClock.updateFromGPS(currentAttitude.lat, currentAttitude.lon);

    // 2. IMU - Polled every 40ms (Tick 1, 2, 3...)
    /*
        if (now - currentHardware.lastIMUUpdate >= readTimems)
        {
            getRawAccel(currentHardware.accX, currentHardware.accY, currentHardware.accZ);
            getRawGyro(currentHardware.gyroX, currentHardware.gyroY, currentHardware.gyroZ, true); // get calibrated data
            currentHardware.lastIMUUpdate = now;
            updateIMUHistory(currentHardware);
            tick++; // Increment tick only when IMU is polled
        }
    */
    // 3. TOUCH - Polled every 2nd IMU tick (100ms)
    /* if (tick % touchSample == 0)
     {
         currentHardware.touched = getCapTouch(&currentHardware.touchX, &currentHardware.touchY);
     }*/

    // 4. MAG - Polled every 4th IMU tick (200ms)
    // Compass data doesn't change as fast as gravity/gyro
    /*  if (tick % 4 == 0)
      {
          getRawMag(currentHardware.magX, currentHardware.magY, currentHardware.magZ);
          // Serial.printf("RAW -> X: %.0f | Y: %.0f | Z: %.0f\n", currentHardware.magX,currentHardware.magY,currentHardware.magZ);
      }*/
    currentAttitude.vbat = analogRead(BAT_ADC) * ADCFACTOR;
    // 5. DIAGNOSTICS - Every 100 ticks (5 seconds)
    if (tick++ >= 100)
    {
        // Serial.printf("System Heartbeat: FPS %d | Heap %d  Bat V %0.2f\n", lastFPS, ESP.getFreeHeap(),currentAttitude.vbat);
        tick = 0;
    }
}