#include "Sensors.h"
#include "Persistence.h"
#include "Display.h"
#include <Wire.h>
#include "Map.h"
#include "Hardware.h"
#include <NimBLEDevice.h>
#include <math.h>
#include <string.h>

// --- Mutex Handles ---
SemaphoreHandle_t i2cMutex = NULL;
SemaphoreHandle_t i2cMagMutex = NULL;
SemaphoreHandle_t stateMutex = NULL;

void initStateMutex() {
    if (stateMutex == NULL) {
        stateMutex = xSemaphoreCreateMutex();
    }
}

void setFlightAttitude(const FlightData &data) {
    if (stateMutex != NULL && xSemaphoreTake(stateMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
        currentAttitude = data;
        xSemaphoreGive(stateMutex);
    } else {
        currentAttitude = data;
    }
}

FlightData getFlightAttitude() {
    FlightData result;
    if (stateMutex != NULL && xSemaphoreTake(stateMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
        result = currentAttitude;
        xSemaphoreGive(stateMutex);
    } else {
        result = currentAttitude;
    }
    return result;
}

// Core 0 AHRS ONLY writes attitude fields -> never clobbers Core 1 GPS/Sim/Map/Battery!
void updateAttitudeState(float pitch, float roll, float slip, float heading, float normA, float centripetalGf) {
    if (stateMutex != NULL && xSemaphoreTake(stateMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
        if (!mockGPS) {
            currentAttitude.pitch = pitch;
            currentAttitude.roll = roll;
            currentAttitude.slip = slip;
            currentAttitude.heading = heading;
        }
        currentAttitude.normA = normA;
        currentAttitude.centripetal_gf = centripetalGf;
        xSemaphoreGive(stateMutex);
    }
}

// Core 1 GPS ONLY writes GPS/Nav/VSI fields -> never clobbers Core 0 AHRS attitude!
void updateGpsState(float lat, float lon, float alt, float speed, float track, float vsi,
                    bool gpsValid, int sats, bool overrideAttitude,
                    float mockPitch, float mockRoll, float mockHeading) {
    if (stateMutex != NULL && xSemaphoreTake(stateMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
        currentAttitude.gpsValid = gpsValid;
        currentAttitude.sats = constrain(sats, 0, 99);
        if (gpsValid) {
            currentAttitude.lat = lat;
            currentAttitude.lon = lon;
            if (!currentAttitude.simEnabled || overrideAttitude) {
                currentAttitude.alt = alt;
                currentAttitude.speed = speed;
                currentAttitude.filteredVSI = vsi;
            }
            currentAttitude.track = track;
        }
        if (overrideAttitude) {
            currentAttitude.pitch = mockPitch;
            currentAttitude.roll = mockRoll;
            currentAttitude.heading = mockHeading;
        }
        xSemaphoreGive(stateMutex);
    }
}

void updateSimFlightState(float speed, float alt, float vsi) {
    if (stateMutex != NULL && xSemaphoreTake(stateMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
        currentAttitude.speed = speed;
        currentAttitude.alt = alt;
        currentAttitude.filteredVSI = vsi;
        xSemaphoreGive(stateMutex);
    }
}

void updateBatteryVoltage(float vbat) {
    if (stateMutex != NULL && xSemaphoreTake(stateMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
        currentAttitude.vbat = vbat;
        xSemaphoreGive(stateMutex);
    }
}

void updateMapOffset(float dx, float dy, bool resetToZero, bool decay) {
    if (stateMutex != NULL && xSemaphoreTake(stateMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
        if (resetToZero) {
            currentAttitude.mapX = 0.0f;
            currentAttitude.mapY = 0.0f;
        } else if (decay) {
            currentAttitude.mapX = (9.0f * currentAttitude.mapX) / 10.0f;
            currentAttitude.mapY = (9.0f * currentAttitude.mapY) / 10.0f;
            if (fabsf(currentAttitude.mapX) < 1.0f) currentAttitude.mapX = 0.0f;
            if (fabsf(currentAttitude.mapY) < 1.0f) currentAttitude.mapY = 0.0f;
        } else {
            currentAttitude.mapX += dx;
            currentAttitude.mapY += dy;
        }
        xSemaphoreGive(stateMutex);
    }
}

void setBaselineCoordsIfNoFix(float lat, float lon) {
    if (stateMutex != NULL && xSemaphoreTake(stateMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
        if (!currentAttitude.gpsValid) {
            currentAttitude.lat = lat;
            currentAttitude.lon = lon;
        }
        xSemaphoreGive(stateMutex);
    }
}

void setSensorState(const SensorState &state) {
    if (stateMutex != NULL && xSemaphoreTake(stateMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
        currentHardware = state;
        xSemaphoreGive(stateMutex);
    } else {
        currentHardware = state;
    }
}

SensorState getSensorState() {
    SensorState result;
    if (stateMutex != NULL && xSemaphoreTake(stateMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
        result = currentHardware;
        xSemaphoreGive(stateMutex);
    } else {
        result = currentHardware;
    }
    return result;
}

// --- GPS & Magnetometer Globals ---
TinyGPSPlus gps;
TinyGPSCustom satsInView(gps, "GPGSV", 3);
TinyGPSCustom gnSatsInView(gps, "GNGSV", 3);

HardwareSerial ss(1);
MagType detectedMag = MAG_NONE;
uint8_t magAddr = 0;
Adafruit_Mahony filter;

MapTrailData mapTrail;
int vibFilterLevel = 2; // Default to MED (Level 2)
int vibSpeedIdx = 2;    // Default to 30 knots
const int vibSpeedValues[5] = {20, 25, 30, 35, 40};
const char* const vibLevelNames[5] = {"OFF", "LOW", "MED", "HIGH", "ULT"};
bool mockGPS = false;

int mgx = 0, mgy = 0, mgz = 0;
#define TOUCH_I2C_ADD 0x15

static float magOffX = 0.0f, magOffY = 0.0f, magOffZ = 0.0f;
static float magScaleX = 1.0f, magScaleY = 1.0f, magScaleZ = 1.0f;

static float pitchOffset = 0.0f;
static float rollOffset = 0.0f;
static float slipOffset = 0.0f;

// Accelerometer & Gyro Biases
float accBiasX = 0.0f;
float accBiasY = 0.0f;
float accBiasZ = 0.0f;
static float gyroBiasX = 0.0f, gyroBiasY = 0.0f, gyroBiasZ = 0.0f;

// QMI8658C Registers & Scaling
// CTRL2 = 0x16 -> +/-4g (8192 LSB/g), 117.5 Hz ODR (prevents 2g clipping in 60 deg steep turns & turbulence!)
// CTRL3 = 0x56 -> +/-512 dps (64 LSB/dps), 117.5 Hz ODR (4x sharper gyro resolution vs 2048 dps!)
// CTRL5 = 0x77 -> 15 Hz hardware anti-aliasing LPF on both accel & gyro
#define QMI_ADDR  0x6B
#define QMI_CTRL1 0x02
#define QMI_CTRL2 0x03
#define QMI_CTRL3 0x04
#define QMI_CTRL5 0x06
#define QMI_CTRL7 0x08
static constexpr float QMI_ACC_LSB_PER_G   = 8192.0f;
static constexpr float QMI_GYRO_LSB_PER_DPS = 64.0f;

#define MAHONY_KP kpValues[kpIdx]
#define MAHONY_KI kiValues[kiIdx]

// GPS Health & Watchdog State
static uint32_t activeGpsBaud = 115200;
static uint32_t lastGpsByteMs = 0;
static uint32_t lastGpsReprobeMs = 0;
static float lastGpsHdop = 99.9f;

uint32_t getActiveGpsBaud() { return activeGpsBaud; }
float getLastGpsHdop() { return lastGpsHdop; }

// ============================================================================
// --- GPS INITIALIZATION WITH AUTO-BAUD DETECTION & VERIFIED CASIC COMMANDS ---
// ============================================================================

static bool probeGpsForNmea(uint32_t baud, uint32_t timeoutMs) {
    ss.updateBaudRate(baud);
    while (ss.available()) ss.read(); // flush stale bytes
    uint32_t t0 = millis();
    int validChars = 0;
    bool sawDollar = false;
    while (millis() - t0 < timeoutMs) {
        while (ss.available()) {
            int c = ss.read();
            if (c == '$') sawDollar = true;
            if (sawDollar && ((c >= 32 && c <= 126) || c == '\r' || c == '\n')) {
                validChars++;
                if (validChars >= 12) return true;
            }
        }
        delay(5);
    }
    return false;
}

static void configureCasicGps() {
    // All checksums mathematically verified:
    // 1. Enable GPS + BeiDou + GLONASS (QZSS enabled by default)
    ss.println("$PCAS04,7*1E");
    delay(40);
    // 2. Airborne < 2G Dynamic Platform Model (aviation dynamics, no road snapping!)
    ss.println("$PCAS11,5*18");
    delay(40);
    // 3. Disable Static Navigation / Zero-Speed Hold
    ss.println("$PCAS12,0*1E");
    delay(40);
    // 4. 5 Hz position update rate (200 ms)
    ss.println("$PCAS02,200*1D");
    delay(40);
    // 5. GGA=5Hz, GSV=1Hz (every 5th fix while searching), RMC=5Hz
    ss.println("$PCAS03,1,0,0,5,1,0,0,0*07");
    delay(40);
}

void initGPS() {
    Serial.println("Initializing GPS (Auto-Baud 115200/9600 + Airborne 5Hz)...");
    initGPSPersistence();

    ss.setRxBufferSize(1024); // Generous UART RX ring buffer prevents dropped NMEA sentences at 5Hz
    ss.begin(115200, SERIAL_8N1, GPS_RX, GPS_TX);
    delay(80);

    // 1. Check if GPS is ALREADY at 115200 (warm ESP32 reboot / menu exit)
    if (probeGpsForNmea(115200, 350)) {
        activeGpsBaud = 115200;
        configureCasicGps();
        Serial.println("GPS detected already at 115200 baud (warm start configured)");
    } else {
        // 2. Cold boot: talk at 9600, configure, and switch module to 115200
        ss.updateBaudRate(9600);
        delay(80);
        configureCasicGps();
        ss.println("$PCAS01,5*19"); // Switch module to 115200 baud (verified checksum *19)
        delay(100);

        if (probeGpsForNmea(115200, 400)) {
            activeGpsBaud = 115200;
            Serial.println("GPS switched & verified at 115200 baud");
        } else if (probeGpsForNmea(9600, 400)) {
            // Module ignored baud switch (e.g. non-CASIC receiver): stay cleanly at 9600!
            activeGpsBaud = 9600;
            Serial.println("GPS remained at 9600 baud (fallback verified)");
        } else {
            // No GPS connected yet: default to 115200, watchdog will auto-reprobe
            ss.updateBaudRate(115200);
            activeGpsBaud = 115200;
            Serial.println("GPS silent at boot; listening at 115200 (watchdog active)");
        }
    }
    lastGpsByteMs = millis();
    lastGpsReprobeMs = millis();
}

// ============================================================================
// --- DIFFERENTIAL GPS GROUND TRACK WITH CIRCULAR EMA FILTER ---
// ============================================================================
struct GPSHistoryEntry {
    double lat;
    double lon;
    uint32_t timeMs;
};

static const int GPS_HISTORY_SIZE = 30; // ~6s at 5Hz
static GPSHistoryEntry gpsHistory[GPS_HISTORY_SIZE];
static int gpsHistIndex = 0;
static int gpsHistTotal = 0;

static float filteredTrackSin = 0.0f;
static float filteredTrackCos = 1.0f;
static bool trackFilterInit = false;

void updateGroundTrack(FlightData &data) {
    if (!data.gpsValid) {
        trackFilterInit = false;
        gpsHistTotal = 0;
        return;
    }

    uint32_t now = millis();

    if (gpsHistTotal == 0 || (now - gpsHistory[(gpsHistIndex - 1 + GPS_HISTORY_SIZE) % GPS_HISTORY_SIZE].timeMs >= 150)) {
        gpsHistory[gpsHistIndex].lat = data.lat;
        gpsHistory[gpsHistIndex].lon = data.lon;
        gpsHistory[gpsHistIndex].timeMs = now;
        gpsHistIndex = (gpsHistIndex + 1) % GPS_HISTORY_SIZE;
        if (gpsHistTotal < GPS_HISTORY_SIZE) gpsHistTotal++;
    }

    const uint32_t TARGET_DIFF_WINDOW_MS = 2500;
    int bestSampleIdx = -1;
    uint32_t bestTimeDiff = 999999;

    for (int i = 0; i < gpsHistTotal; i++) {
        int idx = (gpsHistIndex - 1 - i + GPS_HISTORY_SIZE) % GPS_HISTORY_SIZE;
        uint32_t age = now - gpsHistory[idx].timeMs;
        if (age >= 1000 && age <= 5000) {
            uint32_t diff = (age > TARGET_DIFF_WINDOW_MS) ? (age - TARGET_DIFF_WINDOW_MS) : (TARGET_DIFF_WINDOW_MS - age);
            if (diff < bestTimeDiff) {
                bestTimeDiff = diff;
                bestSampleIdx = idx;
            }
        }
    }

    float rawTrack = -1.0f;

    if (bestSampleIdx >= 0) {
        double dLat = (data.lat - gpsHistory[bestSampleIdx].lat);
        double dLon = (data.lon - gpsHistory[bestSampleIdx].lon);
        double avgLatRad = ((data.lat + gpsHistory[bestSampleIdx].lat) * 0.5) * 0.017453292519943295;

        double dY = dLat * 111139.0;
        double dX = dLon * 111139.0 * cos(avgLatRad);
        double distMeters = sqrt(dX * dX + dY * dY);

        if (distMeters >= 1.5 || data.speed >= 2.0f) {
            double bearingRad = atan2(dX, dY);
            rawTrack = (float)(bearingRad * 57.29577951308232);
            if (rawTrack < 0.0f) rawTrack += 360.0f;
        }
    }

    if (rawTrack < 0.0f && gps.course.isValid() && data.speed >= 2.0f) {
        rawTrack = gps.course.deg();
    }

    if (rawTrack >= 0.0f) {
        float rawRad = rawTrack * 0.0174532925f;
        float s = sinf(rawRad);
        float c = cosf(rawRad);

        if (!trackFilterInit) {
            filteredTrackSin = s;
            filteredTrackCos = c;
            trackFilterInit = true;
        } else {
            const float alpha = 0.22f;
            filteredTrackSin = (1.0f - alpha) * filteredTrackSin + alpha * s;
            filteredTrackCos = (1.0f - alpha) * filteredTrackCos + alpha * c;
        }

        float smoothTrack = atan2f(filteredTrackSin, filteredTrackCos) * 57.2957795f;
        if (smoothTrack < 0.0f) smoothTrack += 360.0f;
        data.track = smoothTrack;
    }
}

// ============================================================================
// --- SLIDING-WINDOW GPS VERTICAL SPEED INDICATOR (VSI in FPM) ---
// ============================================================================
struct AltSample {
    float altFt;
    uint32_t timeMs;
};
static const int VSI_BUF_SIZE = 20; // ~4s at 5Hz
static AltSample vsiBuf[VSI_BUF_SIZE];
static int vsiIdx = 0;
static int vsiCount = 0;

void updateVSI(FlightData &data) {
    if (!data.gpsValid) {
        vsiCount = 0;
        data.filteredVSI *= 0.85f;
        if (fabsf(data.filteredVSI) < 5.0f) data.filteredVSI = 0.0f;
        return;
    }

    uint32_t now = millis();
    if (vsiCount == 0 || (now - vsiBuf[(vsiIdx - 1 + VSI_BUF_SIZE) % VSI_BUF_SIZE].timeMs >= 180)) {
        vsiBuf[vsiIdx].altFt = data.alt;
        vsiBuf[vsiIdx].timeMs = now;
        vsiIdx = (vsiIdx + 1) % VSI_BUF_SIZE;
        if (vsiCount < VSI_BUF_SIZE) vsiCount++;
    }

    // Find altitude sample ~2.5-3.0s ago for clean, low-noise GPS climb/descent rate
    const uint32_t TARGET_MS = 2800;
    int bestIdx = -1;
    uint32_t bestDiff = 999999;
    for (int i = 0; i < vsiCount; i++) {
        int idx = (vsiIdx - 1 - i + VSI_BUF_SIZE) % VSI_BUF_SIZE;
        uint32_t age = now - vsiBuf[idx].timeMs;
        if (age >= 1200 && age <= 5000) {
            uint32_t diff = (age > TARGET_MS) ? (age - TARGET_MS) : (TARGET_MS - age);
            if (diff < bestDiff) {
                bestDiff = diff;
                bestIdx = idx;
            }
        }
    }

    if (bestIdx >= 0) {
        float dtSec = (now - vsiBuf[bestIdx].timeMs) / 1000.0f;
        if (dtSec > 0.5f) {
            float rawFpm = ((data.alt - vsiBuf[bestIdx].altFt) / dtSec) * 60.0f;
            rawFpm = constrain(rawFpm, -4000.0f, 4000.0f);
            // Reject single-frame wild GPS altitude glitches (>1500 fpm jump)
            if (fabsf(rawFpm - data.filteredVSI) > 1500.0f) {
                rawFpm = data.filteredVSI + ((rawFpm > data.filteredVSI) ? 350.0f : -350.0f);
            }
            data.filteredVSI = (data.filteredVSI * 0.80f) + (rawFpm * 0.20f);
            if (fabsf(data.filteredVSI) < 15.0f) data.filteredVSI = 0.0f;
        }
    }
}

// ============================================================================
// --- GPS DISTANCE & NVS BASELINE PERSISTENCE ---
// ============================================================================
float calculateDistanceMiles(float lat1, float lon1, float lat2, float lon2) {
    const float DEG_TO_RAD_F = 0.01745329251994329577f;
    float dLat = (lat2 - lat1) * DEG_TO_RAD_F;
    float dLon = (lon2 - lon1) * DEG_TO_RAD_F;
    float rLat1 = lat1 * DEG_TO_RAD_F;
    float rLat2 = lat2 * DEG_TO_RAD_F;

    float sinHalfDLat = sinf(dLat * 0.5f);
    float sinHalfDLon = sinf(dLon * 0.5f);

    float a = sinHalfDLat * sinHalfDLat +
              cosf(rLat1) * cosf(rLat2) * sinHalfDLon * sinHalfDLon;
    a = constrain(a, 0.0f, 1.0f);

    float c = 2.0f * atan2f(sqrtf(a), sqrtf(1.0f - a));
    return 3958.8f * c;
}

static float lastRecordedLat = 0.0f;
static float lastRecordedLon = 0.0f;
static bool hasRecordedPos = false;
static bool gpsPersistenceInit = false;

void initGPSPersistence() {
    float lat = 0.0f, lon = 0.0f;
    if (loadLastGPSCoords(lat, lon)) {
        lastRecordedLat = lat;
        lastRecordedLon = lon;
        hasRecordedPos = true;
        Serial.printf(">> NVS GPS Baseline loaded: Lat=%.6f, Lon=%.6f\n", lat, lon);
    } else {
        hasRecordedPos = false;
        Serial.println(">> NVS GPS Baseline: None stored (first fix will establish baseline)");
    }
    gpsPersistenceInit = true;
}

void checkAndSaveGPSDistance(float currentLat, float currentLon) {
    if (fabsf(currentLat) < 0.0001f && fabsf(currentLon) < 0.0001f) return;

    if (!gpsPersistenceInit) initGPSPersistence();

    if (!hasRecordedPos) {
        saveLastGPSCoords(currentLat, currentLon);
        lastRecordedLat = currentLat;
        lastRecordedLon = currentLon;
        hasRecordedPos = true;
        Serial.printf(">> GPS Initial baseline recorded to NVS: Lat=%.6f, Lon=%.6f\n", currentLat, currentLon);
    } else {
        float dist = calculateDistanceMiles(lastRecordedLat, lastRecordedLon, currentLat, currentLon);
        if (dist >= 50.0f) {
            Serial.printf(">> GPS moved %.1f miles from baseline (%.6f, %.6f). Saving to NVS: Lat=%.6f, Lon=%.6f\n",
                          dist, lastRecordedLat, lastRecordedLon, currentLat, currentLon);
            saveLastGPSCoords(currentLat, currentLon);
            lastRecordedLat = currentLat;
            lastRecordedLon = currentLon;
        }
    }
}

void updateGPS(FlightData &data) {
    static unsigned long lastBreadcrumbLocalMs = 0;

    if (mockGPS) {
        static unsigned long mockStartMs = 0;
        if (mockStartMs == 0) mockStartMs = millis();
        float t = (millis() - mockStartMs) / 1000.0f;

        // Center: 1.5 NM NE (bearing 045 deg) of KSAN (32.733600, -117.189700)
        const float lat0 = 32.751311f;
        const float lon0 = -117.168615f;
        const float rLat = 0.016698f;
        const float rLon = 0.019879f;
        const float omega = 0.024973f;
        float angle = omega * t;

        float lat = lat0 + rLat * cosf(angle);
        float lon = lon0 + rLon * sinf(angle);
        float hdg = fmodf(90.0f + angle * 57.29578f, 360.0f);
        if (hdg < 0.0f) hdg += 360.0f;

        updateGpsState(lat, lon, 2500.0f, 90.0f, hdg, 0.0f, true, 12, true, 0.0f, 15.0f, hdg);

        static unsigned long lastMockSaveCheckMs = 0;
        if (millis() - lastMockSaveCheckMs > 1000) {
            lastMockSaveCheckMs = millis();
            checkAndSaveGPSDistance(lat, lon);
        }

        if (millis() - lastBreadcrumbLocalMs > 3000) {
            float lonPct = (lon - MAP_LON_MIN) / (MAP_LON_MAX - MAP_LON_MIN);
            float latPct = (MAP_LAT_MAX - lat) / (MAP_LAT_MAX - MAP_LAT_MIN);
            mapTrail.trailX[mapTrail.trailPtr] = (int16_t)(lonPct * MAP_PIXEL_W);
            mapTrail.trailY[mapTrail.trailPtr] = (int16_t)(latPct * MAP_PIXEL_H);
            mapTrail.trailPtr = (mapTrail.trailPtr + 1) % MAX_BREADCRUMBS;
            if (mapTrail.trailCount < MAX_BREADCRUMBS) mapTrail.trailCount++;
            lastBreadcrumbLocalMs = millis();
        }
        return;
    }

    static bool gsvEnabled = true;
    FlightData snap = getFlightAttitude();

    // 1. Toggle GSV cleanly (ON while searching for live sat acquisition, OFF once locked to save GPS CPU)
    if (!snap.gpsValid && !gsvEnabled) {
        ss.println("$PCAS03,1,0,0,1,1,0,0,0*03");
        gsvEnabled = true;
    } else if (snap.gpsValid && gsvEnabled) {
        ss.println("$PCAS03,1,0,0,0,1,0,0,0*02");
        gsvEnabled = false;
    }

    // 2. Drain UART RX buffer cleanly (cap bytes per loop so loop() never stalls)
    int bytesRead = 0;
    while (ss.available() > 0 && bytesRead < 256) {
        int a = ss.read();
        gps.encode(a);
        bytesRead++;
    }
    uint32_t now = millis();
    if (bytesRead > 0) {
        lastGpsByteMs = now;
    } else if ((now - lastGpsByteMs > 12000) && (now - lastGpsReprobeMs > 15000)) {
        // Non-blocking baud watchdog: toggle between 115200 and 9600 if GPS goes completely silent
        lastGpsReprobeMs = now;
        activeGpsBaud = (activeGpsBaud == 115200) ? 9600 : 115200;
        ss.updateBaudRate(activeGpsBaud);
        Serial.printf(">> GPS Watchdog: silent >12s, probing %lu baud\n", (unsigned long)activeGpsBaud);
    }

    // 3. Live Satellite Count
    int sats = snap.sats;
    if (!snap.gpsValid) {
        if (satsInView.isUpdated() && satsInView.value()[0] != '\0')
            sats = atoi(satsInView.value());
        else if (gnSatsInView.isUpdated() && gnSatsInView.value()[0] != '\0')
            sats = atoi(gnSatsInView.value());
    } else if (gps.satellites.isValid()) {
        sats = (int)gps.satellites.value();
    }
    sats = constrain(sats, 0, 99);

    // 4. HDOP & Freshness-Gated Fix Validation (rejects stale >3.5s fixes & wild multipath HDOP >= 8.0)
    lastGpsHdop = gps.hdop.isValid() ? (float)gps.hdop.hdop() : 99.9f;
    bool hdopOk = (!gps.hdop.isValid() || lastGpsHdop < 8.0f);
    bool fixFresh = gps.location.isValid() && gps.location.age() < 3500 && hdopOk;

    if (fixFresh) {
        snap.speed = gps.speed.isValid() ? (float)gps.speed.knots() : snap.speed;
        if (snap.speed < 0.8f) snap.speed = 0.0f; // Clean stationary speed deadband
        snap.alt = gps.altitude.isValid() ? (float)gps.altitude.feet() : snap.alt;
        snap.lat = (float)gps.location.lat();
        snap.lon = (float)gps.location.lng();
        snap.gpsValid = true;
        snap.sats = sats;

        updateGroundTrack(snap);
        updateVSI(snap);

        updateGpsState(snap.lat, snap.lon, snap.alt, snap.speed, snap.track, snap.filteredVSI, true, sats);

        static unsigned long lastGpsSaveCheckMs = 0;
        if (now - lastGpsSaveCheckMs > 1000) {
            lastGpsSaveCheckMs = now;
            checkAndSaveGPSDistance(snap.lat, snap.lon);
        }

        if (now - lastBreadcrumbLocalMs > 5000) {
            float lonPct = (snap.lon - MAP_LON_MIN) / (MAP_LON_MAX - MAP_LON_MIN);
            float latPct = (MAP_LAT_MAX - snap.lat) / (MAP_LAT_MAX - MAP_LAT_MIN);
            mapTrail.trailX[mapTrail.trailPtr] = (int16_t)(lonPct * MAP_PIXEL_W);
            mapTrail.trailY[mapTrail.trailPtr] = (int16_t)(latPct * MAP_PIXEL_H);
            mapTrail.trailPtr = (mapTrail.trailPtr + 1) % MAX_BREADCRUMBS;
            if (mapTrail.trailCount < MAX_BREADCRUMBS) mapTrail.trailCount++;
            lastBreadcrumbLocalMs = now;
        }
    } else {
        snap.gpsValid = false;
        updateVSI(snap);
        updateGpsState(snap.lat, snap.lon, snap.alt, snap.speed, snap.track, snap.filteredVSI, false, sats);
    }

    if (gps.time.isUpdated()) {
        syncClockWithGPS();
    }
}

void syncClockWithGPS() {
    if (gps.time.isUpdated() && gps.date.isValid() && gps.date.year() >= 2025) {
        struct tm t = {};
        t.tm_year  = gps.date.year() - 1900;
        t.tm_mon   = gps.date.month() - 1;
        t.tm_mday  = gps.date.day();
        t.tm_hour  = gps.time.hour();
        t.tm_min   = gps.time.minute();
        t.tm_sec   = gps.time.second();
        t.tm_isdst = 0; // Explicitly UTC: prevents uninitialized tm_isdst random 1-hour offset!
        time_t timeSinceEpoch = mktime(&t);
        if (timeSinceEpoch != (time_t)-1) {
            struct timeval tv = {.tv_sec = timeSinceEpoch, .tv_usec = 0};
            settimeofday(&tv, NULL);
        }
    }
}

// ============================================================================
// --- QMI8658C IMU & MAGNETOMETER INITIALIZATION + BURST READ + RECOVERY ---
// ============================================================================

void writeReg(uint8_t deviceAddr, uint8_t reg, uint8_t value) {
    I2CMagLock lock;
    if (!lock.isLocked()) return;
    Wire1.beginTransmission(deviceAddr);
    Wire1.write(reg);
    Wire1.write(value);
    Wire1.endTransmission();
}

static bool configureQmi8658cUnlocked() {
    Wire.beginTransmission(QMI_ADDR);
    if (Wire.endTransmission() != 0) return false;

    auto wr = [](uint8_t reg, uint8_t val) {
        Wire.beginTransmission(QMI_ADDR);
        Wire.write(reg);
        Wire.write(val);
        Wire.endTransmission();
    };

    wr(QMI_CTRL1, 0x40); // Address auto-increment for 12-byte burst reads
    wr(QMI_CTRL2, 0x16); // +/-4g (8192 LSB/g), 117.5 Hz ODR (no 2g turn/turbulence clipping!)
    wr(QMI_CTRL3, 0x56); // +/-512 dps (64 LSB/dps), 117.5 Hz ODR (4x finer angular resolution!)
    wr(QMI_CTRL5, 0x77); // 15 Hz hardware LPF on both Accel & Gyro (rejects engine vibration!)
    wr(QMI_CTRL7, 0x43); // Enable Accel & Gyro + high-speed internal clock
    return true;
}

void initSensors() {
    {
        I2CLock lock;
        if (lock.isLocked() && configureQmi8658cUnlocked()) {
            Serial.println("QMI8658C Initialized (+/-4g, +/-512dps, 117.5Hz, 15Hz HW LPF)");
        } else {
            Serial.println("WARNING: QMI8658C not found on Wire!");
        }
    }

#if defined(BOARD_S3_TOUCH_128)
    recoverI2CBus(MAG_SDA, MAG_SCL);
    Wire1.begin(MAG_SDA, MAG_SCL, 100000);
    Wire1.setTimeOut(15);
#endif

    // --- AUTO-DETECT MAGNETOMETER ---
    {
        I2CMagLock lock;
        if (lock.isLocked()) {
            Wire1.beginTransmission(HMC_ADDR);
            if (Wire1.endTransmission() == 0) {
                detectedMag = MAG_HMC;
                magAddr = HMC_ADDR;
                Wire1.beginTransmission(magAddr); Wire1.write(0x00); Wire1.write(0x70); Wire1.endTransmission(); // 8-avg, 15Hz
                Wire1.beginTransmission(magAddr); Wire1.write(0x02); Wire1.write(0x00); Wire1.endTransmission(); // Continuous
                Serial.println("Detected: HMC5883L (0x1E)");
            } else {
                Wire1.beginTransmission(QMC_ADDR);
                if (Wire1.endTransmission() == 0) {
                    detectedMag = MAG_QMC;
                    magAddr = QMC_ADDR;
                    Wire1.beginTransmission(magAddr); Wire1.write(0x0B); Wire1.write(0x01); Wire1.endTransmission();
                    delay(10);
                    Wire1.beginTransmission(magAddr); Wire1.write(0x09); Wire1.write(0x1D); Wire1.endTransmission(); // 50Hz, 8G, 512OSR
                    Serial.println("Detected: QMC5883L (0x0D)");
                } else {
                    Wire1.beginTransmission(HP_ADDR);
                    if (Wire1.endTransmission() == 0) {
                        detectedMag = MAG_HP5883;
                        magAddr = HP_ADDR;
                        Wire1.beginTransmission(magAddr); Wire1.write(0x0B); Wire1.write(0x01); Wire1.endTransmission();
                        delay(20);
                        Wire1.beginTransmission(magAddr); Wire1.write(0x00); Wire1.write(0x01); Wire1.endTransmission();
                        Wire1.beginTransmission(magAddr); Wire1.write(0x01); Wire1.write(0x01); Wire1.endTransmission();
                        Wire1.beginTransmission(magAddr); Wire1.write(0x02); Wire1.write(0x01); Wire1.endTransmission();
                        Wire1.beginTransmission(magAddr); Wire1.write(0x09); Wire1.write(0x1D); Wire1.endTransmission();
                        Wire1.beginTransmission(magAddr); Wire1.write(0x0A); Wire1.write(0x01); Wire1.endTransmission();
                        delay(50);
                        Serial.println("Detected: HP5883 (0x2C)");
                    }
                }
            }
        }
    }

    if (detectedMag == MAG_NONE) {
        Serial.println("No Magnetometer Found (will use GPS track / gyro heading fallback)");
    }

    // Load calibration values from NVS
    loadAdvancedMagCal(magOffX, magOffY, magOffZ, magScaleX, magScaleY, magScaleZ);
    loadAccelOffsets(accBiasX, accBiasY, accBiasZ);
    loadGyroBias(gyroBiasX, gyroBiasY, gyroBiasZ);

    Serial.printf("Mag Offsets: %.2f, %.2f, %.2f | Scales: %.2f, %.2f, %.2f\n",
                  magOffX, magOffY, magOffZ, magScaleX, magScaleY, magScaleZ);
    Serial.printf("Accel Bias : %.3f, %.3f, %.3f | Gyro Bias: %.3f, %.3f, %.3f\n",
                  accBiasX, accBiasY, accBiasZ, gyroBiasX, gyroBiasY, gyroBiasZ);

    // Match SensorTask's exact 100 Hz execution rate! (Previously hardcoded to 20 Hz -> 5x wrong!)
    filter.begin(100.0f);
}

static uint8_t consecutiveImuErrors = 0;

// Single 12-byte I2C burst read of Accel (0x35..0x3A) + Gyro (0x3B..0x40):
// 2x faster, zero accel/gyro timestamp skew, automatic I2C bus recovery on stall!
bool readImuBurst(float &ax, float &ay, float &az, float &gx, float &gy, float &gz, bool calibrate) {
    I2CLock lock;
    if (!lock.isLocked()) return false;
#if defined(BOARD_S3_TOUCH_128)
    Wire.beginTransmission(QMI_ADDR);
    Wire.write(0x35);
    if (Wire.endTransmission(false) == 0 && Wire.requestFrom((uint8_t)QMI_ADDR, (uint8_t)12) >= 12) {
        uint8_t b[12];
        for (int i = 0; i < 12; i++) b[i] = Wire.read();

        int16_t rawAx = (int16_t)((b[1] << 8) | b[0]);
        int16_t rawAy = (int16_t)((b[3] << 8) | b[2]);
        int16_t rawAz = (int16_t)((b[5] << 8) | b[4]);
        int16_t rawGx = (int16_t)((b[7] << 8) | b[6]);
        int16_t rawGy = (int16_t)((b[9] << 8) | b[8]);
        int16_t rawGz = (int16_t)((b[11] << 8) | b[10]);

        float rX = (float)rawAx / QMI_ACC_LSB_PER_G;
        float rY = (float)rawAy / QMI_ACC_LSB_PER_G;
        float rZ = (float)rawAz / QMI_ACC_LSB_PER_G;

        // Body-frame remapping for perpendicular cockpit panel mount
        ax = -rZ; // Forward
        ay = -rY; // Lateral
        az = -rX; // Vertical

        float gX = -(float)rawGz / QMI_GYRO_LSB_PER_DPS; // Roll Rate
        float gY = -(float)rawGy / QMI_GYRO_LSB_PER_DPS; // Pitch Rate
        float gZ = -(float)rawGx / QMI_GYRO_LSB_PER_DPS; // Yaw Rate
        if (calibrate) {
            gX -= gyroBiasX;
            gY -= gyroBiasY;
            gZ -= gyroBiasZ;
        }
        gx = gX;
        gy = gY;
        gz = gZ;

        consecutiveImuErrors = 0;
        return true;
    }

    // Automatic I2C bus recovery after 10 consecutive IMU failures (EMI / glitch protection)
    if (++consecutiveImuErrors >= 10) {
        consecutiveImuErrors = 0;
        Serial.println(">> IMU I2C stall detected! Running 9-clock bus recovery + QMI8658C re-init...");
        Wire.end();
        recoverI2CBus(I2C_SDA, I2C_SCL);
        Wire.begin(I2C_SDA, I2C_SCL, 400000);
        Wire.setTimeOut(25);
        configureQmi8658cUnlocked();
    }
#endif
    return false;
}

void getRawAccel(float &x, float &y, float &z) {
    float gx = 0.0f, gy = 0.0f, gz = 0.0f;
    readImuBurst(x, y, z, gx, gy, gz, false);
}

void getRawGyro(float &gx, float &gy, float &gz, bool calibrate) {
    float ax = 0.0f, ay = 0.0f, az = 1.0f;
    readImuBurst(ax, ay, az, gx, gy, gz, calibrate);
}

int16_t readMag16(uint8_t reg) {
    Wire1.beginTransmission(magAddr);
    Wire1.write(reg);
    if (Wire1.endTransmission(false) != 0) return 0;
    if (Wire1.requestFrom(magAddr, (uint8_t)2) < 2) return 0;
    uint8_t low = Wire1.read();
    uint8_t high = Wire1.read();
    return (int16_t)((high << 8) | low);
}

bool getRawMag(float &x, float &y, float &z) {
    if (detectedMag == MAG_NONE) return false;
    I2CMagLock lock;
    if (!lock.isLocked()) return false;

    if (detectedMag == MAG_HMC) {
        Wire1.beginTransmission(magAddr);
        Wire1.write(0x03);
        if (Wire1.endTransmission(false) != 0) return false;
        if (Wire1.requestFrom(magAddr, (uint8_t)6) >= 6) {
            uint8_t xH = Wire1.read(); uint8_t xL = Wire1.read();
            uint8_t zH = Wire1.read(); uint8_t zL = Wire1.read();
            uint8_t yH = Wire1.read(); uint8_t yL = Wire1.read();
            x = (int16_t)((xH << 8) | xL);
            z = (int16_t)((zH << 8) | zL);
            y = (int16_t)((yH << 8) | yL);
            return true;
        }
    } else if (detectedMag == MAG_HP5883) {
        x = (float)readMag16(0x01);
        y = (float)readMag16(0x03);
        z = (float)readMag16(0x05);
        return (x != 0.0f || y != 0.0f || z != 0.0f);
    } else if (detectedMag == MAG_QMC) {
        Wire1.beginTransmission(magAddr);
        Wire1.write(0x00);
        if (Wire1.endTransmission(false) != 0) return false;
        if (Wire1.requestFrom((uint8_t)magAddr, (uint8_t)6) >= 6) {
            uint8_t xL = Wire1.read(); uint8_t xH = Wire1.read();
            uint8_t yL = Wire1.read(); uint8_t yH = Wire1.read();
            uint8_t zL = Wire1.read(); uint8_t zH = Wire1.read();
            x = (int16_t)((xH << 8) | xL);
            y = (int16_t)((yH << 8) | yL);
            z = (int16_t)((zH << 8) | zL);
            return true;
        }
    }
    return false;
}

// ============================================================================
// --- TILT-COMPENSATED GEOMETRIC HEADING + GPS/GYRO FALLBACK ---
// ============================================================================
static float smoothedHdgSin = 0.0f;
static float smoothedHdgCos = 1.0f;
static bool hdgFilterInit = false;

static void mapMagToBody(float rawMx, float rawMy, float rawMz, float &mx, float &my, float &mz) {
    float calMx = (rawMx - magOffX) * magScaleX;
    float calMy = (rawMy - magOffY) * magScaleY;
    float calMz = (rawMz - magOffZ) * magScaleZ;

    // True Aircraft Body NED frame: mx = Forward (North at 0 deg), my = Right (East at 0 deg), mz = Down
    // Matches the original verified hardware mounting where atan2(old_mx, old_my) == atan2(-my, mx) == 0 deg at North!
    if (detectedMag == MAG_HMC) {
        mx = -calMy;
        my = -calMx;
        mz = -calMz;
    } else {
        // HP5883 / QMC mount on CYD PCB: Sensor +X = Forward, Sensor +Y = Right, Sensor +Z = Up
        mx =  calMx;
        my =  calMy;
        mz = -calMz;
    }
}

static void calculateGeometricHeading(FlightData &data, const SensorState &hw, float magOffset, float dtSec) {
    const float deg2rad = 0.0174532925f;
    const float rad2deg = 57.2957795f;

    // Fallback when no magnetometer is connected or healthy:
    // Blend cleanly toward GPS ground track when moving (>= 3 kts), else integrate yaw gyro smoothly
    if (detectedMag == MAG_NONE || !hw.magHealthy) {
        if (data.gpsValid && data.speed >= 3.0f) {
            float tRad = data.track * deg2rad;
            float s = sinf(tRad), c = cosf(tRad);
            if (!hdgFilterInit) {
                smoothedHdgSin = s; smoothedHdgCos = c; hdgFilterInit = true;
            } else {
                const float alpha = 0.12f;
                smoothedHdgSin = (1.0f - alpha) * smoothedHdgSin + alpha * s;
                smoothedHdgCos = (1.0f - alpha) * smoothedHdgCos + alpha * c;
            }
            float h = atan2f(smoothedHdgSin, smoothedHdgCos) * rad2deg;
            if (h < 0.0f) h += 360.0f;
            data.heading = h;
        } else if (dtSec > 0.0f && dtSec < 0.1f) {
            // Free-gyro directional gyro integration when stationary with no mag
            float h = data.heading + (hw.gyroZ * dtSec);
            while (h < 0.0f) h += 360.0f;
            while (h >= 360.0f) h -= 360.0f;
            data.heading = h;
        }
        return;
    }

    float rawMx = hw.magX;
    float rawMy = hw.magY;
    float rawMz = hw.magZ;

    // Saturation & zero-glitch rejection
    if (fabsf(rawMx) >= 32000.0f || fabsf(rawMy) >= 32000.0f || fabsf(rawMz) >= 32000.0f) return;
    if (rawMx == 0.0f && rawMy == 0.0f && rawMz == 0.0f) return;

    float mx, my, mz;
    mapMagToBody(rawMx, rawMy, rawMz, mx, my, mz);

    // True horizon-referenced tilt compensation using fused AHRS pitch & roll (immune to turn centripetal tilt!)
    // Clamp pitch away from exact +/-90 deg gimbal pole
    float pitchRad = constrain(data.pitch, -80.0f, 80.0f) * deg2rad;
    float rollRad  = data.roll * deg2rad;

    float cosP = cosf(pitchRad);
    float sinP = sinf(pitchRad);
    float cosR = cosf(rollRad);
    float sinR = sinf(rollRad);

    // Project body magnetic vector onto Earth horizontal plane
    float Xh = mx * cosP + my * sinR * sinP + mz * cosR * sinP;
    float Yh = my * cosR - mz * sinR;

    float rawHeading = atan2f(-Yh, Xh) * rad2deg;
    rawHeading += magOffset + data.northCorrection;

    // Circular EMA filter (immune to 0/360 wraparound jumps)
    float s = sinf(rawHeading * deg2rad);
    float c = cosf(rawHeading * deg2rad);
    if (!hdgFilterInit) {
        smoothedHdgSin = s;
        smoothedHdgCos = c;
        hdgFilterInit = true;
    } else {
        const float alpha = 0.08f;
        smoothedHdgSin = (1.0f - alpha) * smoothedHdgSin + alpha * s;
        smoothedHdgCos = (1.0f - alpha) * smoothedHdgCos + alpha * c;
    }

    float finalHeading = atan2f(smoothedHdgSin, smoothedHdgCos) * rad2deg;
    if (finalHeading < 0.0f) finalHeading += 360.0f;
    data.heading = finalHeading;
}

void setMagOffsets(float ox, float oy, float oz, float sx, float sy, float sz) {
    magOffX = ox; magOffY = oy; magOffZ = oz;
    magScaleX = constrain(sx, 0.25f, 4.0f);
    magScaleY = constrain(sy, 0.25f, 4.0f);
    magScaleZ = constrain(sz, 0.25f, 4.0f);
    hdgFilterInit = false;
}

// Samples live tilt-compensated raw magnetic heading (0..360 deg, without northCorrection/magOffset)
// Works during boot config menu BEFORE SensorTask starts!
bool sampleLiveRawHeading(float &outRawHeadingDeg) {
    if (detectedMag == MAG_NONE) return false;
    float rx = 0, ry = 0, rz = 0;
    if (!getRawMag(rx, ry, rz)) return false;
    if (fabsf(rx) >= 32000.0f || fabsf(ry) >= 32000.0f || fabsf(rz) >= 32000.0f) return false;
    if (rx == 0.0f && ry == 0.0f && rz == 0.0f) return false;

    float mx, my, mz;
    mapMagToBody(rx, ry, rz, mx, my, mz);

    float pitchDeg = 0.0f, rollDeg = 0.0f;
    getRawAccelAngles(pitchDeg, rollDeg);
    const float deg2rad = 0.0174532925f;
    const float rad2deg = 57.2957795f;
    float pitchRad = constrain(pitchDeg, -80.0f, 80.0f) * deg2rad;
    float rollRad  = rollDeg * deg2rad;

    float cosP = cosf(pitchRad), sinP = sinf(pitchRad);
    float cosR = cosf(rollRad),  sinR = sinf(rollRad);

    float Xh = mx * cosP + my * sinR * sinP + mz * cosR * sinP;
    float Yh = my * cosR - mz * sinR;

    float h = atan2f(-Yh, Xh) * rad2deg;
    while (h < 0.0f) h += 360.0f;
    while (h >= 360.0f) h -= 360.0f;
    outRawHeadingDeg = h;
    return true;
}

void setAccelBiases(float bx, float by, float bz) {
    accBiasX = bx;
    accBiasY = by;
    accBiasZ = bz;
}

// ============================================================================
// --- AHRS FILTER STATES & ALGORITHMS (100 Hz) ---
// ============================================================================
static float lpfAx = 0.0f, lpfAy = 0.0f, lpfAz = 1.0f;
static float lpfGx = 0.0f, lpfGy = 0.0f, lpfGz = 0.0f;
static float lpfNorm = 1.0f;
static bool lpfInitialized = false;

// Stationary Zero-Velocity Gyro Bias Tracking (ZUPT)
static float zuptBiasX = 0.0f, zuptBiasY = 0.0f, zuptBiasZ = 0.0f;

// Mahony Mode 1 internal states (file-scope so resetAHRS() resets ALL of them cleanly!)
static uint32_t mahonyPrevMs = 0;
static bool mahonyInitialized = false;
static float mahonyVx = 0.0f, mahonyVy = 0.0f, mahonyVz = 1.0f;
static float mahonyEIntX = 0.0f, mahonyEIntY = 0.0f, mahonyEIntZ = 0.0f;
static uint32_t stdPrevMs = 0;

void resetAHRS() {
    lpfInitialized = false;
    mahonyInitialized = false;
    mahonyPrevMs = 0;
    mahonyEIntX = mahonyEIntY = mahonyEIntZ = 0.0f;
    stdPrevMs = 0;
    hdgFilterInit = false;
    filter.begin(100.0f);
}

// Helper: shortest-angle circular smoothing (prevents +/-180 deg roll wraparound snap!)
static float smoothAngleDeg(float currentDeg, float targetDeg, float alpha) {
    float diff = targetDeg - currentDeg;
    while (diff >  180.0f) diff -= 360.0f;
    while (diff < -180.0f) diff += 360.0f;
    float out = currentDeg + diff * alpha;
    while (out >  180.0f) out -= 360.0f;
    while (out < -180.0f) out += 360.0f;
    return out;
}

// Mode 2: Adafruit Mahony (Fixed 100 Hz sample rate + correct deg/s gyro units + 6-DOF fallback!)
void updateAHRSMahony_ADA(FlightData &data, const SensorState &hw, float magOffset) {
    filter.setKp(MAHONY_KP);
    filter.setKi(MAHONY_KI);

    float ax = hw.accX - accBiasX;
    float ay = hw.accY - accBiasY;
    float az = hw.accZ - accBiasZ;

    // Adafruit_Mahony::update expects gyro in DEGREES PER SECOND (NOT rad/s!)
    float gxDps = hw.gyroX - zuptBiasX;
    float gyDps = hw.gyroY - zuptBiasY;
    float gzDps = hw.gyroZ - zuptBiasZ;

    if (detectedMag != MAG_NONE && hw.magHealthy &&
        (hw.magX != 0.0f || hw.magY != 0.0f || hw.magZ != 0.0f)) {
        float mx, my, mz;
        mapMagToBody(hw.magX, hw.magY, hw.magZ, mx, my, mz);
        filter.update(gxDps, gyDps, gzDps, ax, ay, az, mx, my, mz);
    } else {
        filter.updateIMU(gxDps, gyDps, gzDps, ax, ay, az);
    }

    data.roll  = filter.getRoll();
    data.pitch = filter.getPitch();
    data.normA = fabsf(sqrtf(ax * ax + ay * ay + az * az) - 1.0f);
    data.centripetal_gf = 0.0f;

    calculateGeometricHeading(data, hw, magOffset, 0.01f);
    data.slip = (-ay * 0.1f) + (data.slip * 0.9f);
}

// Mode 1 (Primary Aviation AHRS): Rodrigues Axis-Angle Mahony + GPS Turn/Accel Comp + ZUPT + Vib LPF
void updateAHRSMahony(FlightData &data, const SensorState &hw, float magOffset) {
    uint32_t nowMs = millis();
    if (mahonyPrevMs == 0) {
        mahonyPrevMs = nowMs;
        return;
    }
    float dt = (nowMs - mahonyPrevMs) / 1000.0f;
    mahonyPrevMs = nowMs;
    if (dt <= 0.0f || dt > 0.1f) dt = 0.01f;

    // 1. Raw sensor data minus calibration biases
    float rawAx = hw.accX - accBiasX;
    float rawAy = hw.accY - accBiasY;
    float rawAz = hw.accZ - accBiasZ;

    float rawGx = hw.gyroX; // Static bias already subtracted in readImuBurst
    float rawGy = hw.gyroY;
    float rawGz = hw.gyroZ;

    // 2. Speed & Flight Condition Evaluation
    float currentSpd = (data.gpsValid || data.simEnabled) ? data.speed : 0.0f;
    int speedThreshold = vibSpeedValues[constrain(vibSpeedIdx, 0, 4)];
    bool inFlight = (currentSpd >= (float)speedThreshold);

    // 3. Stationary Detection & Online Zero-Velocity Gyro Bias Tracking (ZUPT)
    float rawNorm = sqrtf(rawAx * rawAx + rawAy * rawAy + rawAz * rawAz);
    static float prevNorm = 1.0f;
    float normDelta = fabsf(rawNorm - prevNorm);
    prevNorm = rawNorm;

    static float motionVariance = 0.0f;
    motionVariance += (normDelta - motionVariance) * 0.05f;

    bool isStationary = (!inFlight && currentSpd < 2.0f && motionVariance < 0.035f &&
                         fabsf(rawGx) < 4.5f && fabsf(rawGy) < 4.5f && fabsf(rawGz) < 4.5f);

    if (isStationary) {
        // Adapt online thermal gyro bias smoothly while stationary on desk/ramp
        float zuptAlpha = constrain(0.02f * dt, 0.0f, 0.02f);
        zuptBiasX += (rawGx - zuptBiasX) * zuptAlpha;
        zuptBiasY += (rawGy - zuptBiasY) * zuptAlpha;
        zuptBiasZ += (rawGz - zuptBiasZ) * zuptAlpha;
        zuptBiasX = constrain(zuptBiasX, -8.0f, 8.0f);
        zuptBiasY = constrain(zuptBiasY, -8.0f, 8.0f);
        zuptBiasZ = constrain(zuptBiasZ, -8.0f, 8.0f);
    }

    rawGx -= zuptBiasX;
    rawGy -= zuptBiasY;
    rawGz -= zuptBiasZ;

    // 4. Dynamic Low-Pass Filter for Engine/Propeller Vibration Rejection
    float alphaAcc = 1.0f;
    float alphaGyro = 1.0f;

    if (inFlight) {
        switch (vibFilterLevel) {
            case 0: alphaAcc = 1.00f; alphaGyro = 1.00f; break; // OFF
            case 1: alphaAcc = 0.35f; alphaGyro = 0.45f; break; // LOW (~8 Hz)
            case 2: alphaAcc = 0.20f; alphaGyro = 0.25f; break; // MED (~4 Hz - flight default)
            case 3: alphaAcc = 0.10f; alphaGyro = 0.14f; break; // HIGH (~2 Hz)
            case 4: alphaAcc = 0.05f; alphaGyro = 0.08f; break; // ULTRA (~1 Hz)
            default: alphaAcc = 0.20f; alphaGyro = 0.25f; break;
        }
    } else {
        alphaAcc = 0.45f;
        alphaGyro = 0.65f;
    }

    if (!lpfInitialized) {
        lpfAx = rawAx; lpfAy = rawAy; lpfAz = rawAz;
        lpfGx = rawGx; lpfGy = rawGy; lpfGz = rawGz;
        lpfNorm = rawNorm;
        lpfInitialized = true;
    } else {
        lpfAx += (rawAx - lpfAx) * alphaAcc;
        lpfAy += (rawAy - lpfAy) * alphaAcc;
        lpfAz += (rawAz - lpfAz) * alphaAcc;
        lpfGx += (rawGx - lpfGx) * alphaGyro;
        lpfGy += (rawGy - lpfGy) * alphaGyro;
        lpfGz += (rawGz - lpfGz) * alphaGyro;
    }

    float ax = lpfAx;
    float ay = lpfAy;
    float az = lpfAz;

    const float dps2rad = 0.0174532925f;
    float gx = lpfGx * dps2rad;
    float gy = lpfGy * dps2rad;
    float gz = lpfGz * dps2rad;

    // 5. GPS Dynamic Acceleration Compensation (Centripetal Turn & Longitudinal Accel)
    float centripetal_g = 0.0f;
    float forward_g = 0.0f;
    static float filtered_g = 0.0f;
    static float filteredFwdG = 0.0f;
    static float lastGpsSpeedMS = 0.0f;
    static uint32_t lastGpsSpeedTime = 0;
    static float dynamicGyroBiasZ = 0.0f;
    static float prevTrack = -1.0f;
    static uint32_t prevTrackTime = 0;

    if (data.gpsValid && data.speed > 3.0f) {
        float speedMS = data.speed * 0.514444f;

        if (prevTrackTime == 0) {
            prevTrack = data.track;
            prevTrackTime = nowMs;
        } else if (nowMs - prevTrackTime >= 200) {
            float dtTrack = (nowMs - prevTrackTime) / 1000.0f;
            float dTrack = data.track - prevTrack;
            while (dTrack >  180.0f) dTrack -= 360.0f;
            while (dTrack < -180.0f) dTrack += 360.0f;
            float trackTurnRate = dTrack / dtTrack;
            prevTrack = data.track;
            prevTrackTime = nowMs;

            if (fabsf(trackTurnRate) < 0.6f && data.speed > 5.0f) {
                dynamicGyroBiasZ += (lpfGz - dynamicGyroBiasZ) * 0.05f;
            }
        }

        float netYawRate = lpfGz - dynamicGyroBiasZ;
        float absRate = fabsf(netYawRate);
        float effectiveRateDPS = 0.0f;
        if (absRate > 1.2f) {
            effectiveRateDPS = absRate - 1.2f;
            if (netYawRate < 0.0f) effectiveRateDPS = -effectiveRateDPS;
        }

        float effectiveGz = effectiveRateDPS * dps2rad;
        float raw_g = (speedMS * effectiveGz) / 9.80665f;

        float alphaG = constrain(15.0f / (data.speed + 18.0f), 0.03f, 0.50f);
        filtered_g = (filtered_g * (1.0f - alphaG)) + (raw_g * alphaG);
        centripetal_g = constrain(filtered_g, -0.8f, 0.8f);
        ay += centripetal_g;

        if (lastGpsSpeedTime > 0 && (nowMs - lastGpsSpeedTime >= 150)) {
            float dtSpeed = (nowMs - lastGpsSpeedTime) / 1000.0f;
            float rawFwdG = (speedMS - lastGpsSpeedMS) / (dtSpeed * 9.80665f);
            filteredFwdG = (filteredFwdG * 0.75f) + (rawFwdG * 0.25f);
            forward_g = constrain(filteredFwdG, -0.6f, 0.6f);
            lastGpsSpeedMS = speedMS;
            lastGpsSpeedTime = nowMs;
        } else if (lastGpsSpeedTime == 0) {
            lastGpsSpeedMS = speedMS;
            lastGpsSpeedTime = nowMs;
        }
        ax -= forward_g;
    } else {
        filtered_g = 0.0f;
        centripetal_g = 0.0f;
        filteredFwdG = 0.0f;
        forward_g = 0.0f;
        lastGpsSpeedTime = 0;
        prevTrackTime = 0;
    }
    data.centripetal_gf = centripetal_g;

    // 6. Post-Compensated Accel Norm & G-Guard (tracks true gravity cleanly even in coordinated turns!)
    float norm = sqrtf(ax * ax + ay * ay + az * az);
    lpfNorm += (norm - lpfNorm) * 0.08f;

    float g_deviation = constrain(fabsf(lpfNorm - 1.0f), 0.0f, 1.0f);
    data.normA = g_deviation;

    float Kp_base = MAHONY_KP;
    if (isStationary && Kp_base < 0.25f) Kp_base = 0.35f;

    float Kp_effective = Kp_base;
    if (g_deviation > 0.06f) {
        float throttle = constrain(1.0f - (g_deviation - 0.06f) * 2.0f, 0.0f, 1.0f);
        Kp_effective = Kp_base * (throttle * throttle);
    }

    // 7. Initial Alignment
    if (!mahonyInitialized) {
        if (norm > 0.1f) {
            mahonyVx = ax / norm;
            mahonyVy = ay / norm;
            mahonyVz = az / norm;
            mahonyInitialized = true;
        }
        return;
    }

    // 8. Normalize Compensated Accel Vector
    if (norm > 0.1f) {
        ax /= norm; ay /= norm; az /= norm;
    }

    // 9. Error Cross Product (measured gravity x estimated gravity)
    float ex = (ay * mahonyVz - az * mahonyVy);
    float ey = (az * mahonyVx - ax * mahonyVz);
    float ez = (ax * mahonyVy - ay * mahonyVx);

    // 10. Integral Feedback (paused during high-G maneuvers to prevent integrator windup)
    float Ki_effective = (Kp_effective < Kp_base) ? 0.0f : MAHONY_KI;
    mahonyEIntX = constrain(mahonyEIntX + ex * Ki_effective * dt, -0.1f, 0.1f);
    mahonyEIntY = constrain(mahonyEIntY + ey * Ki_effective * dt, -0.1f, 0.1f);
    mahonyEIntZ = constrain(mahonyEIntZ + ez * Ki_effective * dt, -0.1f, 0.1f);

    // 11. Apply PI Feedback to Gyro Rates
    gx += (ex * Kp_effective) + mahonyEIntX;
    gy += (ey * Kp_effective) + mahonyEIntY;
    gz += (ez * Kp_effective) + mahonyEIntZ;

    // 12. Exact Rodrigues Axis-Angle Gravity Vector Rotation (zero 1st-order Euler drift in steep rolls!)
    float wMag = sqrtf(gx * gx + gy * gy + gz * gz);
    float theta = wMag * dt;
    if (theta > 1e-6f) {
        float invW = 1.0f / wMag;
        float kx = -gx * invW;
        float ky = -gy * invW;
        float kz = -gz * invW;
        float ct = cosf(theta);
        float st = sinf(theta);
        float omc = 1.0f - ct;

        float kDotV = kx * mahonyVx + ky * mahonyVy + kz * mahonyVz;
        float cx = ky * mahonyVz - kz * mahonyVy;
        float cy = kz * mahonyVx - kx * mahonyVz;
        float cz = kx * mahonyVy - ky * mahonyVx;

        float nVx = mahonyVx * ct + cx * st + kx * kDotV * omc;
        float nVy = mahonyVy * ct + cy * st + ky * kDotV * omc;
        float nVz = mahonyVz * ct + cz * st + kz * kDotV * omc;

        float vNorm = sqrtf(nVx * nVx + nVy * nVy + nVz * nVz);
        if (vNorm > 0.0001f) {
            mahonyVx = nVx / vNorm;
            mahonyVy = nVy / vNorm;
            mahonyVz = nVz / vNorm;
        }
    }
    mahonyVx = constrain(mahonyVx, -0.9999f, 0.9999f);

    // 13. Output Attitude (shortest-angle circular roll smoothing prevents +/-180 deg flip glitch)
    float rawPitch = -asinf(mahonyVx) * 57.2957795f;
    float rawRoll  = atan2f(mahonyVy, mahonyVz) * 57.2957795f;

    if (inFlight && vibFilterLevel >= 2) {
        float angleAlpha = (vibFilterLevel >= 3) ? 0.35f : 0.55f;
        data.pitch = data.pitch + (rawPitch - data.pitch) * angleAlpha;
        data.roll  = smoothAngleDeg(data.roll, rawRoll, angleAlpha);
    } else {
        data.pitch = rawPitch;
        data.roll  = rawRoll;
    }

    // 14. Slip Indicator Damping (uncompensated body lateral G = true inclinometer ball!)
    float slipDamp = inFlight ? (vibFilterLevel >= 2 ? 0.03f : 0.06f) : 0.10f;
    data.slip = (-lpfAy * slipDamp) + (data.slip * (1.0f - slipDamp));

    calculateGeometricHeading(data, hw, magOffset, dt);
}

// Mode 0: Complementary Filter (enhanced with proper LPF init & GPS centripetal comp)
void updateAHRSstd(FlightData &data, const SensorState &hw, float magOffset, float alpha) {
    uint32_t nowMs = millis();
    if (stdPrevMs == 0) {
        stdPrevMs = nowMs;
        return;
    }
    float dt = (nowMs - stdPrevMs) / 1000.0f;
    stdPrevMs = nowMs;
    if (dt <= 0.0f || dt > 0.1f) dt = 0.01f;

    float rawAx = hw.accX - accBiasX;
    float rawAy = hw.accY - accBiasY;
    float rawAz = hw.accZ - accBiasZ;

    float rawGx = hw.gyroX - zuptBiasX;
    float rawGy = hw.gyroY - zuptBiasY;
    float rawGz = hw.gyroZ - zuptBiasZ;

    float currentSpd = (data.gpsValid || data.simEnabled) ? data.speed : 0.0f;
    int speedThreshold = vibSpeedValues[constrain(vibSpeedIdx, 0, 4)];
    bool inFlight = (currentSpd >= (float)speedThreshold);

    float alphaFilt = inFlight ? ((vibFilterLevel >= 3) ? 0.15f : 0.25f) : 0.50f;
    if (!lpfInitialized) {
        lpfAx = rawAx; lpfAy = rawAy; lpfAz = rawAz;
        lpfGx = rawGx; lpfGy = rawGy; lpfGz = rawGz;
        lpfInitialized = true;
    } else {
        lpfAx += (rawAx - lpfAx) * alphaFilt;
        lpfAy += (rawAy - lpfAy) * alphaFilt;
        lpfAz += (rawAz - lpfAz) * alphaFilt;
        lpfGx += (rawGx - lpfGx) * alphaFilt;
        lpfGy += (rawGy - lpfGy) * alphaFilt;
        lpfGz += (rawGz - lpfGz) * alphaFilt;
    }

    float ax = lpfAx, ay = lpfAy, az = lpfAz;
    // Centripetal turn compensation in Mode 0 too!
    float centG = 0.0f;
    if (data.gpsValid && data.speed > 5.0f && fabsf(lpfGz) > 1.2f) {
        centG = constrain((data.speed * 0.514444f * lpfGz * 0.0174532925f) / 9.80665f, -0.7f, 0.7f);
        ay += centG;
    }
    data.centripetal_gf = centG;

    float norm = sqrtf(ax * ax + ay * ay + az * az);
    float accP = data.pitch;
    float accR = data.roll;
    if (norm > 0.1f) {
        accP = atan2f(-ax, sqrtf(ay * ay + az * az)) * 57.2957795f;
        accR = atan2f(ay, az) * 57.2957795f;
    }

    float g_dev = fabsf(norm - 1.0f);
    data.normA = g_dev;
    float effectiveAlpha = inFlight ? fmaxf(alpha, 0.97f) : alpha;
    if (g_dev > 0.05f) {
        float blend = constrain(1.0f - (g_dev - 0.05f) * 2.0f, 0.0f, 1.0f);
        effectiveAlpha = 1.0f - (1.0f - effectiveAlpha) * blend;
    }

    float predPitch = data.pitch + (lpfGy * dt);
    float predRoll  = data.roll  - (lpfGx * dt);

    const float rad2deg = 57.2957795f;
    const float deg2rad = 0.0174532925f;

    float pitchSin = effectiveAlpha * sinf(predPitch * deg2rad) + (1.0f - effectiveAlpha) * sinf(accP * deg2rad);
    float pitchCos = effectiveAlpha * cosf(predPitch * deg2rad) + (1.0f - effectiveAlpha) * cosf(accP * deg2rad);
    data.pitch = atan2f(pitchSin, pitchCos) * rad2deg;

    float rollSin = effectiveAlpha * sinf(predRoll * deg2rad) + (1.0f - effectiveAlpha) * sinf(accR * deg2rad);
    float rollCos = effectiveAlpha * cosf(predRoll * deg2rad) + (1.0f - effectiveAlpha) * cosf(accR * deg2rad);
    data.roll = atan2f(rollSin, rollCos) * rad2deg;

    float slipAlpha = inFlight ? 0.03f : 0.10f;
    data.slip = (-lpfAy * slipAlpha) + (data.slip * (1.0f - slipAlpha));

    calculateGeometricHeading(data, hw, magOffset, dt);
}

// ============================================================================
// --- CALIBRATION, TOUCH & MOTION DETECTION ---
// ============================================================================

void updateAccelOffsets(float /*p*/, float /*r*/) {
    float xSum = 0.0f, ySum = 0.0f, zSum = 0.0f;
    int valid = 0;
    for (int i = 0; i < 50; i++) {
        float ax, ay, az, gx, gy, gz;
        if (readImuBurst(ax, ay, az, gx, gy, gz, false)) {
            xSum += ax; ySum += ay; zSum += az;
            valid++;
        }
        delay(5);
    }
    if (valid > 0) {
        accBiasX = xSum / valid;
        accBiasY = ySum / valid;
        accBiasZ = (zSum / valid) - 1.0f;
        saveAccelOffsets(accBiasX, accBiasY, accBiasZ);
        resetAHRS();
    }
}

bool getCapTouch(uint16_t *x, uint16_t *y) {
    I2CLock lock;
    if (!lock.isLocked()) return false;

    Wire.beginTransmission(TOUCH_I2C_ADD);
    Wire.write(0x02);
    if (Wire.endTransmission() != 0) return false;
    Wire.requestFrom((uint8_t)TOUCH_I2C_ADD, (uint8_t)5);
    if (Wire.available() < 5) return false;

    uint8_t tp = Wire.read();
    uint8_t xH = Wire.read() & 0x0F;
    uint8_t xL = Wire.read();
    uint8_t yH = Wire.read() & 0x0F;
    uint8_t yL = Wire.read();

    static uint32_t touchStartTime = 0;
    uint32_t now = millis();

    if (tp != 1) {
        touchStartTime = 0;
        return false;
    }
    uint16_t rx = (xH << 8) | xL;
    uint16_t ry = (yH << 8) | yL;
    if (rx < 8 || rx > 232 || ry < 8 || ry > 232) {
        touchStartTime = 0;
        return false;
    }

    if (touchStartTime == 0) {
        touchStartTime = now;
        return false;
    }
    if (now - touchStartTime < 25) return false;

    *x = rx;
    *y = ry;
    return true;
}

void debugRawGPS() {
    while (ss.available()) {
        Serial.print((char)ss.read());
    }
}

void getCompensatedAngles(float &p, float &r) {
    float ax = 0.0f, ay = 0.0f, az = 1.0f;
    getRawAccel(ax, ay, az);
    ax -= accBiasX; ay -= accBiasY; az -= accBiasZ;
    p = atan2f(-ax, sqrtf(ay * ay + az * az)) * 57.2957795f;
    r = atan2f(ay, az) * 57.2957795f;
}

void calibrateGyro() {
    float sumX = 0.0f, sumY = 0.0f, sumZ = 0.0f;
    int valid = 0;
    const int samples = 120;

    Serial.println("Calibrating Gyro... Keep device STILL");
    for (int i = 0; i < samples; i++) {
        float ax, ay, az, gx, gy, gz;
        if (readImuBurst(ax, ay, az, gx, gy, gz, false)) {
            sumX += gx; sumY += gy; sumZ += gz;
            valid++;
        }
        delay(10);
    }

    if (valid > 10) {
        gyroBiasX = sumX / valid;
        gyroBiasY = sumY / valid;
        gyroBiasZ = sumZ / valid;
        zuptBiasX = zuptBiasY = zuptBiasZ = 0.0f;
        saveGyroBias(gyroBiasX, gyroBiasY, gyroBiasZ);
        resetAHRS();
        Serial.printf("Gyro Bias Saved (%d samples): X:%.3f Y:%.3f Z:%.3f dps\n",
                      valid, gyroBiasX, gyroBiasY, gyroBiasZ);
    } else {
        Serial.println("Gyro Calibration FAILED: insufficient IMU samples!");
    }
}

bool isMoving() {
    FlightData att = getFlightAttitude();
    if (att.gpsValid) {
        return (att.speed > 2.0f);
    }

    SensorState hw = getSensorState();
    float currentMag = sqrtf(hw.accX * hw.accX + hw.accY * hw.accY + hw.accZ * hw.accZ);

    static float filteredMag = 1.0f;
    static float magVariance = 0.0f;

    float delta = fabsf(currentMag - filteredMag);
    filteredMag += (currentMag - filteredMag) * 0.1f;
    magVariance += (delta - magVariance) * 0.05f;

    return (magVariance > 0.06f);
}

// ============================================================================
// --- ZERO-ALLOCATION THREAD-SAFE NIMBLE CONNEXT / GDL50 AVIONICS GATEWAY ---
// ============================================================================

static const uint16_t bleCrcTable[256] = {
    0x0000, 0x1021, 0x2042, 0x3063, 0x4084, 0x50A5, 0x60C6, 0x70E7,
    0x8108, 0x9129, 0xA14A, 0xB16B, 0xC18C, 0xD1AD, 0xE1CE, 0xF1EF,
    0x1231, 0x0210, 0x3273, 0x2252, 0x52B5, 0x4294, 0x72F7, 0x62D6,
    0x9339, 0x8318, 0xB37B, 0xA35A, 0xD3BD, 0xC39C, 0xF3FF, 0xE3DE,
    0x2462, 0x3443, 0x0420, 0x1401, 0x64E6, 0x74C7, 0x44A4, 0x5485,
    0xA56A, 0xB54B, 0x8528, 0x9509, 0xE5EE, 0xF5CF, 0xC5AC, 0xD58D,
    0x3653, 0x2672, 0x1611, 0x0630, 0x76D7, 0x66F6, 0x5695, 0x46B4,
    0xB75B, 0xA77A, 0x9719, 0x8738, 0xF7DF, 0xE7FE, 0xD79D, 0xC7BC,
    0x48C4, 0x58E5, 0x6886, 0x78A7, 0x0840, 0x1061, 0x2802, 0x3823,
    0xC9CC, 0xD9ED, 0xE98E, 0xF9AF, 0x8948, 0x9969, 0xA90A, 0xB92B,
    0x5AF5, 0x4AD4, 0x7AB7, 0x6A96, 0x1A71, 0x0A50, 0x3A33, 0x2A12,
    0xDBFD, 0xCBDC, 0xFBBF, 0xEB9E, 0x9B79, 0x8B58, 0xBB3B, 0xAB1A,
    0x6C61, 0x7C42, 0x4C23, 0x5C02, 0x2CE5, 0x3CC4, 0x0CA1, 0x1C80,
    0xED69, 0xFD48, 0xCD2B, 0xDD0A, 0xADED, 0xBDCC, 0x8DAF, 0x9D8E,
    0x7E72, 0x6E53, 0x5E30, 0x4E11, 0x3EF6, 0x2ED7, 0x1EB4, 0x0E95,
    0xFF7F, 0xEF5E, 0xDF3D, 0xCF1C, 0xBFFB, 0xAF9A, 0x9FB9, 0x8F98,
    0x9188, 0x81A9, 0xB1CA, 0xA1EB, 0xD10C, 0xC12D, 0xF14E, 0xE16F,
    0x1080, 0x00A1, 0x30C2, 0x20E3, 0x5084, 0x40A5, 0x70C6, 0x60E7,
    0x83B9, 0x9398, 0xA3FB, 0xB3DA, 0xC33D, 0xD31C, 0xE37F, 0xF35E,
    0x02B1, 0x1290, 0x22F3, 0x32D2, 0x4235, 0x5214, 0x6277, 0x7256,
    0xB5EA, 0xA5CB, 0x95A8, 0x8589, 0xF56E, 0xE54F, 0xD52C, 0xC50D,
    0x34E2, 0x24C3, 0x14A0, 0x0481, 0x7466, 0x6447, 0x5424, 0x4405,
    0xA7DB, 0xB7FA, 0x8799, 0x97B8, 0xE75F, 0xF77E, 0xC71D, 0xD73C,
    0x26D3, 0x36F2, 0x0691, 0x16B0, 0x6657, 0x7676, 0x4615, 0x5634,
    0xD94C, 0xC96D, 0xF90E, 0xE92F, 0x99C8, 0x89E9, 0xB98A, 0xA9AB,
    0x5844, 0x4865, 0x7806, 0x6827, 0x18C0, 0x08E1, 0x3882, 0x28A3,
    0xCB7D, 0xDB5C, 0xEB3F, 0xFB1E, 0x8BF9, 0x9BD8, 0xABBB, 0xBB9A,
    0x4BF5, 0x5BD4, 0x6B37, 0x7B16, 0x0BF1, 0x1BD0, 0x2B93, 0x3B72,
    0xFD2E, 0xED0F, 0xDD6C, 0xCD4D, 0xBDAA, 0xAD8B, 0x9DE8, 0x8DC9,
    0x7C26, 0x6C07, 0x5C64, 0x4C45, 0x3CA2, 0x2C83, 0x1CE0, 0x0CC1,
    0xEF1F, 0xFF3E, 0xCF5D, 0xDF7C, 0xAF9B, 0xBFBA, 0x8FD9, 0x9FF8,
    0x6E17, 0x7E36, 0x4E55, 0x5E74, 0x2E93, 0x3EB2, 0x0ED1, 0x1EF0
};

static NimBLECharacteristic* pTxCharacteristic = nullptr;
static volatile bool bleClientConnected = false;
static volatile bool handshakeVerified = false;
static uint32_t bleHeartbeatTime = 0;
static uint32_t bleDataTime = 0;
static uint8_t bleFrameCount = 0;

static uint16_t computeBLEConnextCRC(const uint8_t* data, size_t length) {
    uint16_t crc = 0x0000;
    for (size_t i = 0; i < length; i++) {
        crc = (crc << 8) ^ bleCrcTable[((crc >> 8) ^ data[i]) & 0xFF];
    }
    return crc;
}

static inline void appendEscapedByte(uint8_t b, uint8_t* out, size_t &len, size_t cap) {
    if (b == 0x7E || b == 0x7D) {
        if (len + 2 <= cap) {
            out[len++] = 0x7D;
            out[len++] = b ^ 0x20;
        }
    } else if (len + 1 <= cap) {
        out[len++] = b;
    }
}

static void sendBLEConnextFrame(uint8_t msgId, const uint8_t* payload, size_t payloadLen) {
    if (!bleClientConnected || pTxCharacteristic == nullptr || payloadLen > 48) return;

    uint8_t rawPacket[52];
    rawPacket[0] = msgId;
    if (payloadLen > 0) memcpy(&rawPacket[1], payload, payloadLen);

    uint16_t crc = computeBLEConnextCRC(rawPacket, payloadLen + 1);
    uint8_t txBuf[120];
    size_t txLen = 0;
    txBuf[txLen++] = 0x7E;
    appendEscapedByte(msgId, txBuf, txLen, sizeof(txBuf));
    for (size_t i = 0; i < payloadLen; i++) {
        appendEscapedByte(payload[i], txBuf, txLen, sizeof(txBuf));
    }
    appendEscapedByte(crc & 0xFF, txBuf, txLen, sizeof(txBuf));
    appendEscapedByte((crc >> 8) & 0xFF, txBuf, txLen, sizeof(txBuf));
    if (txLen < sizeof(txBuf)) txBuf[txLen++] = 0x7E;

    pTxCharacteristic->setValue(txBuf, txLen);
    pTxCharacteristic->notify();
}

static void sendAviationDeviceInfo() {
    uint8_t infoPayload[35];
    memset(infoPayload, 0, sizeof(infoPayload));
    infoPayload[0] = 0x01;
    infoPayload[1] = 0x03;
    memcpy(&infoPayload[2], "ESP32S3CONNEXT", 14);
    strncpy((char*)&infoPayload[16], "GDL50", 10);
    infoPayload[26] = 0x01;
    infoPayload[27] = 0x00;
    sendBLEConnextFrame(0x04, infoPayload, sizeof(infoPayload));
}

class AvionicsRxCallbacks : public NimBLECharacteristicCallbacks {
    void onWrite(NimBLECharacteristic* pCharacteristic) override {
        std::string rxValue = pCharacteristic->getValue();
        if (!rxValue.empty() && !handshakeVerified) {
            handshakeVerified = true;
            sendAviationDeviceInfo();
        }
    }
};

class AvionicsServerCallbacks : public NimBLEServerCallbacks {
    void onConnect(NimBLEServer* /*pServer*/) override {
        bleClientConnected = true;
        handshakeVerified = false;
        Serial.println("BLE Connext: Client connected");
    }
    void onDisconnect(NimBLEServer* /*pServer*/) override {
        bleClientConnected = false;
        handshakeVerified = false;
        Serial.println("BLE Connext: Client disconnected, re-advertising");
        NimBLEDevice::startAdvertising();
    }
};

static void initBLEConnext() {
    NimBLEDevice::init("GDL50-GI275");
    NimBLEDevice::setOwnAddrType(BLE_OWN_ADDR_PUBLIC);
    NimBLEDevice::setMTU(185);

    NimBLEServer* pServer = NimBLEDevice::createServer();
    pServer->setCallbacks(new AvionicsServerCallbacks());

    NimBLEService* pService = pServer->createService(NimBLEUUID((uint16_t)0xFFF0));
    pTxCharacteristic = pService->createCharacteristic(
        NimBLEUUID((uint16_t)0xFFF1),
        NIMBLE_PROPERTY::NOTIFY | NIMBLE_PROPERTY::INDICATE
    );
    NimBLECharacteristic* pRxCharacteristic = pService->createCharacteristic(
        NimBLEUUID((uint16_t)0xFFF2),
        NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_NR
    );
    pRxCharacteristic->setCallbacks(new AvionicsRxCallbacks());
    pService->createCharacteristic(
        NimBLEUUID((uint16_t)0xFFF3),
        NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::WRITE
    );
    pService->start();

    NimBLEAdvertising* pAdvertising = NimBLEDevice::getAdvertising();
    NimBLEAdvertisementData advData;
    advData.setFlags(BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP);
    advData.setAppearance(0x0540);
    advData.setCompleteServices16({NimBLEUUID((uint16_t)0xFFF0)});
    pAdvertising->setAdvertisementData(advData);

    NimBLEAdvertisementData scanResponseData;
    scanResponseData.setName("GDL50-GI275");
    uint8_t mfgData[] = { 0x83, 0x00, 0x50 };
    scanResponseData.setManufacturerData(std::string((char*)mfgData, sizeof(mfgData)));
    pAdvertising->setScanResponseData(scanResponseData);

    pAdvertising->setMinPreferred(0x06);
    pAdvertising->setMaxPreferred(0x12);
    pAdvertising->setScanResponse(true);

    NimBLEDevice::startAdvertising();
    Serial.println("BLE Connext Gateway Active (GDL50-GI275)");
}

static void processBLEStream(const FlightData &data) {
    if (!bleClientConnected || !handshakeVerified) return;
    uint32_t now = millis();

    if (now - bleHeartbeatTime >= 1000) {
        uint8_t hb[6] = { (uint8_t)(data.gpsValid ? 0x81 : 0x80), 0x03, bleFrameCount++, 0x00, 0x00, 0x00 };
        sendBLEConnextFrame(0x00, hb, sizeof(hb));
        bleHeartbeatTime = now;
    }

    if (now - bleDataTime >= 100) {
        bleDataTime = now;

        uint8_t pos[27];
        pos[0] = 0x00; pos[1] = 0xF0; pos[2] = 0x00; pos[3] = 0x02;
        long latS = (long)(data.lat * (8388608.0f / 180.0f));
        long lonS = (long)(data.lon * (8388608.0f / 180.0f));
        pos[4] = (latS >> 16) & 0xFF; pos[5] = (latS >> 8) & 0xFF; pos[6] = latS & 0xFF;
        pos[7] = (lonS >> 16) & 0xFF; pos[8] = (lonS >> 8) & 0xFF; pos[9] = lonS & 0xFF;

        int altV = 0xFFF;
        if (data.gpsValid) {
            altV = constrain((int)((data.alt + 1000.0f) / 25.0f), 0, 0xFFE);
        }
        pos[10] = (altV >> 4) & 0xFF;
        pos[11] = ((altV & 0x0F) << 4) | 0x01;
        int spdV = data.gpsValid ? constrain((int)data.speed, 0, 0xFFE) : 0;
        // Pack 12-bit signed VSI in 64 fpm increments per GDL90 spec!
        int vsiEnc = data.gpsValid ? constrain((int)(data.filteredVSI / 64.0f), -511, 511) : 0x800;
        pos[12] = (spdV >> 4) & 0xFF;
        pos[13] = ((spdV & 0x0F) << 4) | ((vsiEnc >> 8) & 0x0F);
        pos[14] = vsiEnc & 0xFF;
        pos[15] = (uint8_t)(data.track * (256.0f / 360.0f));
        pos[16] = 0x01;
        memset(&pos[17], 0x20, 8); pos[25] = 0x20; pos[26] = 0x00;
        sendBLEConnextFrame(0x0A, pos, sizeof(pos));

        uint8_t ahrs[12];
        ahrs[0] = 0x01;
        int16_t r = (int16_t)(data.roll * 10.0f);
        int16_t p = (int16_t)(data.pitch * 10.0f);
        uint16_t h = (uint16_t)(data.heading * 10.0f) | 0x8000;
        ahrs[1] = (r >> 8) & 0xFF; ahrs[2] = r & 0xFF;
        ahrs[3] = (p >> 8) & 0xFF; ahrs[4] = p & 0xFF;
        ahrs[5] = (h >> 8) & 0xFF; ahrs[6] = h & 0xFF;
        memset(&ahrs[7], 0xFF, 5);
        sendBLEConnextFrame(0x65, ahrs, sizeof(ahrs));
    }
}

static void bleConnextWorker(void* /*pvParameters*/) {
    for (;;) {
        FlightData snap = getFlightAttitude(); // Thread-safe snapshot!
        processBLEStream(snap);
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

void startBLEConnextTask(FlightData &/*data*/) {
    initBLEConnext();
    xTaskCreatePinnedToCore(bleConnextWorker, "BLE_Connext_Task", 4096, NULL, 2, NULL, 0);
}
