#include "Sensors.h"
#include "Persistence.h"
#include <Wire.h>
#include <SoftwareSerial.h>
#include "Map.h"
#include "Hardware.h"

SemaphoreHandle_t i2cMutex = NULL;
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

TinyGPSPlus gps;
// Extracts field #3 of $GPGSV / $GNGSV (Satellites in View)
TinyGPSCustom satsInView(gps, "GPGSV", 3); 
TinyGPSCustom gnSatsInView(gps, "GNGSV", 3);

HardwareSerial ss(1);
MagType detectedMag = MAG_NONE;
uint8_t magAddr = 0;
Adafruit_Mahony filter;

MapTrailData mapTrail;
int vibFilterLevel = 2; // Default to MED (Level 2)
int vibSpeedIdx = 2;    // Default to 30 knots (Index 2 in [20, 25, 30, 35, 40])
const int vibSpeedValues[5] = {20, 25, 30, 35, 40};
const char* const vibLevelNames[5] = {"OFF", "LOW", "MED", "HIGH", "ULT"};
bool mockGPS = false; // Normal live GPS operation

// Global Sensor Variables
int mgx, mgy, mgz;
#define TOUCH_I2C_ADD 0x15

static float magOffX = 0, magOffY = 0, magOffZ = 0;
static float magScaleX = 1.0, magScaleY = 1.0, magScaleZ = 1.0;

static float pitchOffset = 0.0f;
static float rollOffset = 0.0f;
static float slipOffset = 0.0f;

// Accelerometer Bias (Zero-offsets)
float accBiasX = 0.0f;
float accBiasY = 0.0f;
float accBiasZ = 0.0f;


// Gyro Bias Variables (To be used for stationary calibration)
static float gyroBiasX = 0.0f, gyroBiasY = 0.0f, gyroBiasZ = 0.0f;

// QMI8658C Registers
#define QMI_ADDR 0x6B
#define QMI_CTRL1 0x02
#define QMI_CTRL7 0x08

#define MAHONY_KP kpValues[kpIdx]
#define MAHONY_KI kiValues[kiIdx]

// Quaternion representing the orientation
static float q0 = 1.0f, q1 = 0.0f, q2 = 0.0f, q3 = 0.0f;
// Integral error terms
static float integralFBx = 0.0f, integralFBy = 0.0f, integralFBz = 0.0f;

// --- GPS LOGIC ---
long int gpsAge;


void initGPS1()
{
    Serial.println("Initializing GPS (Baud Handshake -> 115200)...");
    
    // 1. Start at the default 9600 baud to talk to the module initially
    ss.begin(9600, SERIAL_8N1, GPS_RX, GPS_TX);
    delay(100);

    // 2. Change GPS module internal baud rate to 115200 (Command $PCAS01,5)
    // We send this at 9600 so the module hears it, then we switch our ESP32 baud.
    ss.println("$PCAS01,5*13"); 
    delay(100);
    
    // 3. Restart the ESP32 serial bus at 115200 baud to match the module
    ss.end();
    delay(50);
    ss.begin(115200, SERIAL_8N1, GPS_RX, GPS_TX);
    delay(100);

    // 4. Set Dynamic Platform Model to Airborne < 2G (Mode 5)
    // Your old command was $PCAS11,3 (Vehicle). Mode 5 tells the filter to expect aviation dynamics.
    ss.println("$PCAS11,5*18"); 
    delay(50);

    // 5. Disable Static Navigation / Zero-Speed Hold
    // This stops the internal Kalman filter from locking your velocity when signals fluctuate
    ss.println("$PCAS12,0*1C"); 
    delay(50);

    // 6. Set Update Rate to 5Hz (200ms)
    // Safe to do now because 115200 baud handles the bandwidth effortlessly
    ss.println("$PCAS02,200*1D"); 
    delay(50);

    // 7. Sentence Configuration: Only output GGA (1) and RMC (1)
    ss.println("$PCAS03,1,0,0,0,1,0,0,0*02"); 
    delay(50);
    
    Serial.println("GPS Init Complete at 115200 Baud (Airborne Mode Enabled).");
}

void initGPS()
{
    Serial.println("Initializing GPS...");
    initGPSPersistence();

    // GPS initially powers up at 9600
    ss.begin(9600, SERIAL_8N1, GPS_RX, GPS_TX);
    delay(100);

    // ----------------------------------------------------
    // 1. Hot start
    //    0 = hot, 1 = warm, 2 = cold
    // ----------------------------------------------------
    //ss.println("$PCAS10,0*1C");
    //delay(100);

    // ----------------------------------------------------
    // 2. Enable GPS + GLONASS + BeiDou
    //    QZSS is enabled by default
    // ----------------------------------------------------
    ss.println("$PCAS04,7*1E");
    delay(50);

    // ----------------------------------------------------
    // 3. 5 Hz position update
    // ----------------------------------------------------
    ss.println("$PCAS02,200*1D");
    delay(50);

    // ----------------------------------------------------
    // 4. NMEA output:
    //
    // GGA = 5 Hz
    // GLL = off
    // GSA = off
    // GSV = 1 Hz
    // RMC = 5 Hz
    // VTG = off
    // ZDA = off
    // ANT = off
    //
    // PCAS03 fields are:
    // GGA,GLL,GSA,GSV,RMC,VTG,ZDA,ANT
    // ----------------------------------------------------
    ss.println("$PCAS03,1,0,0,5,1,0,0,0*07");
    delay(50);

    // ----------------------------------------------------
    // 5. Change GPS baud rate to 115200
    //    PCAS01,5 = 115200
    // ----------------------------------------------------
    ss.println("$PCAS01,5*19");
    delay(100);

    // ESP32 UART must now follow the GPS
    ss.updateBaudRate(115200);

    delay(100);

    Serial.println("GPS initialized at 115200 baud");
}

void initGPS010826()
{
    Serial.println("init GPS (Pos + Speed + Alt)\n");
    ss.begin(9600, SERIAL_8N1, GPS_RX, GPS_TX);
    // 1. Cold Start
    ss.println("$PCAS10,2*1E"); 
    delay(100);
    // 2. Enable All Constellations
   ss.println("$PCAS04,7*1E"); 
    // 3. Set Update Rate to 5Hz (200ms)
    ss.println("$PCAS02,200*1D"); 
    ss.println("$PCAS03,1,0,0,1,1,0,0,0*03");
    // 5. Automotive/Flight Dynamics Mode
    //ss.println("$PCAS11,3*1E"); 

    delay(50);
}

void initGPS_080826()
{
    Serial.println("Initializing GPS (Automotive Mode)...");
    
    // Baud Handshake to 115200
    ss.begin(9600, SERIAL_8N1, GPS_RX, GPS_TX);
    delay(100);
    ss.println("$PCAS01,5*13"); 
    delay(100);
    ss.end();
    delay(50);
    ss.begin(115200, SERIAL_8N1, GPS_RX, GPS_TX);
    delay(100);

    // Mode 3: Vehicle / Automotive (Tuned for road acceleration)
    ss.println("$PCAS11,3*1E"); 
    delay(50);

    // Static Navigation: ENABLED (Snaps speed to 0.0 at red lights)
    ss.println("$PCAS12,1*1D"); 
    delay(50);

    // 5Hz Update Rate
    ss.println("$PCAS02,200*1D"); 
    delay(50);

    // GGA + RMC only (Disables GSV overhead)
//    ss.println("$PCAS03,1,0,0,0,1,0,0,0*02"); 
    ss.println("$PCAS03,1,0,0,1,1,0,0,0*03");


    delay(50);
}


void initGPSonld()
{
    Serial.println("init GPS\n");
    ss.begin(9600, SERIAL_8N1, GPS_RX, GPS_TX);

    ss.println("$PCAS10,03*1C"); // cold start GPS
    delay(100);
    ss.println("$PCAS04,7*1E"); // enable all constellations
    ss.println("$PUBX,40,RMC,0,1,0,0*47");
    ss.println("$PUBX,40,GGA,0,1,0,0*5A");
    ss.println("$PCAS02,200*1D");
    ss.println("$PCAS11,3*1E");
    ss.println("$PCAS03,1*1E"); // fast search
    delay(50);
    while (ss.available())
        Serial.print((char)ss.read());
    Serial.println("\n");
    gpsAge = millis();
}

// --- DIFFERENTIAL GPS GROUND TRACK CALCULATION WITH CIRCULAR EMA FILTER ---
struct GPSHistoryEntry {
    double lat;
    double lon;
    uint32_t timeMs;
};

static const int GPS_HISTORY_SIZE = 30; // 30 samples (~6s at 5Hz)
static GPSHistoryEntry gpsHistory[GPS_HISTORY_SIZE];
static int gpsHistIndex = 0;
static int gpsHistTotal = 0;

static float filteredTrackSin = 0.0f;
static float filteredTrackCos = 1.0f;
static bool trackFilterInit = false;

void updateGroundTrack(FlightData &data)
{
    if (!data.gpsValid)
    {
        trackFilterInit = false;
        gpsHistTotal = 0;
        return;
    }

    uint32_t now = millis();

    // 1. Record incoming position samples every ~150-200ms
    if (gpsHistTotal == 0 || (now - gpsHistory[(gpsHistIndex - 1 + GPS_HISTORY_SIZE) % GPS_HISTORY_SIZE].timeMs >= 150))
    {
        gpsHistory[gpsHistIndex].lat = data.lat;
        gpsHistory[gpsHistIndex].lon = data.lon;
        gpsHistory[gpsHistIndex].timeMs = now;
        gpsHistIndex = (gpsHistIndex + 1) % GPS_HISTORY_SIZE;
        if (gpsHistTotal < GPS_HISTORY_SIZE)
            gpsHistTotal++;
    }

    // 2. Find reference sample from ~2.0 to 3.5 seconds ago (target: 2.5s)
    const uint32_t TARGET_DIFF_WINDOW_MS = 2500;
    int bestSampleIdx = -1;
    uint32_t bestTimeDiff = 999999;

    for (int i = 0; i < gpsHistTotal; i++)
    {
        int idx = (gpsHistIndex - 1 - i + GPS_HISTORY_SIZE) % GPS_HISTORY_SIZE;
        uint32_t age = now - gpsHistory[idx].timeMs;
        if (age >= 1000 && age <= 5000)
        {
            uint32_t diff = (age > TARGET_DIFF_WINDOW_MS) ? (age - TARGET_DIFF_WINDOW_MS) : (TARGET_DIFF_WINDOW_MS - age);
            if (diff < bestTimeDiff)
            {
                bestTimeDiff = diff;
                bestSampleIdx = idx;
            }
        }
    }

    float rawTrack = -1.0f;

    if (bestSampleIdx >= 0)
    {
        double dLat = (data.lat - gpsHistory[bestSampleIdx].lat);
        double dLon = (data.lon - gpsHistory[bestSampleIdx].lon);
        double avgLatRad = ((data.lat + gpsHistory[bestSampleIdx].lat) * 0.5) * 0.017453292519943295;

        // Metric displacements in meters (1 deg lat = 111,139 meters)
        double dY = dLat * 111139.0;
        double dX = dLon * 111139.0 * cos(avgLatRad);
        double distMeters = sqrt(dX * dX + dY * dY);

        // Calculate differential track if moved at least 1.5m or speed >= 1.5 kts
        if (distMeters >= 1.5 || data.speed >= 1.5f)
        {
            double bearingRad = atan2(dX, dY);
            rawTrack = (float)(bearingRad * 57.29577951308232);
            if (rawTrack < 0.0f)
                rawTrack += 360.0f;
        }
    }

    // Fallback to GPS RMC/VTG course if differential window is still filling or stationary
    if (rawTrack < 0.0f && gps.course.isValid() && data.speed >= 1.5f)
    {
        rawTrack = gps.course.deg();
    }

    // 3. Circular Exponential Moving Average Filter (Vector components prevent 0/360 boundary glitches)
    if (rawTrack >= 0.0f)
    {
        float rawRad = rawTrack * 0.0174532925f;
        float s = sin(rawRad);
        float c = cos(rawRad);

        if (!trackFilterInit)
        {
            filteredTrackSin = s;
            filteredTrackCos = c;
            trackFilterInit = true;
        }
        else
        {
            // Filter weight: alpha = 0.18 for smooth, robust, and lag-free track damping
            const float alpha = 0.18f;
            filteredTrackSin = (1.0f - alpha) * filteredTrackSin + alpha * s;
            filteredTrackCos = (1.0f - alpha) * filteredTrackCos + alpha * c;
        }

        float smoothTrack = atan2(filteredTrackSin, filteredTrackCos) * 57.2957795f;
        if (smoothTrack < 0.0f)
            smoothTrack += 360.0f;
        data.track = smoothTrack;
    }
}

float calculateDistanceMiles(float lat1, float lon1, float lat2, float lon2)
{
    const float DEG_TO_RAD_F = 0.01745329251994329577f;
    float dLat = (lat2 - lat1) * DEG_TO_RAD_F;
    float dLon = (lon2 - lon1) * DEG_TO_RAD_F;
    float rLat1 = lat1 * DEG_TO_RAD_F;
    float rLat2 = lat2 * DEG_TO_RAD_F;

    float sinHalfDLat = sinf(dLat * 0.5f);
    float sinHalfDLon = sinf(dLon * 0.5f);

    float a = sinHalfDLat * sinHalfDLat +
              cosf(rLat1) * cosf(rLat2) * sinHalfDLon * sinHalfDLon;
    
    if (a < 0.0f) a = 0.0f;
    if (a > 1.0f) a = 1.0f;

    float c = 2.0f * atan2f(sqrtf(a), sqrtf(1.0f - a));
    const float EARTH_RADIUS_MILES = 3958.8f;
    return EARTH_RADIUS_MILES * c;
}

static float lastRecordedLat = 0.0f;
static float lastRecordedLon = 0.0f;
static bool hasRecordedPos = false;
static bool gpsPersistenceInit = false;

void initGPSPersistence()
{
    float lat = 0.0f, lon = 0.0f;
    if (loadLastGPSCoords(lat, lon))
    {
        lastRecordedLat = lat;
        lastRecordedLon = lon;
        hasRecordedPos = true;
        Serial.printf(">> NVS GPS Baseline loaded: Lat=%.6f, Lon=%.6f\n", lat, lon);
    }
    else
    {
        hasRecordedPos = false;
        Serial.println(">> NVS GPS Baseline: None stored (first fix will establish baseline)");
    }
    gpsPersistenceInit = true;
}

void checkAndSaveGPSDistance(float currentLat, float currentLon)
{
    if (fabsf(currentLat) < 0.0001f && fabsf(currentLon) < 0.0001f)
        return;

    if (!gpsPersistenceInit)
    {
        initGPSPersistence();
    }

    if (!hasRecordedPos)
    {
        saveLastGPSCoords(currentLat, currentLon);
        lastRecordedLat = currentLat;
        lastRecordedLon = currentLon;
        hasRecordedPos = true;
        Serial.printf(">> GPS Initial baseline recorded to NVS: Lat=%.6f, Lon=%.6f\n", currentLat, currentLon);
    }
    else
    {
        float dist = calculateDistanceMiles(lastRecordedLat, lastRecordedLon, currentLat, currentLon);
        if (dist >= 50.0f)
        {
            Serial.printf(">> GPS moved %.1f miles from baseline (%.6f, %.6f). Saving to NVS: Lat=%.6f, Lon=%.6f\n",
                          dist, lastRecordedLat, lastRecordedLon, currentLat, currentLon);
            saveLastGPSCoords(currentLat, currentLon);
            lastRecordedLat = currentLat;
            lastRecordedLon = currentLon;
        }
    }
}

void updateGPS(FlightData &data)
{
    if (mockGPS)
    {
        static unsigned long mockStartMs = 0;
        if (mockStartMs == 0) mockStartMs = millis();
        float t = (millis() - mockStartMs) / 1000.0f;

        // Center: 1.5 NM NE (bearing 045 deg) of KSAN (32.733600, -117.189700)
        const float lat0 = 32.751311f;
        const float lon0 = -117.168615f;

        // 1 NM radius circular orbit
        // 1 NM = 1852m -> rLat = 0.016698 deg, rLon = 0.019879 deg
        const float rLat = 0.016698f;
        const float rLon = 0.019879f;

        // Speed: 90 KT (46.25 m/s) -> angular rate omega = 46.25 / 1852 = 0.024973 rad/s (approx 1.431 deg/s)
        const float omega = 0.024973f;
        float angle = omega * t;

        // Clockwise circle:
        data.lat = lat0 + rLat * cosf(angle);
        data.lon = lon0 + rLon * sinf(angle);
        data.speed = 90.0f;
        data.alt = 2500.0f;
        data.gpsValid = true;
        data.sats = 12;

        // Check if GPS position moved > 50 miles from last recorded location and save to NVS
        static unsigned long lastMockSaveCheckMs = 0;
        if (millis() - lastMockSaveCheckMs > 1000)
        {
            lastMockSaveCheckMs = millis();
            checkAndSaveGPSDistance(data.lat, data.lon);
        }

        // Clockwise tangent heading: 90 deg + angle_deg
        float hdg = fmodf(90.0f + angle * 57.29578f, 360.0f);
        if (hdg < 0.0f) hdg += 360.0f;
        data.heading = hdg;
        data.track = hdg;
        data.roll = 15.0f; // Turn coordination bank angle
        data.pitch = 0.0f;

        // Drop breadcrumbs trail every 3 seconds
        if (millis() - data.lastBreadcrumbMs > 3000)
        {
            float lonPct = (data.lon - MAP_LON_MIN) / (MAP_LON_MAX - MAP_LON_MIN);
            float latPct = (MAP_LAT_MAX - data.lat) / (MAP_LAT_MAX - MAP_LAT_MIN);
            mapTrail.trailX[mapTrail.trailPtr] = (int16_t)(lonPct * MAP_PIXEL_W);
            mapTrail.trailY[mapTrail.trailPtr] = (int16_t)(latPct * MAP_PIXEL_H);
            mapTrail.trailPtr = (mapTrail.trailPtr + 1) % MAX_BREADCRUMBS;
            if (mapTrail.trailCount < MAX_BREADCRUMBS)
                mapTrail.trailCount++;
            data.lastBreadcrumbMs = millis();
        }
        return;
    }
   
    static bool gsvEnabled = true;

// 1. While searching: Keep GSV enabled to see live acquisition count
if (!data.gpsValid && !gsvEnabled) {
    ss.println("$PCAS03,1,0,0,1,1,0,0,0*03"); // Enable GSV
    
    gsvEnabled = true;
} 
// 2. Once locked: Shut GSV off to free GPS CPU and eliminate lag
else if (data.gpsValid && gsvEnabled) {
    ss.println("$PCAS03,1,0,0,0,1,0,0,0*02"); // Disable GSV
    gsvEnabled = false;
}
    // if ((millis() - gpsAge) > 90000)
   //     initGPS(); // restart GPS every 15 seconds if not locked.
    while (ss.available() > 0)
    {
        int a = ss.read();
        gps.encode(a);
        // Serial.print((char)a);
    }

// --- LIVE SATELLITE COUNT ---
    if (!data.gpsValid)
    {
        // Pull Satellites in View while searching
        if (satsInView.isUpdated() && satsInView.value()[0] != '\0')
            data.sats = atoi(satsInView.value());
        else if (gnSatsInView.isUpdated() && gnSatsInView.value()[0] != '\0')
            data.sats = atoi(gnSatsInView.value());
    }
    else if (gps.satellites.isValid())
    {
        // Use Satellites in Use once locked
        data.sats = gps.satellites.value();
    }

    if (gps.location.isValid() && gps.location.age() < 10000)
    {
        data.speed = gps.speed.knots();
        data.alt = gps.altitude.feet();
        data.lat = gps.location.lat();
        data.lon = gps.location.lng();
        data.gpsValid = true;
        gpsAge = millis();

        // Calculate robust differential ground track
        updateGroundTrack(data);

        // Check if GPS position moved > 50 miles from last recorded location and save to NVS
        static unsigned long lastGpsSaveCheckMs = 0;
        if (millis() - lastGpsSaveCheckMs > 1000)
        {
            lastGpsSaveCheckMs = millis();
            checkAndSaveGPSDistance(data.lat, data.lon);
        }

        if (millis() - data.lastBreadcrumbMs > 5000)
        {
            float lonPct = (data.lon - MAP_LON_MIN) / (MAP_LON_MAX - MAP_LON_MIN);
            float latPct = (MAP_LAT_MAX - data.lat) / (MAP_LAT_MAX - MAP_LAT_MIN);
            mapTrail.trailX[mapTrail.trailPtr] = (int16_t)(lonPct * MAP_PIXEL_W);
            mapTrail.trailY[mapTrail.trailPtr] = (int16_t)(latPct * MAP_PIXEL_H);
            mapTrail.trailPtr = (mapTrail.trailPtr + 1) % MAX_BREADCRUMBS;
            if (mapTrail.trailCount < MAX_BREADCRUMBS)
                mapTrail.trailCount++;
            data.lastBreadcrumbMs = millis();
        }
        
    }
    else
    {
        data.gpsValid = false;
    }

    if (gps.time.isUpdated())
        syncClockWithGPS();
}

void syncClockWithGPS()
{
    if (gps.time.isUpdated() && gps.date.isValid() && gps.date.year() >= 2025)
    {
        struct tm t;
        t.tm_year = gps.date.year() - 1900;
        t.tm_mon = gps.date.month() - 1;
        t.tm_mday = gps.date.day();
        t.tm_hour = gps.time.hour();
        t.tm_min = gps.time.minute();
        t.tm_sec = gps.time.second();
        time_t timeSinceEpoch = mktime(&t);
        if (timeSinceEpoch != (time_t)-1)
        {
            struct timeval tv = {.tv_sec = timeSinceEpoch, .tv_usec = 0};
            settimeofday(&tv, NULL);
        }
    }
}
void writeReg(uint8_t deviceAddr, uint8_t reg, uint8_t value)
{
    Wire1.beginTransmission(deviceAddr);
    Wire1.write(reg);
    Wire1.write(value);
    Wire1.endTransmission();
}

void initSensors()
{
    Wire.beginTransmission(QMI_ADDR);
    if (Wire.endTransmission() == 0)
    {
        Wire.beginTransmission(QMI_ADDR);
        Wire.write(QMI_CTRL7);
        Wire.write(0x43); // Enable Accel & Gyro ** and high speed clock (0x40)
        Wire.endTransmission();

        Wire.beginTransmission(QMI_ADDR);
        Wire.write(QMI_CTRL1);
        Wire.write(0x40); // address auto increment
        Wire.endTransmission();

        Wire.beginTransmission(QMI_ADDR);
        Wire.write(0x03); // CTRL2
        Wire.write(0x06); // 2G accel range, ODR of 117Hz
        Wire.endTransmission();

        Wire.beginTransmission(QMI_ADDR);
        Wire.write(0x04); // CTRL3
        Wire.write(0x76); // 2048dps full range, ODR of 117Hz
        Wire.endTransmission();

        Wire.beginTransmission(QMI_ADDR);
        Wire.write(0x06); // CTRL5
        Wire.write(0x77); // LPF for accel and gyro, at 13% of ODR (15Hz)
        Wire.endTransmission();

        Serial.println("QMI8658C Initialized");
    }

    Wire1.begin(MAG_SDA, MAG_SCL, 100000);
    Wire1.setTimeOut(10);

    // --- AUTO-DETECT MAGNETOMETER ---
    // 1. Try HMC5883L (0x1E)
    Wire1.beginTransmission(HMC_ADDR);
    if (Wire1.endTransmission() == 0)
    {
        detectedMag = MAG_HMC;
        magAddr = HMC_ADDR;
        writeReg(magAddr, 0x02, 0x00); // Continuous mode
        Serial.println("Detected: HMC5883L");
    }
    // 2. Try Standard QMC5883L (0x0D)
    else
    {
        Wire1.beginTransmission(QMC_ADDR);
        if (Wire1.endTransmission() == 0)
        {
            detectedMag = MAG_QMC;
            magAddr = QMC_ADDR;
            writeReg(magAddr, 0x0B, 0x01); // Soft Reset/Set
            delay(10);
            writeReg(magAddr, 0x09, 0x1D); // 50Hz, 8G, 512OSR, Continuous
            Serial.println("Detected: QMC5883L");
        }
        // 3. Try HP5883 Variant (0x2C) - Your new discovery
        else
        {
            Wire1.beginTransmission(HP_ADDR);
            if (Wire1.endTransmission() == 0)
            {
                detectedMag = MAG_HP5883;
                magAddr = HP_ADDR;
                // This is the needed init (I hope)

                writeReg(magAddr, 0x0B, 0x01); // reset
                delay(20);

                writeReg(magAddr, 0x00, 0x01);
                writeReg(magAddr, 0x01, 0x01);
                writeReg(magAddr, 0x02, 0x01);
                writeReg(magAddr, 0x09, 0x1D);
                writeReg(magAddr, 0x0A, 0x01);
                delay(50);
                Serial.println("Detected: HP5883 (0x2C)");
            }
        }
    }

    if (detectedMag == MAG_NONE)
        Serial.println("No Magnetometer Found!");

    // Load calibration values from Persistence
    loadAdvancedMagCal(magOffX, magOffY, magOffZ, magScaleX, magScaleY, magScaleZ);
    loadAccelOffsets(accBiasX, accBiasY, accBiasZ);
    //loadAccelOffsets(pitchOffset, rollOffset, slipOffset);
    loadGyroBias(gyroBiasX, gyroBiasY, gyroBiasZ);

    Serial.printf("Mag Offsets: %.2f, %.2f, %.2f\n", magOffX, magOffY, magOffZ);
    Serial.printf("Mag Scales: %.2f, %.2f, %.2f\n", magScaleX, magScaleY, magScaleZ);


    filter.begin(20); // Set your sample rate in Hz - 20 is the current FPS

}

void getRawAccel(float &x, float &y, float &z)
{
    I2CLock lock;
    if (!lock.isLocked()) return;
#if defined(BOARD_S3_TOUCH_128)
    Wire.beginTransmission(QMI_ADDR);
    Wire.write(0x35);
    if (Wire.endTransmission(false) != 0)
        return;
    Wire.requestFrom((uint8_t)QMI_ADDR, (uint8_t)6);
    if (Wire.available() >= 6)
    {
        uint8_t xL = Wire.read(); uint8_t xH = Wire.read();
        uint8_t yL = Wire.read(); uint8_t yH = Wire.read();
        uint8_t zL = Wire.read(); uint8_t zH = Wire.read();

        int16_t rawX = (int16_t)((xH << 8) | xL);
        int16_t rawY = (int16_t)((yH << 8) | yL);
        int16_t rawZ = (int16_t)((zH << 8) | zL);

        float rX = rawX / 16384.0f;
        float rY = rawY / 16384.0f;
        float rZ = rawZ / 16384.0f;

        // Remapping for perpendicular mount
        x = -rZ; // Forward
        y = -rY; // Lateral
        z = -rX; // Vertical
    }
#endif
}

void getRawGyro(float &gx, float &gy, float &gz, bool calibrate)
{
    I2CLock lock;
    if (!lock.isLocked()) return;
#if defined(BOARD_S3_TOUCH_128)
    Wire.beginTransmission(QMI_ADDR);
    Wire.write(0x3B);
    if (Wire.endTransmission(false) != 0)
        return;
    Wire.requestFrom((uint8_t)QMI_ADDR, (uint8_t)6);
    if (Wire.available() >= 6)
    {
        uint8_t xL = Wire.read(); uint8_t xH = Wire.read();
        uint8_t yL = Wire.read(); uint8_t yH = Wire.read();
        uint8_t zL = Wire.read(); uint8_t zH = Wire.read();

        int16_t rgx = (int16_t)((xH << 8) | xL);
        int16_t rgy = (int16_t)((yH << 8) | yL);
        int16_t rgz = (int16_t)((zH << 8) | zL);

        // Gyro is set to 2048dps -> sensitivity is 16.0 LSB / (deg/s)
        float sensitivity = 16.0f;
        if (calibrate)
        {
            gx = -(float)rgz / sensitivity - gyroBiasX; // Roll Rate
            gy = -(float)rgy / sensitivity - gyroBiasY; // Pitch Rate
            gz = -(float)rgx / sensitivity - gyroBiasZ; // Yaw Rate
        }
        else
        {
            // Apply remap for perpendicular mount
            gx = -(float)rgz / sensitivity; // Roll Rate
            gy = -(float)rgy / sensitivity; // Pitch Rate
            gz = -(float)rgx / sensitivity; // Yaw Rate
        }
    }
#endif
}

int16_t readMag16(uint8_t reg)
{
    Wire1.beginTransmission(magAddr);
    Wire1.write(reg);
    Wire1.endTransmission(false);
    Wire1.requestFrom(magAddr, (uint8_t)2);
    if (Wire1.available() < 2)
        return 0;
    uint8_t low = Wire1.read();
    uint8_t high = Wire1.read();
    return (int16_t)((high << 8) | low);
}

void getRawMag(float &x, float &y, float &z)
{
    if (detectedMag == MAG_NONE)
        return;

    if (detectedMag == MAG_HMC)
    {
        // HMC5883L: Standard Big-Endian, starts at 0x03
        Wire1.beginTransmission(magAddr);
        Wire1.write(0x03);
        Wire1.endTransmission(false);
        Wire1.requestFrom(magAddr, (uint8_t)6);
        if (Wire1.available() >= 6)
        {
            uint8_t xH = Wire1.read(); uint8_t xL = Wire1.read();
            uint8_t zH = Wire1.read(); uint8_t zL = Wire1.read();
            uint8_t yH = Wire1.read(); uint8_t yL = Wire1.read();
            x = (int16_t)((xH << 8) | xL);
            z = (int16_t)((zH << 8) | zL);
            y = (int16_t)((yH << 8) | yL);
        }
    }
    else if (detectedMag == MAG_HP5883)
    {
        // HP5883 Clone: Little-Endian, specific registers 0x01, 0x03, 0x05
        x = (float)readMag16(0x01);
        y = (float)readMag16(0x03);
        z = (float)readMag16(0x05);
    }
    else if (detectedMag == MAG_QMC)
    {
        // Standard QMC5883: Little-Endian, starts at 0x00
        Wire1.beginTransmission(magAddr);
        Wire1.write(0x00);
        if (Wire1.endTransmission(false) != 0) return;
        Wire1.requestFrom((uint8_t)magAddr, (uint8_t)6);
        if (Wire1.available() >= 6)
        {
            uint8_t xL = Wire1.read(); uint8_t xH = Wire1.read();
            uint8_t yL = Wire1.read(); uint8_t yH = Wire1.read();
            uint8_t zL = Wire1.read(); uint8_t zH = Wire1.read();
            x = (int16_t)((xH << 8) | xL);
            y = (int16_t)((yH << 8) | yL);
            z = (int16_t)((zH << 8) | zL);
        }
    }
}

void getRawMag1(float &x, float &y, float &z)
{
#if defined(BOARD_S3_TOUCH_128)

    // 5603
    /*
       Wire1.beginTransmission(0x2C);
       Wire1.write(0x08);
       Wire1.write(0x01); // Take measurement
       Wire1.endTransmission();

       delay(7); // Wait for conversion

       // 4. Read 6 Bytes starting at 0x00 (X, Y, Z are 2-bytes each)
       Wire1.beginTransmission(0x2C);
       Wire1.write(0x00);
       Wire1.endTransmission();

       Wire1.requestFrom(0x2C, 6);
       if(Wire1.available() == 6) {
           uint32_t x_raw = Wire1.read() << 10 | Wire1.read() << 2; // Simplified 18-bit to 16-bit shift
           uint32_t y_raw = Wire1.read() << 10 | Wire1.read() << 2;
           uint32_t z_raw = Wire1.read() << 10 | Wire1.read() << 2;

           // Convert to signed integers (centered around 131072 for 18-bit)
           // For 16-bit output:
           x = (float)(x_raw - 32768);
           y = (float)(y_raw - 32768);
           z = (float)(z_raw - 32768);
       }
    */

    Wire1.beginTransmission(HMC_ADDR);
    Wire1.write(0x03);
    if (Wire1.endTransmission(false) != 0)
        return;
    Wire1.requestFrom(HMC_ADDR, 6);
    if (Wire1.available() >= 6)
    {
        int16_t rawXi = (Wire1.read() << 8) | Wire1.read();
        int16_t rawZi = (Wire1.read() << 8) | Wire1.read();
        int16_t rawYi = (Wire1.read() << 8) | Wire1.read();
        x = (float)rawXi;
        y = (float)rawYi;
        z = (float)rawZi;
    }

#endif
}

void calculateGeometricHeading(FlightData &data, float magOffset)
{
    // 1. Get raw values and check for saturation/errors
    float rawMx, rawMy, rawMz;
    // getRawMag(rawMx, rawMy, rawMz);
    rawMx = currentHardware.magX;
    rawMy = currentHardware.magY;
    rawMz = currentHardware.magZ;

    // Saturation Check (Typical for 16-bit sensors near magnets)
    if (abs(rawMx) >= 32000 || abs(rawMy) >= 32000 || abs(rawMz) >= 32000)
        return;

    // 2. Apply Calibration Offsets and Scaling
    float calMx = (rawMx - magOffX) * magScaleX;
    float calMy = (rawMy - magOffY) * magScaleY;
    float calMz = (rawMz - magOffZ) * magScaleZ;
    // Serial.printf("Raw -> X: %.0f | Y: %.0f | Z: %.0f\n", rawMx,rawMy,rawMz);

    // Serial.printf("off -> X: %.0f | Y: %.0f | Z: %.0f\n", magOffX,magOffY,magOffZ);

    // Serial.printf("Cal -> X: %.0f | Y: %.0f | Z: %.0f\n", calMx,calMy,calMz);

    // 3. REMAPPING TO AIRCRAFT BODY FRAME
    // We need: mx = Forward, my = Right, mz = Down
    float mx, my, mz;

    if (detectedMag == MAG_HMC)
    {
        // HMC Orientation: Y-Back, X-Left, Z-Up
        mx = calMx;  // Forward
        my = -calMy; // Right
        mz = -calMz; // Down
    }
    else
    {
        // HP5883 / QMC Orientation:
        // Based on your mount: Sensor X is Right, Sensor Y is Back
        mx = -calMy; // Forward (Inverse of Sensor Y)
        my = calMx;  // Right (Direct Sensor X)
        mz = -calMz; // Down (Inverse of Sensor Z)
    }

    // 4. Tilt Compensation Math
    // Get normalized Accelerometer values for gravity reference
    float ax = currentHardware.accX;
    float ay = currentHardware.accY;
    float az = currentHardware.accZ;
    float accNorm = sqrt(ax * ax + ay * ay + az * az);
    if (accNorm == 0)
        return;
    ax /= accNorm;
    ay /= accNorm;
    az /= accNorm;
    //data.normA=accNorm;
    // Calculate Pitch (theta) and Roll (phi) in radians
    float pitch = asin(-ax);
    float roll = atan2(ay, az);

    // Project Magnetometer onto the horizontal plane
    float cosP = cos(pitch);
    float sinP = sin(pitch);
    float cosR = cos(roll);
    float sinR = sin(roll);

    // Tilt compensation formulas
    float Xh = mx * cosP + mz * sinP;
    float Yh = mx * sinR * sinP + my * cosR - mz * sinR * cosP;

    // 5. Final Heading Calculation
    // Use -Yh because atan2 is CCW by default; we want CW positive
    // float heading = atan2(-Yh, Xh) * 57.29578f;
    // float heading = atan2(-calMy, calMx) * 57.29578f;
    float rawHeading = atan2(mx, my) * 57.29578f;
    // now do circular (vector) filtering
    rawHeading += data.northCorrection; // Apply both fixes here

    // Apply Magnetic Variation / Manual Offset and Normalize 0-360
    // heading += magOffset;

    // 3. Circular Smoothing (The Jump Fix)
    // We convert the new reading to a vector, blend it, then convert back
    static float smoothedSin = 0;
    static float smoothedCos = 0;
    float alpha = 0.05f; // Filter strength (0.0 to 1.0). Lower = smoother.

    smoothedSin = (alpha * sin(rawHeading * 0.017453f)) + ((1.0f - alpha) * smoothedSin);
    smoothedCos = (alpha * cos(rawHeading * 0.017453f)) + ((1.0f - alpha) * smoothedCos);

    float finalHeading = atan2(smoothedSin, smoothedCos) * 57.29578f;

    // 4. Final Normalization
    if (finalHeading < 0)
        finalHeading += 360.0f;
    data.heading = finalHeading;
}

void setMagOffsets(float ox, float oy, float oz, float sx, float sy, float sz)
{
    magOffX = ox;
    magOffY = oy;
    magOffZ = oz;
    magScaleX = sx;
    magScaleY = sy;
    magScaleZ = sz;
}



// Vibration Low-Pass Filter State (100Hz loop)
static float lpfAx = 0.0f, lpfAy = 0.0f, lpfAz = 1.0f;
static float lpfGx = 0.0f, lpfGy = 0.0f, lpfGz = 0.0f;
static float lpfNorm = 1.0f;
static bool lpfInitialized = false;

// Stationary Zero-Velocity Gyro Bias Tracking (ZUPT) State
static float zuptBiasX = 0.0f, zuptBiasY = 0.0f, zuptBiasZ = 0.0f;

void resetAHRS() {
    lpfInitialized = false;
}

void updateAHRSMahony_ADA(FlightData &data, const SensorState &hw, float magOffset) {
    filter.setKp(MAHONY_KP);
    filter.setKi(MAHONY_KI);

    // 1. Clean Accel
    float ax = hw.accX - accBiasX;
    float ay = hw.accY - accBiasY;
    float az = hw.accZ - accBiasZ;

    // 2. Clean and Convert Gyro (DPS to Radians/s)
    float gx = (hw.gyroX - zuptBiasX) * 0.0174533f;
    float gy = (hw.gyroY - zuptBiasY) * 0.0174533f;
    float gz = (hw.gyroZ - zuptBiasZ) * 0.0174533f;

    // 3. Magnetic Data
    float mx = hw.magX;
    float my = hw.magY;
    float mz = hw.magZ;

    // 4. FULL UPDATE (9-DOF)
    filter.update(gx, gy, gz, ax, ay, az, mx, my, mz);

    // 5. Results
    data.roll = filter.getRoll();
    data.pitch = filter.getPitch();
    
    calculateGeometricHeading(data, magOffset);
    data.slip = (-ay * 0.1f) + (data.slip * 0.9f);
}

void updateAHRSMahony(FlightData &data, const SensorState &hw, float magOffset)
{
    static uint32_t prevIMUTime = 0;
    static bool initialized = false;
    static float vx = 0.0f, vy = 0.0f, vz = 1.0f; 
    static float eIntX = 0.0f, eIntY = 0.0f, eIntZ = 0.0f;

    uint32_t nowMs = millis();
    if (prevIMUTime == 0) {
        prevIMUTime = nowMs;
        return;
    }
    float dt = (nowMs - prevIMUTime) / 1000.0f;
    prevIMUTime = nowMs;
    if (dt <= 0.0f || dt > 0.1f) dt = 0.01f;

    // 1. RAW SENSOR DATA MINUS CALIBRATION OFFSETS
    float rawAy = hw.accY - accBiasY;
    float rawAx = hw.accX - accBiasX;
    float rawAz = hw.accZ - accBiasZ;

    float rawGx = hw.gyroX; // Already calibrated with gyroBias in getRawGyro
    float rawGy = hw.gyroY;
    float rawGz = hw.gyroZ;

    // 2. SPEED & FLIGHT CONDITION EVALUATION
    float currentSpd = (data.gpsValid || data.simEnabled) ? data.speed : 0.0f;
    int speedThreshold = vibSpeedValues[constrain(vibSpeedIdx, 0, 4)];
    bool inFlight = (currentSpd >= (float)speedThreshold);

    // 3. STATIONARY DETECTION & ONLINE ZERO-VELOCITY GYRO DRIFT COMPENSATION (ZUPT)
    float rawNorm = sqrt(rawAx * rawAx + rawAy * rawAy + rawAz * rawAz);
    static float prevNorm = 1.0f;
    float normDelta = abs(rawNorm - prevNorm);
    prevNorm = rawNorm;
    
    static float motionVariance = 0.0f;
    motionVariance += (normDelta - motionVariance) * 0.05f;

    bool isStationary = (!inFlight && currentSpd < 2.0f && motionVariance < 0.035f &&
                         abs(rawGx) < 6.0f && abs(rawGy) < 6.0f && abs(rawGz) < 6.0f);

    if (isStationary) {
        // Automatically adapt online zero-velocity bias to eliminate thermal drift while on the desk or ramp
        zuptBiasX += (rawGx - zuptBiasX) * (0.01f * dt);
        zuptBiasY += (rawGy - zuptBiasY) * (0.01f * dt);
        zuptBiasZ += (rawGz - zuptBiasZ) * (0.01f * dt);
    }

    // Apply ZUPT online bias correction
    rawGx -= zuptBiasX;
    rawGy -= zuptBiasY;
    rawGz -= zuptBiasZ;

    // 4. DYNAMIC LOW-PASS FILTER FOR ACCELEROMETER & GYROSCOPE
    float alphaAcc = 1.0f;
    float alphaGyro = 1.0f;

    if (inFlight) {
        switch (vibFilterLevel) {
            case 0: // OFF
                alphaAcc = 1.0f;  alphaGyro = 1.0f;  break;
            case 1: // LOW (~8 Hz cutoff)
                alphaAcc = 0.35f; alphaGyro = 0.45f; break;
            case 2: // MED (~4 Hz cutoff - recommended flight default)
                alphaAcc = 0.20f; alphaGyro = 0.25f; break;
            case 3: // HIGH (~2 Hz cutoff)
                alphaAcc = 0.10f; alphaGyro = 0.14f; break;
            case 4: // ULTRA (~1 Hz cutoff)
                alphaAcc = 0.05f; alphaGyro = 0.08f; break;
            default:
                alphaAcc = 0.20f; alphaGyro = 0.25f; break;
        }
    } else {
        // Ground / Taxi: responsive filter (~12 Hz cutoff) to reject idle engine rumble while staying agile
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
        lpfNorm += (rawNorm - lpfNorm) * 0.08f; // Low-pass filter the sustained G-load
    }

    float ax = lpfAx;
    float ay = lpfAy;
    float az = lpfAz;

    const float dps2rad = 0.0174533f;
    float gx = lpfGx * dps2rad;
    float gy = lpfGy * dps2rad;
    float gz = lpfGz * dps2rad;

    // 5. GPS DYNAMIC ACCELERATION COMPENSATION (CENTRIPETAL & LONGITUDINAL)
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
        float speedMS = data.speed * 0.514444f; // knots to m/s

        if (prevTrackTime == 0) {
            prevTrack = data.track;
            prevTrackTime = nowMs;
        } else if (nowMs - prevTrackTime >= 200) {
            float dtTrack = (nowMs - prevTrackTime) / 1000.0f;
            float dTrack = data.track - prevTrack;
            while (dTrack > 180.0f) dTrack -= 360.0f;
            while (dTrack < -180.0f) dTrack += 360.0f;
            float trackTurnRate = dTrack / dtTrack;
            prevTrack = data.track;
            prevTrackTime = nowMs;

            if (abs(trackTurnRate) < 0.6f && data.speed > 5.0f) {
                dynamicGyroBiasZ += (lpfGz - dynamicGyroBiasZ) * 0.05f;
            }
        }

        float netYawRate = lpfGz - dynamicGyroBiasZ;
        float absRate = abs(netYawRate);
        float effectiveRateDPS = 0.0f;
        if (absRate > 1.2f) {
            effectiveRateDPS = absRate - 1.2f;
            if (netYawRate < 0.0f) effectiveRateDPS = -effectiveRateDPS;
        }

        float effectiveGz = effectiveRateDPS * dps2rad;
        float raw_g = (speedMS * effectiveGz) / 9.80665f;

        float alphaG = 15.0f / (data.speed + 18.0f);
        alphaG = constrain(alphaG, 0.03f, 0.50f);
        filtered_g = (filtered_g * (1.0f - alphaG)) + (raw_g * alphaG);
        centripetal_g = constrain(filtered_g, -0.6f, 0.6f);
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

    // 6. NORMALIZE MEASURED ACCEL & CALCULATE G-FORCE (VIBRATION-TOLERANT)
    float norm = sqrt(ax * ax + ay * ay + az * az);
    
    // G-Guard: use low-pass filtered sustained norm deviation
    float g_deviation = abs(lpfNorm - 1.0f);
    g_deviation = constrain(g_deviation, 0.0f, 1.0f);
    data.normA = g_deviation;

    float Kp_base = MAHONY_KP;
    // When stationary, ensure healthy Kp for quick leveling and stability
    if (isStationary && Kp_base < 0.25f) {
        Kp_base = 0.35f;
    }

    float Kp_effective = Kp_base;
    if (g_deviation > 0.06f) {
        float throttle = 1.0f - (g_deviation - 0.06f) * 2.0f;
        if (throttle < 0.0f) throttle = 0.0f;
        Kp_effective = Kp_base * (throttle * throttle);
    }

    // 7. INITIAL ALIGNMENT
    if (!initialized) {
        if (norm > 0.1f) {
            vx = ax / norm; vy = ay / norm; vz = az / norm;
            initialized = true;
        }
        return;
    }

    // 8. NORMALIZE ACCEL VECTOR
    if (norm > 0.1f) { ax /= norm; ay /= norm; az /= norm; }

    // 9. ERROR CROSS PRODUCT
    float ex = (ay * vz - az * vy);
    float ey = (az * vx - ax * vz);
    float ez = (ax * vy - ay * vx);

    // 10. INTEGRAL FEEDBACK
    float Ki_effective = MAHONY_KI;
    if (Kp_effective < Kp_base) Ki_effective = 0.0f;

    eIntX += ex * Ki_effective * dt;
    eIntY += ey * Ki_effective * dt;
    eIntZ += ez * Ki_effective * dt;

    eIntX = constrain(eIntX, -0.1f, 0.1f);
    eIntY = constrain(eIntY, -0.1f, 0.1f);
    eIntZ = constrain(eIntZ, -0.1f, 0.1f);

    // 11. APPLY FEEDBACK
    gx += (ex * Kp_effective) + eIntX;
    gy += (ey * Kp_effective) + eIntY;
    gz += (ez * Kp_effective) + eIntZ;

    // 12. VECTOR ROTATION (Runge-Kutta 1st order)
    float oldVx = vx, oldVy = vy, oldVz = vz;
    vx += (oldVy * gz - oldVz * gy) * dt;
    vy += (oldVz * gx - oldVx * gz) * dt;
    vz += (oldVx * gy - oldVy * gx) * dt;

    float vNorm = sqrt(vx * vx + vy * vy + vz * vz);
    if (vNorm > 0.0001f) {
        vx /= vNorm; vy /= vNorm; vz /= vNorm;
    }
    vx = constrain(vx, -0.9999f, 0.9999f);

    // 13. OUTPUT ATTITUDE
    float rawPitch = -asin(vx) * 57.29578f;
    float rawRoll  = atan2(vy, vz) * 57.29578f;

    // In flight with strong filter: apply gentle angle smoothing to eliminate micro-vibration jitter
    if (inFlight && vibFilterLevel >= 2) {
        float angleAlpha = (vibFilterLevel >= 3) ? 0.35f : 0.55f;
        data.pitch = (data.pitch * (1.0f - angleAlpha)) + (rawPitch * angleAlpha);
        data.roll  = (data.roll  * (1.0f - angleAlpha)) + (rawRoll  * angleAlpha);
    } else {
        data.pitch = rawPitch;
        data.roll  = rawRoll;
    }

    // 14. SLIP INDICATOR DAMPING
    float slipDamp = inFlight ? (vibFilterLevel >= 2 ? 0.03f : 0.06f) : 0.10f;
    data.slip = (-lpfAy * slipDamp) + (data.slip * (1.0f - slipDamp));

    calculateGeometricHeading(data, magOffset);
}

void updateAHRSstd(FlightData &data, const SensorState &hw, float magOffset, float alpha)
{
    static uint32_t prevIMUTime = 0;
    uint32_t nowMs = millis();
    if (prevIMUTime == 0) {
        prevIMUTime = nowMs;
        return;
    }

    float dt = (nowMs - prevIMUTime) / 1000.0f;
    prevIMUTime = nowMs;
    if (dt <= 0.0f || dt > 0.1f) dt = 0.01f;

    float rawAx = hw.accX - accBiasX; 
    float rawAy = hw.accY - accBiasY; 
    float rawAz = hw.accZ - accBiasZ;

    float rawGx = hw.gyroX - zuptBiasX;
    float rawGy = hw.gyroY - zuptBiasY;

    // Check flight speed condition
    float currentSpd = (data.gpsValid || data.simEnabled) ? data.speed : 0.0f;
    int speedThreshold = vibSpeedValues[constrain(vibSpeedIdx, 0, 4)];
    bool inFlight = (currentSpd >= (float)speedThreshold);

    float alphaFilt = inFlight ? ((vibFilterLevel >= 3) ? 0.15f : 0.25f) : 0.50f;
    lpfAx += (rawAx - lpfAx) * alphaFilt;
    lpfAy += (rawAy - lpfAy) * alphaFilt;
    lpfAz += (rawAz - lpfAz) * alphaFilt;
    lpfGx += (rawGx - lpfGx) * alphaFilt;
    lpfGy += (rawGy - lpfGy) * alphaFilt;

    float ax = lpfAx;
    float ay = lpfAy;
    float az = lpfAz;

    float pitchRateDPS = lpfGy;
    float rollRateDPS  = lpfGx;

    // 1. Calculate Accel Angles (Source of Truth)
    float norm = sqrt(ax * ax + ay * ay + az * az);
    float accP = data.pitch;
    float accR = data.roll;
    if (norm > 0.1f) {
        accP = atan2(-ax, sqrt(ay * ay + az * az)) * 57.29578f;
        accR = atan2(ay, az) * 57.29578f;
    }

    // Dynamic G-Guard: adjust alpha if under acceleration/braking
    float g_dev = abs(norm - 1.0f);
    float effectiveAlpha = inFlight ? max(alpha, 0.97f) : alpha;
    if (g_dev > 0.05f) {
        float blend = 1.0f - (g_dev - 0.05f) * 2.0f;
        if (blend < 0.0f) blend = 0.0f;
        effectiveAlpha = 1.0f - (1.0f - effectiveAlpha) * blend;
    }

    // 2. Integration
    float predPitch = data.pitch + (pitchRateDPS * dt);
    float predRoll  = data.roll  - (rollRateDPS  * dt);

    // 3. Roll/Pitch Fusion
    float rad2deg = 57.29578f;
    float deg2rad = 0.0174533f;

    float pitchSin = effectiveAlpha * sin(predPitch * deg2rad) + (1.0f - effectiveAlpha) * sin(accP * deg2rad);
    float pitchCos = effectiveAlpha * cos(predPitch * deg2rad) + (1.0f - effectiveAlpha) * cos(accP * deg2rad);
    data.pitch = atan2(pitchSin, pitchCos) * rad2deg;

    float rollSin = effectiveAlpha * sin(predRoll * deg2rad) + (1.0f - effectiveAlpha) * sin(accR * deg2rad);
    float rollCos = effectiveAlpha * cos(predRoll * deg2rad) + (1.0f - effectiveAlpha) * cos(accR * deg2rad);
    data.roll = atan2(rollSin, rollCos) * rad2deg;

    // 4. Slip Calculation
    float slipAlpha = inFlight ? 0.03f : 0.10f;
    data.slip = (-lpfAy * slipAlpha) + (data.slip * (1.0f - slipAlpha));

    calculateGeometricHeading(data, magOffset);
}

void updateAHRSstdCartesian(FlightData &data, float magOffset, float alpha)
{
    // 1. Delta Time Calculation (Using the hardware timestamp)
    static uint32_t prevIMUTime = 0;

    // Safety for first run
    if (prevIMUTime == 0)
    {
        prevIMUTime = currentHardware.lastIMUUpdate;
        return;
    }

    // dt is based on the interval between the actual sensor reads
    float dt = (currentHardware.lastIMUUpdate - prevIMUTime) / 1000.0f;
    prevIMUTime = currentHardware.lastIMUUpdate;

    if (dt <= 0)
        return;

    // 2. Accelerometer (Using currentHardware)
    // Angles from Accel (Inverted AX to match forward perpendicular mounting)
    float accP = atan2(-currentHardware.accX, sqrt(currentHardware.accY * currentHardware.accY + currentHardware.accZ * currentHardware.accZ)) * 57.29578f - pitchOffset;
    float accR = atan2(currentHardware.accY, currentHardware.accZ) * 57.29578f - rollOffset;

    // 3. Gyroscope (Using currentHardware)
    // Subtract biases
    float pitchRate = currentHardware.gyroY;
    float rollRate = currentHardware.gyroX;

    // Applying your current logic: rates are suppressed for now
    if (abs(pitchRate) < 5)
        pitchRate = 0;
    if (abs(rollRate) < 5)
        rollRate = 0;

    // pitchRate = 0;
    // rollRate = 0;

    // 4. THE FUSION (Complimentary Filter)
    data.pitch = alpha * (data.pitch + pitchRate * dt) + (1.0f - alpha) * accP;
    data.roll = alpha * (data.roll - rollRate * dt) + (1.0f - alpha) * accR;

    // 5. Slip (Lateral Force)
    float rawAY = currentHardware.accY;
    if (rawAY > 0.8f)
        rawAY = 0.8f;
    if (rawAY < -0.8f)
        rawAY = -0.8f;
    float correctedAy = -rawAY;
    data.slip = (correctedAy * 0.1f) + (data.slip * 0.9f);

    calculateGeometricHeading(data, magOffset);
   
}

// --- CALIBRATION LOGIC ---

void updateAccelOffsets(float p, float r)
{
    float ax, ay, az;
    getRawAccel(ax, ay, az);

    // We capture raw values here because p and r passed in are already compensated
    // We want the raw "error" to store as the new offset
    float rawP = atan2(-ax, sqrt(ay * ay + az * az)) * 57.29578f;
    float rawR = atan2(ay, az) * 57.29578f;

    pitchOffset = rawP;
    rollOffset = rawR;
    slipOffset = ay; // Capture lateral G as zero

    saveAccelOffsets(pitchOffset, rollOffset, slipOffset);
    Serial.printf("Saved Level: P:%.2f R:%.2f S:%.3f\n", pitchOffset, rollOffset, slipOffset);
}

void setMagOffsets1(float ox, float oy, float oz, float sx, float sy, float sz)
{
    magOffX = ox;
    magOffY = oy;
    magOffZ = oz;
    magScaleX = sx;
    magScaleY = sy;
    magScaleZ = sz;
    saveAdvancedMagCal(ox, oy, oz, sx, sy, sz);
}

// --- TOUCH LOGIC ---

bool getCapTouch(uint16_t *x, uint16_t *y)
{
    I2CLock lock;
    if (!lock.isLocked()) return false;

    Wire.beginTransmission(TOUCH_I2C_ADD);
    Wire.write(0x02);
    if (Wire.endTransmission() != 0)
        return false;
    Wire.requestFrom((uint8_t)TOUCH_I2C_ADD, (uint8_t)5);
    if (Wire.available() < 5)
        return false;
    uint8_t tp = Wire.read();
    uint8_t xH = Wire.read() & 0x0F;
    uint8_t xL = Wire.read();
    uint8_t yH = Wire.read() & 0x0F;
    uint8_t yL = Wire.read();

    static uint32_t touchStartTime = 0;
    uint32_t now = millis();

    if (tp != 1)
    {
        touchStartTime = 0;
        return false;
    }
    uint16_t rx = (xH << 8) | xL;
    uint16_t ry = (yH << 8) | yL;
    if (rx < 8 || rx > 232 || ry < 8 || ry > 232)
    {
        touchStartTime = 0;
        return false;
    }

    // Debounce USB electrical capacitive noise: require touch to persist > 25ms
    if (touchStartTime == 0) {
        touchStartTime = now;
        return false;
    }

    if (now - touchStartTime < 25) {
        return false;
    }

    *x = rx;
    *y = ry;
    return true;
}

// Dummy/Utility functions
void debugRawGPS()
{
    if (ss.available())
    {
        while (ss.available())
            Serial.print((char)ss.read());
    }
}
void getRawMag(float &x, float &y, float &z); // Already implemented above
void getCompensatedAngles(float &p, float &r)
{
    float ax, ay, az;
    getRawAccel(ax, ay, az);
    p = (atan2(-ax, sqrt(ay * ay + az * az)) * 57.29578f) - pitchOffset;
    r = (atan2(ay, az) * 57.29578f) - rollOffset;
}

void calibrateGyro()
{
    float sumX = 0, sumY = 0, sumZ = 0;
    const int samples = 100;

    Serial.println("Calibrating Gyro... Keep device STILL");

    for (int i = 0; i < samples; i++)
    {
        float gx, gy, gz;
        getRawGyro(gx, gy, gz, false);
        sumX += gx;
        sumY += gy;
        sumZ += gz;
        delay(20); // Small delay between samples
    }

    gyroBiasX = sumX / samples;
    gyroBiasY = sumY / samples;
    gyroBiasZ = sumZ / samples;

    // Reset online ZUPT bias state
    zuptBiasX = 0.0f;
    zuptBiasY = 0.0f;
    zuptBiasZ = 0.0f;

    // Save to NVS so we don't have to do this every flight
    saveGyroBias(gyroBiasX, gyroBiasY, gyroBiasZ);

    Serial.printf("Gyro Bias Saved: X:%.3f Y:%.3f Z:%.3f\n", gyroBiasX, gyroBiasY, gyroBiasZ);
}

static float lastMag = 1.0f;
bool isMovingOLD()
{
    float ax, ay, az;
    getRawAccel(ax, ay, az);

    // Total G-force magnitude
    float currentMag = sqrt(ax * ax + ay * ay + az * az);
    float delta = abs(currentMag - lastMag);
    lastMag = currentMag;

    uint16_t tx, ty;
    bool touched = getCapTouch(&tx, &ty);

    // Movement threshold (0.05G) or screen touch
    return (delta > 0.05f || touched);
}

bool isMoving()
{
    // If GPS is valid, ground speed is definitive proof of movement
    FlightData att = getFlightAttitude();
    if (att.gpsValid)
    {
        return (att.speed > 2.0f);
    }

    // Otherwise, check sustained variance in acceleration magnitude
    SensorState hw = getSensorState();
    float currentMag = sqrt(hw.accX * hw.accX +
                            hw.accY * hw.accY +
                            hw.accZ * hw.accZ);

    static float filteredMag = 1.0f;
    static float magVariance = 0.0f;

    float delta = abs(currentMag - filteredMag);
    filteredMag += (currentMag - filteredMag) * 0.1f;
    magVariance += (delta - magVariance) * 0.05f;

    // Moving requires sustained variance above noise floor (0.06G)
    return (magVariance > 0.06f);
}

void runMagCalibrationCycle()
{
    Serial.println("MAG CALIBRATION: Rotate device in all directions (Figure 8)...");

    int16_t xmin = 32767, xmax = -32768;
    int16_t ymin = 32767, ymax = -32768;
    int16_t zmin = 32767, zmax = -32768;

    unsigned long startTime = millis();
    while (millis() - startTime < 30000)
    { // 30 seconds
        float rx, ry, rz;
        getRawMag(rx, ry, rz);

        if (rx < xmin)
            xmin = rx;
        if (rx > xmax)
            xmax = rx;
        if (ry < ymin)
            ymin = ry;
        if (ry > ymax)
            ymax = ry;
        if (rz < zmin)
            zmin = rz;
        if (rz > zmax)
            zmax = rz;

        // Provide UI feedback if possible
        // drawProgress((millis() - startTime) / 300);
        delay(20);
    }

    // Calculate Hard-Iron Offsets (Center of the sphere)
    magOffX = (xmax + xmin) / 2.0f;
    magOffY = (ymax + ymin) / 2.0f;
    magOffZ = (zmax + zmin) / 2.0f;

    // Optional: Calculate Scaling (Soft-Iron)
    float avgDeltaX = (xmax - xmin) / 2.0f;
    float avgDeltaY = (ymax - ymin) / 2.0f;
    float avgDeltaZ = (zmax - zmin) / 2.0f;
    float avgDelta = (avgDeltaX + avgDeltaY + avgDeltaZ) / 3.0f;

    magScaleX = avgDelta / avgDeltaX;
    magScaleY = avgDelta / avgDeltaY;
    magScaleZ = avgDelta / avgDeltaZ;

    // Save to NVS
    setMagOffsets(magOffX, magOffY, magOffZ, magScaleX, magScaleY, magScaleZ);
    Serial.printf("Calibrated: Offsets(%.1f, %.1f, %.1f) Scales(%.2f, %.2f, %.2f)\n",
                  magOffX, magOffY, magOffZ, magScaleX, magScaleY, magScaleZ);
}


/*

// ============================================================================
// --- GDL90 SYSTEM INTERFACE & UDP PACKET STREAMING IMPLEMENTATION ---
// ============================================================================

#include <WiFi.h>
#include <WiFiUdp.h>
#include <vector>

static WiFiUDP gdlUdp;
static IPAddress gdlBroadcastIP;
static const int GDL90_PORT = 4000;
static const char* apSSID = "GI275-SmartStream";

// Complete, standard GDL90 CCITT CRC-16 Look-Up Table
static const uint16_t crcTable[256] = {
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

// Computes standard table-driven CCITT CRC-16
uint16_t gdl90CRC(uint8_t* data, size_t length) {
    uint16_t crc = 0x0000;
    for (size_t i = 0; i < length; i++) {
        crc = (crc << 8) ^ crcTable[((crc >> 8) ^ data[i]) & 0xFF];
    }
    return crc;
}

// Implements critical asynchronous GDL90 character framing/byte-stuffing constraints
void writeEscapedFrameByte(uint8_t b, std::vector<uint8_t>& frame) {
    if (b == 0x7E || b == 0x7D) {
        frame.push_back(0x7D);
        frame.push_back(b ^ 0x20);
    } else {
        frame.push_back(b);
    }
}

// Standard framing builder wraps arrays, calculates vectors, packages frames and dispatches via UDP
void sendGDL90Message(uint8_t msgId, uint8_t* payload, size_t payloadLen) {
    std::vector<uint8_t> rawContent;
    rawContent.push_back(msgId);
    for (size_t i = 0; i < payloadLen; i++) {
        rawContent.push_back(payload[i]);
    }

    uint16_t crc = gdl90CRC(rawContent.data(), rawContent.size());
    uint8_t crcLow = crc & 0xFF;
    uint8_t crcHigh = (crc >> 8) & 0xFF;

    std::vector<uint8_t> txBuffer;
    txBuffer.push_back(0x7E); // Initial Frame Flag Identifier
    
    writeEscapedFrameByte(msgId, txBuffer);
    for (size_t i = 0; i < payloadLen; i++) {
        writeEscapedFrameByte(payload[i], txBuffer);
    }
    writeEscapedFrameByte(crcLow, txBuffer);
    writeEscapedFrameByte(crcHigh, txBuffer);
    
    txBuffer.push_back(0x7E); // Terminal Frame Flag Identifier

    gdlUdp.beginPacket(gdlBroadcastIP, GDL90_PORT);
    gdlUdp.write(txBuffer.data(), txBuffer.size());
    gdlUdp.endPacket();
}

void initGDL90WiFi() {
    // Configure the ESP32-S3 to use the exact IP subnet expected by Garmin hardware
    IPAddress local_IP(192, 168, 10, 1);
    IPAddress gateway(192, 168, 10, 1);
    IPAddress subnet(255, 255, 255, 0);
    
    WiFi.softAPConfig(local_IP, gateway, subnet);
    WiFi.softAP(apSSID);
    
    // Hardcode the broadcast vector to match the new subnet target
    gdlBroadcastIP = IPAddress(192, 168, 10, 255); 
    
    gdlUdp.begin(GDL90_PORT);
    Serial.println("GDL90 Data Engine: Spoofing Garmin GDL Gateway at 192.168.10.1");
}

// Packs structural variables into standardized 3-byte binary GDL90 scale blocks
void packLongGeoCoordinate(long val, uint8_t* dest) {
    dest[0] = (val >> 16) & 0xFF;
    dest[1] = (val >> 8) & 0xFF;
    dest[2] = val & 0xFF;
}


// Keep a rolling counter tracking your heartbeat packets (Required by Garmin Android)
static uint8_t gdl90Count = 0;

// Re-engineered to strictly enforce Big-Endian packing for multi-byte values
void emitGDL90Ownship(FlightData &data) {
    uint8_t payload[27];
    
    payload[0] = 0x00; // Ownship Alert Status
    payload[1] = 0xF0; payload[2] = 0x00; payload[3] = 0x01; // ICAO Address Base

    // Scale coordinates: (Degrees * 2^23) / 180
    long latScaled = (long)(data.lat * (8388608.0f / 180.0f));
    long lonScaled = (long)(data.lon * (8388608.0f / 180.0f));
    
    // STRICT BIG-ENDIAN PACKING (MSB First)
    payload[4] = (latScaled >> 16) & 0xFF;
    payload[5] = (latScaled >> 8) & 0xFF;
    payload[6] = latScaled & 0xFF;

    payload[7] = (lonScaled >> 16) & 0xFF;
    payload[8] = (lonScaled >> 8) & 0xFF;
    payload[9] = lonScaled & 0xFF;

    // Altitude packing: 25ft increments from -1000 base
    int altVal = 0xFFF; 
    if (data.gpsValid) {
        altVal = (int)((data.alt + 1000.0f) / 25.0f);
        if (altVal < 0) altVal = 0;
        if (altVal > 0xFFE) altVal = 0xFFE;
    }
    // Split 12 bits into Big-Endian format
    payload[10] = (altVal >> 4) & 0xFF;
    payload[11] = ((altVal & 0x0F) << 4) | 0x01; // Set Position Valid bit

    // Ground Speed (12 bits) & Vertical Speed (12 bits)
    int speedVal = data.gpsValid ? (int)data.speed : 0;
    if (speedVal > 0xFFE) speedVal = 0xFFE;
    int vsiVal = 0; // Omit vertical speed calculations for now

    payload[12] = (speedVal >> 4) & 0xFF;
    payload[13] = ((speedVal & 0x0F) << 4) | ((vsiVal >> 8) & 0x0F);
    payload[14] = vsiVal & 0xFF;

    // Track heading calculation: Mapped 0-255 scaling
    uint8_t trackByte = (uint8_t)(data.track * (256.0f / 360.0f));
    payload[15] = trackByte;

    payload[16] = 0x01; // Aircraft Category: Light General Aviation
    memset(&payload[17], 0x20, 8); // Clear Call Sign space (ASCII Spaces)
    payload[25] = 0x20;
    payload[26] = 0x00; 

    sendGDL90Message(0x0A, payload, sizeof(payload));
}

void emitGDL90AHRS(FlightData &data) {
    uint8_t payload[12];
    
    // Garmin-specific sub-IDs: 0x01 flags an active attitude metrics block
    payload[0] = 0x01; 

    // Convert floats into scaled integers (tenths of a degree)
    int16_t r = (int16_t)(data.roll * 10.0f);
    int16_t p = (int16_t)(data.pitch * 10.0f);
    uint16_t h = (uint16_t)(data.heading * 10.0f);
    h |= 0x8000; // Bit 15 Set high = Force target application to register Magnetic Heading

    // STRICT BIG-ENDIAN PACKING (MSB First)
    payload[1] = (r >> 8) & 0xFF;   payload[2] = r & 0xFF;
    payload[3] = (p >> 8) & 0xFF;   payload[4] = p & 0xFF;
    payload[5] = (h >> 8) & 0xFF;   payload[6] = h & 0xFF;
    
    // Mark remaining parameters (Indicated Airspeed data channels) as empty/invalid
    memset(&payload[7], 0xFF, 5); 

    sendGDL90Message(0x65, payload, sizeof(payload));
}

void emitGDL90Heartbeat(FlightData &data) {
    uint8_t payload[6];
    
    // 0x81 configures basic tracking and GPS synchronization checks
    payload[0] = data.gpsValid ? 0x81 : 0x80; 
    
    // 0x03 lets Garmin Pilot treat this device as a functional GDL-series accessory
    payload[1] = 0x03; 
    
    // Inject the real-time sequential message byte counter
    payload[2] = gdl90Count++; 
    
    payload[3] = 0x00; 
    payload[4] = 0x00; 
    payload[5] = 0x00;

    sendGDL90Message(0x00, payload, sizeof(payload));
}


// Background Task Execution context isolated safely from display core rendering pipelines
void gdl90CoreWorker(void* pvParameters) {
    FlightData* data = (FlightData*)pvParameters;
    uint32_t heartbeatTimer = 0;

    for (;;) {
        uint32_t now = millis();

        // Broadcast System Heartbeat frame exactly once per second (1 Hz)
        if (now - heartbeatTimer >= 1000) {
            emitGDL90Heartbeat(*data);
            heartbeatTimer = now;
        }

        // Broadcast Positional telemetry and AHRS spatial vector maps at 10 Hz (100ms intervals)
        emitGDL90Ownship(*data);
        emitGDL90AHRS(*data);

        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

void startGDL90Task(FlightData &data) {
    initGDL90WiFi();
    
    xTaskCreatePinnedToCore(
        gdl90CoreWorker,   // Task callback function pointer
        "GDL90_Network",   // Descriptive system track label
        6144,              // Task stack resource allocations
        &data,             // Structural configuration memory address parameter
        2,                 // Higher scheduling priority to minimize frame-drop jitter
        NULL,              // Task handle tracking references
        0                  // Pin task execution entirely to Core 0 (away from display logic)
    );
}
    */

    // ============================================================================
// --- CONNEXT / GDL50 BLUETOOTH AVIONICS ENGINE SIMULATION ---
// ============================================================================
// ============================================================================
// --- OPTIMIZED NIMBLE AVIONICS CONNEXT ENGINE FOR ESP32-S3 ---
// ============================================================================
// ============================================================================
// --- COMPREHENSIVE NIMBLE CONNEXT / GDL50 AVIONICS GATEWAY SIMULATION ---
// ============================================================================

#include <NimBLEDevice.h>
#include <vector>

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

// Official Garmin Bluetooth Connext Aviation Profile Specs
#define SERVICE_UUID           "0000FFF0-0000-1000-8000-00805F9B34FB"
#define CHARACTERISTIC_UUID_TX "0000FFF1-0000-1000-8000-00805F9B34FB" // Avionics Out (Notify)
#define CHARACTERISTIC_UUID_RX "0000FFF2-0000-1000-8000-00805F9B34FB" // Avionics In (Write)
#define CHARACTERISTIC_UUID_CT "0000FFF3-0000-1000-8000-00805F9B34FB" // Control

static NimBLECharacteristic* pTxCharacteristic = nullptr;
static bool bleClientConnected = false;
static bool handshakeVerified = false;
static uint32_t bleHeartbeatTime = 0;
static uint32_t bleDataTime = 0;
static uint8_t bleFrameCount = 0;

uint16_t computeBLEConnextCRC(uint8_t* data, size_t length) {
    uint16_t crc = 0x0000;
    for (size_t i = 0; i < length; i++) {
        crc = (crc << 8) ^ bleCrcTable[((crc >> 8) ^ data[i]) & 0xFF];
    }
    return crc;
}

void writeBLEEscapedByte(uint8_t b, std::vector<uint8_t>& frame) {
    if (b == 0x7E || b == 0x7D) {
        frame.push_back(0x7D);
        frame.push_back(b ^ 0x20);
    } else {
        frame.push_back(b);
    }
}

void sendBLEConnextFrame(uint8_t msgId, uint8_t* payload, size_t payloadLen) {
    if (!bleClientConnected || pTxCharacteristic == nullptr) return;

    std::vector<uint8_t> rawPacket;
    rawPacket.push_back(msgId);
    for (size_t i = 0; i < payloadLen; i++) {
        rawPacket.push_back(payload[i]);
    }

    uint16_t crc = computeBLEConnextCRC(rawPacket.data(), rawPacket.size());
    uint8_t crcLow = crc & 0xFF;
    uint8_t crcHigh = (crc >> 8) & 0xFF;

    std::vector<uint8_t> txBuffer;
    txBuffer.push_back(0x7E); 
    
    writeBLEEscapedByte(msgId, txBuffer);
    for (size_t i = 0; i < payloadLen; i++) {
        writeBLEEscapedByte(payload[i], txBuffer);
    }
    writeBLEEscapedByte(crcLow, txBuffer);
    writeBLEEscapedByte(crcHigh, txBuffer);
    txBuffer.push_back(0x7E); 

    pTxCharacteristic->setValue(txBuffer.data(), txBuffer.size());
    pTxCharacteristic->notify();
}

// Emulates a full Garmin Connext Response when Garmin Pilot inquiries features
void sendAviationDeviceInfo() {
    // Message ID 0x04: Garmin Hardware Serialization Matrix info
    uint8_t infoPayload[35];
    infoPayload[0] = 0x01; // Version
    infoPayload[1] = 0x03; // GDL Hardware Series Identifier
    
    // Serial Number string allocation ("ESP32S3-G1000")
    const char* serialStr = "ESP32S3CONNEXT";
    memcpy(&infoPayload[2], serialStr, 14);
    
    // Friendly product name allocation ("GDL50")
    memset(&infoPayload[16], 0, 10);
    strncpy((char*)&infoPayload[16], "GDL50", 10);
    
    infoPayload[26] = 0x01; // Major SW Version
    infoPayload[27] = 0x00; // Minor SW Version
    memset(&infoPayload[28], 0x00, 7); // Pad remaining metadata fields
    
    sendBLEConnextFrame(0x04, infoPayload, sizeof(infoPayload));
    Serial.println("Connext Handshake: Dispatched Aviation Device Specs (Msg 0x04)");
}

// Handles input events coming from Garmin Pilot
class AvionicsRxCallbacks : public NimBLECharacteristicCallbacks {
    void onWrite(NimBLECharacteristic* pCharacteristic) override {
        std::string rxValue = pCharacteristic->getValue();
        if (rxValue.length() > 0) {
            // Log incoming handshakes for bench trace validation
            Serial.printf("Garmin App Activity: Captured %d bytes on Rx channel\n", rxValue.length());
            
            // Unconditionally authorize the session and clear the connection lock
            if (!handshakeVerified) {
                handshakeVerified = true;
                Serial.println("Connext Handshake: Received application request. Confirming session initialization.");
                sendAviationDeviceInfo();
            }
        }
    }
};

class AvionicsServerCallbacks : public NimBLEServerCallbacks {
    void onConnect(NimBLEServer* pServer) override { 
        bleClientConnected = true; 
        handshakeVerified = false; // Reset handshake tracking for fresh session
        Serial.println("Tablet Hardware Level BLE Connected.");
    }
    void onDisconnect(NimBLEServer* pServer) override { 
        bleClientConnected = false;
        handshakeVerified = false;
        Serial.println("Tablet BLE Disconnected. Re-arming discovery advertisement loops...");
        NimBLEDevice::startAdvertising(); 
    }
};

void initBLEConnext() {
    // 1. Initialize the device name exactly
    NimBLEDevice::init("GDL50-GI275");
    NimBLEDevice::setOwnAddrType(BLE_OWN_ADDR_PUBLIC);
    NimBLEDevice::setMTU(185); 
    
    NimBLEServer* pServer = NimBLEDevice::createServer();
    pServer->setCallbacks(new AvionicsServerCallbacks());

    // 2. Build the Aviation GATT Profile Matrix using exact 16-bit types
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
    
    // 3. Re-architect split-packet Garmin Advertising Layout
    NimBLEAdvertising* pAdvertising = NimBLEDevice::getAdvertising();
    
    // Define the primary advertisement payload (Max 31 bytes total)
    NimBLEAdvertisementData advData;
    advData.setFlags(BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP);
    advData.setAppearance(0x0540); // Multi-sensor/Generic Computer
    
    // FIX: Pass the native 16-bit Short UUID directly to the standard builder.
    // NimBLE handles the byte ordering perfectly behind the scenes without breaking packet specs.
    advData.setCompleteServices16({NimBLEUUID((uint16_t)0xFFF0)});
    pAdvertising->setAdvertisementData(advData);
    
    // Define the Scan Response payload to hold the Garmin Manufacturer Data
    NimBLEAdvertisementData scanResponseData;
    scanResponseData.setName("GDL50-GI275");
    
    // Garmin's official Manufacturing Data Tag (Company ID: 0x0083)
    uint8_t mfgData[] = { 0x83, 0x00, 0x50 }; 
    scanResponseData.setManufacturerData(std::string((char*)mfgData, sizeof(mfgData)));
    pAdvertising->setScanResponseData(scanResponseData);
    
    // Force transmission timing constraints
    pAdvertising->setMinPreferred(0x06);  
    pAdvertising->setMaxPreferred(0x12);
    pAdvertising->setScanResponse(true);
    
    NimBLEDevice::startAdvertising();
    Serial.println("Aviation Handshake Engine Active. Clean native structures deployed.");
}


void processBLEStream(FlightData &data) {
    if (!bleClientConnected || !handshakeVerified) return;
    uint32_t now = millis();

    // 1 Hz Base System Heartbeat
    if (now - bleHeartbeatTime >= 1000) {
        uint8_t hb[6] = { (uint8_t)(data.gpsValid ? 0x81 : 0x80), 0x03, bleFrameCount++, 0x00, 0x00, 0x00 };
        sendBLEConnextFrame(0x00, hb, sizeof(hb));
        bleHeartbeatTime = now;
    }

    // 10 Hz Data Burst (Positioning Matrix & AHRS attitude profiles)
    if (now - bleDataTime >= 100) {
        bleDataTime = now;

        // Position Frame
        uint8_t pos[27];
        pos[0] = 0x00; pos[1] = 0xF0; pos[2] = 0x00; pos[3] = 0x02;
        long latS = (long)(data.lat * (8388608.0f / 180.0f));
        long lonS = (long)(data.lon * (8388608.0f / 180.0f));
        pos[4] = (latS >> 16) & 0xFF;  pos[5] = (latS >> 8) & 0xFF;  pos[6] = latS & 0xFF;
        pos[7] = (lonS >> 16) & 0xFF;  pos[8] = (lonS >> 8) & 0xFF;  pos[9] = lonS & 0xFF;

        int altV = 0xFFF;
        if (data.gpsValid) {
            altV = (int)((data.alt + 1000.0f) / 25.0f);
            if (altV < 0) altV = 0; if (altV > 0xFFE) altV = 0xFFE;
        }
        pos[10] = (altV >> 4) & 0xFF;  pos[11] = ((altV & 0x0F) << 4) | 0x01;
        int spdV = data.gpsValid ? (int)data.speed : 0;
        pos[12] = (spdV >> 4) & 0xFF;  pos[13] = ((spdV & 0x0F) << 4); pos[14] = 0x00;
        pos[15] = (uint8_t)(data.track * (256.0f / 360.0f));
        pos[16] = 0x01;
        memset(&pos[17], 0x20, 8); pos[25] = 0x20; pos[26] = 0x00;
        sendBLEConnextFrame(0x0A, pos, sizeof(pos));

        // Attitude Structural Frame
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

void bleConnextWorker(void* pvParameters) {
    FlightData* data = (FlightData*)pvParameters;
    for (;;) {
        processBLEStream(*data);
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

void startBLEConnextTask(FlightData &data) {
    initBLEConnext();
    xTaskCreatePinnedToCore(bleConnextWorker, "BLE_Connext_Task", 4096, &data, 2, NULL, 0);
}
