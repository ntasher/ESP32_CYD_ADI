#ifndef SENSORS_H
#define SENSORS_H

#include <Arduino.h>
#include <TinyGPS++.h>
#include <HardwareSerial.h>
#include "Hardware.h"
#include <Adafruit_AHRS_Mahony.h>

// Global State Mutex for Inter-Core Thread-Safe Access
extern SemaphoreHandle_t stateMutex;

// Gains (tuned for GA aircraft)
static const float Kp = 1.0f;   // proportional gain
static const float Ki = 0.001f; // integral gain (gyro bias correction)

#define HMC_ADDR 0x1E
#define slipFilter 0.2

// Global GPS object
extern TinyGPSPlus gps;

#define MAX_BREADCRUMBS 500

struct MapTrailData
{
    int16_t trailX[MAX_BREADCRUMBS];
    int16_t trailY[MAX_BREADCRUMBS];
    int trailPtr = 0;
    int trailCount = 0;
};
extern MapTrailData mapTrail;

struct FlightData
{
    float pitch = 0.0f;
    float roll = 0.0f;
    float slip = 0.0f;
    float heading = 0.0f;
    float alt = 0.0f;
    float speed = 0.0f;
    float track = 0.0f;
    // Initializing to baseline location within map bounds (32.0N, 35.0E)
    float lat = 32.000000f;
    float lon = 35.000000f;
    bool gpsValid = false;
    float lastAlt = 0.0f;
    unsigned long lastVsiMs = 0;
    float filteredVSI = 0.0f;
    float mapX = 0.0f;
    float mapY = 0.0f;
    bool simEnabled = false;
    bool GPSdebug = false;
    unsigned long lastBreadcrumbMs = 0;
    float vbat = 4.0f;
    float northCorrection = 0.0f;
    int simProfile = 0;
    float normA = 0.0f;
    bool displayAHRSsetup = false;
    float centripetal_gf = 0.0f;
    int sats = 0;
};

struct SensorState
{
    // Raw Data (body frame: X=Forward, Y=Right/Lateral, Z=Down/Vertical)
    float accX = 0.0f, accY = 0.0f, accZ = 1.0f;
    float gyroX = 0.0f, gyroY = 0.0f, gyroZ = 0.0f;
    float magX = 0.0f, magY = 0.0f, magZ = 0.0f;

    // Touch
    uint16_t touchX = 0, touchY = 0;
    bool touched = false;

    // Timestamps & Health Telemetry
    uint32_t lastIMUUpdate = 0;
    uint32_t lastTouchUpdate = 0;
    uint32_t lastGPSUpdate = 0;
    uint32_t imuErrorCount = 0;
    uint32_t magErrorCount = 0;
    bool imuHealthy = false;
    bool magHealthy = false;
};

extern SensorState currentHardware;
extern FlightData currentAttitude;

enum MagType
{
    MAG_NONE,
    MAG_HMC,
    MAG_QMC,
    MAG_MMC,
    MAG_HP5883
};
extern MagType detectedMag;
extern uint8_t magAddr;

// HP5883 / QMC Clones use these
#define HP_ADDR  0x2C
#define QMC_ADDR 0x0D
#define HMC_ADDR 0x1E

// --- Thread-Safe Non-Clobbering State Accessors ---
void initStateMutex();
void setFlightAttitude(const FlightData &data);
FlightData getFlightAttitude();
void updateAttitudeState(float pitch, float roll, float slip, float heading, float normA, float centripetalGf);
void updateGpsState(float lat, float lon, float alt, float speed, float track, float vsi, bool gpsValid, int sats, bool overrideAttitude = false, float mockPitch = 0.0f, float mockRoll = 0.0f, float mockHeading = 0.0f);
void updateSimFlightState(float speed, float alt, float vsi);
void updateBatteryVoltage(float vbat);
void updateMapOffset(float dx, float dy, bool resetToZero = false, bool decay = false);
void setBaselineCoordsIfNoFix(float lat, float lon);
void setSensorState(const SensorState &state);
SensorState getSensorState();

// --- GPS & VSI ---
void syncClockWithGPS();
void debugRawGPS();
void initGPS();
void updateGPS(FlightData &data);
void updateGroundTrack(FlightData &data);
void updateVSI(FlightData &data);
uint32_t getActiveGpsBaud();
float getLastGpsHdop();

// --- IMU, Magnetometer, Touch & AHRS ---
void initSensors();
bool readImuBurst(float &ax, float &ay, float &az, float &gx, float &gy, float &gz, bool calibrate = true);
bool getCapTouch(uint16_t *x, uint16_t *y);
bool getRawMag(float &x, float &y, float &z);
void getRawAccel(float &x, float &y, float &z);
void getRawAccelAngles(float &p, float &r);
void getCompensatedAngles(float &p, float &r);
void setMagOffsets(float ox, float oy, float oz, float sx, float sy, float sz);
bool sampleLiveRawHeading(float &outRawHeadingDeg);
void setAccelBiases(float bx, float by, float bz);
bool isMoving();
void updateAccelOffsets(float p, float r);
void getRawGyro(float &gx, float &gy, float &gz, bool calibrate = false);
void calibrateGyro();
void updateAHRSstd(FlightData &data, const SensorState &hw, float magOffset, float alpha = 0.98f);
void updateAHRSMahony(FlightData &data, const SensorState &hw, float magOffset);
void updateAHRSMahony_ADA(FlightData &data, const SensorState &hw, float magOffset);
void resetAHRS();

void writeReg(uint8_t deviceAddr, uint8_t reg, uint8_t value);
int16_t readMag16(uint8_t reg);

extern int mgx, mgy, mgz;

// Vibration Filter Parameters
extern int vibFilterLevel; // 0=OFF, 1=LOW, 2=MED, 3=HIGH, 4=ULTRA
extern int vibSpeedIdx;    // 0=20, 1=25, 2=30, 3=35, 4=40 kts
extern const int vibSpeedValues[5];
extern const char* const vibLevelNames[5];
extern bool mockGPS;

float calculateDistanceMiles(float lat1, float lon1, float lat2, float lon2);
void checkAndSaveGPSDistance(float currentLat, float currentLon);
void initGPSPersistence();

void startBLEConnextTask(FlightData &data);

#endif // SENSORS_H
