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

// Global GPS objects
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
    float pitch;
    float roll;
    float slip;
    float heading;
    float alt;
    float speed;
    float track;
    // Initializing to baseline location within map bounds (32.0N, 35.0E)
    float lat = 32.000000f;
    float lon = 35.000000f;
    bool gpsValid = false;
    float lastAlt;
    unsigned long lastVsiMs;
    float filteredVSI;
    float mapX = 1512.0f;
    float mapY = 2937.0f;
    bool simEnabled;
    bool GPSdebug;
    unsigned long lastBreadcrumbMs = 0;
    float vbat;
    float northCorrection;
    int simProfile;
    float normA;
    bool displayAHRSsetup;
    float centripetal_gf;
    int sats;
};

struct SensorState
{
    // Raw Data
    float accX, accY, accZ;
    float gyroX, gyroY, gyroZ;
    float magX, magY, magZ;

    // Touch
    uint16_t touchX, touchY;
    bool touched;

    // Timestamps for DT calculation
    uint32_t lastIMUUpdate;
    uint32_t lastTouchUpdate;
    uint32_t lastGPSUpdate;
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
#define HP_ADDR 0x2C
#define QMC_ADDR 0x0D
#define HMC_ADDR 0x1E

// --- Thread-Safe State Accessors ---
void initStateMutex();
void setFlightAttitude(const FlightData &data);
FlightData getFlightAttitude();
void setSensorState(const SensorState &state);
SensorState getSensorState();

void syncClockWithGPS();
void debugRawGPS();
void initGPS();
void updateGPS(FlightData &data);
void updateGroundTrack(FlightData &data);

void initSensors();
void updateAHRS(FlightData &data, float magOffset, float filter);
bool getCapTouch(uint16_t *x, uint16_t *y);
void getRawMag(float &x, float &y, float &z);
void getRawAccel(float &x, float &y, float &z);
void getRawAccelAngles(float &p, float &r);
void getCompensatedAngles(float &p, float &r);
void setMagOffsets(float ox, float oy, float oz, float sx, float sy, float sz);
bool isMoving();
void updateAccelOffsets(float p, float r);
void getRawGyro(float &gx, float &gy, float &gz, bool calibrate = false);
void calibrateGyro();
void updateAHRSstd(FlightData &data, const SensorState &hw, float magOffset, float alpha = 0.98f);
void updateAHRSMahony(FlightData &data, const SensorState &hw, float magOffset);
void updateAHRSMahony_ADA(FlightData &data, const SensorState &hw, float magOffset);
void resetAHRS();
void updateVSI(FlightData &data);

void writeReg(uint8_t deviceAddr, uint8_t reg, uint8_t value);
int16_t readMag16(uint8_t reg);

extern int mgx, mgy, mgz;
extern float MAHONY_KP;
extern float MAHONY_KI;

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