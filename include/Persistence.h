#ifndef PERSISTENCE_H
#define PERSISTENCE_H

#include <Arduino.h>


void saveNorthOffset(float offset);

void loadNorthOffset(float &nc);

void saveSettings(float zoom, float mag);
void loadSettings(float &zoom, float &mag, float &ox, float &oy, float &oz, float &sx, float &sy, float &sz);

// --- Magnetometer Calibration ---
void saveAdvancedMagCal(float ox, float oy, float oz, float sx, float sy, float sz);

// --- Accelerometer & Slip Leveling ---
// Updated to include 's' for Slip Offset
void saveAccelOffsets(float p, float r, float s); 
void loadAccelOffsets(float &p, float &r, float &s);

// --- Gyroscope Bias (IMU Slosh Prevention) ---
void saveGyroBias(float gx, float gy, float gz);
void loadGyroBias(float &gx, float &gy, float &gz);

// --- Simulation Settings ---
void saveSimSetting(bool enabled);
bool loadSimSetting();
void saveSimProfile(int profile);
int loadSimProfile();
void zeroMagSettings();

// --- System & UI Settings ---
void saveClockTimeout(int seconds);
int loadClockTimeout();
bool loadGPSDebug();
void saveGPSDebug(bool state);

bool loadAHRSMode();
void saveAHRSMode(bool val);

void saveMahonyGains(float kp, float ki);
void loadMahonyGains(float &kp, float &ki);

void saveAdvancedMagCal(float ox, float oy, float oz, float sx, float sy, float sz);
void loadAdvancedMagCal(float &ox, float &oy, float &oz, float &sx, float &sy, float &sz);

int getStoredSerial();
void saveStoredSerial(int sn);

void saveAHRSDSettings(int scurrentAHRSMode, int skpIdx, int skiIdx);
  

void loadAHRSDSettings(int &scurrentAHRSMode, int &skpIdx, int &skiIdx);

void saveVibSettings(int level, int speedIdx);
void loadVibSettings(int &level, int &speedIdx);

// --- GPS Location Persistence ---
void saveLastGPSCoords(float lat, float lon);
bool loadLastGPSCoords(float &lat, float &lon);
void clearLastGPSCoords();

#endif