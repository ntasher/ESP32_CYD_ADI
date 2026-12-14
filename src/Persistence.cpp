#include "Persistence.h"
#include <Preferences.h>

Preferences prefs;


void saveNorthOffset(float offset) {
    Preferences prefs;
    if (prefs.begin("flight-inst", false)) {
        prefs.putFloat("nOffset", offset);
        prefs.end();
    }
}

// Call this in your setup() after loadAdvancedMagCal
void loadNorthOffset(float &nc) {
    Preferences prefs;
    if (prefs.begin("flight-inst", true)) {
        nc = prefs.getFloat("nOffset", 0.0f);
        prefs.end();
    }
}


// --- EXISTING METHODS ---
void loadAdvancedMagCal(float &ox, float &oy, float &oz, float &sx, float &sy, float &sz) {
    Preferences prefs;
    prefs.begin("flight-inst", true); // true = read-only
    ox = prefs.getFloat("mox", 0.0f);
    oy = prefs.getFloat("moy", 0.0f);
    oz = prefs.getFloat("moz", 0.0f);
    sx = prefs.getFloat("msx", 1.0f);
    sy = prefs.getFloat("msy", 1.0f);
    sz = prefs.getFloat("msz", 1.0f);
    prefs.end();
}

void saveAdvancedMagCal(float ox, float oy, float oz, float sx, float sy, float sz) {
    prefs.begin("flight-inst", false);
    prefs.putFloat("mox", ox);
    prefs.putFloat("moy", oy);
    prefs.putFloat("moz", oz);
    prefs.putFloat("msx", sx);
    prefs.putFloat("msy", sy);
    prefs.putFloat("msz", sz);
    prefs.end();
}

void saveSettings(float zoom, float mag) {
    prefs.begin("flight-inst", false); 
    prefs.putFloat("zoom", zoom);
    prefs.putFloat("mag", mag);
    prefs.end();
    Serial.println("General settings saved to NVS");
}

void zeroMagSettings()
{
    prefs.begin("flight-inst", false); 
    prefs.putFloat("mag", 0);
    prefs.end();
    Serial.println("zeroed Mag");

}

void loadSettings(float &zoom, float &mag, float &ox, float &oy, float &oz, float &sx, float &sy, float &sz) {
    prefs.begin("flight-inst", true);
    zoom = prefs.getFloat("zoom", 6.5f);
    mag = prefs.getFloat("mag", 0.0f);
    while (mag > 360) mag -= 360;
    ox = prefs.getFloat("ox", 0.0f);
    oy = prefs.getFloat("oy", 0.0f);
    oz = prefs.getFloat("oz", 0.0f);
    sx = prefs.getFloat("sx", 1.0f);
    sy = prefs.getFloat("sy", 1.0f);
    sz = prefs.getFloat("sz", 1.0f);
    prefs.end();
}

void saveSimSetting(bool enabled) {
    prefs.begin("flight-inst", false);
    prefs.putBool("simMode", enabled);
    prefs.end();
}

bool loadSimSetting() {
    prefs.begin("flight-inst", true);
    bool val = prefs.getBool("simMode", false);
    prefs.end();
    return val;
}

// --- UPDATED ACCEL & IMU LOGIC ---

// Save Pitch, Roll, and Slip Offsets
void saveAccelOffsets(float p, float r, float s) {
    prefs.begin("flight-inst", false);
    prefs.putFloat("apOff", p);
    prefs.putFloat("arOff", r);
    prefs.putFloat("asOff", s); // NEW: Slip Offset
    prefs.end();
    Serial.printf("NVS Saved -> P:%.2f R:%.2f S:%.3f\n", p, r, s);
}

// Load Pitch, Roll, and Slip Offsets
void loadAccelOffsets(float &p, float &r, float &s) {
    prefs.begin("flight-inst", true);
    p = prefs.getFloat("apOff", 0.0f);
    r = prefs.getFloat("arOff", 0.0f);
    s = prefs.getFloat("asOff", 0.0f); // NEW: Slip Offset
    prefs.end();
}

// Gyro Bias (Essential for IMU slosh-prevention)
void saveGyroBias(float gx, float gy, float gz) {
    prefs.begin("flight-inst", false);
    prefs.putFloat("gbx", gx);
    prefs.putFloat("gby", gy);
    prefs.putFloat("gbz", gz);
    prefs.end();
}

void loadGyroBias(float &gx, float &gy, float &gz) {
    prefs.begin("flight-inst", true);
    gx = prefs.getFloat("gbx", 0.0f);
    gy = prefs.getFloat("gby", 0.0f);
    gz = prefs.getFloat("gbz", 0.0f);
    prefs.end();
}

// --- REMAINING LOGIC ---

void saveSimProfile(int profile) {
    prefs.begin("flight-inst", false);
    prefs.putInt("simProf", profile);
    prefs.end();
}

int loadSimProfile() {
    prefs.begin("flight-inst", true);
    int val = prefs.getInt("simProf", 0); 
    prefs.end();
    return val;
}

void saveClockTimeout(int seconds) {
    prefs.begin("flight-inst", false);
    prefs.putInt("clkTout", seconds);
    prefs.end();
}

int loadClockTimeout() {
    prefs.begin("flight-inst", true);
    int val = prefs.getInt("clkTout", 0); 
    prefs.end();
    return val;
}

bool loadGPSDebug() {
    prefs.begin("flight-inst", true);
    bool val = prefs.getBool("gps_db", false); 
    prefs.end();
    return val;
}

void saveGPSDebug(bool state) {
    prefs.begin("flight-inst", false);
    prefs.putBool("gps_db", state);
    prefs.end();
}

bool loadAHRSMode()
{
    prefs.begin("flight-inst", true);
    bool val = prefs.getBool("AHRSmode", false); 
    prefs.end();
    Serial.println(val?"MAhony":"STD");
    return val;

}

void saveAHRSMode(bool val)
{
    prefs.begin("flight-inst", false);
    prefs.putBool("AHRSmode", val); 
    prefs.end();


}

// Example Persistence additions
void saveMahonyGains(float kp, float ki) {
    prefs.begin("flight-inst", false);
    prefs.putFloat("kp", kp);
    prefs.putFloat("ki", ki);
    prefs.end();
}

void loadMahonyGains(float &kp, float &ki) {
    prefs.begin("flight-inst", true);
    kp = prefs.getFloat("kp", 1.0f);   // Default Kp = 1.0
    ki = prefs.getFloat("ki", 0.001f); // Default Ki = 0.001
    prefs.end();
}

int getStoredSerial() {
    prefs.begin("dev_info", true);
    int sn = prefs.getInt("serial", 0);
    prefs.end();
    return sn;
}

void saveStoredSerial(int sn) {
    prefs.begin("dev_info", false);
    if (!prefs.isKey("serial")) { // Write once check
        prefs.putInt("serial", sn);
    }
    prefs.end();
}

void saveAHRSDSettings(int scurrentAHRSMode, int skpIdx, int skiIdx){
    prefs.begin("ahrs_conf", false);
    prefs.putInt("ahrs", scurrentAHRSMode);
   prefs.putInt("kpi", skpIdx);
   prefs.putInt("kii", skiIdx);

    prefs.end();

}

void loadAHRSDSettings(int &scurrentAHRSMode, int &skpIdx, int &skiIdx){
    prefs.begin("ahrs_conf", false);
    scurrentAHRSMode=prefs.getInt("ahrs", 1);
   skpIdx=prefs.getInt("kpi", 1);
   skiIdx=prefs.getInt("kii", 1);

    prefs.end();

}

void saveVibSettings(int level, int speedIdx) {
    Preferences prefs;
    if (prefs.begin("vib_conf", false)) {
        prefs.putInt("lvl", level);
        prefs.putInt("spd", speedIdx);
        prefs.end();
    }
}

void loadVibSettings(int &level, int &speedIdx) {
    Preferences prefs;
    if (prefs.begin("vib_conf", true)) {
        level = prefs.getInt("lvl", 2); // Default to MED (Level 2)
        speedIdx = prefs.getInt("spd", 2); // Default to 30 knots (Index 2 in [20, 25, 30, 35, 40])
        prefs.end();
    } else {
        level = 2;
        speedIdx = 2;
    }
}

// --- GPS Location Persistence ---
void saveLastGPSCoords(float lat, float lon) {
    Preferences p;
    if (p.begin("flight-inst", false)) {
        p.putFloat("lastLat", lat);
        p.putFloat("lastLon", lon);
        p.putBool("hasGpsFix", true);
        p.end();
        Serial.printf(">> NVS: Saved GPS coordinates (Lat: %.6f, Lon: %.6f)\n", lat, lon);
    }
}

bool loadLastGPSCoords(float &lat, float &lon) {
    Preferences p;
    if (p.begin("flight-inst", true)) {
        if (p.getBool("hasGpsFix", false) || (p.isKey("lastLat") && p.isKey("lastLon"))) {
            lat = p.getFloat("lastLat", lat);
            lon = p.getFloat("lastLon", lon);
            p.end();
            return true;
        }
        p.end();
    }
    return false;
}

void clearLastGPSCoords() {
    Preferences p;
    if (p.begin("flight-inst", false)) {
        p.remove("lastLat");
        p.remove("lastLon");
        p.remove("hasGpsFix");
        p.end();
        Serial.println(">> NVS: Cleared stored GPS baseline coordinates");
    }
}