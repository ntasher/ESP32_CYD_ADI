#include "Persistence.h"
#include <Preferences.h>
#include <math.h>

// Safe float sanitizer to guard against corrupted/NaN NVS entries
static inline float sanitizeFloat(float v, float fallback) {
    return isfinite(v) ? v : fallback;
}

void saveNorthOffset(float offset) {
    if (!isfinite(offset)) return;
    Preferences p;
    if (p.begin("flight-inst", false)) {
        p.putFloat("nOffset", offset);
        p.end();
    }
}

void loadNorthOffset(float &nc) {
    Preferences p;
    nc = 0.0f;
    if (p.begin("flight-inst", true)) {
        if (p.isKey("nOffset")) nc = sanitizeFloat(p.getFloat("nOffset", 0.0f), 0.0f);
        p.end();
    }
}

void loadAdvancedMagCal(float &ox, float &oy, float &oz, float &sx, float &sy, float &sz) {
    Preferences p;
    if (p.begin("flight-inst", true)) {
        ox = sanitizeFloat(p.getFloat("mox", 0.0f), 0.0f);
        oy = sanitizeFloat(p.getFloat("moy", 0.0f), 0.0f);
        oz = sanitizeFloat(p.getFloat("moz", 0.0f), 0.0f);
        sx = constrain(sanitizeFloat(p.getFloat("msx", 1.0f), 1.0f), 0.25f, 4.0f);
        sy = constrain(sanitizeFloat(p.getFloat("msy", 1.0f), 1.0f), 0.25f, 4.0f);
        sz = constrain(sanitizeFloat(p.getFloat("msz", 1.0f), 1.0f), 0.25f, 4.0f);
        p.end();
    } else {
        ox = oy = oz = 0.0f;
        sx = sy = sz = 1.0f;
    }
}

void saveAdvancedMagCal(float ox, float oy, float oz, float sx, float sy, float sz) {
    Preferences p;
    if (p.begin("flight-inst", false)) {
        p.putFloat("mox", sanitizeFloat(ox, 0.0f));
        p.putFloat("moy", sanitizeFloat(oy, 0.0f));
        p.putFloat("moz", sanitizeFloat(oz, 0.0f));
        p.putFloat("msx", constrain(sanitizeFloat(sx, 1.0f), 0.25f, 4.0f));
        p.putFloat("msy", constrain(sanitizeFloat(sy, 1.0f), 0.25f, 4.0f));
        p.putFloat("msz", constrain(sanitizeFloat(sz, 1.0f), 0.25f, 4.0f));
        p.end();
    }
}

void saveSettings(float zoom, float mag) {
    Preferences p;
    if (p.begin("flight-inst", false)) {
        p.putFloat("zoom", constrain(sanitizeFloat(zoom, 6.5f), 3.0f, 12.0f));
        p.putFloat("mag", sanitizeFloat(mag, 0.0f));
        p.end();
        Serial.println("General settings saved to NVS");
    }
}

void zeroMagSettings() {
    Preferences p;
    if (p.begin("flight-inst", false)) {
        p.putFloat("mag", 0.0f);
        p.end();
        Serial.println("Zeroed Mag");
    }
}

void loadSettings(float &zoom, float &mag, float &ox, float &oy, float &oz, float &sx, float &sy, float &sz) {
    zoom = 6.5f; mag = 0.0f;
    ox = oy = oz = 0.0f;
    sx = sy = sz = 1.0f;
    Preferences p;
    if (p.begin("flight-inst", true)) {
        if (p.isKey("zoom")) zoom = constrain(sanitizeFloat(p.getFloat("zoom", 6.5f), 6.5f), 3.0f, 12.0f);
        if (p.isKey("mag"))  mag  = sanitizeFloat(p.getFloat("mag", 0.0f), 0.0f);
        while (mag > 180.0f) mag -= 360.0f;
        while (mag < -180.0f) mag += 360.0f;
        if (p.isKey("ox")) ox = sanitizeFloat(p.getFloat("ox", 0.0f), 0.0f);
        if (p.isKey("oy")) oy = sanitizeFloat(p.getFloat("oy", 0.0f), 0.0f);
        if (p.isKey("oz")) oz = sanitizeFloat(p.getFloat("oz", 0.0f), 0.0f);
        if (p.isKey("sx")) sx = sanitizeFloat(p.getFloat("sx", 1.0f), 1.0f);
        if (p.isKey("sy")) sy = sanitizeFloat(p.getFloat("sy", 1.0f), 1.0f);
        if (p.isKey("sz")) sz = sanitizeFloat(p.getFloat("sz", 1.0f), 1.0f);
        p.end();
    }
}

void saveSimSetting(bool enabled) {
    Preferences p;
    if (p.begin("flight-inst", false)) {
        p.putBool("simMode", enabled);
        p.end();
    }
}

bool loadSimSetting() {
    Preferences p;
    bool val = false;
    if (p.begin("flight-inst", true)) {
        val = p.getBool("simMode", false);
        p.end();
    }
    return val;
}

void saveAccelOffsets(float bx, float by, float bz) {
    Preferences p;
    if (p.begin("flight-inst", false)) {
        p.putFloat("apOff", sanitizeFloat(bx, 0.0f));
        p.putFloat("arOff", sanitizeFloat(by, 0.0f));
        p.putFloat("asOff", sanitizeFloat(bz, 0.0f));
        p.end();
        Serial.printf("NVS Saved Accel Bias -> X:%.3f Y:%.3f Z:%.3f\n", bx, by, bz);
    }
}

void loadAccelOffsets(float &bx, float &by, float &bz) {
    Preferences p;
    if (p.begin("flight-inst", true)) {
        bx = sanitizeFloat(p.getFloat("apOff", 0.0f), 0.0f);
        by = sanitizeFloat(p.getFloat("arOff", 0.0f), 0.0f);
        bz = sanitizeFloat(p.getFloat("asOff", 0.0f), 0.0f);
        p.end();
    } else {
        bx = by = bz = 0.0f;
    }
}

void saveGyroBias(float gx, float gy, float gz) {
    Preferences p;
    if (p.begin("flight-inst", false)) {
        p.putFloat("gbx", sanitizeFloat(gx, 0.0f));
        p.putFloat("gby", sanitizeFloat(gy, 0.0f));
        p.putFloat("gbz", sanitizeFloat(gz, 0.0f));
        p.end();
    }
}

void loadGyroBias(float &gx, float &gy, float &gz) {
    Preferences p;
    if (p.begin("flight-inst", true)) {
        gx = sanitizeFloat(p.getFloat("gbx", 0.0f), 0.0f);
        gy = sanitizeFloat(p.getFloat("gby", 0.0f), 0.0f);
        gz = sanitizeFloat(p.getFloat("gbz", 0.0f), 0.0f);
        p.end();
    } else {
        gx = gy = gz = 0.0f;
    }
}

void saveSimProfile(int profile) {
    Preferences p;
    if (p.begin("flight-inst", false)) {
        p.putInt("simProf", constrain(profile, 0, 3));
        p.end();
    }
}

int loadSimProfile() {
    Preferences p;
    int val = 0;
    if (p.begin("flight-inst", true)) {
        val = constrain(p.getInt("simProf", 0), 0, 3);
        p.end();
    }
    return val;
}

void saveClockTimeout(int seconds) {
    Preferences p;
    if (p.begin("flight-inst", false)) {
        p.putInt("clkTout", seconds);
        p.end();
    }
}

int loadClockTimeout() {
    Preferences p;
    int val = 0;
    if (p.begin("flight-inst", true)) {
        val = p.getInt("clkTout", 0);
        p.end();
    }
    return val;
}

bool loadGPSDebug() {
    Preferences p;
    bool val = false;
    if (p.begin("flight-inst", true)) {
        val = p.getBool("gps_db", false);
        p.end();
    }
    return val;
}

void saveGPSDebug(bool state) {
    Preferences p;
    if (p.begin("flight-inst", false)) {
        p.putBool("gps_db", state);
        p.end();
    }
}

bool loadAHRSMode() {
    Preferences p;
    bool val = false;
    if (p.begin("flight-inst", true)) {
        val = p.getBool("AHRSmode", false);
        p.end();
    }
    return val;
}

void saveAHRSMode(bool val) {
    Preferences p;
    if (p.begin("flight-inst", false)) {
        p.putBool("AHRSmode", val);
        p.end();
    }
}

void saveMahonyGains(float kp, float ki) {
    Preferences p;
    if (p.begin("flight-inst", false)) {
        p.putFloat("kp", sanitizeFloat(kp, 1.0f));
        p.putFloat("ki", sanitizeFloat(ki, 0.001f));
        p.end();
    }
}

void loadMahonyGains(float &kp, float &ki) {
    Preferences p;
    if (p.begin("flight-inst", true)) {
        kp = sanitizeFloat(p.getFloat("kp", 1.0f), 1.0f);
        ki = sanitizeFloat(p.getFloat("ki", 0.001f), 0.001f);
        p.end();
    } else {
        kp = 1.0f;
        ki = 0.001f;
    }
}

int getStoredSerial() {
    Preferences p;
    int sn = 0;
    if (p.begin("dev_info", true)) {
        sn = p.getInt("serial", 0);
        p.end();
    }
    return sn;
}

void saveStoredSerial(int sn) {
    Preferences p;
    if (p.begin("dev_info", false)) {
        if (!p.isKey("serial")) { // Write once check
            p.putInt("serial", sn);
        }
        p.end();
    }
}

void saveAHRSDSettings(int scurrentAHRSMode, int skpIdx, int skiIdx) {
    Preferences p;
    if (p.begin("ahrs_conf", false)) {
        p.putInt("ahrs", constrain(scurrentAHRSMode, 0, 2));
        p.putInt("kpi", constrain(skpIdx, 0, 4));
        p.putInt("kii", constrain(skiIdx, 0, 4));
        p.end();
    }
}

void loadAHRSDSettings(int &scurrentAHRSMode, int &skpIdx, int &skiIdx) {
    Preferences p;
    if (p.begin("ahrs_conf", true)) {
        scurrentAHRSMode = constrain(p.getInt("ahrs", 1), 0, 2);
        skpIdx = constrain(p.getInt("kpi", 1), 0, 4);
        skiIdx = constrain(p.getInt("kii", 1), 0, 4);
        p.end();
    } else {
        scurrentAHRSMode = 1;
        skpIdx = 1;
        skiIdx = 1;
    }
}

void saveVibSettings(int level, int speedIdx) {
    Preferences p;
    if (p.begin("vib_conf", false)) {
        p.putInt("lvl", constrain(level, 0, 4));
        p.putInt("spd", constrain(speedIdx, 0, 4));
        p.end();
    }
}

void loadVibSettings(int &level, int &speedIdx) {
    Preferences p;
    if (p.begin("vib_conf", true)) {
        level = constrain(p.getInt("lvl", 2), 0, 4);
        speedIdx = constrain(p.getInt("spd", 2), 0, 4);
        p.end();
    } else {
        level = 2;
        speedIdx = 2;
    }
}

// --- GPS Location Persistence ---
void saveLastGPSCoords(float lat, float lon) {
    if (!isfinite(lat) || !isfinite(lon)) return;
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
            float l1 = p.getFloat("lastLat", lat);
            float l2 = p.getFloat("lastLon", lon);
            p.end();
            if (isfinite(l1) && isfinite(l2) && (fabsf(l1) > 0.001f || fabsf(l2) > 0.001f)) {
                lat = l1;
                lon = l2;
                return true;
            }
            return false;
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
