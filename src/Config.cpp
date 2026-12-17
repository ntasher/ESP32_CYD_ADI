#include "Config.h"
#include "Display.h"
#include "Sensors.h"
#include "Persistence.h"
#include <FS.h>
#include <LittleFS.h>

extern LGFX tft;
extern FlightData currentAttitude; // Accessing northCorrection from your struct
extern bool simEnabled;
extern float magDeclination;

// --- FORWARD DECLARATIONS ---
// This ensures the main menu can "see" all functions regardless of their order in the file
void setupSimMode();
void setupMagCal();
void setupNorthCal();
void setupAccelLevel();
void setupGyroCal();
void setupAutoClock();
void setupAHRSMode();
void setupGPSDebug();
void getRawAccelAngles(float &p, float &r);

// --- UTILITY FUNCTIONS ---
void drawSplash(const char* path) { 
    if (!LittleFS.exists(path)) return;
    File file = LittleFS.open(path, "r");
    if (!file) return;
    tft.drawBmp(&file, 0, 0);
    file.close();
}

int getMenuTouch() {
    uint16_t tx, ty;
    if (!getCapTouch(&tx, &ty)) return 0;
    // Map touch zones for the 240x240 CYD Display
    if (ty > 50 && ty < 150 && tx > 30 && tx < 210) return 1; // Center
    if (ty >= 155 && ty < 210 && tx < 120) return 2;         // Bottom Left
    if (ty >= 155 && ty < 210 && tx >= 120) return 3;        // Bottom Right
    return 0;
}

void waitForRelease() {
    unsigned long lastTouch = millis();
    while (millis() - lastTouch < 150) {
        if (getMenuTouch() != 0) lastTouch = millis(); 
        delay(10);
    }
    delay(300); 
}





void setupSerialNumber() {
    int currentSN = getStoredSerial();
    String input = "";
    waitForRelease();

    while(true) {
        tft.startWrite();
        tft.fillScreen(0x0000);
        tft.drawCircle(120, 120, 119, 0x4444);
        tft.setTextColor(0xFFFF);
        tft.setTextDatum(middle_center);

        if (currentSN > 0) {
            // VIEW ONLY MODE
            tft.setFont(&fonts::FreeSans12pt7b);
            tft.drawString("S/N:", 120, 80);
            tft.setFont(&fonts::FreeSansBold18pt7b);
            tft.setTextColor(0x07E0); // Green
            tft.drawNumber(currentSN, 120, 125);
            
            tft.setFont(&fonts::FreeSans9pt7b);
            tft.setTextColor(0xFFFF);
            tft.drawRoundRect(85, 170, 70, 40, 8, 0xFFFF);
            tft.drawString("BACK", 120, 190);
        } else {
            // ENTRY MODE
            tft.setFont(&fonts::FreeSans12pt7b);
            tft.drawString("S/N: " + input, 120, 40);

            // Keypad Grid (3x4) - Designed for Round Screen Safe-Zone
            const int startX = 65, startY = 65;
            const int btnW = 34, btnH = 34, gap = 5;
            const char* labels[] = {"1","2","3","4","5","6","7","8","9","C","0","OK"};

            for (int i = 0; i < 12; i++) {
                int r = i / 3; int c = i % 3;
                int bx = startX + (c * (btnW + gap));
                int by = startY + (r * (btnH + gap));
                tft.drawRoundRect(bx, by, btnW, btnH, 4, 0xFFFF);
                tft.setFont(&fonts::Font0);
                tft.setTextSize(2);
                tft.drawString(labels[i], bx + (btnW/2), by + (btnH/2));
            }
        }
        tft.endWrite();

        uint16_t tx, ty;
        if (getCapTouch(&tx, &ty)) {
            if (currentSN > 0) {
                if (tx > 85 && tx < 155 && ty > 170 && ty < 210) break; // BACK
            } else {
                // Keypad Logic
                const int startX = 65, startY = 65, btnW = 34, btnH = 34, gap = 5;
                for (int i = 0; i < 12; i++) {
                    int r = i / 3; int c = i % 3;
                    int bx = startX + (c * (btnW + gap));
                    int by = startY + (r * (btnH + gap));
                    
                    if (tx > bx && tx < bx + btnW && ty > by && ty < by + btnH) {
                        if (i < 9) { if(input.length() < 3) input += String(i+1); }
                        else if (i == 10) { if(input.length() < 3) input += "0"; }
                        else if (i == 9) { waitForRelease(); return; } // Cancel / Clear
                        else if (i == 11 && input.length() > 0) { // OK
                            saveStoredSerial(input.toInt());
                            waitForRelease();
                            return;
                        }
                        delay(200); // Simple debounce
                    }
                }
            }
        }
        delay(10);
    }
    waitForRelease();
}
// --- UI DRAWING ---

void drawConfigScreen(const char* title) {
    tft.fillScreen(0x0000); 
    tft.drawCircle(120, 120, 119, 0x4444); 

    tft.setFont(&fonts::Font0); 
    tft.setTextSize(2);         
    tft.setTextColor(0xFFFF);
    tft.setTextDatum(textdatum_t::top_left); 

    tft.fillRoundRect(40, 60, 160, 80, 12, 0x014B); 
    tft.drawRoundRect(40, 60, 160, 80, 12, 0xFFFF);
    
    int textX = 120 - (strlen(title) * 6); 
    tft.setCursor(textX, 93);
    tft.print(title);

    tft.fillRoundRect(50, 160, 65, 35, 8, 0x3186); 
    tft.setTextSize(1); 
    tft.setCursor(68, 173);
    tft.print("NEXT");

    tft.fillRoundRect(125, 160, 65, 35, 8, 0xA000); 
    tft.setCursor(145, 173);
    tft.print("EXIT");
}

void drawMenuUI(const char* msg, const char* btn1, const char* btn2) {
    tft.fillScreen(0x0000);
    tft.setTextColor(0xFFFF);
    tft.setTextDatum(textdatum_t::middle_center);
    tft.setFont(&fonts::FreeSans12pt7b);
    tft.drawString(msg, 120, 85);
    
    tft.setFont(&fonts::FreeSans9pt7b);
    tft.drawRoundRect(45, 150, 70, 40, 8, 0xFFFF);
    tft.drawString(btn1, 80, 170);

    if (btn2 != nullptr && btn2[0] != '\0') {
        tft.drawRoundRect(125, 150, 70, 40, 8, tft.color565(255, 50, 50));
        tft.drawString(btn2, 160, 170);
    }
}

// --- SUB-MENUS ---

void setupNorthCal() {
    waitForRelease();
    float liveRaw = 0.0f;
    bool haveLive = false;
    while(true) {
        if (sampleLiveRawHeading(liveRaw)) {
            haveLive = true;
        }
        float dispHdg = haveLive ? (liveRaw + currentAttitude.northCorrection) : currentAttitude.heading;
        while (dispHdg < 0.0f) dispHdg += 360.0f;
        while (dispHdg >= 360.0f) dispHdg -= 360.0f;

        tft.startWrite();
        tft.fillScreen(0x0000);
        tft.setTextColor(0xFFFF);
        tft.setTextDatum(middle_center);
        tft.setFont(&fonts::FreeSans12pt7b);
        tft.drawString("POINT NORTH", 120, 60);

        char buf[32];
        sprintf(buf, "Hdg: %03.0f", dispHdg);
        tft.drawString(buf, 120, 100);

        tft.setFont(&fonts::FreeSans9pt7b);
        tft.drawRoundRect(45, 150, 70, 40, 8, 0x07E0); // Green SET
        tft.drawString("SET", 80, 170);
        tft.drawRoundRect(125, 150, 70, 40, 8, 0xA000); // Red BACK
        tft.drawString("BACK", 160, 170);
        tft.endWrite();

        int sel = getMenuTouch();
        if (sel == 2) { // SET
            float currentRaw = haveLive ? liveRaw : (currentAttitude.heading - currentAttitude.northCorrection);
            while(currentRaw < 0) currentRaw += 360;
            while(currentRaw >= 360) currentRaw -= 360;

            float corr = -currentRaw;
            if (corr < -180.0f) corr += 360.0f;
            currentAttitude.northCorrection = corr;
            saveNorthOffset(currentAttitude.northCorrection); // Persist to NVS
            Serial.printf("North Cal Saved: raw=%.1f -> northCorrection=%.1f\n", currentRaw, corr);

            drawMenuUI("NORTH SAVED", "OK", "");
            waitForRelease();
            while(getMenuTouch() == 0) delay(10);
            break;
        } else if (sel == 3) break; // BACK
        delay(80);
    }
    waitForRelease();
}

void setupMagCal() {
    drawMenuUI("ROTATE ALL WAYS", "START", "EXIT");
    waitForRelease();
    while(true) {
        int sel = getMenuTouch();
        if (sel == 3) return;
        if (sel == 2) break;
        delay(10);
    }
    waitForRelease();

    // Re-init sensor for calibration mode
    if (detectedMag == MAG_HP5883) {
        writeReg(magAddr, 0x0B, 0x01); delay(20);
        writeReg(magAddr, 0x00, 0x01); writeReg(magAddr, 0x01, 0x01);
        writeReg(magAddr, 0x02, 0x01); writeReg(magAddr, 0x09, 0x1D); 
        writeReg(magAddr, 0x0A, 0x01);
    } else if (detectedMag == MAG_HMC) {
        writeReg(magAddr, 0x02, 0x00); 
    }

    tft.fillScreen(0x0000);
    tft.drawString("KEEP ROTATING...", 120, 80);

    float xmin = 32767, xmax = -32768, ymin = 32767, ymax = -32768, zmin = 32767, zmax = -32768;
    int validSamples = 0;
    unsigned long startTime = millis();
    while (millis() - startTime < 30000) {
        float rx = 0, ry = 0, rz = 0;
        if (getRawMag(rx, ry, rz) &&
            fabsf(rx) < 32000.0f && fabsf(ry) < 32000.0f && fabsf(rz) < 32000.0f &&
            (rx != 0.0f || ry != 0.0f || rz != 0.0f)) {
            if (rx < xmin) xmin = rx; if (rx > xmax) xmax = rx;
            if (ry < ymin) ymin = ry; if (ry > ymax) ymax = ry;
            if (rz < zmin) zmin = rz; if (rz > zmax) zmax = rz;
            validSamples++;
        }

        int barWidth = map(millis() - startTime, 0, 30000, 0, 160);
        tft.startWrite();
        tft.drawRect(40, 140, 162, 22, 0xFFFF);
        tft.fillRect(41, 141, barWidth, 20, 0x07E0);
        tft.endWrite();
        delay(40);
    }

    if (validSamples > 20 && xmax > xmin && ymax > ymin && zmax > zmin) {
        float ox = (xmax + xmin) / 2.0f;
        float oy = (ymax + ymin) / 2.0f;
        float oz = (zmax + zmin) / 2.0f;

        // Soft-iron ellipsoid normalization with safe divide-by-zero & clamp guards
        float dx = (xmax - xmin) / 2.0f;
        float dy = (ymax - ymin) / 2.0f;
        float dz = (zmax - zmin) / 2.0f;
        float avgD = (dx + dy + dz) / 3.0f;
        float sx = (dx > 10.0f) ? constrain(avgD / dx, 0.5f, 2.0f) : 1.0f;
        float sy = (dy > 10.0f) ? constrain(avgD / dy, 0.5f, 2.0f) : 1.0f;
        float sz = (dz > 10.0f) ? constrain(avgD / dz, 0.5f, 2.0f) : 1.0f;

        saveAdvancedMagCal(ox, oy, oz, sx, sy, sz);
        setMagOffsets(ox, oy, oz, sx, sy, sz);
        // Clear any stale manual North/Declination trim from previous calibrations!
        currentAttitude.northCorrection = 0.0f;
        magDeclination = 0.0f;
        saveNorthOffset(0.0f);
        zeroMagSettings();
        Serial.printf("Mag Cal Saved (%d pts): Off(%.1f,%.1f,%.1f) Scale(%.2f,%.2f,%.2f) [NorthCorr & MagDecl zeroed]\n",
                      validSamples, ox, oy, oz, sx, sy, sz);
        drawMenuUI("MAG SAVED", "OK", "");
    } else {
        drawMenuUI("MAG FAILED", "OK", "");
    }
    waitForRelease();
    while(getMenuTouch() == 0) delay(10);
    waitForRelease();
}

void setupAccelLevel() {
    waitForRelease();
    while(true) {
        float p, r;
        getRawAccelAngles(p, r); 
        tft.startWrite(); 
        tft.fillScreen(0x0000);
        tft.drawCircle(120, 120, 119, 0x4444);
        tft.setTextColor(0xFFFF);
        tft.setTextDatum(middle_center);
        tft.setFont(&fonts::FreeSans12pt7b);
        tft.drawString("LEVEL DEVICE", 120, 40);
        tft.setFont(&fonts::FreeSans9pt7b);
        char buf[32];
        sprintf(buf, "Raw P: %2.1f", p); tft.drawString(buf, 120, 80);
        sprintf(buf, "Raw R: %2.1f", r); tft.drawString(buf, 120, 105);
        tft.drawRoundRect(45, 150, 70, 40, 8, 0x07E0); 
        tft.drawString("LEVEL", 80, 170);
        tft.drawRoundRect(125, 150, 70, 40, 8, 0xA000); 
        tft.drawString("EXIT", 160, 170);
        tft.endWrite();

        int sel = getMenuTouch();
        if (sel == 2) { 
            float xSum = 0, ySum = 0, zSum = 0;
            int valid = 0;
            for (int i = 0; i < 60; i++) {
                float ax, ay, az, gx, gy, gz;
                if (readImuBurst(ax, ay, az, gx, gy, gz, false)) {
                    xSum += ax; ySum += ay; zSum += az;
                    valid++;
                }
                delay(5);
            }
            if (valid > 10) {
                float bx = xSum / valid;
                float by = ySum / valid;
                float bz = (zSum / valid) - 1.0f;
                saveAccelOffsets(bx, by, bz);
                setAccelBiases(bx, by, bz);
                resetAHRS();
            }
            drawMenuUI("SAVED", "OK", "");
            waitForRelease();
            while(getMenuTouch() == 0) delay(10);
            break;
        } else if (sel == 3) break;
        delay(50); 
    }
    waitForRelease();
}

void setupSimMode() {
    bool simState = loadSimSetting();
    int profile = loadSimProfile();
    if (profile < 0 || profile > 3) profile = 0;
    const char* aircraft[] = {"C-172", "A-320", "B-737", "F-16"};

    while(true) {
        char msg[36];
        sprintf(msg, "PLANE: %s", aircraft[profile]);
        drawMenuUI(msg, simState ? "SIM: ON" : "SIM: OFF", "EXIT");

        int sel = 0;
        while(!(sel = getMenuTouch())) delay(10);

        if (sel == 1) { // Tap Center: Cycle Aircraft Profile (C-172, A-320, B-737, F-16)
            profile = (profile + 1) % 4;
            saveSimProfile(profile);
            currentAttitude.simProfile = profile;
            waitForRelease();
        } else if (sel == 2) { // Tap Bottom-Left: Toggle SIM Mode ON/OFF
            simState = !simState;
            saveSimSetting(simState);
            currentAttitude.simEnabled = simState;
            simEnabled = simState;
            waitForRelease();
        } else if (sel == 3) { // Tap Bottom-Right: Exit
            waitForRelease();
            break;
        }
    }
}

void setupGyroCal() {
    drawMenuUI("STAY STILL", "START", "EXIT");
    waitForRelease();
    while(true) {
        int sel = getMenuTouch();
        if (sel == 2) { 
            tft.fillScreen(0x0000);
            tft.drawString("CALIBRATING...", 120, 120);
            calibrateGyro();  
            drawMenuUI("GYRO SAVED", "OK", "");
            waitForRelease();
            while(getMenuTouch() == 0) delay(10);
            break;
        } else if (sel == 3) break;
        delay(10);
    }
    waitForRelease();
}

void setupGPSDebug() {
    bool debugState = loadGPSDebug(); 
    while(true) {
        char msg[32];
        sprintf(msg, "GPS Debug: %s", debugState ? "ON" : "OFF");
        drawMenuUI(msg, "TOGGLE", "SAVE");
        int sel = 0;
        while(!(sel = getMenuTouch())) delay(10);
        if (sel == 2) { debugState = !debugState; waitForRelease(); }
        else if (sel == 3) { saveGPSDebug(debugState); waitForRelease(); break; }
    }
}

void setupAutoClock() {
    int options[] = {0, 10, 30, 60};
    const char* labels[] = {"NEVER", "10s", "30s", "60s"};
    int currentIdx = 0;
    int currentVal = loadClockTimeout();
    for(int i=0; i<4; i++) if(options[i] == currentVal) currentIdx = i;

    while(true) {
        char msg[32];
        sprintf(msg, "Clock: %s", labels[currentIdx]);
        drawMenuUI(msg, "NEXT", "SAVE");
        int sel = 0;
        while(!(sel = getMenuTouch())) delay(10);
        if (sel == 2) { currentIdx = (currentIdx + 1) % 4; waitForRelease(); }
        else if (sel == 3) { saveClockTimeout(options[currentIdx]); waitForRelease(); break; }
    }
}

void setupAHRSMode() {
    bool isMahony = loadAHRSMode(); 
    while(true) {
        char msg[32];
        sprintf(msg, "AHRS: %s", isMahony ? "CONFIG" : "FIX");
        drawMenuUI(msg, "TOGGLE", "SAVE");
        int sel = 0;
        while(!(sel = getMenuTouch())) delay(10);
        if (sel == 2) { isMahony = !isMahony; waitForRelease(); }
        else if (sel == 3) { saveAHRSMode(isMahony); waitForRelease(); break; }
    }
}

void getRawAccelAngles(float &p, float &r) {
    float ax, ay, az;
    getRawAccel(ax, ay, az);
    p = atan2(-ax, sqrt(ay * ay + az * az)) * 57.29578f;
    r = atan2(ay, az) * 57.29578f;
}

void setupVibFilter() {
    int level = vibFilterLevel;
    int speedIdx = vibSpeedIdx;

    while(true) {
        char msg[32];
        sprintf(msg, "VIB:%s >%dKT", vibLevelNames[constrain(level, 0, 4)], vibSpeedValues[constrain(speedIdx, 0, 4)]);
        drawMenuUI(msg, "LEVEL", "EXIT");

        int sel = 0;
        while(!(sel = getMenuTouch())) delay(10);

        if (sel == 1) { // Center: Cycle Speed Threshold (20..40 kt)
            speedIdx = (speedIdx + 1) % 5;
            vibSpeedIdx = speedIdx;
            saveVibSettings(level, speedIdx);
            waitForRelease();
        } else if (sel == 2) { // Bottom-Left: Cycle Filter Strength (OFF..ULT)
            level = (level + 1) % 5;
            vibFilterLevel = level;
            saveVibSettings(level, speedIdx);
            waitForRelease();
        } else if (sel == 3) { // Bottom-Right: Exit & Save
            saveVibSettings(level, speedIdx);
            waitForRelease();
            break;
        }
    }
}

// --- MAIN MENU ---
void runSetupMenu() {
    int currentMenu = 0;
    const int totalMenus = 10; // Increased from 9
    const char* titles[] = {
        "SIMULATION", "MAGNETOMETER", "ZERO NORTH", 
        "ACCEL LEVEL", "GYRO CAL", "AUTO-CLOCK",
        "AHRS MODE", "VIB FILTER", "GPS DEBUG", "DEVICE S/N"
    };
    
    while(true) {
        drawConfigScreen(titles[currentMenu]); 
        delay(500);
        int selection = 0;
        while (!(selection = getMenuTouch())) delay(10);

        if (selection == 1) { // Center Button (Enter Submenu)
            waitForRelease();
            if (currentMenu == 0) setupSimMode();
            else if (currentMenu == 1) setupMagCal();
            else if (currentMenu == 2) setupNorthCal();
            else if (currentMenu == 3) setupAccelLevel();
            else if (currentMenu == 4) setupGyroCal();
            else if (currentMenu == 5) setupAutoClock();
            else if (currentMenu == 6) setupAHRSMode(); 
            else if (currentMenu == 7) setupVibFilter();
            else if (currentMenu == 8) setupGPSDebug(); 
            else if (currentMenu == 9) setupSerialNumber(); // New Submenu
        } 
        else if (selection == 2) { // NEXT
            currentMenu = (currentMenu + 1) % totalMenus;
            waitForRelease();
        } 
        else if (selection == 3) { // EXIT
            waitForRelease();
            ESP.restart(); 
            return; 
        }
    }
}