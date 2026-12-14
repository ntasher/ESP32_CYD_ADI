    #include "Clock.h"
    #include <time.h>

    void renderClock() {
        Serial.println("START");
       time_t now;
    struct tm timeinfo;
    time(&now);           // Get the current time (seconds since epoch)
    localtime_r(&now, &timeinfo); // Convert to struct tm without blocking

    // Check if the year is reasonable (greater than 1970)
    // If it's 1970, it means the GPS hasn't synced the RTC yet.
    if (timeinfo.tm_year < (2025 - 1900)) { 
        timeinfo.tm_hour = 0;
        timeinfo.tm_min = 0;
        timeinfo.tm_sec = 0;
    }

    int h = timeinfo.tm_hour;
    int m = timeinfo.tm_min;
    int s = timeinfo.tm_sec;

        canvas.fillSprite(0x0000);
        int cx = 120, cy = 120;

        // --- Draw Clock Face ---
        for (int i = 0; i < 24; i++) {
            float angle = (i * 15 - 90) * 0.0174533f;
            float cosA = cos(angle);
            float sinA = sin(angle);
            
            // 1. SHORT TICK MARKS
            int tickLen = (i % 6 == 0) ? 8 : 4;
            canvas.drawLine(cx + cosA * 119, cy + sinA * 119, 
                            cx + cosA * (119 - tickLen), cy + sinA * (119 - tickLen), 0x7BEF);
            
            // 2. REPOSITIONED NUMERALS
            canvas.setTextDatum(middle_center);
            canvas.setTextColor(0xFFFF);
            
            if (i % 3 == 0) {
                // Use the standard 9pt Bold font for major hours
                canvas.setFont(&fonts::FreeSansBold9pt7b);
                canvas.drawNumber(i, cx + cosA * 95, cy + sinA * 95);
            } else {
                // Use the built-in GLCD font (Font 0) for minor hours - very compact!
                canvas.setTextFont(0); 
                canvas.setTextSize(1); // Smallest scale
                canvas.drawNumber(i, cx + cosA * 98, cy + sinA * 98);
            }
        }

        // --- Hand Math ---
        float hAng = (h * 15 + m * 0.25f - 90) * 0.0174533f;
        float mAng = (m * 6 - 90) * 0.0174533f;
        float sAng = (s * 6 - 90) * 0.0174533f;

        // 1. Hour Hand (Reaches the numbers)
        int hx = cx + cos(hAng) * 85; 
        int hy = cy + sin(hAng) * 85;
        canvas.fillTriangle(cx + cos(hAng+0.12)*12, cy + sin(hAng+0.12)*12, 
                            cx + cos(hAng-0.12)*12, cy + sin(hAng-0.12)*12, 
                            hx, hy, 0xFFFF);

        // 2. Minute Hand (Cyan)
        canvas.drawWideLine(cx, cy, cx + cos(mAng)*110, cy + sin(mAng)*110, 2, 0x07FF);

        // 3. Second Hand (Red)
        canvas.drawLine(cx, cy, cx + cos(sAng)*118, cy + sin(sAng)*118, 0xF800);
        
        // Center Hub
        canvas.fillCircle(cx, cy, 4, 0x7BEF);
        canvas.drawCircle(cx, cy, 4, 0xFFFF);
        myClock.render(120, 85); 

        canvas.pushSprite(0, 0);
        Serial.println("END");
    }


    #include "Clock.h"

// 1. Define Rules (Israel, Europe, USA, etc.)
// Israel: Friday before last Sunday of March to last Sunday of October
TimeChangeRule isrDST = {"IDT", Fri, Last, Mar, 2, 180}; 
TimeChangeRule isrStd = {"IST", Sun, Last, Oct, 2, 120}; 
Timezone tzIsrael(isrDST, isrStd);

// Central Europe: Last Sunday of March to last Sunday of October
TimeChangeRule ceDST = {"CEST", Sun, Last, Mar, 2, 120}; 
TimeChangeRule ceStd = {"CET", Sun, Last, Oct, 3, 60}; 
Timezone tzCentralEurope(ceDST, ceStd);


// Eastern Europe (EET/EEST) - Ukraine, Romania, Greece, etc.
TimeChangeRule eeDST = {"EEST", Sun, Last, Mar, 3, 180}; 
TimeChangeRule eeStd = {"EET", Sun, Last, Oct, 4, 120}; 
Timezone tzEasternEurope(eeDST, eeStd);

// East Asia - Japan (JST) - No DST
TimeChangeRule jpStd = {"JST", Sun, Last, Mar, 0, 540}; // UTC +9
Timezone tzJapan(jpStd, jpStd);

// East Asia - China (CST) - No DST
TimeChangeRule cnStd = {"CST", Sun, Last, Mar, 0, 480}; // UTC +8
Timezone tzChina(cnStd, cnStd);

// --- FULL US TIMEZONES ---

// Eastern Time (UTC-5 / UTC-4)
TimeChangeRule usEDT = {"EDT", Sun, Second, Mar, 2, -240};
TimeChangeRule usEST = {"EST", Sun, First, Nov, 2, -300};
Timezone tzEasternUS(usEDT, usEST);

// Central Time (UTC-6 / UTC-5)
TimeChangeRule usCDT = {"CDT", Sun, Second, Mar, 2, -300};
TimeChangeRule usCST = {"CST", Sun, First, Nov, 2, -360};
Timezone tzCentralUS(usCDT, usCST);

// Mountain Time (UTC-7 / UTC-6)
TimeChangeRule usMDT = {"MDT", Sun, Second, Mar, 2, -360};
TimeChangeRule usMST = {"MST", Sun, First, Nov, 2, -420};
Timezone tzMountainUS(usMDT, usMST);

// Pacific Time (UTC-8 / UTC-7)
TimeChangeRule usPDT = {"PDT", Sun, Second, Mar, 2, -420};
TimeChangeRule usPST = {"PST", Sun, First, Nov, 2, -480};
Timezone tzPacificUS(usPDT, usPST);



// UTC (No offset)
TimeChangeRule utcRule = {"UTC", Sun, Last, Mar, 0, 0}; 
Timezone tzUTC(utcRule, utcRule);

FlightClock::FlightClock() : _activeTZ(&tzIsrael), _currentTZID(1) {}

void FlightClock::begin() {
    Preferences prefs;
    prefs.begin("clock", true); // Read-only mode
    _currentTZID = prefs.getInt("tz_id", 1); // Default to Israel (1)
    _setTZByID(_currentTZID);
    prefs.end();
}

void FlightClock::_setTZByID(int id) {
    switch(id) {
        case 1: _activeTZ = &tzIsrael; break;
        case 2: _activeTZ = &tzCentralEurope; break;
        case 3: _activeTZ = &tzEasternUS; break;
        case 4: _activeTZ = &tzEasternEurope; break;
        case 5: _activeTZ = &tzCentralUS; break;
        case 6: _activeTZ = &tzChina; break;
        case 7: _activeTZ = &tzJapan; break;
        case 8: _activeTZ = &tzMountainUS; break;
        case 9: _activeTZ = &tzPacificUS; break;
        default: _activeTZ = &tzUTC; break;
    }
}

void FlightClock::updateFromGPS(float lat, float lon) {
    int newID = 0; // Default UTC

    // 1. ISRAEL
    if (lat > 29.0 && lat < 34.0 && lon > 34.0 && lon < 36.0) newID = 1;
    
    // 2. CENTRAL/EASTERN EUROPE
    else if (lat > 35.0 && lat < 65.0 && lon > -10.0 && lon < 25.0) newID = 2;
    else if (lat > 34.0 && lat < 70.0 && lon > 25.0 && lon < 45.0) newID = 4;

    // 3. USA EASTERN (Approx. -67 to -81 Lon)
    else if (lat > 24.0 && lat < 48.0 && lon > -81.0 && lon < -67.0) newID = 3;

    // 4. USA CENTRAL (Approx. -81 to -103 Lon)
    else if (lat > 25.0 && lat < 49.0 && lon > -103.0 && lon < -81.0) newID = 5;

    // 5. USA MOUNTAIN (Approx. -103 to -115 Lon)
    else if (lat > 31.0 && lat < 49.0 && lon > -115.0 && lon < -103.0) newID = 8;

    // 6. USA PACIFIC (Approx. -115 to -125 Lon)
    else if (lat > 32.0 && lat < 49.0 && lon > -125.0 && lon < -115.0) newID = 9;

    // 7. EAST ASIA / JAPAN
    else if (lat > 18.0 && lat < 53.0 && lon > 73.0 && lon < 135.0) newID = 6;
    else if (lat > 30.0 && lat < 45.0 && lon > 128.0 && lon < 146.0) newID = 7;

    if (newID != _currentTZID) {
        _currentTZID = newID;
        _setTZByID(newID);
        
        Preferences prefs;
        prefs.begin("clock", false);
        prefs.putInt("tz_id", newID);
        prefs.end();
    }
}

void FlightClock::render(int x, int y,int color) {
    time_t now = time(nullptr);
    if (now < 1000000) return; // Wait for GPS sync

    TimeChangeRule *tcr;
    time_t local = _activeTZ->toLocal(now, &tcr);

    int h = hour(local);
    int m = minute(local);
    int s = second(local);

    canvas.setFont(&fonts::Font7);
    canvas.setTextColor(color); 
    canvas.setTextDatum(middle_center); // Centered on the colon

    char timeStr[6];
    canvas.setTextColor(0x2124); //dark grey
    sprintf(timeStr, "%02d:%02d", 88, 88);
    canvas.drawString(timeStr, x, y);

    // Blink logic: if seconds are even, show colon, else space
    canvas.setTextColor(color); 
    if (s % 2 == 0) {
        sprintf(timeStr, "%02d:%02d", h, m);
    } else {
        sprintf(timeStr, "%02d %02d", h, m);
    }

    // Since text is middle_centered, (x, y) is now the colon location
    canvas.drawString(timeStr, x, y);

    // Optional: Keep the Zone label below the clock
    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(0xFFFF);
    canvas.setTextDatum(top_center); // Align label under the center
    canvas.drawString(tcr->abbrev, x, y + 15);
}