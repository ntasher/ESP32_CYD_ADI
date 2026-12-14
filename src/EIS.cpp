#include "EIS.h"
#include "Display.h"
#include "Clock.h"
#include <time.h>
#include <sys/time.h>

// =========================================================================
// Helper: Draw Garmin GI 275 Red 'X' Box for Unavailable Sensor Data
// =========================================================================
static void drawEISRedX(int x, int y, int w, int h)
{
    canvas.fillRect(x, y, w, h, canvas.color565(35, 0, 0));
    canvas.drawRect(x, y, w, h, 0xF800);
    canvas.drawLine(x, y, x + w - 1, y + h - 1, 0xF800);
    canvas.drawLine(x + w - 1, y, x, y + h - 1, 0xF800);
}

// =========================================================================
// Helper: Draw Garmin GI 275 Top Dial White Arc (11 o'clock to 3 o'clock = 120 deg)
// =========================================================================
static void drawTopDialArc(int cx, int cy, int r, float frac, bool showPointer)
{
    // Sweeping angle: 240 deg (11 o'clock) through 270 deg (12 o'clock) to 360 deg (3 o'clock) = 120 deg span
    const float START_DEG = 240.0f;
    const float SPAN_DEG  = 120.0f;
    const float END_DEG   = START_DEG + SPAN_DEG;
    
    frac = constrain(frac, 0.0f, 1.0f);
    float currentDeg = START_DEG + frac * SPAN_DEG;

    // 1. Clean 2px Fixed White Arc Track
    for (float deg = START_DEG; deg <= END_DEG; deg += 0.8f) {
        float rad = deg * 0.0174533f;
        float cosA = cos(rad);
        float sinA = sin(rad);
        canvas.drawPixel(cx + (int)(cosA * r), cy + (int)(sinA * r), 0xFFFF);
        canvas.drawPixel(cx + (int)(cosA * (r + 1)), cy + (int)(sinA * (r + 1)), 0xFFFF);
    }

    // 2. White End Ticks (11 o'clock and 3 o'clock)
    float startRad = START_DEG * 0.0174533f;
    float endRad   = END_DEG * 0.0174533f;
    canvas.drawLine(cx + (int)(cos(startRad) * (r - 3)), cy + (int)(sin(startRad) * (r - 3)),
                    cx + (int)(cos(startRad) * (r + 4)), cy + (int)(sin(startRad) * (r + 4)), 0xFFFF);
    canvas.drawLine(cx + (int)(cos(endRad) * (r - 3)), cy + (int)(sin(endRad) * (r - 3)),
                    cx + (int)(cos(endRad) * (r + 4)), cy + (int)(sin(endRad) * (r + 4)), 0xFFFF);

    // 3. Downward/Inward Pointing Solid White Triangle Pointer on the Arc
    if (showPointer) {
        float ptrRad = currentDeg * 0.0174533f;
        float cosP = cos(ptrRad);
        float sinP = sin(ptrRad);
        float perpX = -sinP;
        float perpY = cosP;

        // Tip points inward toward the center
        int tipX = cx + (int)(cosP * (r - 2));
        int tipY = cy + (int)(sinP * (r - 2));
        int b1X  = cx + (int)(cosP * (r + 6)) + (int)(perpX * 3);
        int b1Y  = cy + (int)(sinP * (r + 6)) + (int)(perpY * 3);
        int b2X  = cx + (int)(cosP * (r + 6)) - (int)(perpX * 3);
        int b2Y  = cy + (int)(sinP * (r + 6)) - (int)(perpY * 3);
        canvas.fillTriangle(tipX, tipY, b1X, b1Y, b2X, b2Y, 0xFFFF);
    }
}

// =========================================================================
// Helper: Draw Garmin GI 275 Horizontal Slider Row (3 Rows Layout)
// =========================================================================
static void drawSliderRow(int y, const char *label, const char *valStr, const char *unit, float frac, int sliderType, bool valid)
{
    frac = constrain(frac, 0.0f, 1.0f);

    // 1. Left Label (White)
    canvas.setFont(&fonts::Font0);
    canvas.setTextDatum(middle_left);
    canvas.setTextColor(0xFFFF);
    canvas.drawString(label, 122, y + 14);

    // 2. Center Slider Track (X: 142 to 178, W = 36)
    int trackX = 142;
    int trackW = 36;
    int trackY = y + 14;

    // White baseline track
    canvas.drawFastHLine(trackX, trackY, trackW, 0xFFFF);

    if (sliderType == 0) {
        // Type 0: Left Red tick, Middle Green bar, Right Red tick (Oil P style)
        canvas.fillRect(trackX, trackY - 3, 3, 7, 0xF800); // Left Red
        canvas.fillRect(trackX + 10, trackY - 2, 16, 5, 0x07E0); // Green normal zone
        canvas.fillRect(trackX + trackW - 3, trackY - 3, 3, 7, 0xF800); // Right Red
    } else if (sliderType == 1) {
        // Type 1: Left White cap, Long Green bar, Right Red block (Oil T style)
        canvas.fillRect(trackX, trackY - 3, 2, 7, 0xFFFF);
        canvas.fillRect(trackX + 2, trackY - 2, 26, 5, 0x07E0);
        canvas.fillRect(trackX + 28, trackY - 3, 6, 7, 0xF800);
    } else {
        // Type 2: Left Red tick, Green bar, Right Red tick (Fuel P style)
        canvas.fillRect(trackX, trackY - 3, 3, 7, 0xF800);
        canvas.fillRect(trackX + 8, trackY - 2, 20, 5, 0x07E0);
        canvas.fillRect(trackX + trackW - 3, trackY - 3, 3, 7, 0xF800);
    }

    if (valid) {
        // Downward Pointing White Triangle Cursor
        int ptrX = trackX + (int)(frac * trackW);
        ptrX = constrain(ptrX, trackX, trackX + trackW);
        canvas.fillTriangle(ptrX, trackY, ptrX - 3, trackY - 6, ptrX + 3, trackY - 6, 0xFFFF);

        // 3. Right Value (Bold White) & Unit
        canvas.setFont(&fonts::FreeSansBold9pt7b);
        canvas.setTextDatum(top_right);
        canvas.setTextColor(0xFFFF);
        canvas.drawString(valStr, 214, y + 4);

        canvas.setFont(&fonts::Font0);
        canvas.setTextDatum(top_right);
        canvas.setTextColor(canvas.color565(180, 190, 205));
        canvas.drawString(unit, 214, y + 20);
    } else {
        // Red X over the readout
        drawEISRedX(184, y + 4, 34, 22);
    }
}

// =========================================================================
// Main EIS Rendering Routine (Garmin GI 275 Exact Replica)
// =========================================================================
void renderEIS(const FlightData &data)
{
    // 1. Fetch Current UTC & Israel Local Time
    time_t now;
    time(&now);

    // GPS Time is valid only when valid real-world broadcast (>= 2025) is received and clock is synced
    bool hasGpsTime = ((gps.time.isValid() && gps.date.isValid() && gps.date.year() >= 2025 && gps.time.age() < 15000) ||
                       (data.gpsValid && gps.date.year() >= 2025)) && (now >= 1700000000);

    // UTC (Zulu) Time
    struct tm utcTimeinfo;
    gmtime_r(&now, &utcTimeinfo);
    int utcHour   = utcTimeinfo.tm_hour;
    int utcMinute = utcTimeinfo.tm_min;
    int utcSecond = utcTimeinfo.tm_sec;

    // Israel Local Time (DST-Aware using tzIsrael)
    TimeChangeRule *tcr;
    time_t isrEpoch = tzIsrael.toLocal(now, &tcr);
    struct tm isrTimeinfo;
    gmtime_r(&isrEpoch, &isrTimeinfo);
    int isrHour  = isrTimeinfo.tm_hour;
    int isrYear  = isrTimeinfo.tm_year + 1900;
    int isrMonth = isrTimeinfo.tm_mon + 1; // 1-12
    int isrDay   = isrTimeinfo.tm_mday;    // 1-31

    // Smooth second counter (advances continuously from system timer or GPS)
    uint32_t m = millis();
    int liveSecond = hasGpsTime ? utcSecond : ((m / 1000) % 60);
    float msFrac = (float)(m % 1000) / 1000.0f;
    float secFrac = ((float)liveSecond + msFrac) / 60.0f;

    // 2. Fetch Accelerations (Absolute Gs)
    SensorState hw = getSensorState();
    float accX = abs(hw.accX);
    float accY = abs(hw.accY);
    if (accX > 2.0f) accX = 2.0f;
    if (accY > 2.0f) accY = 2.0f;

    // 3. Clear Screen to Solid Jet Black
    canvas.fillSprite(0x0000);

    // =========================================================================
    // SECTION 1: TOP SECTION (POWER 75%, SEC Dial, UTF/UTC Dial) (Y: 0 to 70)
    // =========================================================================
    // --- CENTER TOP: "POWER 75%" (Compact) ---
    canvas.setFont(&fonts::Font0);
    canvas.setTextDatum(top_center);
    canvas.setTextColor(0xFFFF);
    canvas.drawString("POWER", 120, 3);
    canvas.drawString("75%", 120, 12);

    // --- TOP LEFT GAUGE: "SEC" -> Seconds (0..59) ---
    // Arc center moved 15px left and 5px down: CX=71, CY=51, R=33
    drawTopDialArc(71, 51, 33, secFrac, true);

    canvas.setFont(&fonts::Font0);
    canvas.setTextDatum(top_center);
    canvas.setTextColor(0xFFFF);
    canvas.drawString("SEC", 78, 25); // Label changed to "SEC" and lowered 3px

    // Digital readout: Seconds with decimal (+20% size, shifted 10px right to X=70)
    char manBuf[12];
    sprintf(manBuf, "%02d.%1d", liveSecond, (int)(msFrac * 10));
    canvas.setFont(&fonts::FreeSansBold12pt7b);
    canvas.setTextSize(1.2f, 1.2f); // 20% larger
    canvas.setTextDatum(middle_center);
    canvas.setTextColor(0xFFFF);
    canvas.drawString(manBuf, 70, 50);
    canvas.setTextSize(1.0f, 1.0f); // Reset text size

    // Unit "IN"
    canvas.setFont(&fonts::Font0);
    canvas.setTextDatum(bottom_left);
    canvas.setTextColor(0xFFFF);
    canvas.drawString("IN", 94, 58);

    // --- TOP RIGHT GAUGE: "UTF" -> HHMM Zulu Time (No Colon) ---
    // Arc center moved 15px left and 5px down: CX=161, CY=51, R=33
    float timeFrac = (float)(utcHour * 60 + utcMinute) / 1440.0f;
    drawTopDialArc(161, 51, 33, timeFrac, hasGpsTime);

    canvas.setFont(&fonts::Font0);
    canvas.setTextDatum(top_center);
    canvas.setTextColor(0xFFFF);
    canvas.drawString("UTF", 168, 25); // Label changed to "UTF" and lowered 3px

    if (hasGpsTime) {
        char timeBuf[12];
        sprintf(timeBuf, "%02d%02d", utcHour, utcMinute); // HHMM with no colon
        canvas.setFont(&fonts::FreeSansBold12pt7b);
        canvas.setTextSize(1.2f, 1.2f); // 20% larger
        canvas.setTextDatum(middle_center);
        canvas.setTextColor(0xFFFF);
        canvas.drawString(timeBuf, 160, 50);
        canvas.setTextSize(1.0f, 1.0f); // Reset text size
    } else {
        // Red X over time value when GPS time is unavailable
        drawEISRedX(134, 38, 54, 24);
    }

    // =========================================================================
    // SECTION 2: WHITE STRUCTURAL DIVIDING LINES
    // =========================================================================
    // Top Horizontal White Line (Y = 70)
    canvas.drawFastHLine(16, 70, 208, 0xFFFF);
    canvas.drawFastHLine(16, 71, 208, 0xFFFF);

    // Center Vertical White Line (X = 118, Y: 70 to 174)
    canvas.drawFastVLine(118, 70, 104, 0xFFFF);

    // Bottom Horizontal White Line (Y = 174)
    canvas.drawFastHLine(16, 174, 208, 0xFFFF);
    canvas.drawFastHLine(16, 175, 208, 0xFFFF);

    // =========================================================================
    // SECTION 3: MIDDLE-LEFT (CHT°F / EGT°F / TIT°F CYLINDER BARGRAPH) (Y: 72 to 173)
    // =========================================================================
    // Header Row: CHT°F (white), EGT°F (white), TIT°F (white)
    canvas.setFont(&fonts::Font0);
    canvas.setTextDatum(top_left);
    canvas.setTextColor(0xFFFF);
    canvas.drawString("CHT\xf7""F", 20, 74);
    canvas.drawString("EGT\xf7""F", 54, 74);
    canvas.drawString("TIT\xf7""F", 88, 74);

    if (hasGpsTime) {
        // Header Values: Green HH (Israel Local Hour), Cyan MM (UTC Min), White SS (UTC Sec)
        char chtBuf[8], egtBuf[8], titBuf[8];
        sprintf(chtBuf, "%02d", isrHour);
        sprintf(egtBuf, "%02d", utcMinute);
        sprintf(titBuf, "%02d", utcSecond);

        canvas.setFont(&fonts::FreeSansBold9pt7b);
        canvas.setTextDatum(top_left);
        canvas.setTextColor(0x07E0); // Bright Green (Israel Local Hour)
        canvas.drawString(chtBuf, 22, 84);

        canvas.setTextColor(canvas.color565(80, 180, 255)); // Bright Sky Cyan (Minutes)
        canvas.drawString(egtBuf, 56, 84);

        canvas.setTextColor(0xFFFF); // White (Seconds)
        canvas.drawString(titBuf, 90, 84);
    } else {
        // Red X over CHT/EGT/TIT time numeric header row
        drawEISRedX(18, 83, 94, 20);
    }

    // CHT Red Reference Line & Label on Far Left
    canvas.setFont(&fonts::Font0);
    canvas.setTextDatum(middle_left);
    canvas.setTextColor(0xFFFF);
    canvas.drawString("CHT", 14, 118);
    canvas.drawFastHLine(28, 118, 72, 0xF800); // Red limit line across CHT bars

    // Cylinder Bargraph (6 Cylinders with paired Green CHT + Cyan EGT, plus 1 TIT White bar)
    int cylStartX = 30;
    int colBaseY  = 155;
    const int MAX_BAR_H = 46;
    float t = (float)m / 1000.0f;

    uint16_t cChtGreen = 0x07E0;
    uint16_t cEgtCyan  = canvas.color565(80, 180, 255);

    for (int c = 0; c < 6; c++) {
        int cx = cylStartX + c * 12;

        // Multi-harmonic wavy calculation
        float waveCht = sin(t * 1.5f + c * 0.85f);
        float waveEgt = cos(t * 2.2f - c * 0.55f);
        float normCht = 0.50f + 0.22f * waveCht + (accX * 0.08f);
        float normEgt = 0.65f + 0.20f * waveEgt + (accY * 0.08f);

        normCht = constrain(normCht, 0.20f, 0.95f);
        normEgt = constrain(normEgt, 0.30f, 0.98f);

        int chtH = (int)(normCht * MAX_BAR_H);
        int egtH = (int)(normEgt * MAX_BAR_H);

        // Draw CHT Green Bar (width 4)
        canvas.fillRect(cx, colBaseY - chtH, 4, chtH, cChtGreen);

        // Draw EGT Cyan Bar (width 4, next to CHT)
        canvas.fillRect(cx + 5, colBaseY - egtH, 4, egtH, cEgtCyan);

        // Bottom Cylinder Number
        canvas.setFont(&fonts::Font0);
        canvas.setTextDatum(top_center);
        canvas.setTextColor(0xFFFF);
        char cStr[2];
        cStr[0] = (c + 1) + '0';
        cStr[1] = '\0';
        canvas.drawString(cStr, cx + 4, colBaseY + 2);
    }

    // 7th Column: TIT White Bar (Turbine Inlet Temp)
    int titX = cylStartX + 6 * 12 + 2;
    float normTit = 0.72f + 0.15f * sin(t * 1.8f);
    int titH = (int)(normTit * MAX_BAR_H);
    canvas.fillRect(titX, colBaseY - titH, 5, titH, 0xFFFF);

    canvas.setFont(&fonts::Font0);
    canvas.setTextDatum(top_center);
    canvas.setTextColor(0xFFFF);
    canvas.drawString("T", titX + 2, colBaseY + 2);

    // Hottest Cylinder [H] Indicator Badge (Cyan Box with 'H')
    canvas.drawRect(18, colBaseY + 1, 8, 9, canvas.color565(80, 180, 255));
    canvas.setFont(&fonts::Font0);
    canvas.setTextDatum(middle_center);
    canvas.setTextColor(canvas.color565(80, 180, 255));
    canvas.drawString("H", 22, colBaseY + 5);

    // Small highlight dashes under Cyl 3 & 5
    canvas.drawFastHLine(cylStartX + 2 * 12 + 1, colBaseY + 10, 7, canvas.color565(80, 180, 255)); // Cyan dash under 3
    canvas.drawFastHLine(cylStartX + 4 * 12 + 1, colBaseY + 10, 7, 0x07E0);                         // Green dash under 5

    // =========================================================================
    // SECTION 4: MIDDLE-RIGHT (3 HORIZONTAL SLIDER ROWS FOR CALENDAR DATA)
    // =========================================================================
    // Row 1 ($Y: 71 to 104): Year 2-Digits (26 / YR)
    char yrBuf[8];
    sprintf(yrBuf, "%02d", isrYear % 100);
    drawSliderRow(71, "Oil P", yrBuf, "YR", (float)(isrYear % 100) / 99.0f, 0, hasGpsTime);
    canvas.drawFastHLine(118, 105, 106, canvas.color565(60, 65, 75));

    // Row 2 ($Y: 105 to 138): Month Numerical (8 / MO)
    char monBuf[8];
    sprintf(monBuf, "%d", isrMonth);
    drawSliderRow(105, "Oil T", monBuf, "MO", (float)isrMonth / 12.0f, 1, hasGpsTime);
    canvas.drawFastHLine(118, 139, 106, canvas.color565(60, 65, 75));

    // Row 3 ($Y: 139 to 173): Day Numerical (31 / DAY)
    char dayBuf[8];
    sprintf(dayBuf, "%d", isrDay);
    drawSliderRow(139, "Fuel P", dayBuf, "DAY", (float)isrDay / 31.0f, 2, hasGpsTime);

    // =========================================================================
    // SECTION 5: BOTTOM SECTION (ALT 10A, DUAL FUEL TANKS, BATT VOLTAGE) (Y: 175 to 240)
    // =========================================================================
    // --- LEFT: Current / Alt (10 A / ALT) ---
    canvas.setFont(&fonts::FreeSansBold12pt7b);
    canvas.setTextDatum(top_center);
    canvas.setTextColor(0xFFFF);
    canvas.drawString("10", 42, 178);

    canvas.setFont(&fonts::Font0);
    canvas.setTextDatum(bottom_left);
    canvas.setTextColor(0xFFFF);
    canvas.drawString("A", 58, 192);

    canvas.setTextDatum(top_center);
    canvas.drawString("ALT", 46, 200);

    // --- CENTER: DUAL FUEL TANKS (Seconds filling 0..59 / emptying 59..0) ---
    int tankY = 189, tankW = 10, tankH = 27;

    // Left Tank (Fills up 0 -> 59 seconds)
    float fuelLFrac = constrain((float)liveSecond / 59.0f, 0.0f, 1.0f);
    int fuelLH = (int)(fuelLFrac * (tankH - 5));

    canvas.setFont(&fonts::FreeSansBold9pt7b);
    canvas.setTextDatum(top_center);
    canvas.setTextColor(0xFFFF);
    char secLBuf[8];
    sprintf(secLBuf, "%02d", liveSecond);
    canvas.drawString(secLBuf, 96, 176);

    canvas.drawRect(91, tankY, tankW, tankH, 0xFFFF);
    canvas.fillRect(92, tankY + tankH - 4, tankW - 2, 3, 0xF800); // Red bottom zone
    if (fuelLH > 0) {
        canvas.fillRect(92, tankY + tankH - 4 - fuelLH, tankW - 2, fuelLH, canvas.color565(80, 180, 255)); // Cyan liquid
        canvas.drawFastHLine(91, tankY + tankH - 4 - fuelLH, tankW, 0xFFFF); // White level line
    }

    // Right Tank (Empties 59 -> 0 seconds)
    int secRemaining = 59 - liveSecond;
    float fuelRFrac = constrain((float)secRemaining / 59.0f, 0.0f, 1.0f);
    int fuelRH = (int)(fuelRFrac * (tankH - 5));

    char secRBuf[8];
    sprintf(secRBuf, "%02d", secRemaining);
    canvas.drawString(secRBuf, 144, 176);

    canvas.drawRect(139, tankY, tankW, tankH, 0xFFFF);
    canvas.fillRect(140, tankY + tankH - 4, tankW - 2, 3, 0xF800); // Red bottom zone
    if (fuelRH > 0) {
        canvas.fillRect(140, tankY + tankH - 4 - fuelRH, tankW - 2, fuelRH, canvas.color565(80, 180, 255)); // Cyan liquid
        canvas.drawFastHLine(139, tankY + tankH - 4 - fuelRH, tankW, 0xFFFF); // White level line
    }

    // "Fuel" & "GAL" Labels Below Tanks
    canvas.setFont(&fonts::FreeSansBold9pt7b);
    canvas.setTextDatum(top_center);
    canvas.setTextColor(0xFFFF);
    canvas.drawString("Fuel", 120, 194);

    canvas.setFont(&fonts::Font0);
    canvas.setTextDatum(top_center);
    canvas.setTextColor(canvas.color565(180, 190, 205));
    canvas.drawString("GAL", 120, 214);

    // --- RIGHT: Direct Sensed Battery Voltage (e.g. 4.2V) ---
    char batBuf[8];
    float vDisplay = (data.vbat > 0.1f && data.vbat <= 6.0f) ? data.vbat : 4.18f;
    sprintf(batBuf, "%.1f", vDisplay);
    canvas.setFont(&fonts::FreeSansBold12pt7b);
    canvas.setTextDatum(top_center);
    canvas.setTextColor(0xFFFF);
    canvas.drawString(batBuf, 188, 178);

    canvas.setFont(&fonts::Font0);
    canvas.setTextDatum(bottom_left);
    canvas.setTextColor(0xFFFF);
    canvas.drawString("V", 212, 192);

    canvas.setTextDatum(top_center);
    canvas.drawString("BATT", 194, 200);

    // =========================================================================
    // 5. PUSH FRAME TO DISPLAY BUFFER
    // =========================================================================
    tft.startWrite();
    canvas.pushSprite(0, 0);
    tft.endWrite();
}





