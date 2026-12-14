#include "Clock.h"
#include <time.h>

// 1. Define Rules (Israel, Europe, USA, Asia, UTC)
TimeChangeRule isrDST = {"IDT", Fri, Last, Mar, 2, 180};
TimeChangeRule isrStd = {"IST", Sun, Last, Oct, 2, 120};
Timezone tzIsrael(isrDST, isrStd);

TimeChangeRule ceDST = {"CEST", Sun, Last, Mar, 2, 120};
TimeChangeRule ceStd = {"CET", Sun, Last, Oct, 3, 60};
Timezone tzCentralEurope(ceDST, ceStd);

TimeChangeRule eeDST = {"EEST", Sun, Last, Mar, 3, 180};
TimeChangeRule eeStd = {"EET", Sun, Last, Oct, 4, 120};
Timezone tzEasternEurope(eeDST, eeStd);

TimeChangeRule jpStd = {"JST", Sun, Last, Mar, 0, 540}; // UTC +9
Timezone tzJapan(jpStd, jpStd);

TimeChangeRule cnStd = {"CST", Sun, Last, Mar, 0, 480}; // UTC +8
Timezone tzChina(cnStd, cnStd);

TimeChangeRule usEDT = {"EDT", Sun, Second, Mar, 2, -240};
TimeChangeRule usEST = {"EST", Sun, First, Nov, 2, -300};
Timezone tzEasternUS(usEDT, usEST);

TimeChangeRule usCDT = {"CDT", Sun, Second, Mar, 2, -300};
TimeChangeRule usCST = {"CST", Sun, First, Nov, 2, -360};
Timezone tzCentralUS(usCDT, usCST);

TimeChangeRule usMDT = {"MDT", Sun, Second, Mar, 2, -360};
TimeChangeRule usMST = {"MST", Sun, First, Nov, 2, -420};
Timezone tzMountainUS(usMDT, usMST);

TimeChangeRule usPDT = {"PDT", Sun, Second, Mar, 2, -420};
TimeChangeRule usPST = {"PST", Sun, First, Nov, 2, -480};
Timezone tzPacificUS(usPDT, usPST);

TimeChangeRule utcRule = {"UTC", Sun, Last, Mar, 0, 0};
Timezone tzUTC(utcRule, utcRule);

FlightClock::FlightClock() : _activeTZ(&tzIsrael), _currentTZID(1) {}

void FlightClock::begin() {
    Preferences p;
    if (p.begin("clock", true)) {
        _currentTZID = p.getInt("tz_id", 1);
        p.end();
    } else {
        _currentTZID = 1;
    }
    _setTZByID(_currentTZID);
}

void FlightClock::_setTZByID(int id) {
    switch (id) {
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

time_t FlightClock::toLocalTime(time_t utcNow, TimeChangeRule **tcr) const {
    if (!_activeTZ) return utcNow;
    return _activeTZ->toLocal(utcNow, tcr);
}

void FlightClock::updateFromGPS(float lat, float lon) {
    int newID = 0; // Default UTC

    if (lat > 29.0f && lat < 34.0f && lon > 34.0f && lon < 36.0f) newID = 1;           // Israel
    else if (lat > 35.0f && lat < 65.0f && lon > -10.0f && lon < 25.0f) newID = 2;     // Central Europe
    else if (lat > 34.0f && lat < 70.0f && lon >= 25.0f && lon < 45.0f) newID = 4;     // Eastern Europe
    else if (lat > 24.0f && lat < 48.0f && lon > -81.0f && lon < -67.0f) newID = 3;    // USA Eastern
    else if (lat > 25.0f && lat < 49.0f && lon > -103.0f && lon <= -81.0f) newID = 5;  // USA Central
    else if (lat > 31.0f && lat < 49.0f && lon > -115.0f && lon <= -103.0f) newID = 8; // USA Mountain
    else if (lat > 32.0f && lat < 49.0f && lon > -125.0f && lon <= -115.0f) newID = 9; // USA Pacific
    else if (lat > 30.0f && lat < 46.0f && lon >= 129.0f && lon < 146.0f) newID = 7;   // Japan (checked before China!)
    else if (lat > 18.0f && lat < 53.0f && lon > 73.0f && lon < 129.0f) newID = 6;     // China

    if (newID != _currentTZID) {
        _currentTZID = newID;
        _setTZByID(newID);

        Preferences p;
        if (p.begin("clock", false)) {
            p.putInt("tz_id", newID);
            p.end();
        }
    }
}

void FlightClock::render(int x, int y, int color) {
    time_t now = time(nullptr);
    if (now < 1700000000) return; // Wait for valid GPS sync

    TimeChangeRule *tcr = nullptr;
    time_t local = toLocalTime(now, &tcr);

    int h = hour(local);
    int m = minute(local);
    int s = second(local);

    canvas.setFont(&fonts::Font7);
    canvas.setTextDatum(middle_center);

    char timeStr[6];
    canvas.setTextColor(0x2124); // dark grey ghost segments
    sprintf(timeStr, "%02d:%02d", 88, 88);
    canvas.drawString(timeStr, x, y);

    canvas.setTextColor(color);
    sprintf(timeStr, (s % 2 == 0) ? "%02d:%02d" : "%02d %02d", h, m);
    canvas.drawString(timeStr, x, y);

    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(0xFFFF);
    canvas.setTextDatum(top_center);
    canvas.drawString(tcr ? tcr->abbrev : "UTC", x, y + 15);
}

void renderClock() {
    time_t now;
    time(&now);

    int h = 0, m = 0, s = 0;
    if (now >= 1700000000) {
        // Use local timezone consistently for both analog hands and digital readout!
        time_t local = myClock.toLocalTime(now);
        h = hour(local);
        m = minute(local);
        s = second(local);
    }

    canvas.fillSprite(0x0000);
    int cx = 120, cy = 120;

    // --- Draw Clock Face (Visuals preserved 100%) ---
    for (int i = 0; i < 24; i++) {
        float angle = (i * 15 - 90) * 0.0174533f;
        float cosA = cosf(angle);
        float sinA = sinf(angle);

        int tickLen = (i % 6 == 0) ? 8 : 4;
        canvas.drawLine(cx + cosA * 119, cy + sinA * 119,
                        cx + cosA * (119 - tickLen), cy + sinA * (119 - tickLen), 0x7BEF);

        canvas.setTextDatum(middle_center);
        canvas.setTextColor(0xFFFF);

        if (i % 3 == 0) {
            canvas.setFont(&fonts::FreeSansBold9pt7b);
            canvas.drawNumber(i, cx + cosA * 95, cy + sinA * 95);
        } else {
            canvas.setTextFont(0);
            canvas.setTextSize(1);
            canvas.drawNumber(i, cx + cosA * 98, cy + sinA * 98);
        }
    }

    float hAng = (h * 15 + m * 0.25f - 90) * 0.0174533f;
    float mAng = (m * 6 - 90) * 0.0174533f;
    float sAng = (s * 6 - 90) * 0.0174533f;

    int hx = cx + cosf(hAng) * 85;
    int hy = cy + sinf(hAng) * 85;
    canvas.fillTriangle(cx + cosf(hAng + 0.12f) * 12, cy + sinf(hAng + 0.12f) * 12,
                        cx + cosf(hAng - 0.12f) * 12, cy + sinf(hAng - 0.12f) * 12,
                        hx, hy, 0xFFFF);

    canvas.drawWideLine(cx, cy, cx + cosf(mAng) * 110, cy + sinf(mAng) * 110, 2, 0x07FF);
    canvas.drawLine(cx, cy, cx + cosf(sAng) * 118, cy + sinf(sAng) * 118, 0xF800);

    canvas.fillCircle(cx, cy, 4, 0x7BEF);
    canvas.drawCircle(cx, cy, 4, 0xFFFF);
    myClock.render(120, 85);

    canvas.pushSprite(0, 0);
}
