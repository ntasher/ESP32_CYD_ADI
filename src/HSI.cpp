#include "HSI.h"
#include <sys/time.h>
#include <time.h>

// --- HELPER STRUCT FOR 2D GEOMETRY ---
struct Point
{
    float x;
    float y;
};

// --- ROTATION HELPER ---
// Rotates a point around (0,0) by 'angleDeg' (Clockwise)
static Point rotatePoint(float x, float y, float angleDeg)
{
    float rad = angleDeg * 0.0174532925f; // DEG_TO_RAD
    float cosA = cos(rad);
    float sinA = sin(rad);

    return {
        x * cosA - y * sinA,
        x * sinA + y * cosA
    };
}

// --- HELPER: DRAW THICK ROTATED LINE SEGMENT ON WORLD SPRITE ---
static void drawThickRotatedSegment(int cx, int cy, float x1, float y1, float x2, float y2, float angleDeg, uint16_t col)
{
    Point r1 = rotatePoint(x1, y1, angleDeg);
    Point r2 = rotatePoint(x2, y2, angleDeg);
    world.drawLine(cx + (int)r1.x, cy + (int)r1.y, cx + (int)r2.x, cy + (int)r2.y, col);

    // 2px thickness offset perpendicular to line
    float dx = -(y2 - y1);
    float dy = (x2 - x1);
    float len = sqrtf(dx * dx + dy * dy);
    if (len > 0.001f)
    {
        dx = (dx / len) * 0.8f;
        dy = (dy / len) * 0.8f;
        Point r1b = rotatePoint(x1 + dx, y1 + dy, angleDeg);
        Point r2b = rotatePoint(x2 + dx, y2 + dy, angleDeg);
        world.drawLine(cx + (int)r1b.x, cy + (int)r1b.y, cx + (int)r2b.x, cy + (int)r2b.y, col);
    }
}

// --- HELPER: DRAW INDIVIDUAL CHARACTER ROTATED ON WORLD SPRITE ---
static void drawRotatedChar(int cx, int cy, char ch, float offsetX, float offsetY, float angleDeg, uint16_t col)
{
    auto drawSeg = [&](float x1, float y1, float x2, float y2) {
        drawThickRotatedSegment(cx, cy, x1 + offsetX, y1 + offsetY, x2 + offsetX, y2 + offsetY, angleDeg, col);
    };

    float w = 3.5f;
    float h = 5.5f;

    switch (ch)
    {
    case 'N':
        drawSeg(-w, -h, -w, h);
        drawSeg(-w, -h, w, h);
        drawSeg(w, -h, w, h);
        break;
    case 'E':
        drawSeg(w, -h, -w, -h);
        drawSeg(-w, -h, -w, h);
        drawSeg(-w, h, w, h);
        drawSeg(-w, 0, w * 0.6f, 0);
        break;
    case 'S':
        drawSeg(w, -h, -w, -h);
        drawSeg(-w, -h, -w, 0);
        drawSeg(-w, 0, w, 0);
        drawSeg(w, 0, w, h);
        drawSeg(w, h, -w, h);
        break;
    case 'W':
        drawSeg(-w, -h, -w * 0.6f, h);
        drawSeg(-w * 0.6f, h, 0, -h * 0.2f);
        drawSeg(0, -h * 0.2f, w * 0.6f, h);
        drawSeg(w * 0.6f, h, w, -h);
        break;
    case '0':
        drawSeg(-w, -h, w, -h);
        drawSeg(w, -h, w, h);
        drawSeg(w, h, -w, h);
        drawSeg(-w, h, -w, -h);
        break;
    case '1':
        drawSeg(-1.5f, -h + 2.0f, 0, -h);
        drawSeg(0, -h, 0, h);
        drawSeg(-2.0f, h, 2.0f, h);
        break;
    case '2':
        drawSeg(-w, -h, w, -h);
        drawSeg(w, -h, w, 0);
        drawSeg(w, 0, -w, h);
        drawSeg(-w, h, w, h);
        break;
    case '3':
        drawSeg(-w, -h, w, -h);
        drawSeg(w, -h, w, 0);
        drawSeg(w, 0, -w * 0.3f, 0);
        drawSeg(w, 0, w, h);
        drawSeg(w, h, -w, h);
        break;
    case '4':
        drawSeg(-w, -h, -w, 0);
        drawSeg(-w, 0, w, 0);
        drawSeg(w * 0.5f, -h, w * 0.5f, h);
        break;
    case '5':
        drawSeg(w, -h, -w, -h);
        drawSeg(-w, -h, -w, 0);
        drawSeg(-w, 0, w, 0);
        drawSeg(w, 0, w, h);
        drawSeg(w, h, -w, h);
        break;
    case '6':
        drawSeg(w, -h, -w, -h);
        drawSeg(-w, -h, -w, h);
        drawSeg(-w, h, w, h);
        drawSeg(w, h, w, 0);
        drawSeg(w, 0, -w, 0);
        break;
    }
}

// --- HELPER: DRAW STRING LABEL ROTATED ON WORLD SPRITE ---
static void drawRotatedLabel(int cx, int cy, const char *str, float angleDeg, uint16_t col)
{
    int len = strlen(str);
    if (len == 1)
    {
        drawRotatedChar(cx, cy, str[0], 0, 0, angleDeg, col);
    }
    else if (len == 2)
    {
        drawRotatedChar(cx, cy, str[0], -4.5f, 0, angleDeg, col);
        drawRotatedChar(cx, cy, str[1], +4.5f, 0, angleDeg, col);
    }
}

// --- HELPER: DRAW NUMBER WITH SMALL HOLLOW DEGREE CIRCLE ---
static void drawDegreeText(int x, int y, int degVal, const GFXfont *font, uint16_t col, int degOffsetY = -6)
{
    char buf[8];
    sprintf(buf, "%03d", (degVal % 360 + 360) % 360);
    canvas.setFont(font);
    canvas.setTextColor(col);
    canvas.setTextDatum(middle_center);
    int xOff = (font == &fonts::FreeSansBold12pt7b) ? -3 : -2;
    canvas.drawString(buf, x + xOff, y);

    int textW = canvas.textWidth(buf);
    int circX = (x + xOff) + (textW / 2) + 3;
    int circY = y + degOffsetY;
    canvas.drawCircle(circX, circY, 2, col);
}

// =========================================================================
// Garmin GI 275 Authentic HSI Rendering Engine
// =========================================================================
void renderHSI2(float heading, float track, float speed)
{
    // Normalise angles
    while (heading < 0.0f) heading += 360.0f;
    while (heading >= 360.0f) heading -= 360.0f;
    while (track < 0.0f) track += 360.0f;
    while (track >= 360.0f) track -= 360.0f;

    // Sub-second precision time synchronization using gettimeofday (smooth continuous sweep)
    struct timeval tv;
    gettimeofday(&tv, NULL);
    struct tm timeinfo;
    localtime_r(&tv.tv_sec, &timeinfo);
    float currentSec = (float)timeinfo.tm_sec + ((float)tv.tv_usec / 1000000.0f);

    // VOR Needle course driven by current minutes: (00 min = 0 deg, 10 min = 60 deg, etc.)
    float vorCourse = ((float)timeinfo.tm_min + (currentSec / 60.0f)) * 6.0f;
    while (vorCourse >= 360.0f) vorCourse -= 360.0f;
    float relCourse = vorCourse - heading;

    // VOR CDI Deflection driven smoothly across scale dots (-44px to +44px)
    float deflection = -44.0f + (currentSec / 60.0f) * 88.0f;

    // Palette
    const uint16_t cGarminGreen = 0x07E0; // Bright Vibrant Green
    const uint16_t cGarminCyan  = 0x07FF; // Bright Lubber & Selected HDG Cyan
    const uint16_t cGarminMag   = 0xF81F; // Garmin Magenta Track & Bug
    const uint16_t cHeadingBg   = canvas.color565(0x52, 0x51, 0x52); // GI 275 RGB #525152 Box Fill
    const uint16_t cBorder      = 0xFFFF; // Pure White Border
    const uint16_t cSoftKeyBg   = canvas.color565(16, 20, 26);

    // 1. Clear Frame Buffers
    canvas.fillSprite(0x0000);
    world.fillSprite(0x0000);

    // 2. Draw Compass Ticks on 'world' sprite
    for (int i = 0; i < 360; i += 5)
    {
        float rad = (i - 90) * 0.0174533f;
        int tickLen = (i % 30 == 0) ? 14 : ((i % 10 == 0) ? 9 : 5);
        world.drawLine(120 + (int)(cos(rad) * 118), 120 + (int)(sin(rad) * 118),
                       120 + (int)(cos(rad) * (118 - tickLen)), 120 + (int)(sin(rad) * (118 - tickLen)), 0xFFFF);
    }

    // 3. Draw Direction Labels (N, 3, 6, E, 12, 15, S, 21, 24, W, 30, 33) 5px closer to ticks (R=93.0)
    const char *labels[] = {"N", "3", "6", "E", "12", "15", "S", "21", "24", "W", "30", "33"};
    for (int i = 0; i < 360; i += 30)
    {
        float rad = (i - 90) * 0.0174533f;
        int lx = 120 + (int)(cos(rad) * 93.0f);
        int ly = 120 + (int)(sin(rad) * 93.0f);
        drawRotatedLabel(lx, ly, labels[i / 30], (float)i, 0xFFFF);
    }

    // --- TRACK DIAMOND / POINTER (MAGENTA) ON COMPASS CARD ---
    float trackRad = (track - 90) * 0.0174533f;
    int diamondDist = 118;
    Point d1 = {(float)cos(trackRad) * diamondDist, (float)sin(trackRad) * diamondDist};
    Point d2 = {(float)cos(trackRad) * (diamondDist - 10), (float)sin(trackRad) * (diamondDist - 10)};
    Point d3 = {(float)cos(trackRad + 0.045f) * (diamondDist - 5), (float)sin(trackRad + 0.045f) * (diamondDist - 5)};
    Point d4 = {(float)cos(trackRad - 0.045f) * (diamondDist - 5), (float)sin(trackRad - 0.045f) * (diamondDist - 5)};

    world.fillTriangle(120 + d1.x, 120 + d1.y, 120 + d3.x, 120 + d3.y, 120 + d2.x, 120 + d2.y, cGarminMag);
    world.fillTriangle(120 + d1.x, 120 + d1.y, 120 + d4.x, 120 + d4.y, 120 + d2.x, 120 + d2.y, cGarminMag);

    // 4. Rotate Complete Compass Rose onto Canvas by -heading
    world.setPivot(120, 120);
    canvas.setPivot(120, 120);
    world.pushRotated(&canvas, -heading);

    // 5. DRAW COURSE NEEDLE & CDI (GARMIN VIBRANT GREEN)
    int centerX = 120;
    int centerY = 120;
    float needleRadius = 106.0f;

    auto rotP = [&](Point p) { return rotatePoint(p.x, p.y, relCourse); };
    auto drawQuad = [&](Point a, Point b, Point c, Point d, uint16_t col)
    {
        Point pa = rotP(a), pb = rotP(b), pc = rotP(c), pd = rotP(d);
        canvas.fillTriangle(centerX + pa.x, centerY + pa.y, centerX + pb.x, centerY + pb.y, centerX + pc.x, centerY + pc.y, col);
        canvas.fillTriangle(centerX + pa.x, centerY + pa.y, centerX + pb.x, centerY + pb.y, centerX + pc.x, centerY + pc.y, col);
    };

    // A. Course Arrowhead (Head with FLAT WIDE BASE & SHALLOWER TIP: height = 9px, base width = 26px)
    float arrowH = 9.0f;
    Point tip   = {0.0f, -needleRadius};
    Point baseL = {-13.0f, -needleRadius + arrowH};
    Point baseR = {13.0f, -needleRadius + arrowH};

    Point ptTip = rotP(tip), ptBL = rotP(baseL), ptBR = rotP(baseR);
    canvas.fillTriangle(centerX + ptBL.x, centerY + ptBL.y,
                        centerX + ptTip.x, centerY + ptTip.y,
                        centerX + ptBR.x, centerY + ptBR.y, cGarminGreen);

    // B. Top Fixed Shaft
    Point topS1 = {-1.5f, -needleRadius + arrowH};
    Point topS2 = {1.5f, -needleRadius + arrowH};
    Point topS3 = {1.5f, -44.0f};
    Point topS4 = {-1.5f, -44.0f};
    drawQuad(topS1, topS2, topS3, topS4, cGarminGreen);

    // C. TO / FROM Arrow Indicator (Pointing TO at Course Head)
    Point toA1 = {0, -44.0f};
    Point toA2 = {-7.0f, -34.0f};
    Point toA3 = {7.0f, -34.0f};
    Point pta1 = rotP(toA1), pta2 = rotP(toA2), pta3 = rotP(toA3);
    canvas.fillTriangle(centerX + pta1.x, centerY + pta1.y, centerX + pta2.x, centerY + pta2.y, centerX + pta3.x, centerY + pta3.y, cGarminGreen);

    // D. Bottom Fixed Shaft & Reciprocal Tail
    Point botS1 = {-1.5f, 44.0f};
    Point botS2 = {1.5f, 44.0f};
    Point botS3 = {1.5f, 88.0f};
    Point botS4 = {-1.5f, 88.0f};
    drawQuad(botS1, botS2, botS3, botS4, cGarminGreen);

    // Tail Reciprocal Crossbar
    Point tailB1 = {-8.0f, 87.0f};
    Point tailB2 = {8.0f, 87.0f};
    Point tailB3 = {8.0f, 89.0f};
    Point tailB4 = {-8.0f, 89.0f};
    drawQuad(tailB1, tailB2, tailB3, tailB4, cGarminGreen);

    // E. Sliding CDI Bar (Vibrant Green, Lateral Translation driven smoothly by seconds)
    Point cdi1 = {deflection - 1.5f, -34.0f};
    Point cdi2 = {deflection + 1.5f, -34.0f};
    Point cdi3 = {deflection + 1.5f, 34.0f};
    Point cdi4 = {deflection - 1.5f, 34.0f};
    drawQuad(cdi1, cdi2, cdi3, cdi4, cGarminGreen);

    // 6. LATERAL DEVIATION SCALE DOTS (4 Hollow White Circles)
    for (int d = -2; d <= 2; d++)
    {
        if (d == 0) continue; // Center has aircraft symbol
        Point dot = {(float)(d * 22), 0.0f};
        Point rDot = rotP(dot);
        canvas.drawCircle(centerX + (int)rDot.x, centerY + (int)rDot.y, 4, 0xFFFF);
    }

    // 7. MINIATURE CENTER AIRCRAFT SYMBOL (Pure White Stylized Aircraft)
    canvas.fillRect(119, 112, 2, 16, 0xFFFF);  // Fuselage
    canvas.fillRect(106, 119, 28, 2, 0xFFFF);  // Wings
    canvas.fillRect(114, 127, 12, 2, 0xFFFF);  // Tail horizontal stabilizer

    // 8. TOP 12 O'CLOCK LUBBER INDEX & HEADING BUG
    // A. Cyan Lubber Bracket at 12 o'clock
    canvas.fillRect(113, 0, 15, 3, cGarminCyan);
    canvas.fillRect(118, 3, 5, 4, cGarminCyan);

    // B. White Downward Pointer
    canvas.fillTriangle(120, 11, 115, 4, 125, 4, 0xFFFF);

    // C. Magenta Heading Bug at 12 o'clock apex
    canvas.fillTriangle(120, 16, 116, 9, 124, 9, cGarminMag);

    // 9. HEADING DIGITAL READOUT WINDOW (GI 275 RGB #525152 Box scaled +25% with 12pt font)
    int boxW = 58;
    int boxH = 24;
    int boxX = 120 - (boxW / 2);
    int boxY = 34;

    canvas.fillRoundRect(boxX, boxY, boxW, boxH, 4, cHeadingBg);
    canvas.drawRoundRect(boxX, boxY, boxW, boxH, 4, cBorder);

    // Numeric Heading with 12pt bold font (+33% larger) and top-aligned degree circle
    drawDegreeText(120, boxY + (boxH / 2) + 1, (int)heading, &fonts::FreeSansBold12pt7b, 0xFFFF, -8);

    // 10. NAVIGATION ANNUNCIATIONS
    // Top-Left: Nav Source "VOR1"
    canvas.setFont(&fonts::FreeSansBold9pt7b);
    canvas.setTextDatum(middle_left);
    canvas.setTextColor(cGarminGreen);
    canvas.drawString("VOR1", 36, 70);

    // 11. BOTTOM CONTROL SOFTKEY BUTTONS (HDG, CDI, CRS) - PERFECTLY CENTERED ON X
    int btnY = 178;
    int btnH = 26;

    // Left Softkey: "HDG [heading]°" (Cyan Frame & Text, Width 46, X: 46..92, Center: 69)
    canvas.fillRoundRect(46, btnY, 46, btnH, 4, cSoftKeyBg);
    canvas.drawRoundRect(46, btnY, 46, btnH, 4, cGarminCyan);

    canvas.setFont(&fonts::Font0);
    canvas.setTextDatum(middle_center);
    canvas.setTextColor(cGarminCyan);
    canvas.drawString("HDG", 69, btnY + 7);

    drawDegreeText(69, btnY + 18, (int)heading, &fonts::FreeSansBold9pt7b, cGarminCyan, -6);

    // Center Softkey: "CDI" (White Pill Button, Width 36, X: 102..138, Center: 120)
    canvas.fillRoundRect(102, btnY + 10, 36, 16, 4, cSoftKeyBg);
    canvas.drawRoundRect(102, btnY + 10, 36, 16, 4, cBorder);

    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(0xFFFF);
    canvas.drawString("CDI", 120, btnY + 18);

    // Right Softkey: "CRS [vorCourse]°" (White Frame, Cyan Readout, Width 46, X: 148..194, Center: 171)
    canvas.fillRoundRect(148, btnY, 46, btnH, 4, cSoftKeyBg);
    canvas.drawRoundRect(148, btnY, 46, btnH, 4, cBorder);

    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(0xFFFF);
    canvas.drawString("CRS", 171, btnY + 7);

    drawDegreeText(171, btnY + 18, (int)vorCourse, &fonts::FreeSansBold9pt7b, cGarminCyan, -6);

    // 12. Push Completed Frame to TFT
    canvas.pushSprite(0, 0);
}
