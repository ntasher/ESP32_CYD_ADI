#include "Display.h"

int currentAHRSMode = MODE_MAHONY;
int kpIdx = 2; // Default to 0.1
int kiIdx = 0; // Default to 0.0
int barPage = 0;

LGFX tft;
LGFX_Sprite canvas(&tft);
LGFX_Sprite world(&tft);

void drawAeroSymbol();

// const uint16_t cWhite = 0xFFFF, cBlack = 0x0000, cYellow = 0xFFE0, cCyan = 0x07FF;
uint16_t SKY_T, SKY_L, ERT_T, ERT_B;

uint16_t blendColors(uint16_t c1, uint16_t c2, float p)
{
    p = constrain(p, 0.0f, 1.0f);
    uint16_t r = ((c1 >> 11) & 0x1F) + (((c2 >> 11) & 0x1F) - ((c1 >> 11) & 0x1F)) * p;
    uint16_t g = ((c1 >> 5) & 0x3F) + (((c2 >> 5) & 0x3F) - ((c1 >> 5) & 0x3F)) * p;
    uint16_t b = (c1 & 0x1F) + ((c2 & 0x1F) - (c1 & 0x1F)) * p;
    return (r << 11) | (g << 5) | b;
}

void initDisplay()
{
    tft.init();
    tft.setRotation(0);
    tft.fillScreen(0x2222); // Clear the internal buffer to black
    canvas.createSprite(240, 240);
    world.createSprite(240, 240);
    world.setPivot(120, 120);
    //  SKY_T = tft.color565(0, 40, 150); SKY_L = tft.color565(140, 190, 255);
    //  ERT_T = tft.color565(100, 70, 20); ERT_B = tft.color565(30, 15, 0);
    // --- OLD COLORS ---
    // SKY_T = tft.color565(0, 40, 150); SKY_L = tft.color565(140, 190, 255);
    // ERT_T = tft.color565(100, 70, 20); ERT_B = tft.color565(30, 15, 0);

    // --- NEW GI275 INSPIRED COLORS ---
    // Darker, richer sky gradient
    // SKY_T = 0x2A53; // Deep Midnight Blue (Darker)
    SKY_T = tft.color565(60, 110, 226); // Soft Horizon Blue
    // SKY_L = tft.color565(70, 90, 240); // Soft Horizon Blue
    SKY_L = 0x4C3C;
    // SKY_L = 0x047e;
    // SKY_L = 0x025F;
#define HOR_CLR 0xDE77

    // Lighter, more visible earth gradient
    ERT_T = 0xA2E5;
    // ERT_T = 0xB2E4;
    // ERT_T = tft.color565(180, 120, 50);  // Lighter Clay Brown (Top)
    ERT_B = 0x5161; // Darker Soil Brown (Bottom)
}

void drawRedX(int x, int y, int w, int h)
{
    canvas.drawLine(x, y, x + w, y + h, 0xF800);
    canvas.drawLine(x + w, y, x, y + h, 0xF800);
    canvas.drawRect(x, y, w, h, 0xF800);
}

// helper function for the sub tapes
void drawRollingDigit(LGFX_Sprite *canv, int val, int x, int y, int step, int height)
{
    // canv: the canvas, val: current value, step: the "roll" (0-9 or 0-99), height: font height
    int offset = step; // How many pixels to shift based on the fractional part

    // Draw current digit
    canv->drawNumber(val, x, y - offset);
    // Draw next digit below it
    canv->drawNumber((val + 1) % 10, x, y + height - offset);
    // Draw previous digit above it
    canv->drawNumber((val + 9) % 10, x, y - height - offset);
}

void drawRecoveryChevron(int yCenter, bool pointingUp, float pitchZoom)
{
    int width = 20;             // Slightly wider for better visibility
    int height = 5 * pitchZoom; // Scaled height
    int thickness = 10;
    uint16_t color = 0xF800; // Red

    if (pointingUp)
    {
        for (int i = 0; i < thickness; i++)
        {
            //           world.drawLine(120 - width / 2, yCenter + height / 2 + i, 120, yCenter - height / 2 + i, color);
            //           world.drawLine(120 + width / 2, yCenter + height / 2 + i, 120, yCenter - height / 2 + i, color);
            world.drawLine(120 - width / 2 - i, yCenter + height / 2, 120 + thickness / 2 - i, yCenter - height / 2, color);
            world.drawLine(120 + width / 2 + i, yCenter + height / 2, 120 - thickness / 2 + i, yCenter - height / 2, color);
        }
    }
    else
    {
        for (int i = 0; i < thickness; i++)
        {
            //         world.drawLine(120 - width / 2, yCenter - height / 2 - i, 120, yCenter + height / 2 - i, color);
            //         world.drawLine(120 + width / 2, yCenter - height / 2 - i, 120, yCenter + height / 2 - i, color);
            world.drawLine(120 - width / 2 - i, yCenter - height / 2, 120 + thickness / 2 - i, yCenter + height / 2, color);
            world.drawLine(120 + width / 2 + i, yCenter - height / 2, 120 - thickness / 2 + i, yCenter + height / 2, color);
        }
    }
}

void renderInstrument(const FlightData &data, float pitchScale)
{
    const int midY = 120;
    const int sidebarW = 62;
    const int sidetapeW = 41;
    const int yMin = 60;
    const int yMax = 180;
    const int overTint = 10;
    const int tintClipping = 52;
    const int tapeDigitColor = 0xef7d;
    const int VSIascColor = 0x6e71;
    const int VSIdscColor = 0xcb4d;
    world.setPivot(120, 120);
    //--- VSI CALCULATION (3-Second Median) ---
    float fpm = data.filteredVSI;

    world.fillSprite(cBlack);
    int hY = 120 + (int)(data.pitch * pitchScale);

    // Optimized Horizon Rendering
    if (hY <= 0) {
        world.fillSprite(ERT_T);
    } else if (hY >= 240) {
        world.fillSprite(SKY_T);
    } else {
        world.fillRect(0, 0, 240, hY, SKY_T);
        world.fillRect(0, hY, 240, 240 - hY, ERT_T);
        world.drawFastHLine(0, hY, 240, HOR_CLR);
    }

    // Pitch Ladder
    world.setTextColor(cWhite);
    world.setFont(&fonts::FreeSans9pt7b);
    for (float i = -90; i <= 90; i += 2.5)
    {
        if (i == 0)
            continue;
        float yPos = hY - (i * pitchScale);
        if (yPos > 55 && yPos < 200)
        {
            if (i >= 40 && (((int)(i) % 10) == 5))
            {
                drawRecoveryChevron(yPos, false, pitchScale);
            }
            else if (i <= -30 && (((int)(i) % 10) == -5))
            {
                drawRecoveryChevron(yPos, true, pitchScale);
            }
            else if ((int)(i) % 10 == 0)
            {
                world.drawFastHLine(120 - 28, yPos, 56, cWhite);
                world.setCursor(120 - 50, yPos - 7);
                world.print(abs((int)i));
                world.setCursor(120 + 34, yPos - 7);
                world.print(abs((int)i));
            }
            else if ((int)(i) % 5 == 0)
            {
                world.drawFastHLine(120 - 18, yPos, 36, cWhite);
                world.setCursor(120 - 38, yPos - 7);
                world.print(abs((int)i));
                world.setCursor(120 + 22, yPos - 7);
                world.print(abs((int)i));
            }
            else
            {
                if ((i <= 40) && (i >= -30))
                    world.drawFastHLine(120 - 12, yPos, 24, cWhite);
            }
        }
    }
    // Roll Scale & Pointer
    const int scales[] = {-60, -45, -30, -20, -10, 10, 20, 30, 45, 60};
    for (int j = 0; j < (sizeof(scales) / sizeof(int)); j++)
    {
        int a = scales[j];
        int lng = 0;
        if (abs(a) == 30)
            lng = 5;
        if (abs(a) == 60)
            lng = 9;
        if (a == 0)
            continue;
        float rad = (a - 90) * 0.01745;

        // Extreme bank indicators
        if (abs(data.roll) > 40.0f && abs(a) >= 30)
        {
            float markerRad = (a - 90) * 0.0174533f;
            int cx = 120 + cos(markerRad) * 105;
            int cy = 120 + sin(markerRad) * 105;
            float pointRad = (a > 0) ? (markerRad - 1.5708f) : (markerRad + 1.5708f);
            int tipLen = 10;
            int wingSpan = 12;
            int thickness = 6;
            for (int t = 0; t < thickness; t++)
            {
                float inwardRad = markerRad + 3.14159f;
                int ox = cx + cos(inwardRad) * t;
                int oy = cy + sin(inwardRad) * t;
                int tipX = ox + cos(pointRad) * tipLen;
                int tipY = oy + sin(pointRad) * tipLen;
                int w1X = ox + cos(pointRad + 2.4) * wingSpan;
                int w1Y = oy + sin(pointRad + 2.4) * wingSpan;
                int w2X = ox + cos(pointRad - 2.4) * wingSpan;
                int w2Y = oy + sin(pointRad - 2.4) * wingSpan;
                world.drawLine(tipX, tipY, w1X, w1Y, 0xF800);
                world.drawLine(tipX, tipY, w2X, w2Y, 0xF800);
            }
        }
        // Goalposts
        if (data.pitch > 20.0f || data.pitch < -10.0f)
        {
            uint16_t goalColor = cYellow;
            float angles[] = {-30.0f, 30.0f};
            for (float goalA : angles)
            {
                float goalRad = (goalA - 90.0f) * 0.0174533f;
                int x1 = 120 + cos(goalRad) * 90;
                int y1 = 120 + sin(goalRad) * 90;
                int x2 = 120 + cos(goalRad) * 110;
                int y2 = 120 + sin(goalRad) * 110;
                world.drawLine(x1, y1, x2, y2, goalColor);
                world.drawLine(x1 + 1, y1, x2 + 1, y2, goalColor);
                world.drawLine(x1 - 1, y1, x2 - 1, y2, goalColor);
            }
        }
        if (abs(a) != 45)
            world.drawLine(120 + cos(rad) * (105 + lng), 120 + sin(rad) * (105 + lng), 120 + cos(rad) * 95, 120 + sin(rad) * 95, cWhite);
        if (abs(a) == 45)
        {
            float triLen = 12.0f;           // Parametric side length
            float height = triLen * 0.866f; // Height of equilateral triangle (sqrt(3)/2)
            float halfBase = triLen * 0.5f;

            float rTip = 95.0f;
            int x0 = 120 + cos(rad) * rTip;
            int y0 = 120 + sin(rad) * rTip;
            float rBase = rTip + height;

            float perpX = cos(rad + 1.5708f);
            float perpY = sin(rad + 1.5708f);
            int x1 = 120 + cos(rad) * rBase + perpX * halfBase;
            int y1 = 120 + sin(rad) * rBase + perpY * halfBase;
            int x2 = 120 + cos(rad) * rBase - perpX * halfBase;
            int y2 = 120 + sin(rad) * rBase - perpY * halfBase;
            world.drawTriangle(x0, y0, x1, y1, x2, y2, cWhite);
        }
    }
    world.fillTriangle(120, 25, 114, 15, 126, 15, cWhite);

    canvas.fillSprite(cBlack);
    world.pushRotated(&canvas, data.roll, cBlack);

    // Static Overlays
    canvas.fillTriangle(120, 25, 114, 35, 126, 35, cWhite);
    int slipX = 120 + constrain(data.slip * 50, -20, 20);
    canvas.fillRect(slipX - 8, 39, 16, 4, cWhite);
    drawAeroSymbol();
    // Compass Tape
    int tapeY = 200;
    int textBoxY = tapeY + 5;
    canvas.fillRect(0, tapeY, 240, 240 - tapeY, tft.color565(15, 15, 15));
    canvas.drawFastHLine(0, tapeY, 240, tft.color565(80, 80, 80));
    for (int ang = (int)data.heading - 125; ang <= (int)data.heading + 125; ang++) // was 95
    {
        if (ang % 5 == 0)
        {
            int xPos = 120 + (ang - data.heading); // * 1.33;
            if (xPos >= 0 && xPos <= 240)
            {
                int normAng = (ang + 360) % 360;
                if (normAng % 90 == 0)
                {
                    canvas.drawFastVLine(xPos, tapeY, 10, cWhite);
                    canvas.setTextColor(cWhite);
                    canvas.setFont(&fonts::FreeSansBold12pt7b);
                    canvas.setTextDatum(top_center);
                    const char *labels[] = {"N", "E", "S", "W"};
                    canvas.drawString(labels[normAng / 90], xPos, tapeY + 11);
                }
                else if (normAng % 10 == 0)
                {
                    canvas.drawFastVLine(xPos, tapeY, (normAng % 30 == 0) ? 12 : 6, tft.color565(200, 200, 200));
                    if (normAng % 30 == 0)
                    {
                        canvas.setTextColor(cWhite);
                        canvas.setFont(&fonts::FreeSansBold9pt7b);
                        canvas.setTextDatum(top_center);
                        String angnum = String((int)(normAng / 10));
                        canvas.drawString(angnum, xPos, tapeY + 11);
                    }
                }
            }
        }
    }
    // 2. --- DRAW GROUND TRACK BUG (MAGENTA DIAMOND - GI275 STYLE) ---
    if (data.gpsValid || data.simEnabled)
    {
        // Calculate difference between HDG and TRK
        float trackDiff = data.track - data.heading;

        // Normalize diff to -180 to +180 range
        while (trackDiff < -180.0f)
            trackDiff += 360.0f;
        while (trackDiff >= 180.0f)
            trackDiff -= 360.0f;

        // Heading tape scale is 1 pixel per degree (120 = center lubber line)
        int xPos = 120 + (int)round(trackDiff);

        if (xPos >= 4 && xPos <= 236)
        {
            // 50% Larger (Garmin GI275 bearing/track diamond)
            const int diamondW = 8;      // Half-width (total 16px wide, was 10px)
            const int diamondH = 9;      // Half-height (total 18px tall, was 12px)
            const int diamondY = tapeY;  // Positioned on the compass tape line (Y=200)

            const uint16_t cGarminMagenta = 0xF81F; // Bright Vivid Magenta (255, 0, 255)

            // 1. Crisp 1.5px Black Outline / Shadow for high contrast on compass tape
            canvas.fillTriangle(xPos, diamondY - diamondH - 2, xPos - diamondW - 2, diamondY, xPos + diamondW + 2, diamondY, cBlack);
            canvas.fillTriangle(xPos, diamondY + diamondH + 2, xPos - diamondW - 2, diamondY, xPos + diamondW + 2, diamondY, cBlack);

            // 2. Solid Magenta Diamond Body
            canvas.fillTriangle(xPos, diamondY - diamondH, xPos - diamondW, diamondY, xPos + diamondW, diamondY, cGarminMagenta);
            canvas.fillTriangle(xPos, diamondY + diamondH, xPos - diamondW, diamondY, xPos + diamondW, diamondY, cGarminMagenta);
        }
    }
    canvas.setFont(&fonts::FreeSansBold12pt7b);
    canvas.fillRoundRect(90, textBoxY, 60, 26, 3, tft.color565(30, 30, 30));
    canvas.drawRoundRect(90, textBoxY, 60, 26, 3, cWhite);
    canvas.setTextColor(cCyan);
    canvas.setTextDatum(top_center);
    canvas.drawNumber((int)data.heading, 120, textBoxY + 2);
    int numWidth = canvas.textWidth(String((int)data.heading));
    int degreeX = 120 + (numWidth / 2) + 4; // Offset to the right of the digits
    int degreeY = textBoxY + 5;             // Slightly higher than center
    canvas.drawCircle(degreeX, degreeY, 2, cCyan);
    for (int y = yMin - overTint; y < yMax + overTint; y += 2)
    {
        int curveNudge = abs(y - midY) / 4;
        int leftSidebarEnd = min(sidetapeW + curveNudge, tintClipping);
        for (int x = 0; x < leftSidebarEnd; x++)
        {
            uint16_t cL = canvas.readPixel(x, y);
            uint16_t dimmedL = ((cL & 0xF800) >> 1 & 0xF800) | ((cL & 0x07E0) >> 1 & 0x07E0) | ((cL & 0x001F) >> 1 & 0x001F);
            canvas.drawPixel(x, y, dimmedL);
            canvas.drawPixel(x, y + 1, dimmedL);
        }
        int rightSidebarStart = max(240 - tintClipping, (240 - sidetapeW) - curveNudge);
        for (int x = rightSidebarStart; x < 240; x++)
        {
            uint16_t cR = canvas.readPixel(x, y);
            uint16_t dimmedR = ((cR & 0xF800) >> 1 & 0xF800) | ((cR & 0x07E0) >> 1 & 0x07E0) | ((cR & 0x001F) >> 1 & 0x001F);
            canvas.drawPixel(x, y, dimmedR);
            canvas.drawPixel(x, y + 1, dimmedR);
        }
    }
    uint16_t numColor = cWhite;
    if (data.gpsValid)
        numColor = cMagenta;
    // --- SPEED SECTION (TAPE & ROLLER) ---
    if (data.gpsValid || data.simEnabled)
    {
        SpeedBands b = profiles[constrain(data.simProfile, 0, 3)];
        const int bandWidth = 12; // ~3 times thicker (from 4px)
        for (int y = yMin; y <= yMax; y++)
        {
            float v = data.speed - (float)(y - midY) / 2.0f;
            if (v < 0)
                continue;
            float angle = (float)(y - midY) * 0.013f;
            int curveNudge = (1.0f - cos(angle)) * 60;

            uint16_t bandColor = 0;
            bool drawMain = false;
            bool drawFlap = false;

            if (v >= b.vne)
            {
                bandColor = 0xF800;
                drawMain = true;
            } // Red
            else if (v >= b.vno)
            {
                bandColor = DARK_YELLOW;
                drawMain = true;
            } // Dark Yellow
            else if (v >= b.vs1)
            {
                bandColor = DARK_GREEN;
                drawMain = true;
            } // Dark Green

            // White Flap Band
            if (v >= b.vso && v <= b.vfe)
                drawFlap = true;

            // Perform the Draw
            if (drawMain)
            {
                // Main operating band
                canvas.drawFastHLine(0 + curveNudge, y, bandWidth, bandColor);
            }
            if (drawFlap)
            {
                // White band is half the width, aligned to the left (0px)
                int whiteWidth = bandWidth / 2;
                canvas.drawFastHLine(0 + curveNudge, y, whiteWidth, 0xFFFF);
            }
        }

        canvas.setTextDatum(middle_right);
        int spdCenter = ((int)data.speed / 20) * 20;

        // --- TICK DRAWING with BLACK HALO OUTLINES ---
        for (int val = spdCenter - 40; val <= spdCenter + 40; val += 5)
        {
            if (val < 0)
                continue;
            int yPos = midY - (val - (int)data.speed) * 2;
            if (yPos >= yMin && yPos <= yMax)
            {
                float angle = (float)(yPos - midY) * 0.013f;
                int curveNudge = (1.0f - cos(angle)) * 60;
                const int tickLen = 10;
                if (val % 10 == 0)
                {
                    canvas.drawFastHLine(0 + curveNudge, yPos - 1, tickLen, cBlack);
                    canvas.drawFastHLine(0 + curveNudge, yPos + 1, tickLen, cBlack);
                    canvas.drawFastVLine(0 + curveNudge + tickLen, yPos - 1, 3, cBlack);

                    canvas.drawFastHLine(0 + curveNudge, yPos, tickLen, cWhite);
                }
                else
                {

                    canvas.drawFastHLine(0 + curveNudge, yPos - 1, tickLen / 2, cBlack);
                    canvas.drawFastHLine(0 + curveNudge, yPos + 1, tickLen / 2, cBlack);
                    canvas.drawFastHLine(0 + curveNudge, yPos, tickLen / 2, cWhite);
                }
            }
        }

        canvas.setFont(&fonts::FreeSans9pt7b);
        canvas.setTextColor(tapeDigitColor);
        for (int val = spdCenter - 40; val <= spdCenter + 40; val += 20)
        {
            if (val < 0 || abs(val - (int)data.speed) < 5)
                continue;
            int yPos = midY - (val - (int)data.speed) * 2;
            if (yPos >= yMin && yPos <= yMax)
            {
                int curveNudge = abs(yPos - midY) / 4;
                canvas.drawNumber(val, (sidebarW - 25) + curveNudge, yPos);
            }
        }

        float sVal = data.speed;
        int sWhole = (int)sVal;
        int sLeftPart = sWhole / 10;
        int sUnits = sWhole % 10;
        float sFrac = sVal - (float)sWhole;

        int sUnitRoll = (int)(sFrac * 22);
        int sLeftRoll = (sUnits == 9) ? (int)(sFrac * 22) : 0;
        const int boxH = 26;      // Height for tens/hundreds
        const int unitH = 52;     // Twice the height for units
        const int midY_Loc = 121; // Vertical center
        const int rwX = 10;
        const int arrowTipX = 2;
        const int splitX = 38; // The point where the box gets taller
        canvas.fillRect(rwX, midY_Loc - (boxH / 2), splitX - rwX, boxH, tft.color565(5, 5, 5));
        canvas.fillTriangle(rwX, midY_Loc - (boxH / 2), rwX, midY_Loc + (boxH / 2), arrowTipX, midY_Loc, tft.color565(5, 5, 5));
        canvas.fillRect(splitX, midY_Loc - (unitH / 2), (sidebarW - splitX), unitH, tft.color565(5, 5, 5));

        canvas.setTextColor(numColor);
        canvas.setFont(&fonts::FreeSansBold12pt7b);

        canvas.setClipRect(rwX + 1, midY_Loc - (boxH / 2) + 1, splitX - rwX - 1, boxH - 2);
        canvas.setTextDatum(top_right);
        // Drawing with roll, but it will be clipped by the 26px box
        canvas.drawNumber(sLeftPart, splitX + 1, midY_Loc - 11 + sLeftRoll);
        if (sLeftRoll > 0)
        {
            canvas.drawNumber(sLeftPart + 1, splitX + 1, midY_Loc - 11 + sLeftRoll - 22);
        }
        canvas.clearClipRect();

        // B. UNITS (Large 56px window)
        canvas.setClipRect(splitX, 100, sidebarW - splitX - 1, 42);
        canvas.setTextDatum(top_right);
        int xPosUnits = 56;

        // The 'Next' digit (sUnits + 1)
        canvas.drawNumber((sUnits + 1) % 10, xPosUnits, midY_Loc - 11 + sUnitRoll - 22);
        // The 'Current' digit
        canvas.drawNumber(sUnits, xPosUnits, midY_Loc - 11 + sUnitRoll);
        // The 'Previous' digit
        canvas.drawNumber((sUnits + 9) % 10, xPosUnits, midY_Loc - 11 + sUnitRoll + 22);
        canvas.clearClipRect();

        canvas.drawFastHLine(rwX, midY_Loc - (boxH / 2), splitX - rwX, cWhite);
        canvas.drawFastHLine(rwX, midY_Loc + (boxH / 2), splitX - rwX, cWhite);
        canvas.drawLine(rwX, midY_Loc - (boxH / 2), arrowTipX, midY_Loc, cWhite);
        canvas.drawLine(arrowTipX, midY_Loc, rwX, midY_Loc + (boxH / 2), cWhite);

        // Tall Box (Right)
        canvas.drawFastVLine(sidebarW - 1, midY_Loc - (unitH / 2), unitH, cWhite);
        canvas.drawFastHLine(splitX, midY_Loc - (unitH / 2), sidebarW - splitX, cWhite);
        canvas.drawFastHLine(splitX, midY_Loc + (unitH / 2), sidebarW - splitX, cWhite);

        // Vertical connectors
        canvas.drawFastVLine(splitX, midY_Loc - (unitH / 2), (unitH - boxH) / 2, cWhite);
        canvas.drawFastVLine(splitX, midY_Loc + (boxH / 2), (unitH - boxH) / 2, cWhite);
    }
    else
    {
        // Red X logic for "NO GPS" remains unchanged
        canvas.fillRect(0, 108, sidebarW, 26, tft.color565(20, 0, 0));
        drawRedX(5, 108, sidebarW - 10, 26);
    }

    // --- ALTITUDE SECTION (TAPE & ROLLER) ---
    if (data.gpsValid || data.simEnabled)
    {
        // 1. ALTITUDE TREND VECTOR (Magenta Bar)
        float trend6s = (fpm / 60.0f) * 6.0f;
        int trendPixels = trend6s * 0.4f; // Matches your 0.4 scale
        if (abs(trendPixels) > 3)
        {
            int trendY = midY - trendPixels;
            for (int tw = 0; tw < 6; tw++)
                canvas.drawFastVLine(239 - tw, (trendPixels > 0 ? trendY : midY), abs(trendPixels), cMagenta);
        }

        // 2. ALTITUDE TAPE (Using your exact logic + COS Curve)
        canvas.setTextDatum(middle_left);
        int altCenter = ((int)data.alt / 100) * 100;

        for (int val = altCenter - 200; val <= altCenter + 200; val += 50)
        {
            int yPos = midY - (val - data.alt) * 0.4;
            if (yPos >= yMin && yPos <= yMax)
            {
                // Smooth COS nudge instead of linear division
                float angle = (float)(yPos - midY) * 0.013f;
                int curveNudge = (1.0f - cos(angle)) * 60;

                int tickLen = (val % 100 == 0) ? 10 : 5;
                canvas.drawFastHLine(240 - tickLen - curveNudge, yPos, tickLen, cWhite);
            }
        }

        canvas.setTextColor(tapeDigitColor);
        for (int val = altCenter - 200; val <= altCenter + 200; val += 100)
        {
            if (abs(val - (int)data.alt) < 45)
                continue;
            int yPos = midY - (val - data.alt) * 0.4;
            if (yPos >= yMin && yPos <= yMax)
            {
                float angle = (float)(yPos - midY) * 0.013f;
                int curveNudge = (1.0f - cos(angle)) * 60;

                // Base X relative to the curve
                int xBase = (240 - sidebarW + 25) - curveNudge;
                int vThous = abs(val) / 1000;
                int vHunds = (abs(val) % 1000) / 100;
                if (val >= 0)
                {
                    canvas.setFont(&fonts::FreeSans12pt7b);
                    if (vThous != 0)
                        canvas.drawNumber(vThous, xBase, yPos);
                    canvas.setFont(&fonts::FreeSans9pt7b);
                    canvas.drawNumber(vHunds, xBase + canvas.textWidth(String(vThous)) + 2, yPos);
                }
            }
        }
        float aVal = data.alt;
        int aWhole = (int)abs(aVal);
        int aTens = aWhole % 100;
        int aLeftPart = aWhole / 100 * (aVal < 0 ? -1 : 1);
        float aFrac = (float)(aWhole % 20) / 20.0f;
        int aTensRoll = (int)(aFrac * 18);
        int aLeftRoll = (aTens >= 80) ? (int)(aFrac * 18) : 0;
        const int boxH = 26;      // Height for hundreds part
        const int unitH = 52;     // Twice height for tens part
        const int midY_Loc = 121; // Center of the roller
        int rollerX = 240 - sidebarW;
        int arrowTipX = 238;         // Pointing right toward bezel
        int splitX_R = rollerX + 30; // The divider between hundreds and tens
        canvas.fillRect(splitX_R, midY_Loc - (unitH / 2), (240 - 10) - splitX_R, unitH, tft.color565(5, 5, 5));
        canvas.fillTriangle(240 - 10, midY_Loc - (boxH / 2), 240 - 10, midY_Loc + (boxH / 2), arrowTipX, midY_Loc, tft.color565(5, 5, 5));
        canvas.fillRect(rollerX, midY_Loc - (boxH / 2), splitX_R - rollerX, boxH, tft.color565(5, 5, 5));
        canvas.setTextColor(numColor);
        char aBuf[16];
        canvas.setClipRect(rollerX + 1, midY_Loc - (boxH / 2) + 1, splitX_R - rollerX - 1, boxH - 2);
        canvas.setFont(&fonts::FreeSansBold12pt7b);
        canvas.setTextDatum(top_right);

        sprintf(aBuf, "%d", aLeftPart);
        canvas.drawString(aBuf, 208, midY_Loc - 8 + aLeftRoll - 2);
        if (aLeftRoll > 0)
        {
            sprintf(aBuf, "%d", aLeftPart + 1);
            canvas.drawString(aBuf, 208, midY_Loc - 8 + aLeftRoll - 18 - 2);
        }
        canvas.clearClipRect();

        canvas.setClipRect(splitX_R, 100, (240 - 10) - splitX_R, 42);
        canvas.setFont(&fonts::FreeSansBold9pt7b);
        canvas.setTextDatum(top_left);

        int xPosAltTens = 212; // Your centered 6px left shift
        int currentStep = (aTens / 20) * 20;
        char aBufNext[8], aBufCurr[8], aBufPrev[8], aBufNextNext[8];

        sprintf(aBufNextNext, "%02d", (currentStep + 40) % 100); // Entering from top
        sprintf(aBufNext, "%02d", (currentStep + 20) % 100);     // Sliding to center
        sprintf(aBufCurr, "%02d", currentStep);                  // Current center
        sprintf(aBufPrev, "%02d", (currentStep + 80) % 100);     // Sliding out bottom

        canvas.drawString(aBufNextNext, xPosAltTens, midY_Loc - 8 + aTensRoll - 36);

        // 2. The "Next" digit
        canvas.drawString(aBufNext, xPosAltTens, midY_Loc - 8 + aTensRoll - 18);

        // 3. The "Current" digit
        canvas.drawString(aBufCurr, xPosAltTens, midY_Loc - 8 + aTensRoll);

        // 4. The "Previous" digit
        canvas.drawString(aBufPrev, xPosAltTens, midY_Loc - 8 + aTensRoll + 18);

        canvas.clearClipRect();
        // --- 5. OUTLINE ---
        // Left Box (Hundreds)
        canvas.drawFastVLine(rollerX, midY_Loc - (boxH / 2), boxH, cWhite);
        canvas.drawFastHLine(rollerX, midY_Loc - (boxH / 2), splitX_R - rollerX, cWhite);
        canvas.drawFastHLine(rollerX, midY_Loc + (boxH / 2), splitX_R - rollerX, cWhite);

        // Tall Box (Right / Tens)
        canvas.drawFastHLine(splitX_R, midY_Loc - (unitH / 2), (240 - 10) - splitX_R, cWhite);
        canvas.drawFastHLine(splitX_R, midY_Loc + (unitH / 2), (240 - 10) - splitX_R, cWhite);
        canvas.drawFastVLine(240 - 10, midY_Loc - (unitH / 2), (unitH - boxH) / 2, cWhite); // Top gap
        canvas.drawFastVLine(240 - 10, midY_Loc + (boxH / 2), (unitH - boxH) / 2, cWhite);  // Bottom gap
        // Arrow Tip
        canvas.drawLine(240 - 10, midY_Loc - (boxH / 2), arrowTipX, midY_Loc, cWhite);
        canvas.drawLine(arrowTipX, midY_Loc, 240 - 10, midY_Loc + (boxH / 2), cWhite);

        // Vertical connectors to join the boxes
        canvas.drawFastVLine(splitX_R, midY_Loc - (unitH / 2), (unitH - boxH) / 2, cWhite);
        canvas.drawFastVLine(splitX_R, midY_Loc + (boxH / 2), (unitH - boxH) / 2, cWhite);
    }
    else
    {
        // Red X Failsafe
        canvas.fillRect(240 - sidebarW, 108, sidebarW, 26, tft.color565(20, 0, 0));
        drawRedX(240 - sidebarW + 5, 108, sidebarW - 10, 26);
    }
    if (data.gpsValid || data.simEnabled)
    {

        int vsiW = 30;
        int vsiH = 18;

        int vsiX = 240 - sidebarW;

        int vsiY = 136;

        uint16_t vsiBgColor = tft.color565(40, 40, 40);
        if (fpm > 50)
            vsiBgColor = DARK_GREEN;
        else if (fpm < -50)
            vsiBgColor = 0x8800; // Deep Red

        // 2. Draw Box
        canvas.fillRoundRect(vsiX, vsiY, vsiW, vsiH, 2, vsiBgColor);
        canvas.drawRoundRect(vsiX, vsiY, vsiW, vsiH, 2, cWhite);

        // 3. Draw Text (No + or - symbols)
        canvas.setTextColor(cWhite);
        canvas.setTextDatum(middle_center);
        canvas.setFont(&fonts::FreeSansBold9pt7b);

        char vsBuf[8];
        float vsDisplay = abs(fpm / 1000.0f); // Use absolute value to remove sign

        if (abs(fpm) < 50)
        {
            sprintf(vsBuf, "0.0");
        }
        else
        {
            sprintf(vsBuf, "%.1f", vsDisplay);
        }

        canvas.drawString(vsBuf, vsiX + (vsiW / 2), vsiY + (vsiH / 2) + 1);
    }

    if (data.displayAHRSsetup) // only if set up to show it
    {

        // --- UPDATED AHRS / VIB ANNUNCIATOR BAR (20px) ---
        const int barH = 20;
        const int barY = 200 - barH; // Positioned at Y=180 to 200

        // Gradient Background
        for (int i = 0; i < barH; i++)
        {
            uint8_t grey = 25 + (i * 2);
            if (i < 7)
                grey = 10 + (i * 3); // Darker top gradient
            canvas.drawFastHLine(0, barY + i, 240, tft.color565(grey, grey, grey));
        }
        canvas.drawFastHLine(0, barY, 240, tft.color565(90, 90, 90)); // Border

        canvas.setFont(&fonts::FreeSans9pt7b);
        canvas.setTextDatum(middle_left);

        if (barPage == 0)
        {
            // PAGE 0: AHRS Gains
            // 1. MODE (X: 45..98)
            canvas.setTextColor(0x07E0); // Green
            const char *modeNames[] = {"STD", "MAH", "ADA"};
            canvas.drawString(modeNames[currentAHRSMode], 48, barY + (barH / 2) + 1);

            // 2. KP (X: 99..145)
            bool kpActive = (currentAHRSMode != 0);
            canvas.setTextColor(kpActive ? 0x07E0 : cWhite);
            String kpStr = "P" + String(kpValues[kpIdx], 2);
            canvas.drawString(kpStr, 102, barY + (barH / 2) + 1);

            // 3. KI (X: 146..188)
            bool kiActive = (currentAHRSMode != 0);
            canvas.setTextColor(kiActive ? 0x07E0 : cWhite);
            String kiStr = "I" + String(kiValues[kiIdx], 3);
            canvas.drawString(kiStr, 149, barY + (barH / 2) + 1);

            // 4. Page indicator (X: 190..210)
            canvas.setTextColor(cCyan);
            canvas.drawString(">", 195, barY + (barH / 2) + 1);

            canvas.drawFastVLine(98, barY, barH, 0x07E0);
            canvas.drawFastVLine(145, barY, barH, 0x07E0);
            canvas.drawFastVLine(190, barY, barH, 0x07E0);
        }
        else
        {
            // PAGE 1: Flight Vibration Filter & Speed
            float curSpd = (data.gpsValid || data.simEnabled) ? data.speed : 0.0f;
            int thresh = vibSpeedValues[constrain(vibSpeedIdx, 0, 4)];
            bool filterActive = (curSpd >= (float)thresh && vibFilterLevel > 0);

            // 1. VIB LEVEL (X: 42..115)
            canvas.setTextColor(filterActive ? 0x07E0 : 0x07FF); // Green if active in flight, Cyan otherwise
            String vibStr = "V:" + String(vibLevelNames[constrain(vibFilterLevel, 0, 4)]);
            canvas.drawString(vibStr, 45, barY + (barH / 2) + 1);

            // 2. SPEED THRESHOLD (X: 116..178)
            canvas.setTextColor(0xFFE0); // Yellow
            String spdStr = ">" + String(thresh) + "KT";
            canvas.drawString(spdStr, 120, barY + (barH / 2) + 1);

            // 3. Page indicator back to page 0 (X: 180..210)
            canvas.setTextColor(cCyan);
            canvas.drawString("<", 195, barY + (barH / 2) + 1);

            canvas.drawFastVLine(115, barY, barH, 0x07FF);
            canvas.drawFastVLine(180, barY, barH, 0x07FF);
        }
    }

    canvas.setFont(&fonts::FreeSans12pt7b);
    canvas.setTextDatum(middle_left);
    String strss = String(data.centripetal_gf);
    canvas.setTextColor(0xffff); // white
                                 //  canvas.drawString(strss, 120, 165);

    // draw norm
    /*
    float absn=abs(data.normA);
    canvas.setTextColor(absn>0.1  ? cRed : cWhite);
    String strn=String(data.normA,3);
    canvas.setFont(&fonts::FreeSansBold12pt7b);
    canvas.drawString(strn, 45, 45);
*/

    // draw Ax
    /*float absn=abs(currentHardware.accX);
    canvas.setTextColor(absn>0.1  ? cRed : cWhite);
    String strn=String(currentHardware.accX,3);
    canvas.setFont(&fonts::FreeSansBold12pt7b);
    canvas.drawString(strn, 45, 45);*/

    // battery status
    const int batX = 25;
    const int batY = 180;
    float vbat = data.vbat;
    static int currentBatBars = 0;
    // 1. Define Dimensions
    int w = 30;  // Total width
    int h = 15;  // Total height
    int tip = 3; // The positive terminal bump

    // 2. Determine Number of Bars (4.2V max, 3.2V empty)
    float dropThresholds[] = {3.40, 3.60, 3.80, 4.00};
    float riseThresholds[] = {3.45, 3.65, 3.85, 4.05};

    if (currentBatBars < 4 && vbat > riseThresholds[currentBatBars])
    {
        currentBatBars++;
    }
    else if (currentBatBars > 0 && vbat < dropThresholds[currentBatBars - 1])
    {
        currentBatBars--;
    }

    // 3. Determine Color
    uint16_t batColor = 0x07E0; // Default Green
    if (currentBatBars == 1)
        batColor = 0xFFE0; // Yellow
    if (vbat < 3.3)
        batColor = 0xF800; // Red

    // 4. Draw Battery Outline
    // Main Body
    canvas.drawRect(batX, batY, w - tip, h, 0xFFFF);
    // Positive Terminal Tip
    canvas.fillRect(batX + w - tip, batY + (h / 4), tip, h / 2, 0xFFFF);

    // 5. Draw the Internal Bars
    for (int i = 0; i < currentBatBars; i++)
    {
        // Each bar is ~5px wide with 1px gap
        canvas.fillRect(batX + 2 + (i * 6), batY + 2, 5, h - 4, batColor);
    }

    // 6. Optional: Small Voltage Text below the icon
    // canvas.setFont(&fonts::Font0); // Tiny font
    // canvas.setTextDatum(top_center);
    // canvas.setTextColor(0xFFFF);

    // --- GPS ACQUISITION STATUS (Top-Left Quadrant) ---
    if (!data.gpsValid && !data.simEnabled)
    {
        // Toggle state every 500ms
        bool flashOn = (millis() / 500) % 2;

        const int iconX = 58;
        const int iconY = 40;
        uint16_t iconColor = flashOn ? cYellow : tft.color565(70, 70, 70);

        // 1. Draw Satellite Icon (Vector Geometry)
        // Left & Right Solar Panels
        if (flashOn)
        {
            canvas.fillRect(iconX, iconY + 3, 4, 6, iconColor);
            canvas.fillRect(iconX + 10, iconY + 3, 4, 6, iconColor);
            canvas.drawFastHLine(iconX + 4, iconY + 5, 2, iconColor); // Left boom
            canvas.drawFastHLine(iconX + 8, iconY + 5, 2, iconColor); // Right boom

            // Main Satellite Body
            canvas.fillRect(iconX + 6, iconY + 2, 4, 8, iconColor);

            // Broadcast Waves (Signal animation when flashing ON)
            if (flashOn)
            {
                canvas.drawPixel(iconX + 8, iconY + 12, cCyan);
                canvas.drawCircle(iconX + 8, iconY + 12, 2, cCyan);
            }
        }
        // 2. Draw Satellite Count
        canvas.setFont(&fonts::FreeSansBold9pt7b);
        canvas.setTextDatum(middle_left);
        canvas.setTextColor(cYellow);

        // Displays satellite count (e.g. "04", "07")
        char satBuf[4];
        sprintf(satBuf, "%02d", data.sats);
        canvas.drawString(satBuf, iconX + 19, iconY + 9);
    }

    tft.startWrite();
    canvas.pushSprite(0, 0);
    tft.endWrite();
}

void drawAeroSymbol()
{
    // Colors
    uint16_t crownYellow = 0xFFE0; // Bright yellow
    uint16_t black = 0x0000;
    uint16_t green = 0xc000;

    // Center point of the screen (120, 120 for your 240x240 display)
    int cx = 120;
    int cy = 120;
    int width = 33;
    int base = 8;
    int height = 21;
    int headdiff = 3;

    int linestart = 65;
    int linelength = 13;
    int lineheight = 4;

    // --- LEFT WING ---
    // We create a "thick" line by drawing a polygon or a narrow triangle
    // Points: Tip(cx-5, cy), Outer Top(cx-60, cy+25), Outer Bottom(cx-60, cy+35)
    canvas.fillTriangle(cx - headdiff, cy, cx - width, cy + height, cx - width - base, cy + height, crownYellow);

    // --- RIGHT WING ---
    // Points: Tip(cx+5, cy), Outer Top(cx+60, cy+25), Outer Bottom(cx+60, cy+35)
    canvas.fillTriangle(cx + headdiff, cy, cx + width, cy + height, cx + width + base, cy + height, crownYellow);

    canvas.fillTriangle(cx - headdiff + 1, cy, cx - width + 1, cy + height, cx - width + base + 1, cy + height, green);

    // --- RIGHT WING ---
    // Points: Tip(cx+5, cy), Outer Top(cx+60, cy+25), Outer Bottom(cx+60, cy+35)
    canvas.fillTriangle(cx + headdiff - 1, cy, cx + width - 1, cy + height, cx + width - base - 1, cy + height, green);

    // add yellow/green lines on the sides
    canvas.fillRect(linestart, cy - lineheight, linelength, lineheight, crownYellow);
    canvas.fillRect(240 - linestart - linelength, cy - lineheight, linelength, lineheight, crownYellow);
    canvas.fillRect(linestart, cy, linelength, lineheight, green);
    canvas.fillRect(240 - linestart - linelength, cy, linelength, lineheight, green);

    // --- THE CENTER "POINT" (The Chevron Tip) ---
    // Small inverted V in the very center to act as the pitch reference
    // canvas.fillTriangle(cx, cy - 5, cx - 10, cy + 5, cx + 10, cy + 5, green);
    // Cut out the bottom of the center triangle to make it a chevron
    //  canvas.fillTriangle(cx, cy + 1, cx - 7, cy + 7, cx + 7, cy + 7, green);
}

/*void renderInstrument(const FlightData &data, float pitchScale) {


    const int midY = 120;
    const int sidebarW = 62;
    const int sidetapeW= 41;
    const int yMin = 60;
    const int yMax = 180;
    const int overTint=10;
    const int tintClipping=60;
    const int tapeDigitColor=0x94b2;
    const int VSIascColor=0x6e71;
    const int VSIdscColor=0xcb4d;
   world.setPivot(120, 120);

    //--- VSI CALCULATION ---
    unsigned long now = millis();
    float dt = (now - data.lastVsiMs) / 1000.0f;
    float fpm = 0;

    if (dt > 0.05f) {
        // 1. Calculate raw vertical speed (ft/sec)
        float rawFPS = (data.alt - data.lastAlt) / dt;
        float rawFPM = rawFPS * 60.0f;

        // 2. Low-pass filter (Using const_cast to modify the persistent filter value)
        float newFiltered = (data.filteredVSI * 0.5f) + (rawFPM * 0.5f);
        const_cast<FlightData&>(data).filteredVSI = newFiltered;

        // 3. Update history
        const_cast<FlightData&>(data).lastAlt = data.alt;
        const_cast<FlightData&>(data).lastVsiMs = now;
    }
    fpm = data.filteredVSI;

    world.fillSprite(cBlack);
    int hY = 120 + (data.pitch * pitchScale);

    // Horizon
    for (int y = 0; y < 240; y++) {
        uint16_t col = (y < hY) ? blendColors(SKY_T, SKY_L, (float)y/max(1,hY)) : blendColors(ERT_T, ERT_B, (float)(y-hY)/max(1,240-hY));
        world.drawFastHLine(0, y, 240, col);
    }

  // Pitch Ladder
    world.setTextColor(cWhite);
    world.setFont(&fonts::FreeSansBold9pt7b); // Ensure font is set for numbers

    for (float i = -90; i <= 90; i += 2.5) {
        if (i == 0) continue;
        float yPos = hY - (i * pitchScale);

        // Expanded window to allow tall chevrons to remain visible
        if (yPos > 35 && yPos < 200) {

            // 1. Check for Recovery Chevrons first
            if (i >= 40 && (((int)(i) % 10) == 5)) {
                drawRecoveryChevron(yPos, false, pitchScale); // Downward for Nose High
            }
            else if (i <= -30 && (((int)(i) % 10) == -5)) {
                drawRecoveryChevron(yPos, true, pitchScale);  // Upward for Nose Low
            }
            // 2. Otherwise draw standard 10-degree lines with numbers
            else if ((int)(i) % 10 == 0) {
                world.drawFastHLine(120 - 35, yPos, 70, cWhite);
                world.setCursor(120 - 58, yPos - 7); world.print(abs((int)i));
                world.setCursor(120 + 42, yPos - 7); world.print(abs((int)i));
            }
            // 3. Draw standard 5-degree lines (only if not in chevron territory)
             else if ((int)(i) % 5 == 0) {
                world.drawFastHLine(120 - 18, yPos, 36, cWhite);
                world.setCursor(120 - 38, yPos - 7); world.print(abs((int)i));
                world.setCursor(120 + 22, yPos - 7); world.print(abs((int)i));
            }
            else {
                //2.5 degree lines - only in the range of -30 to 40
                if ((i<=40)&&(i>=-30)) world.drawFastHLine(120 - 12, yPos, 24, cWhite);
            }
        }
    }

    // Roll Scale & Pointer
    const int scales[]={-60,-45,-30,-20,-10,10,20,30,45,60};
    //for (int a = -60; a <= 60; a += 10) {
    for (int j=0;j<(sizeof(scales)/sizeof(int));j++) {
        int a=scales[j];
        int lng=0;
        if (abs(a)==30) lng=5;
        if (abs(a)==60) lng=9;

        if (a == 0) continue;
        float rad = (a - 90) * 0.01745;

//extreme bank indicators
if (abs(data.roll) > 40.0f && abs(a) >= 30) {
    float markerRad = (a - 90) * 0.0174533f;

    // Anchor point on the scale
    int cx = 120 + cos(markerRad) * 105;
    int cy = 120 + sin(markerRad) * 105;

    // POINTING DIRECTION:
    // Instead of pointing at (120,120), we point TANGENT to the circle.
    // If a is positive (Right), we point "Up/Left" along the arc.
    // If a is negative (Left), we point "Up/Right" along the arc.
    float pointRad = (a > 0) ? (markerRad - 1.5708f) : (markerRad + 1.5708f);

    int tipLen = 10;
    int wingSpan = 12;
    int thickness = 6;

    for (int t = 0; t < thickness; t++) {
        // Offset thickness inward toward center of screen
        float inwardRad = markerRad + 3.14159f;
        int ox = cx + cos(inwardRad) * t;
        int oy = cy + sin(inwardRad) * t;

        int tipX = ox + cos(pointRad) * tipLen;
        int tipY = oy + sin(pointRad) * tipLen;

        // Wing points (aimed back away from the tip)
        int w1X = ox + cos(pointRad + 2.4) * wingSpan;
        int w1Y = oy + sin(pointRad + 2.4) * wingSpan;

        int w2X = ox + cos(pointRad - 2.4) * wingSpan;
        int w2Y = oy + sin(pointRad - 2.4) * wingSpan;

        world.drawLine(tipX, tipY, w1X, w1Y, 0xF800);
        world.drawLine(tipX, tipY, w2X, w2Y, 0xF800);
    }
}

// --- Extreme Pitch Bank Limits (Goalposts) ---
// If nose is high (>20) or low (<-10), show 30-degree bank limits
if (data.pitch > 20.0f || data.pitch < -10.0f) {
    uint16_t goalColor = cYellow;

    // Draw markers at -30 and +30 on the roll scale
    float angles[] = {-30.0f, 30.0f};
    for (float a : angles) {
        float rad = (a - 90.0f) * 0.0174533f;

        // Calculate the inner and outer points for a thick radial bar
        int x1 = 120 + cos(rad) * 90;
        int y1 = 120 + sin(rad) * 90;
        int x2 = 120 + cos(rad) * 110;
        int y2 = 120 + sin(rad) * 110;

        // Draw a thick line (using a small offset for "bold" look)
        world.drawLine(x1, y1, x2, y2, goalColor);
        world.drawLine(x1+1, y1, x2+1, y2, goalColor);
        world.drawLine(x1-1, y1, x2-1, y2, goalColor);
    }
}


//roll scale lines
        world.drawLine(120 + cos(rad)*(105+lng), 120 + sin(rad)*(105+lng), 120 + cos(rad)*95, 120 + sin(rad)*95, cWhite);
        if (abs(a)==45)
        {
        int cx=120 + cos(rad)*98;
        int cy=120 + sin(rad)*98;
        world.fillSmoothCircle(cx,cy,5,cWhite);    //do wider line in the 45 markers

        }

    }
    world.fillTriangle(120, 25, 114, 15, 126, 15, cWhite);

    canvas.fillSprite(cBlack);
    world.pushRotated(&canvas, data.roll, cBlack);

    // Static Overlays
    canvas.fillTriangle(120, 25, 114, 35, 126, 35, cWhite); // Ground pointer
    int slipX = 120 + constrain(data.slip * 150, -20, 20);
    canvas.fillRect(slipX - 8, 37, 16, 4, cWhite); // Slip bar

    // Bird
    canvas.fillRect(45, 118, 40, 4, cYellow); canvas.fillRect(155, 118, 40, 4, cYellow);
    canvas.fillRect(85, 118, 4, 15, cYellow); canvas.fillRect(151, 118, 4, 15, cYellow);
    canvas.fillCircle(120, 120, 5, cYellow);

    // 5. COMPASS TAPE
    int tapeY = 205;
    canvas.fillRect(0, tapeY, 240, 35, tft.color565(15, 15, 15));
    canvas.drawFastHLine(0, tapeY, 240, tft.color565(80, 80, 80));

    for (int ang = (int)data.heading - 95; ang <= (int)data.heading + 95; ang++) {
        if (ang % 5 == 0) {
            int xPos = 120 + (ang - data.heading) * 1.33;
            if (xPos >= 0 && xPos <= 240) {
                int normAng = (ang + 360) % 360;
                if (normAng % 90 == 0) {
                    canvas.drawFastVLine(xPos, tapeY, 10, cWhite);
                    canvas.setTextColor(cWhite); canvas.setFont(&fonts::FreeSansBold12pt7b);
                    canvas.setTextDatum(top_center);
                    const char* labels[] = {"N", "E", "S", "W"};
                    canvas.drawString(labels[normAng / 90], xPos, tapeY + 11);
                } else if (normAng % 10 == 0) {
                    canvas.drawFastVLine(xPos, tapeY, 6, tft.color565(200, 200, 200));
                }
            }
        }
    }

    // THE WHITE BOX (Heading Readout)
    canvas.fillRoundRect(90, tapeY - 5, 60, 26, 3, tft.color565(30, 30, 30)); // Dark background
    canvas.drawRoundRect(90, tapeY - 5, 60, 26, 3, cWhite);                  // White outline
    canvas.setTextColor(cCyan);
    canvas.setTextDatum(top_center);
    canvas.drawNumber((int)data.heading, 120, tapeY - 3);

//TAPES






    // --- 1. CONCAVE SIDEBAR TINTING ---
    // Restricted to yMin-overTint to yMax+overTint
    for (int y = yMin - overTint; y < yMax + overTint; y += 2) {
        int curveNudge = abs(y - midY) / 4;

        // Left Curved Sidebar width calculation
        int leftSidebarEnd = sidetapeW + curveNudge;
        leftSidebarEnd=min(leftSidebarEnd,tintClipping);
        for (int x = 0; x < leftSidebarEnd; x++) {
            uint16_t cL = canvas.readPixel(x, y);
            uint16_t dimmedL = ((cL & 0xF800) >> 1 & 0xF800) | ((cL & 0x07E0) >> 1 & 0x07E0) | ((cL & 0x001F) >> 1 & 0x001F);
            canvas.drawPixel(x, y, dimmedL);
            canvas.drawPixel(x, y + 1, dimmedL);
        }

        // Right Curved Sidebar start calculation
        int rightSidebarStart = (240 - sidetapeW) - curveNudge;
        rightSidebarStart=max(240-tintClipping,rightSidebarStart);
        for (int x = rightSidebarStart; x < 240; x++) {
            uint16_t cR = canvas.readPixel(x, y);
            uint16_t dimmedR = ((cR & 0xF800) >> 1 & 0xF800) | ((cR & 0x07E0) >> 1 & 0x07E0) | ((cR & 0x001F) >> 1 & 0x001F);
            canvas.drawPixel(x, y, dimmedR);
            canvas.drawPixel(x, y + 1, dimmedR);
        }
    }



    // --- 2. SPEED TAPE (Left) ---
    if (data.gpsValid) {
        canvas.setTextDatum(middle_right);
        // Logic to show 3 numbers total (Current +/- nearest 20kts)
        int spdCenter = ((int)data.speed / 20) * 20;
        canvas.setFont(&fonts::FreeSansBold9pt7b);
        canvas.setTextColor(tapeDigitColor);
        for (int val = spdCenter - 40; val <= spdCenter + 40; val += 20) {
            if (val < 0 || abs(val - (int)data.speed) < 5) continue; // Don't draw if too close to pointer
            int yPos = midY - (val - (int)data.speed) * 2;
            if (yPos >= yMin && yPos <= yMax) {
                int curveNudge = abs(yPos - midY) / 4;

                canvas.drawNumber(val, (sidebarW - 25) + curveNudge, yPos); // position the speed tape numbers
            }
        }
        canvas.setTextColor(cWhite);
        // Speed Mask & Pointer
        canvas.fillRect(0, 108, sidebarW, 26, tft.color565(5, 5, 5)); // Opaque black mask
        canvas.setTextDatum(middle_center);
        canvas.setFont(&fonts::FreeSansBold12pt7b);

        canvas.drawNumber((int)data.speed, sidebarW / 2, 124);
    }
    else {
    canvas.fillRect(0, 108, sidebarW, 26, tft.color565(20, 0, 0));
    drawRedX(5, 108, sidebarW - 10, 26);
    }


// --- 2. SPEED ROLLER (LEFT) ---
 float sVal = data.speed;
int sWhole = (int)sVal;
int sLeftPart = sWhole / 10;  // Everything except the units (e.g., 12 from 129)
int sUnits = sWhole % 10;
float sFrac = sVal - (float)sWhole;

int sUnitRoll = (int)(sFrac * 22);
int sLeftRoll = 0;

// The "Kick": If units are 9, start rolling the left side
if (sUnits == 9) {
    sLeftRoll = (int)(sFrac * 22);
}

// Draw Mask & Border
canvas.fillRect(0, 108, sidebarW, 26, tft.color565(5, 5, 5));
canvas.drawRoundRect(-5, 108, sidebarW + 5, 26, 3, cWhite);

// START CLIPPING
canvas.setClipRect(0, 109, sidebarW - 1, 24);
canvas.fillRect(0, 109, sidebarW - 1, 24, tft.color565(5, 5, 5));

canvas.setTextColor(cWhite);
canvas.setFont(&fonts::FreeSansBold12pt7b);
canvas.setTextDatum(top_right);

int sLeftX = 35;  // Adjusted slightly to the left to fit 3 digits
int sUnitX = 52;
int sBaseY = 111;

// --- Draw Left Part (Hundreds + Tens) ---
canvas.drawNumber(sLeftPart, sLeftX, sBaseY + sLeftRoll);
if (sLeftRoll > 0) {
    canvas.drawNumber(sLeftPart + 1, sLeftX, sBaseY + sLeftRoll - 22);
}

// --- Draw Units Column ---
canvas.drawNumber(sUnits, sUnitX, sBaseY + sUnitRoll);
canvas.drawNumber((sUnits + 1) % 10, sUnitX, sBaseY + sUnitRoll - 22);

canvas.clearClipRect();

    // --- 3. ALTITUDE ROLLER (RIGHT) ---
float aVal = data.alt;
int aWhole = (int)abs(aVal);

// The "Tens" part is actually our 20ft step drum (0, 20, 40, 60, 80)
int aTens = aWhole % 100;
int aLeftPart = aWhole / 100; // Hundreds and Thousands combined

// 1. Calculate the 20ft Drum Roll (0 to 18 pixels)
// aWhole % 20 gives 0-19. We map that to the height of the font (18px)
float aFrac = (float)(aWhole % 20) / 20.0f;
int aTensRoll = (int)(aFrac * 18);

// 2. Calculate the Left Part "Kick"
int aLeftRoll = 0;
if (aTens >= 80) {
    // Only kick the left side during the last 20 feet of the hundred
    aLeftRoll = (int)(aFrac * 18);
}

// Draw Mask & Border
canvas.fillRect(240 - sidebarW, 108, sidebarW, 26, tft.color565(5, 5, 5));
canvas.drawRoundRect(240 - sidebarW, 108, sidebarW + 5, 26, 3, cWhite);

// START CLIPPING
canvas.setClipRect(240 - sidebarW + 1, 109, sidebarW - 1, 24);
canvas.fillRect(240 - sidebarW + 1, 109, sidebarW - 1, 24, tft.color565(5, 5, 5));

int aBaseY = 113; // Base Y for the 9pt and 12pt fonts

// --- A. Draw Left Part (Hundreds/Thousands) ---
canvas.setFont(&fonts::FreeSansBold12pt7b);
canvas.setTextDatum(top_right);
int drumX = 210;

char aBuf[16];
if (aVal < 0) sprintf(aBuf, "-%d", aLeftPart);
else sprintf(aBuf, "%d", aLeftPart);

canvas.drawString(aBuf, drumX, aBaseY + aLeftRoll - 2); // -2 to align with smaller font
if (aLeftRoll > 0) {
    if (aVal < 0) sprintf(aBuf, "-%d", aLeftPart + 1);
    else sprintf(aBuf, "%d", aLeftPart + 1);
    canvas.drawString(aBuf, drumX, aBaseY + aLeftRoll - 18 - 2);
}

// --- B. Draw Tens Column (20ft steps) ---
canvas.setFont(&fonts::FreeSansBold9pt7b);
canvas.setTextDatum(top_left);
int rX = drumX + 2;

// Current 20ft step
int currentStep = (aTens / 20) * 20;
sprintf(aBuf, "%02d", currentStep);
canvas.drawString(aBuf, rX, aBaseY + aTensRoll);

// Next 20ft step
sprintf(aBuf, "%02d", (currentStep + 20) % 100);
canvas.drawString(aBuf, rX, aBaseY + aTensRoll - 18);

canvas.clearClipRect();


 // --- 3. ALTITUDE TAPE (Right Scrolling Numbers) ---
if (data.gpsValid) {
    canvas.setTextDatum(middle_left);
    int altCenter = ((int)data.alt / 100) * 100;
    canvas.setTextColor(tapeDigitColor);
    for (int val = altCenter - 200; val <= altCenter + 200; val += 100) {
        // Hide tape numbers when they are behind the center pointer mask
        if (abs(val - (int)data.alt) < 45) continue;

        int yPos = midY - (val - data.alt) * 0.4;
        if (yPos >= yMin && yPos <= yMax) {
            int curveNudge = abs(yPos - midY) / 4;
            int xBase = (240 - sidebarW + 30) - curveNudge; // Base anchor for thousands

            int vThous = abs(val) / 1000;
            int vHunds = (abs(val) % 1000) / 100;

            // Draw Thousands (Larger)
            canvas.setFont(&fonts::FreeSansBold12pt7b);
            canvas.drawNumber(vThous, xBase, yPos);

            // Calculate dynamic offset based on how wide the thousands are
            int thousWidth = canvas.textWidth(String(vThous));

            // Draw Hundred digit (9pt) - Offset dynamically + 2px gap
            canvas.setFont(&fonts::FreeSansBold9pt7b);
            canvas.drawNumber(vHunds, xBase + thousWidth + 2, yPos);
        }
    }

}
else {
    canvas.fillRect(240 - sidebarW, 108, sidebarW, 26, tft.color565(20, 0, 0));
    drawRedX(240 - sidebarW + 5, 108, sidebarW - 10, 26);
}

// --- 4. VERTICAL SPEED INDICATOR (VSI) ---
    int vsiX = 240 - sidebarW;
    int vsiY = 134;
    int vsiW = 48; // Slightly wider to fit the sign and decimal comfortably
    int vsiH = 22;

    // A. Draw the Box
    canvas.fillRoundRect(vsiX, vsiY, vsiW, vsiH, 3, tft.color565(40, 40, 40));
    canvas.drawRoundRect(vsiX, vsiY, vsiW, vsiH, 3, cWhite);

    // B. Format to Thousands (e.g. 1200 -> 1.2)
    float vsDisplay = fpm / 1000.0f;
    char vsBuf[8];

    if (vsDisplay >= 0.05f) {
        sprintf(vsBuf, "+%.1f", vsDisplay);
        canvas.setTextColor(VSIascColor); // Green for climbing
    } else if (vsDisplay <= -0.05f) {
        sprintf(vsBuf, "%.1f", vsDisplay); // sprintf adds the '-' sign
        canvas.setTextColor(VSIdscColor); // Red for descending
    } else {
        sprintf(vsBuf, "0.0");
        canvas.setTextColor(cWhite);
    }

    // C. Render
    canvas.setTextDatum(middle_center);
    canvas.setFont(&fonts::FreeSansBold12pt7b);
    canvas.drawString(vsBuf, vsiX + (vsiW / 2), vsiY + (vsiH / 2) + 1);


       //PUSH
    tft.startWrite(); canvas.pushSprite(0, 0); tft.endWrite();
}
*/
