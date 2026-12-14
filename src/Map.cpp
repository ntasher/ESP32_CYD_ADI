#include "Map.h"
#include <LittleFS.h>
#include <math.h>

extern LGFX_Sprite canvas;
#define GPSBDEBUG



void drawFloatingAlt(float alt, int x, int y, bool gps) {
    int aWhole = (int)abs(alt);
    int aTens = aWhole % 100;
    int aLeft = aWhole / 100;
    float aFrac = (float)(aWhole % 20) / 20.0f;
    int aTensRoll = (int)(aFrac * 18);
    int aLeftRoll = (aTens >= 80) ? aTensRoll : 0;
    uint16_t numColor = cWhite;
    if (gps)
        numColor = cMagenta;
    canvas.setTextColor(numColor);
    canvas.fillRoundRect(x, y, 50, 26, 3, canvas.color565(30, 30, 30));
    canvas.drawRoundRect(x, y, 50, 26, 3, cWhite);
    canvas.setClipRect(x + 1, y + 1, 48, 24);
    
    canvas.setFont(&fonts::FreeSansBold12pt7b);
    canvas.setTextDatum(top_right);
    canvas.drawNumber(aLeft, x + 28, y + 2 + aLeftRoll);
    if (aLeftRoll > 0) canvas.drawNumber(aLeft + 1, x + 28, y + 2 + aLeftRoll - 18);
    
    canvas.setFont(&fonts::FreeSansBold9pt7b);
    canvas.setTextDatum(top_left);
    char buf[4];
    sprintf(buf, "%02d", (aTens / 20) * 20);
    canvas.drawString(buf, x + 30, y + 4 + aTensRoll);
    sprintf(buf, "%02d", ((aTens / 20) * 20 + 20) % 100);
    canvas.drawString(buf, x + 30, y + 4 + aTensRoll - 18);
    canvas.clearClipRect();
}

void drawFloatingSpeed(float speed, int x, int y, bool gps) {
    int sWhole = (int)speed;
    float sFrac = speed - sWhole;
    int sRoll = (int)(sFrac * 18);
    uint16_t numColor = cWhite;
    if (gps)
        numColor = cMagenta;
    canvas.setTextColor(numColor);

    canvas.fillRoundRect(x, y, 50, 26, 3, canvas.color565(30, 30, 30));
    canvas.drawRoundRect(x, y, 50, 26, 3, cWhite);
    canvas.setClipRect(x + 1, y + 1, 48, 24);
    canvas.setFont(&fonts::FreeSansBold12pt7b);
    canvas.setTextDatum(top_center);
    
    canvas.drawNumber(sWhole, x + 25, y + 2 + sRoll);
    canvas.drawNumber(sWhole + 1, x + 25, y + 2 + sRoll - 18);
    canvas.clearClipRect();
}

uint16_t tcx, tcy;
bool exitMap;

static TileCache cache[9];

void renderMap(const FlightData &data) {
    long int nn=millis();
    exitMap = false;
    const int tileSize = 180;
    const int screenSize = 240;

    // --- 1. GPS TO PIXEL TRANSLATION ---
    float lonPct = (data.lon - MAP_LON_MIN) / (MAP_LON_MAX - MAP_LON_MIN);
    float latPct = (MAP_LAT_MAX - data.lat) / (MAP_LAT_MAX - MAP_LAT_MIN);

    // Position of aircraft in the total image
    int currentMapX = (int)(lonPct * MAP_PIXEL_W);
    int currentMapY = (int)(latPct * MAP_PIXEL_H);

    // --- 2. VIEWPORT / CAMERA LOGIC ---
    // Camera is centered on aircraft, worldX/Y is top-left of the 240x240 screen
    int worldX = currentMapX - 120+data.mapX; 
    int worldY = currentMapY - 120+data.mapY;

    // Determine which tile the top-left corner of the screen falls into
    int tileIdxX = (worldX >= 0) ? (worldX / tileSize) : ((worldX - tileSize + 1) / tileSize);
    int tileIdxY = (worldY >= 0) ? (worldY / tileSize) : ((worldY - tileSize + 1) / tileSize);

    // Pixel offset within that starting tile
    int offsetX = worldX - (tileIdxX * tileSize);
    int offsetY = worldY - (tileIdxY * tileSize);

    canvas.fillSprite(0x0000);
    //Serial.printf("1 Rendering took %d ms\n",millis()-nn);
    // --- 3. TILE RENDERING ---
    // Check if the center tile has changed
    static int lastBaseX = -1, lastBaseY = -1;
    bool tilesChanged = (tileIdxX != lastBaseX || tileIdxY != lastBaseY);

    if (tilesChanged) {
        lastBaseX = tileIdxX;
        lastBaseY = tileIdxY;

        for (int i = 0; i < 9; i++) {
            int tx = i % 3;
            int ty = i / 3;
            int currX = tileIdxX + tx;
            int currY = tileIdxY + ty;

            // 1. Free old data
            if (cache[i].data) { free(cache[i].data); cache[i].data = nullptr; }

            // 2. Load new data if within bounds
            if (currX >= 0 && currX < TILE_COLS && currY >= 0 && currY < TILE_ROWS) {
                char path[32];
                sprintf(path, "/t/%d/%d.jpg", currX, currY);
                if (LittleFS.exists(path)) {
                    File f = LittleFS.open(path, "r");
                    if (f) {
                        cache[i].size = f.size();
                        cache[i].data = (uint8_t*)malloc(cache[i].size);
                        if (cache[i].data) {
                            f.read(cache[i].data, cache[i].size);
                        }
                        f.close();
                    }
                }
                cache[i].x = currX;
                cache[i].y = currY;
            }
        }
    }

    // --- RENDERING FROM RAM ---
    for (int i = 0; i < 9; i++) {
        if (cache[i].data) {
            int tx = i % 3;
            int ty = i / 3;
            int dx = (tx * tileSize) - offsetX;
            int dy = (ty * tileSize) - offsetY;

            // DrawJpg from RAM is MUCH faster than from File
            // --- OPTIMIZATION: VIEWBOX SKIP ---
        // Only decode if at least part of the tile is on the 240x240 screen
        if (dx < 240 && dx > -tileSize && dy < 240 && dy > -tileSize) {
            canvas.drawJpg(cache[i].data, cache[i].size, dx, dy);
        }
        }
    }
   // Serial.printf("1 endering took %d ms\n",millis()-nn);
   
// Breadcrumbs

   for (int i = 0; i < mapTrail.trailCount; i++) {
    int sx = mapTrail.trailX[i] - worldX;
    int sy = mapTrail.trailY[i] - worldY;

    // Boundary check with a 2-pixel margin so dots don't "pop" in/out
    if (sx >= -2 && sx < 242 && sy >= -2 && sy < 242) {
        
        // 1. Draw a 3px Black background (The "Halo")
        canvas.fillCircle(sx, sy, 3, 0x0000); 
        
        // 2. Draw a 2px Neon color center
        // Choose Magenta (0xF81F) or Cyan (0x07FF)
        canvas.fillCircle(sx, sy, 2, 0xF81F); 
    }
}
  //  Serial.printf("2 endering took %d ms\n",millis()-nn);
   // --- 4. AIRCRAFT FIGURE (Centered on Screen) ---
   //render only if map is not moved
    float rad = (data.heading - 90) * 0.0174533f;
    float cosR = cos(rad); float sinR = sin(rad);
    auto rotX = [&](float x, float y) { return 120-data.mapX + (x * cosR - y * sinR); };
    auto rotY = [&](float x, float y) { return 120 - data.mapY+ (x * sinR + y * cosR); };

    // Determine colors based on GPS status
    uint16_t bodyColor;
    uint16_t outlineColor;

    if (data.gpsValid) {
        bodyColor = canvas.color565(40, 40, 40); // Dark Grey
        outlineColor = 0xFFFF;                  // White
    } else {
        bodyColor = 0xF800;                     // Red
        outlineColor = 0xFFE0;                  // Yellow
    }

    // Wings
    canvas.fillTriangle(rotX(0,-22), rotY(0,-22), rotX(0,22), rotY(0,22), rotX(10,0), rotY(10,0), bodyColor);
    canvas.drawTriangle(rotX(0,-22), rotY(0,-22), rotX(0,22), rotY(0,22), rotX(10,0), rotY(10,0), outlineColor);
    // Tail
    canvas.fillTriangle(rotX(-12,-10), rotY(-12,-10), rotX(-12,10), rotY(-12,10), rotX(-5,0), rotY(-5,0), bodyColor);
    canvas.drawTriangle(rotX(-12,-10), rotY(-12,-10), rotX(-12,10), rotY(-12,10), rotX(-5,0), rotY(-5,0), outlineColor);
    // Fuselage
    canvas.fillTriangle(rotX(25,0), rotY(25,0), rotX(-18,-3), rotY(-18,-3), rotX(-18,3), rotY(-18,3), bodyColor);
    canvas.drawTriangle(rotX(25,0), rotY(25,0), rotX(-18,-3), rotY(-18,-3), rotX(-18,3), rotY(-18,3), outlineColor);


if (data.GPSdebug) {
        // --- GPS DEBUG OVERLAY ---
        int debugX = 5;
        int debugY = 95;
        canvas.fillRoundRect(debugX, debugY, 90, 55, 3, canvas.color565(0, 0, 50)); // Dark Blue box
        canvas.drawRoundRect(debugX, debugY, 90, 55, 3, cWhite);
        
        canvas.setTextDatum(top_left);
        canvas.setFont(&fonts::Font0); // Use small compact font
        canvas.setTextColor(cWhite);
        
        canvas.setCursor(debugX + 5, debugY + 5);
        canvas.printf("Sats: %d", gps.satellites.value());
        
        canvas.setCursor(debugX + 5, debugY + 15);
        canvas.printf("HDOP: %.1f", gps.hdop.hdop());
        
        canvas.setCursor(debugX + 5, debugY + 25);
        // If Chars is 0, check your RX/TX wiring!
        canvas.printf("Chars: %lu", gps.charsProcessed());
        
        canvas.setCursor(debugX + 5, debugY + 35);
        if (gps.location.age() > 100000) {
            canvas.setTextColor(0xF800); // Red
            canvas.print("Fix: NONE");
        } else {
            canvas.setTextColor(0x07E0); // Green
            canvas.printf("Age: %lums", gps.location.age());
        }
    }
    else 
    {
   
          // 4. Overlays
    drawFloatingSpeed(data.speed, 15, 110,data.gpsValid); 
    drawFloatingAlt(data.alt, 175, 110,data.gpsValid);
    int boxW = 50;
    int boxH = 24;
    int boxX = 120 - (boxW / 2);
    int boxY = 22; // Moved 20 points down from 2
     // B. The Box
    canvas.fillRect(boxX, boxY, boxW, boxH, 0x0000);
    canvas.drawRect(boxX, boxY, boxW, boxH, 0xFFFF);

    // C. Numeric Heading
    canvas.setFont(&fonts::FreeSansBold12pt7b);
    canvas.setTextColor(0xFFFF);
    canvas.setTextDatum(middle_center);
    char hBuf[4];
    sprintf(hBuf, "%03d", (int)data.heading % 360);
    canvas.drawString(hBuf, 120, boxY + (boxH / 2) + 1);
    }

    canvas.pushSprite(0, 0);
    ///Serial.printf("3 Rendering took %d ms\n",millis()-nn);
}