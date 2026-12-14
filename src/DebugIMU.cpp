#include "DebugIMU.h"


void updateIMUHistory(const SensorState& hw) {
    imuHist.data[0][imuHist.head] = hw.accX;
    imuHist.data[1][imuHist.head] = hw.accY;
    imuHist.data[2][imuHist.head] = hw.accZ;
    imuHist.data[3][imuHist.head] = hw.gyroX;
    imuHist.data[4][imuHist.head] = hw.gyroY;
    imuHist.data[5][imuHist.head] = hw.gyroZ;
    
    imuHist.head = (imuHist.head + 1) % GRAPH_SAMPLES;
}

void renderDebugIMU() {
    canvas.fillSprite(TFT_BLACK);
    canvas.setFont(&fonts::Font0);
    canvas.setTextDatum(middle_left);

    const char* labels[] = {"AX", "AY", "AZ", "GX", "GY", "GZ"};
    // Gyro range increased from 6 to 30 rad/s (5x less sensitive)
    float yRanges[] = {2.0f, 2.0f, 2.0f, 30.0f, 30.0f, 30.0f}; 

    for (int i = 0; i < GRAPH_COUNT; i++) {
        int baseY = GRAPH_Y_START + (i * (GRAPH_Y_HEIGHT + GRAPH_SPACING));
        int midY = baseY + (GRAPH_Y_HEIGHT / 2);
        
        // Draw Labels
        canvas.setTextColor(TFT_SILVER);
        canvas.drawString(labels[i], 10, midY);

        // Draw Graph Background/Frame
        canvas.drawRect(GRAPH_X_START - 1, baseY - 1, GRAPH_SAMPLES + 2, GRAPH_Y_HEIGHT + 2, 0x3186);
        
        // --- ZERO Y AXIS (Dark Grey Line) ---
       
        // Draw Data Points
        for (int x = 0; x < GRAPH_SAMPLES; x++) {
            int idx = (imuHist.head + x) % GRAPH_SAMPLES;
            float val = imuHist.data[i][idx];
            
            float limit = yRanges[i];
            // Scale value to +/- 10 pixel offset from center
            int yOff = (int)((val / limit) * (GRAPH_Y_HEIGHT / 2));
            
            uint16_t color = TFT_WHITE;
            if (abs(val) > limit) {
                color = TFT_RED;
                yOff = (val > 0) ? (GRAPH_Y_HEIGHT / 2) : -(GRAPH_Y_HEIGHT / 2);
            }

            int drawY = midY - yOff;
            canvas.drawPixel(GRAPH_X_START + x, drawY, color);
        }
         canvas.drawFastHLine(GRAPH_X_START, midY, GRAPH_SAMPLES, cYellow); // Dark Grey (RGB 64,64,64)

    }

    canvas.setTextColor(TFT_DARKGREY);
    canvas.drawCenterString("IMU DEBUG - ACCEL +/-2G | GYRO +/-30r/s", 120, 220);
    
    canvas.pushSprite(0, 0);
}   