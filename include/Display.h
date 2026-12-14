#ifndef DISPLAY_H
#define DISPLAY_H

#include <Arduino.h>
#include "LGFX_Config.h"
#include "Sensors.h"
#include "Hardware.h"

// Screen modes (Order: ADI -> HSI -> EIS -> MAP)
enum DisplayMode { SCREEN_ADI = 0, SCREEN_HSI = 1, SCREEN_EIS = 2, SCREEN_MAP = 3, SCREEN_CLOCK = 4 };
#define SCREEN_COMPASS SCREEN_HSI

// Global UI State
enum SystemState { SPLASH, MAP_ST, CONFIG_ST }; 

// Function Prototypes
void initDisplay();
void renderInstrument(const FlightData &data, float pitchScale);
void renderEIS(const FlightData &data);

// Global Sprites
extern LGFX tft;
extern LGFX_Sprite canvas; 
extern LGFX_Sprite world;

// Color Definitions
const uint16_t cBlack   = 0x0000;
const uint16_t cWhite   = 0xFFFF;
const uint16_t cYellow  = 0xFFE0;
const uint16_t cRed     = 0xF800;
const uint16_t cCyan    = 0x07FF;
const uint16_t cGrey    = 0x8410;
const uint16_t cSkyBlue = 0x549F; 
const uint16_t cBrown   = 0x8200; 
const uint16_t cMagenta = 0xf09d;
const uint16_t cOffWhile = 0xef5c;


// --- SPEED BAND STRUCTURE ---
struct SpeedBands {
    int vso, vs1, vfe, vno, vne;
};

// Define aircraft profiles (0 = C-172, 1 = A-320, 2 = B-737, 3 = F-16)
const SpeedBands profiles[] = {
    {40, 48, 85, 129, 163},    // 0: C-172
    {115, 135, 215, 290, 350},  // 1: A-320
    {140, 160, 230, 320, 350},  // 2: B-737
    {150, 200, 350, 700, 800}   // 3: F-16
};

// --- COLORS & PROFILES ---
const uint16_t DARK_GREEN = 0x0488; // A richer, dark green for GI275 style
const uint16_t DARK_YELLOW = 0xFF60; // Darker yellow (better visibility)


enum AHRSMode { MODE_STD = 0, MODE_MAHONY = 1, MODE_ADAFRUIT = 2 };
extern int currentAHRSMode;
const float kpValues[] = {0.01,  0.1, 0.5,1.0, 2.0};
const float kiValues[] = {0.0, 0.005, 0.01, 0.05, 0.10};
extern int kpIdx; 
extern int kiIdx; 
extern int barPage;

#endif