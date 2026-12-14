#ifndef CONFIG_H
#define CONFIG_H

#include <Arduino.h>
#include "Hardware.h"


// UI Functions
void runSetupMenu();
void drawSplash(const char* path);
void drawMenuUI(const char* msg, const char* btn1, const char* btn2);
int getMenuTouch();

// Sub-Menu Handlers
void setupSimMode();
void setupMagCal();
void setupAccelLevel();
void setupAutoClock();
void drawConfigScreen(const char* title);
void setupGyroCal();
void setupVibFilter();

// Simulation/Clock Enums
enum SimProfile { CESSNA_172 = 0, BOEING_737 = 1, F16 = 2 };
enum AutoClockTimer { CLOCK_OFF = 0, CLOCK_10S = 10, CLOCK_30S = 30, CLOCK_60S = 60 };

#endif
