#ifndef DEBUG_IMU_H
#define DEBUG_IMU_H

#include "Display.h"
#include "Hardware.h"
#include <Arduino.h>
#include "sensor.h"

#define GRAPH_SAMPLES 150
#define GRAPH_COUNT 6
#define GRAPH_Y_HEIGHT 20
#define GRAPH_SPACING 4
#define GRAPH_X_START 45
#define GRAPH_Y_START 45

struct IMUHistory {
    float data[GRAPH_COUNT][GRAPH_SAMPLES];
    int head = 0;
};

static IMUHistory imuHist;
void updateIMUHistory(const SensorState& hw);
void renderDebugIMU();

#endif