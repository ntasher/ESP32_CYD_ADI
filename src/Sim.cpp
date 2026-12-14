#include "Sim.h"
#include "Persistence.h"
#include "Config.h" // To ensure SimProfile enum is visible
#include "Map.h"
#include <Arduino.h>

struct ProfileStats {
    float maxThrust;
    float dragCoeff;
    float climbRateMult;
};

// Define the profiles locally or in the header
static ProfileStats simProfiles[] = {
    {15.0f, 0.001f, 1.0f},  // Cessna 172
    {45.0f, 0.0005f, 2.5f}, // Boeing 737
    {120.0f, 0.0002f, 8.0f} // F16
};

static float simPower = 0.8f;
static unsigned long lastSimMs = 0;

void updateSimulation(FlightData &data, bool enabled) {
    unsigned long now = millis();
    float dt = (now - lastSimMs) / 1000.0f;
    lastSimMs = now;

    if (!enabled || dt <= 0 || dt > 1) return;

    int profileIdx = loadSimProfile(); 
    ProfileStats p = simProfiles[profileIdx]; // Now 'p' is defined

    // 1. POWER LOGIC
    if (data.pitch < -5.0f) {
        simPower -= (0.8f / 5.0f) * dt;
        if (simPower < 0.2f) simPower = 0.2f;
    } else {
        simPower += (0.8f / 3.0f) * dt;
        if (simPower > 0.8f) simPower = 0.8f;
    }

    // 2. SPEED PHYSICS (using dt)
    float thrust = simPower * p.maxThrust; 
    float drag = (data.speed * data.speed) * p.dragCoeff;
    float gravityEffect = sin(data.pitch * 0.01745f) * 20.0f;

    data.speed += (thrust - drag - gravityEffect) * dt;
    if (data.speed < 0) data.speed = 0;

    // 3. ALTITUDE
    float verticalSpeedFps = (data.speed * 1.68781f) * sin(data.pitch * 0.01745f) * p.climbRateMult;
    data.alt += verticalSpeedFps * dt;
    if (data.alt<0) data.alt=0;
    if (data.alt>9999) data.alt=9999;
 }

void updateMapSim(FlightData &data, float dt) {
    if (data.speed < 1.0f) return; // Don't move if we are stationary

    // Adjust this to change how "fast" the map moves relative to speed
    float pixelsPerKnotSecond = 0.2f; 
    
    // Convert heading to Radians (Standard math uses 0 rad at East, 
    // but aviation uses 0 deg at North, so we adjust by subtracting 90 deg)
    float angleRad = (data.heading - 90.0f) * 0.0174533f;

    // Standard Trig
    data.mapX += data.speed * pixelsPerKnotSecond * cos(angleRad) * dt;
    data.mapY += data.speed * pixelsPerKnotSecond * sin(angleRad) * dt;

    // Keep us on the map
    data.mapX = constrain(data.mapX, 120, MAP_PIXEL_W - 120);
    data.mapY = constrain(data.mapY, 120, MAP_PIXEL_H - 120);
}