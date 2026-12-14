#include "Sim.h"
#include "Persistence.h"
#include "Config.h"
#include "Map.h"
#include <Arduino.h>
#include <math.h>

struct ProfileStats {
    float maxThrust;
    float dragCoeff;
    float climbRateMult;
};

// Matches Display.h SpeedBands profiles[4] and Config.cpp:
// 0 = C-172, 1 = A-320, 2 = B-737, 3 = F-16
static const ProfileStats simProfiles[4] = {
    {15.0f,  0.0010f, 1.0f}, // 0: Cessna 172
    {40.0f,  0.00055f, 2.2f}, // 1: Airbus A-320
    {45.0f,  0.00050f, 2.5f}, // 2: Boeing 737
    {120.0f, 0.00020f, 8.0f}  // 3: F-16
};

static float simPower = 0.8f;
static unsigned long lastSimMs = 0;

void updateSimulation(FlightData &data, bool enabled) {
    unsigned long now = millis();
    if (lastSimMs == 0) {
        lastSimMs = now;
        return;
    }
    float dt = (now - lastSimMs) / 1000.0f;
    lastSimMs = now;

    if (!enabled || dt <= 0.0f || dt > 1.0f) return;

    FlightData snap = getFlightAttitude();
    int profileIdx = constrain(snap.simProfile, 0, 3);
    const ProfileStats &p = simProfiles[profileIdx];

    // 1. Power logic
    if (snap.pitch < -5.0f) {
        simPower -= (0.8f / 5.0f) * dt;
        if (simPower < 0.2f) simPower = 0.2f;
    } else {
        simPower += (0.8f / 3.0f) * dt;
        if (simPower > 0.8f) simPower = 0.8f;
    }

    // 2. Speed physics
    float thrust = simPower * p.maxThrust;
    float drag = (snap.speed * snap.speed) * p.dragCoeff;
    float gravityEffect = sinf(snap.pitch * 0.0174533f) * 20.0f;

    float newSpeed = snap.speed + (thrust - drag - gravityEffect) * dt;
    if (newSpeed < 0.0f) newSpeed = 0.0f;
    if (newSpeed > 999.0f) newSpeed = 999.0f;

    // 3. Altitude & VSI (ft/min)
    float verticalSpeedFps = (newSpeed * 1.68781f) * sinf(snap.pitch * 0.0174533f) * p.climbRateMult;
    float newAlt = constrain(snap.alt + verticalSpeedFps * dt, 0.0f, 9999.0f);
    float rawFpm = constrain(verticalSpeedFps * 60.0f, -6000.0f, 6000.0f);
    float newVsi = (snap.filteredVSI * 0.80f) + (rawFpm * 0.20f);

    updateSimFlightState(newSpeed, newAlt, newVsi);
}

void updateMapSim(FlightData &data, float dt) {
    if (data.speed < 1.0f) return;
    float pixelsPerKnotSecond = 0.2f;
    float angleRad = (data.heading - 90.0f) * 0.0174533f;
    float dx = data.speed * pixelsPerKnotSecond * cosf(angleRad) * dt;
    float dy = data.speed * pixelsPerKnotSecond * sinf(angleRad) * dt;
    updateMapOffset(dx, dy);
}
