#ifndef CLOCK_H
#define CLOCK_H

#include "Display.h"
#include "Hardware.h"
#include <Arduino.h>
#include <Timezone.h>
#include <Preferences.h>

class FlightClock {
public:
    FlightClock();
    void begin();
    void updateFromGPS(float lat, float lon);
    void render(int x, int y, int color = 0x07E0);
    time_t toLocalTime(time_t utcNow, TimeChangeRule **tcr = nullptr) const;

private:
    Timezone* _activeTZ;
    int _currentTZID;
    void _setTZByID(int id);
};

void renderClock();
extern FlightClock myClock;
extern Timezone tzIsrael;

#endif
