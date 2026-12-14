#ifndef EIS_H
#define EIS_H

#include <Arduino.h>
#include "Display.h"
#include "Sensors.h"

// Render the Garmin GI275-style Engine Indication System (EIS) Page
void renderEIS(const FlightData &data);

#endif // EIS_H
