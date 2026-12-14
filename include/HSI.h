#ifndef HSI_H
#define HSI_H
#include "Display.h"
#include "Hardware.h"
#include "Clock.h"


void renderHSI(float heading, float track, float speed);
void renderHSI2(float heading, float track, float speed) ;
extern FlightClock myClock;
#endif