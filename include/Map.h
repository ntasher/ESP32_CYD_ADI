#ifndef MAP_H
#define MAP_H
#include "Display.h"
#include "Hardware.h"


// MapState is redundant if we use currentAttitude.mapX/Y/heading

// --- SHARED MAP CONSTANTS (Europe & Middle East: Netherlands to Jordan) ---
const float MAP_LAT_MAX = 54.000000f; 
const float MAP_LAT_MIN = 29.000000f; 
const float MAP_LON_MAX = 39.500000f; 
const float MAP_LON_MIN = 3.000000f; 

const int MAP_PIXEL_W = 9720; 
const int MAP_PIXEL_H = 8856;
const int TILE_COLS = 54;
const int TILE_ROWS = 50;


void renderMap(const FlightData &data); 
void initMap();

struct TileCache {
    int x = -1, y = -1;
    uint8_t* data = nullptr;
    size_t size = 0;
};


#endif