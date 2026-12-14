#define GC9A01_DRIVER   // correct for almost all 240x240 round LCDs

#define TFT_WIDTH  240
#define TFT_HEIGHT 240

// ===== SAFE GPIOs ONLY =====
/*
#define TFT_MOSI  7
#define TFT_SCLK  6
#define TFT_CS    10
#define TFT_DC    9
#define TFT_RST   8
*/
// ===== DO NOT define BL =====
// BL = GPIO3 → handled manually

#define SPI_FREQUENCY  16000000

// Minimal features
#define LOAD_GLCD
#define LOAD_FONT2
