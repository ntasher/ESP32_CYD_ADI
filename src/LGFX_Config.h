#pragma once
#include <LovyanGFX.hpp>
#include "Hardware.h" // Your Source of Truth

class LGFX : public lgfx::LGFX_Device
{
  lgfx::Panel_GC9A01 _panel;
  lgfx::Bus_SPI      _bus;

public:
  LGFX(void)
  {
    // -------- SPI bus config --------
    {
      auto cfg = _bus.config();

      // Both C3 and S3 typically use SPI2_HOST for the display
      cfg.spi_host = SPI2_HOST;   
      cfg.spi_mode = 0;
      cfg.freq_read  = 16000000;
      cfg.spi_3wire  = false;      // GC9A01 is usually 3-wire SPI
      cfg.use_lock   = true;

      #if defined(BOARD_C3_ROUND)
        cfg.dma_channel = -1;     // No DMA for C3 as per your original setup
         cfg.freq_write = 16000000;  // Bumped to 40MHz for smoother flight gauges
     
      #else
        cfg.dma_channel = SPI_DMA_CH_AUTO; // S3 supports DMA for faster rendering
         cfg.freq_write = 40000000;  // Bumped to 40MHz for smoother flight gauges
     
      #endif

      // Use the macros from Hardware.h
      cfg.pin_sclk = TFT_SCLK;
      cfg.pin_mosi = TFT_MOSI;
      cfg.pin_miso = -1;          // MISO is usually -1 for these displays
      cfg.pin_dc   = TFT_DC;

      _bus.config(cfg);
      _panel.setBus(&_bus);
    }

    // -------- Panel config --------
    {
      auto cfg = _panel.config();

      cfg.pin_cs   = TFT_CS;
      cfg.pin_rst  = TFT_RST;
      cfg.pin_busy = -1;

      cfg.panel_width  = 240;
      cfg.panel_height = 240;
      cfg.offset_x     = 0;
      cfg.offset_y     = 0;

      cfg.readable   = false;
      cfg.invert     = true;
      cfg.rgb_order  = false;
      cfg.dlen_16bit = false;

      _panel.config(cfg);
    }
    setPanel(&_panel);
  }
};
