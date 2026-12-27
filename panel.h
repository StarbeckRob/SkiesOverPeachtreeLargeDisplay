#pragma once

#include <stdint.h>

// Waveshare ESP32-S3-Touch-LCD-7B, 1024x600 RGB565.
// The backlight is the only lamp on the board. It is expander pin IO2.
bool panelBusBegin();
void panelLamp(bool on);
bool panelStart(uint16_t **framebuffer);
