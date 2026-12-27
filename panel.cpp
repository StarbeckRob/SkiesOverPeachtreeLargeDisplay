#include "panel.h"

#include <Arduino.h>
#include "driver/i2c_master.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_panel_rgb.h"
#include "hal/lcd_types.h"

// Pin map and porch timings are the Waveshare ESP32-S3-Touch-LCD-7B values.
// The IO expander is the CH32 device at 0x24. IO2 is the backlight, IO3 is LCD reset.

static constexpr uint8_t EXPANDER_ADDR = 0x24;
static constexpr uint8_t REG_MODE = 0x02;
static constexpr uint8_t REG_OUTPUT = 0x03;
static constexpr int PIN_BACKLIGHT = 2;
static constexpr int PIN_LCD_RST = 3;
static constexpr int PIN_USB_SEL = 5;
static constexpr int PIN_LCD_PWR = 6;
static constexpr uint8_t REG_PWM = 0x05;

static i2c_master_dev_handle_t expander = nullptr;
static uint8_t expanderOut = 0xDF;
static bool busReady = false;

static bool expanderWrite(uint8_t reg, uint8_t value) {
  uint8_t data[2] = {reg, value};
  esp_err_t err = i2c_master_transmit(expander, data, sizeof(data), 100);
  if (err != ESP_OK) {
    Serial.printf("[LCD] expander write %02x failed %d\n", reg, (int)err);
    return false;
  }
  return true;
}

static bool expanderSet(int pin, int value) {
  if (value) expanderOut |= (uint8_t)(1u << pin);
  else expanderOut &= (uint8_t)~(1u << pin);
  return expanderWrite(REG_OUTPUT, expanderOut);
}

bool panelBusBegin() {
  if (busReady) return true;

  i2c_master_bus_config_t busCfg = {};
  busCfg.i2c_port = I2C_NUM_0;
  busCfg.sda_io_num = GPIO_NUM_8;
  busCfg.scl_io_num = GPIO_NUM_9;
  busCfg.clk_source = I2C_CLK_SRC_DEFAULT;
  busCfg.glitch_ignore_cnt = 7;
  busCfg.flags.enable_internal_pullup = 1;

  i2c_master_bus_handle_t bus = nullptr;
  esp_err_t err = i2c_new_master_bus(&busCfg, &bus);
  if (err != ESP_OK) {
    Serial.printf("[LCD] i2c bus %d\n", (int)err);
    return false;
  }

  i2c_device_config_t devCfg = {};
  devCfg.dev_addr_length = I2C_ADDR_BIT_LEN_7;
  devCfg.device_address = EXPANDER_ADDR;
  devCfg.scl_speed_hz = 400000;
  err = i2c_master_bus_add_device(bus, &devCfg, &expander);
  if (err != ESP_OK) {
    Serial.printf("[LCD] expander add %d\n", (int)err);
    return false;
  }

  if (!expanderWrite(REG_MODE, 0xFF)) return false;
  // IO5 low keeps this USB socket connected. IO6 high powers the panel.
  // The lamp stays off until panelLamp(true).
  expanderOut = 0xFF;
  expanderOut &= (uint8_t)~(1u << PIN_USB_SEL);
  expanderOut &= (uint8_t)~(1u << PIN_BACKLIGHT);
  expanderOut |= (uint8_t)(1u << PIN_LCD_PWR);
  expanderOut |= (uint8_t)(1u << PIN_LCD_RST);
  if (!expanderWrite(REG_OUTPUT, expanderOut)) return false;
  busReady = true;
  return true;
}

void panelLamp(bool on) {
  if (!busReady) return;
  if (!on) {
    expanderSet(PIN_BACKLIGHT, 0);
    return;
  }
  // Register 0 is a special "output off" on this CH32. A small non-zero
  // duty is the bright end, because the PWM is inverted. 25 is about 90%.
  uint8_t pwm[2] = {REG_PWM, 25};
  esp_err_t err = i2c_master_transmit(expander, pwm, sizeof(pwm), 100);
  if (err != ESP_OK) Serial.printf("[LCD] pwm %d\n", (int)err);
  expanderSet(PIN_BACKLIGHT, 1);
}

bool panelStart(uint16_t **framebuffer) {
  *framebuffer = nullptr;
  if (!panelBusBegin()) return false;

  // Drop the panel supply, then bring it back, so a stuck controller
  // recovers without pulling the USB cable.
  if (!expanderSet(PIN_LCD_PWR, 0)) return false;
  delay(50);
  if (!expanderSet(PIN_LCD_PWR, 1)) return false;
  delay(20);
  if (!expanderSet(PIN_LCD_RST, 0)) return false;
  delay(20);
  if (!expanderSet(PIN_LCD_RST, 1)) return false;
  delay(120);

  esp_lcd_rgb_panel_config_t cfg = {};
  cfg.clk_src = LCD_CLK_SRC_DEFAULT;
  // 30 MHz stalls the PSRAM stream while Wi-Fi is on, and the glass flickers.
  // 24 MHz is the bottom of the range that keeps this panel fed.
  cfg.timings.pclk_hz = 24 * 1000 * 1000;
  cfg.timings.h_res = 1024;
  cfg.timings.v_res = 600;
  cfg.timings.hsync_pulse_width = 162;
  cfg.timings.hsync_back_porch = 152;
  cfg.timings.hsync_front_porch = 48;
  cfg.timings.vsync_pulse_width = 45;
  // The driver refills the first bounce buffer during this porch, then restarts DMA.
  // 13 lines is shorter than that copy, so the top rows go out while DMA is still restarting.
  cfg.timings.vsync_back_porch = 40;
  cfg.timings.vsync_front_porch = 3;
  cfg.timings.flags.pclk_active_neg = 1;
  cfg.data_width = 16;
  cfg.in_color_format = LCD_COLOR_FMT_RGB565;
  cfg.out_color_format = LCD_COLOR_FMT_RGB565;
  cfg.num_fbs = 1;
  // Two internal copies. The frame must split into an even number of these
  // bands, or the driver swaps each pair and the top line repeats.
  // 25 lines is 24 bands. A larger band means fewer refills and less flicker.
  // 20 lines is the fallback if 25 does not fit in internal RAM.
  int bounceLines = 25;
  cfg.bounce_buffer_size_px = 1024 * bounceLines;
  cfg.dma_burst_size = 64;
  cfg.hsync_gpio_num = GPIO_NUM_46;
  cfg.vsync_gpio_num = GPIO_NUM_3;
  cfg.de_gpio_num = GPIO_NUM_5;
  cfg.pclk_gpio_num = GPIO_NUM_7;
  cfg.disp_gpio_num = GPIO_NUM_NC;
  cfg.data_gpio_nums[0] = GPIO_NUM_14;
  cfg.data_gpio_nums[1] = GPIO_NUM_38;
  cfg.data_gpio_nums[2] = GPIO_NUM_18;
  cfg.data_gpio_nums[3] = GPIO_NUM_17;
  cfg.data_gpio_nums[4] = GPIO_NUM_10;
  cfg.data_gpio_nums[5] = GPIO_NUM_39;
  cfg.data_gpio_nums[6] = GPIO_NUM_0;
  cfg.data_gpio_nums[7] = GPIO_NUM_45;
  cfg.data_gpio_nums[8] = GPIO_NUM_48;
  cfg.data_gpio_nums[9] = GPIO_NUM_47;
  cfg.data_gpio_nums[10] = GPIO_NUM_21;
  cfg.data_gpio_nums[11] = GPIO_NUM_1;
  cfg.data_gpio_nums[12] = GPIO_NUM_2;
  cfg.data_gpio_nums[13] = GPIO_NUM_42;
  cfg.data_gpio_nums[14] = GPIO_NUM_41;
  cfg.data_gpio_nums[15] = GPIO_NUM_40;
  cfg.flags.fb_in_psram = 1;

  esp_lcd_panel_handle_t panel = nullptr;
  esp_err_t err = esp_lcd_new_rgb_panel(&cfg, &panel);
  if (err == ESP_ERR_NO_MEM && bounceLines != 20) {
    bounceLines = 20;
    cfg.bounce_buffer_size_px = 1024 * bounceLines;
    err = esp_lcd_new_rgb_panel(&cfg, &panel);
  }
  if (err != ESP_OK) {
    Serial.printf("[LCD] new panel %d\n", (int)err);
    return false;
  }
  err = esp_lcd_panel_init(panel);
  if (err != ESP_OK) {
    Serial.printf("[LCD] init %d\n", (int)err);
    return false;
  }

  void *fb = nullptr;
  err = esp_lcd_rgb_panel_get_frame_buffer(panel, 1, &fb);
  if (err != ESP_OK || fb == nullptr) {
    Serial.printf("[LCD] framebuffer %d\n", (int)err);
    return false;
  }

  panelLamp(true);
  *framebuffer = static_cast<uint16_t *>(fb);
  Serial.printf("[LCD] 1024x600 ready, pclk 24 MHz, bounce %d lines, vbp 40\n", bounceLines);
  return true;
}
