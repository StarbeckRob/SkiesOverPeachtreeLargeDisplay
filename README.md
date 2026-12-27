# Skies Over Peachtree

A flight radar for the Waveshare ESP32-S3-Touch-LCD-7B.

The title on the glass is **Skies Over Peachtree**. The 1024×600 picture puts the scope on the right, centered on ZIP 30269, Peachtree City, Georgia (33.393891 N, 84.569301 W). Range rings sit at 2, 4, 6 and 8 nautical miles inside a 10 nautical mile radius. A bright radius sweeps clockwise, with a fading trail behind it. Airborne aircraft are blips. The nearest sixteen also show a callsign, altitude, and a heading tick. The left column is the nearest airborne aircraft in any direction: where it is flying from and to, the airline, the aeroplane type, then speed, direction and height. Direction and height keep moving between polls. Unmanned aircraft (ADS-B category B6) and the callsigns BAT and BAT2 are left off. **KirkgateVibe** sits at the bottom left. The status line to its right shows `AIR` plus the number of blips on the scope, then `ADS-B` when the feed is live. Traffic is read from [adsb.fi](https://adsb.fi) for personal, non-commercial use. The feed has no API key. The picture keeps sweeping when the link is down.

## Board

| Item | Value |
|------|--------|
| Board | Waveshare ESP32-S3-Touch-LCD-7B |
| Module | ESP32-S3, 16 MB flash, octal PSRAM |
| Package | esp32 4.0.0 |
| FQBN | `esp32:esp32:esp32s3:UploadSpeed=921600,USBMode=hwcdc,CDCOnBoot=cdc,FlashSize=16M,PSRAM=opi,PartitionScheme=app3M_fat9M_16MB` |
| Display | 1024×600 RGB565, 24 MHz pixel clock, 25-line bounce buffer |
| USB | Native USB Type-C. `Serial` is that port. Leave BOOT released on a normal start. |

Upload from the USB Type-C port. After a BOOT-button download, unplug power and plug it back in without holding BOOT, or the chip stays in the bootloader.

The other Type-C socket is a CH343 UART. This sketch does not use it. With `CDCOnBoot=cdc`, `Serial` is the native USB port.

## Panel

The CH32 expander is I2C address 0x24 on GPIO 8 (SDA) and GPIO 9 (SCL).

| Pin | Function |
|-----|----------|
| IO2 | Backlight. PWM register 0x05 is inverted, and byte 0 switches the lamp off. The sketch writes byte 25, about 90%, then sets this pin high. |
| IO3 | LCD reset |
| IO5 | USB or CAN. Hold this low or the native USB socket drops off the bus. |
| IO6 | LCD power, held high |

There is no user LED. A glow at the edge of the glass, with a dark face, is the backlight alone.

## Drawing

The panel scans one 1024×600 RGB565 framebuffer in PSRAM. Copying a second full frame on every loop saturates that bus, and the glass goes blank while the sketch keeps running. The static scope is copied once. Later frames patch the sweep, the blips, and the status line, and flush only those rows. Wi-Fi modem sleep stays off, and the status line changes only when the aircraft count or the link state changes, so the glass does not blink every few seconds.

Copy `secrets.example.h` to `secrets.h` and fill in the Wi-Fi networks. `secrets.h` is not committed.

Libraries: Adafruit GFX, ArduinoJson.

# ESP32 Wi-Fi & Firmware Security Rules

These sketches build with Arduino-ESP32 4.0.0. In that core, `wifi_auth_mode_t` is not ordered by strength. A larger value is not a safer setting. The header states the real order for personal networks: open, then WEP, then WPA, then WPA2, then WPA3. Mixed modes are not a step on that ladder.

## 1. Wi-Fi link

- **Station floor is WPA2.** Arduino: `WiFi.setMinSecurity(WIFI_AUTH_WPA2_PSK)`. That is already the core default. ESP-IDF: `threshold.authmode = WIFI_AUTH_WPA2_PSK`. The station then refuses open, WEP, and WPA-only access points.
- **Do not use the mixed-mode names as the floor.** Setting the threshold to `WIFI_AUTH_WPA2_WPA3_PSK` does not mean "WPA2 or WPA3". The core treats a mixed mode as the stronger of the two, so that value means WPA3 only, and the board will not join an ordinary WPA2 router. Use `WIFI_AUTH_WPA3_PSK` only when that network is known to be WPA3.
- **PMF when the access point offers it.** Set `pmf_cfg.capable = true` on station and SoftAP. Set `pmf_cfg.required = true` only for WPA3, or for a SoftAP whose clients all support PMF. Requiring PMF against a home WPA2 access point that does not advertise it makes the join fail.
- **No SoftAP once the station has joined.** Mode is `WIFI_MODE_STA`. Do not leave `WIFI_MODE_APSTA` running. These sketches read credentials from a gitignored `secrets.h` or `secrets.yaml`. Do not add a provisioning access point. If one is added later, use Wi-Fi Provisioning security version 2 (SRP6a), not version 1, with a unique per-device proof of possession.

## 2. TLS

- **Check the server.** Do not call `setInsecure()`. Do not set `skip_cert_common_name_check`.
- **Use the certificate bundle.** Arduino: `setCACertBundle()`. ESP-IDF HTTP: `esp_crt_bundle_attach`. That attach is the validation. Pin a root CA only for a server this project controls. A public API (Open-Meteo, postcodes.io, Open Waters) stays on the bundle so a normal certificate rotation does not brick the device.
- **TLS 1.2 or newer.** Do not enable TLS 1.0 or 1.1.

## 3. Secrets and logs

- **Nothing secret is committed.** No Wi-Fi passwords, API keys, or private keys in `.ino`, `.h`, `.cpp`, `.yaml`, or `sdkconfig`. `secrets.h` and `secrets.yaml` stay gitignored. Examples contain placeholders only.
- **Do not print secrets.** No passwords, bearer tokens, session keys, or `Authorization` headers on `Serial` or `ESP_LOGI`. A URL that contains a token is a secret. Production log level is error.
- **Encrypted NVS is for a device that leaves the bench.** Flash encryption and NVS encryption are one-way. Do not turn them on for a board that is still flashed from the Arduino IDE.

## 4. Listeners, OTA, and lockdown

- **No open listener.** No Telnet, no unauthenticated OTA, and no HTTP server without a password. A page on the network that was joined, including an mDNS name, requires a password. That page is not a substitute for TLS. Do not also serve it from a SoftAP.
- **OTA is signed or it is absent.** If an update path exists, the image is fetched over HTTPS with the check in section 2, the signature is verified, and anti-rollback is on. ESPHome OTA and ArduinoOTA have a password and are not left open on an untrusted network.
- **Secure Boot waits until signed images already build.** `CONFIG_SECURE_BOOT` and disabling the ROM download mode (`CONFIG_SECURE_ROM_DL_MODE_ENABLED=n`, or the UART-download eFuse) are the last step, after the signing keys are backed up. Burning those fuses on a development board rejects the next unsigned upload.
