# Smoker Monitor

ESP32 barrel-smoker controller with a Bluetooth web app.

- `index.html`, `sw.js`, `manifest.json`, icons: the web app (Web Bluetooth; Chrome on Android over HTTPS, or Bluefy on iPhone).
- `SmokerController/SmokerController.ino`: the ESP32 firmware (Arduino IDE, ESP32 board package).

## Firmware (v11)
- Probes: three Pit Boss PT1000 probes (pit on GPIO36, meat on GPIO34 and GPIO35), each with a 1k pull-up to 3.3 V and a 0.1 uF capacitor to GND. Temperatures come from the PT1000 resistance table.
- Display: 240x240 ST7789. Probe readings only update when they move 5 F, to stop flicker. Bluetooth icon in the top right when connected.
- Fan: 100% when 20 F or more below the setpoint, slows to 15% at the setpoint, off and gate closed 10 F above it. Gate reopens within 5 F above the setpoint.
- Gate: 28BYJ-48 stepper on a ULN2003 board, opens 90 degrees. Needs its own 5 V supply with grounds tied to the ESP32.
- Settings near the top of the file: `PIT_OFFSET_F`, `MEAT_OFFSET_F`, `PULLUP_R`, `SUPPLY_MV`, `SCREEN_ROTATION`, `ENCODER_REVERSE`, `OPEN_ANGLE_DEG`, stepper speeds, fan curve constants.

## Bluetooth characteristics
Service `4fafc201-1fb5-459e-8fcc-c5c9c331914b`; all values are text.

| UUID ending | Use |
|---|---|
| ...26a1 | pit temp (notify) |
| ...26a2 | meat 1 temp (notify) |
| ...26a3 | meat 2 temp (notify) |
| ...26a4 | pit setpoint (read/write, 100 to 400 F) |
| ...26a5 | fan percent (notify) |
| ...26a6 | gate "OPEN" or "CLOSED" (notify) |

## Updating the web app
Bump `CACHE` in `sw.js` when you change any app file so phones pick up the new version.
