# Line Follower — Minimalist (V13)

A slim, single-file ESP32 line follower. Same proven wiring and control logic as
your working `my code.ino` (V13), trimmed to the essentials, with one new feature:
a simple way to stop the WiFi "local host".

## Files
- `line_follower_min.ino` — the complete sketch (the only deliverable).

## Wiring (unchanged from your machine)
- Motors: `ENA=25 IN1=26 IN2=27` (left), `ENB=14 IN3=12 IN4=13` (right)
- Sensors: `S_L1=35 S_L2=34 S_R1=32 S_R2=33` (black line = 1, white = 0)
- Buzzer: `23`
- Layout: `[L1]--[R1]` front row, `[L2]    [R2]` back row

The control logic (debounce, 9-branch decision order, speeds, `delay(8)`) is
identical to your V13 — nothing about how the robot drives was changed.

## New feature: stopping the local host
Using the wireless local host is not allowed during a run, so there are two ways
to shut it off — pick whichever fits.

1. **Compile-time (recommended for competition):** at the top of the TUNING
   section set
   ```cpp
   #define ENABLE_WIFI 0
   ```
   This removes ALL networking from the build — no WiFi, no web server, nothing.
   Verified: the binary drops from ~951 KB (72%) to ~296 KB (22%) and RAM from
   14% to 6%. Pure line follower.

2. **Runtime:** with `ENABLE_WIFI 1`, connect to the AP `LineFollower`
   (password `12345678`), open `http://192.168.4.1`, and press **STOP HOST**.
   That hits `/stop`, which shuts the access point down (`server.stop()`,
   `WiFi.softAPdisconnect(true)`, `WiFi.mode(WIFI_OFF)`) and the loop stops
   polling it. The radio is off until the next reboot.

When enabled, the page is intentionally tiny: it shows the four sensor states
(L2 L1 R1 R2) and the current mode, refreshing once a second. No frameworks,
no CDN, plain HTTP.

## Build (arduino-cli)
arduino-cli needs the `.ino` inside a folder of the same name:
```sh
mkdir line_follower_min
copy line_follower_min.ino line_follower_min\line_follower_min.ino
arduino-cli compile --fqbn esp32:esp32:esp32 line_follower_min
arduino-cli upload  -p COM3 --fqbn esp32:esp32:esp32 line_follower_min
```
Or just open `line_follower_min.ino` in the Arduino IDE and Verify/Upload.

Both builds were compile-verified with arduino-cli 1.3.1 / ESP32 core 3.3.10.
The sketch supports both the 3.x LEDC API (`ledcAttach`) and the legacy 2.x API
(`ledcSetup`/`ledcAttachPin`) automatically, so it builds on either core.
