# LinkX Delivery Bot — HX711 Load-Cell Payload Monitor + Overload Lock

## Objective
Monitor payload weight live on the dashboard and automatically lock the motors if the load exceeds a safe threshold, protecting the motors/chassis from overload while still allowing an explicit manual override.

## Real-World Applications
Small delivery/warehouse carts, weight-limited conveyor robots, teaching load-cell calibration and safety interlocks.

## Hardware & Pin Mapping
| Component | Pin | Notes |
|---|---|---|
| Motor driver, RGB, Buzzer | built-in | |
| HX711 DOUT | GPIO39 | |
| HX711 SCK | GPIO40 | |
| HX711 VCC/GND | 5V / GND | |
| Load cell | wired into HX711 E+/E-/A+/A- | per your cell's 4-wire color code |

## Wiring
| HX711 Pin | ESP32-S3 Pin |
|---|---|
| VCC | 5V |
| GND | GND |
| DT | GPIO39 |
| SCK | GPIO40 |

Mount the load cell so the chassis/payload platform rests entirely on it (a simple bar/beam load cell under a small platform works well).

## Dashboard
- Live weight readout (grams) + bar gauge that turns red past threshold
- **Tare / Zero** button
- **Calibrate with known weight**: enter a known reference weight (e.g. a 500g bag of rice), tap Calibrate — computes and saves a scale factor
- Overload threshold slider (100–5000g)
- **Force Override** toggle — explicitly bypasses the lock if you need to drive anyway
- Standard D-pad (auto-disabled when locked, unless override is on)
- Event log + CSV download

## Calibration Procedure (do this once after mounting the load cell)
1. With the platform empty, tap **Tare / Zero**
2. Place a known weight (anything you can weigh accurately, e.g. a kitchen-scale-verified object) on the platform
3. Enter that weight in grams and tap **Calibrate**
4. The firmware computes `factor = raw_reading / known_weight` and saves it to `/calibration.txt` on LittleFS — it survives reboots, so you only need to do this once per physical setup (redo it if you ever remount the load cell)

## Overload Lock Logic
- Locks the moment `weight > threshold`
- Unlocks only once `weight < threshold - 50g` (hysteresis prevents rapid lock/unlock flicker right at the edge)
- The **instant** lock triggers, motors are force-stopped even mid-drive
- **Force Override** lets you bypass the lock entirely for testing or emergencies — used sparingly, since it defeats the safety purpose

## RGB / Buzzer
- Green = idle, unlocked | Blue = moving, unlocked | **Amber = overloaded/locked** | Purple = boot
- 4 beeps the instant an overload lock triggers

## Data Logging & OTA
Every threshold change, calibration, tare, and lock/unlock transition is logged to `/log.csv` on LittleFS (downloadable from the dashboard). OTA via `ArduinoOTA` hostname `linkx-deliverybot`.

## Error Handling
- If the HX711 doesn't respond within 1s at boot, the firmware logs an error to Serial and disables load-cell features rather than hanging
- Calibration requests with an invalid/zero known weight, or a zero raw reading, are rejected with a logged reason instead of silently producing garbage factors
- Small negative noise near zero (common with load cells) is clamped to 0 for display

## Testing Procedure
1. Flash + upload `/data`, wire the HX711, power on
2. Confirm Serial shows `[HX711] ready`
3. Tare with platform empty, then calibrate using a known weight
4. Add weight — confirm the dashboard gauge tracks it accurately
5. Add weight above your threshold — confirm instant motor lock, amber RGB, 4 beeps, log entry
6. Remove weight below threshold − 50g — confirm auto-unlock
7. Enable Force Override while overloaded — confirm the D-pad works again, and disable it afterward

## Folder Structure
```
loadcell_bot/
├── delivery_bot.ino
├── data/
│   └── index.html
└── README.md
```

## Libraries
`ESPAsyncWebServer`, `AsyncTCP`, `ArduinoJson`, `LittleFS`, `ArduinoOTA` (bundled), plus **`HX711` by bogde** (install via Library Manager).

## Future Improvements
- Add a running "trip odometer" of total weight-time delivered
- Add a second load cell for center-of-mass / tilt-imbalance detection
- Add a "gentle stop" ramp-down instead of an instant motor cut on overload, to avoid jostling fragile payloads
