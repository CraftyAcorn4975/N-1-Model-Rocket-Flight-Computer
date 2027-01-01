# N-1-Model-Rocket-Flight-Computer


ESP32 flight computer for a model rocket. The same flight code runs on two boards, and **Tools > Board** in the Arduino IDE picks which one it is built for:

| | Hand-wired modules (`flight_computer_parts_list.txt`) | Custom board (`pcb/`) |
|---|---|---|
| Board | ESP32 Dev Module | ESP32C3 Dev Module |
| USB CDC On Boot | not shown | **Enabled** |
| Partition Scheme | default | **No OTA (2MB APP/2MB SPIFFS)**, the default is almost full |
| Libraries | Adafruit BME280, TinyGPSPlus | RadioLib 8 or newer, TinyGPSPlus |
| Status | LED | buzzer |
| Extra | | battery voltage, compass, live radio |

The custom board version has only been tested in simulation, because the board has not been made yet.

## Before a flight

1. Set `LAUNCH_ROD_M` near the top of the code to your launch rod length.
2. Hand-wired version: mount the MPU-6500 flat across the tube with its chip facing the nose, as in `enclosure/`. For any other mounting, change `MOUNT_UP_AXIS` and `MOUNT_UP_NEGATIVE`.
3. Power on with the rocket still. Once it is upright on the pad, press **ZERO** and keep it still for 2 seconds.
4. Check that the preflight panel shows **GO**. If it says **STAND UP** while the rocket is upright, the motion sensor is mounted the wrong way round.

## Status light (blue LED on the ESP32)

| Light | Meaning |
|---|---|
| Short blink every 2 s | Ready |
| Rapid blinking | Not ready, see the preflight panel |
| Solid | In flight |
| Counted blinks after landing | Peak altitude in metres, digit by digit (10 blinks = 0) |

## Buzzer (custom board)

| Sound | Meaning |
|---|---|
| One beep every 3 s | Ready |
| Three beeps every 3 s | Not ready, see the preflight panel |
| Silent | In flight |
| Counted beeps after landing | Peak altitude in metres, digit by digit (10 beeps = 0). Also helps find the rocket |

## Battery (custom board)

Below 3.6 V (`BATTERY_LOW_V`) the preflight panel shows **CHARGE** and **NO-GO**.

## Compass (custom board)

Calibrate it once with the rocket fully assembled and the battery in: power on, then slowly turn the rocket so its nose and sides point in every direction, until the preflight panel shows a heading. This is remembered. Redo it the same way if you change the battery or metal parts.

The heading is the true direction the nose leans towards, so it means little while the rocket stands exactly upright. Set `MAG_DECLINATION_DEG` to the magnetic declination at your field. The steel rods and the speaker near the compass can still bend the reading by some degrees.

## Live radio and ground station (custom board)

`ground-station/ground-station.ino` runs on a Heltec WiFi LoRa 32 V3 or V4 (915 MHz) plugged into a laptop.

1. In the Arduino IDE, open it, pick that board and install RadioLib 8 or newer. For the V4, set **USB CDC On Boot** to **Enabled**.
2. **Attach the antennas to both radios before you power them.** Sending without one can damage the radio.
3. Open the Serial Monitor at 115200. Each line is one packet: once a second on the pad and after landing, 5 a second in flight. Copy the lines into a `.csv` file to keep them.
4. After landing it prints a map link to the last known position.

The radio settings at the top of the ground station must match those in the "LIVE RADIO" part of the flight code. Nothing can be sent to the rocket by radio.

## If a part is not found

Open the Serial Monitor at 115200 and press the EN button. The board scans for the sensors for up to 5 seconds, then keeps looking every 3 seconds until launch.

- `[SCAN]` lists the addresses that answered.
- `[FAIL]` says why a part did not start.
- `[LOST]` means a part was working and then stopped answering, which points to a loose wire. The preflight panel stays on **NO-GO** and counts the dropouts until you press **ZERO**.

A sensor that turns up late is calibrated before the panel can show **GO**, so keep the rocket still when you see `[CAL]`.

## Files on the SD card

- `flight_NN.csv`: full log. 10 rows a second on the pad, 100 a second in flight, starting 1 second before launch.
- `flights.csv`: one summary row per flight. Enter `0` in the download box to get it.

In `flight_NN.csv`, `alt_m` and `vz_ms` are still the raw barometer values. `agl_m` and `vz_filt_ms` are the filtered ones.
`flags`: 1 = acceleration went over the sensor's 16 g limit, 2 = descent faster than 15 m/s, 4 = motion sensor not connected, 8 = barometer not connected (added together).
`batt_v` is 0 and `heading_deg` is -1 when they are not measured.

## Limits

- `EJECT_JUMP_G` (ejection detection) is an estimate. Adjust it after the first few flights.
- Neither board can measure above 16 g. Readings near that are flagged.
- The flight computer does not fire any ejection charge.
