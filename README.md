# N-1-Model-Rocket-Flight-Computer


ESP32 flight computer for a model rocket. Uses only the parts in `flight_computer_parts_list.txt`.

## Before a flight

1. Set `LAUNCH_ROD_M` near the top of the code to your launch rod length.
2. Mount the MPU-6500 flat across the tube with its chip facing the nose, as in `enclosure/`. For any other mounting, change `MOUNT_UP_AXIS` and `MOUNT_UP_NEGATIVE`.
3. Power on with the rocket still. Once it is upright on the pad, press **ZERO** and keep it still for 2 seconds.
4. Check that the preflight panel shows **GO**. If it says **STAND UP** while the rocket is upright, the motion sensor is mounted the wrong way round.

## Status light (blue LED on the ESP32)

| Light | Meaning |
|---|---|
| Short blink every 2 s | Ready |
| Rapid blinking | Not ready, see the preflight panel |
| Solid | In flight |
| Counted blinks after landing | Peak altitude in metres, digit by digit (10 blinks = 0) |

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

## Limits

- `EJECT_JUMP_G` (ejection detection) is an estimate. Adjust it after the first few flights.
- The flight computer does not fire any ejection charge.
