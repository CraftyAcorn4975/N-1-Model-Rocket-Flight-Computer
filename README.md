# N-1-Model-Rocket-Flight-Computer


ESP32 flight computer for a model rocket. Uses only the parts in `flight_computer_parts_list.txt`.

## Before a flight

1. Set `LAUNCH_ROD_M` near the top of the code to your launch rod length.
2. Power on with the rocket upright and still. The motion sensor can be mounted in any direction that is square to the rocket.
3. If you powered on with the rocket lying down, stand it up, press **ZERO** and keep it still for 2 seconds.
4. Check that the preflight panel shows **GO**.

## Status light (blue LED on the ESP32)

| Light | Meaning |
|---|---|
| Short blink every 2 s | Ready |
| Rapid blinking | Not ready, see the preflight panel |
| Solid | In flight |
| Counted blinks after landing | Peak altitude in metres, digit by digit (10 blinks = 0) |

## Files on the SD card

- `flight_NN.csv`: full log. 10 rows a second on the pad, 100 a second in flight, starting 1 second before launch.
- `flights.csv`: one summary row per flight. Enter `0` in the download box to get it.

In `flight_NN.csv`, `alt_m` and `vz_ms` are still the raw barometer values. `agl_m` and `vz_filt_ms` are the filtered ones.
`flags`: 1 = acceleration went over the sensor's 16 g limit, 2 = descent faster than 15 m/s.

## Limits

- `EJECT_JUMP_G` (ejection detection) is an estimate. Adjust it after the first few flights.
- The flight computer does not fire any ejection charge.
