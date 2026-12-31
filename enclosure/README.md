# N-1 enclosure build notes

The finished cage is 37.2 mm in diameter and 69.9 mm long, about 76 cm³. Give the rocket a 38 mm inside diameter for a sliding fit. The ESP32 board is 28.3 mm wide and the battery 31.75 mm, but the 25 mm square GPS antenna, 35.4 mm across its corners, sets the diameter.

![Assembly](Assembly.png)

![Wiring](Wiring.png)

Open `N1_Flight_Computer_Assembly.step` in Fusion for the cage, parts, wires and screws. The `.stl` files are for printing. `enclosure_model.py` is the CadQuery source.

## Check before you power it

Measure the battery voltage. A single 3.7 V LiPo is too low for the ESP32’s VIN pin and needs a small 5 V booster between the plug and VIN. There is free space of 14 × 9.5 × 3 mm for one above the SD card, but the wires to it are not modelled. A regulated 5 V pack connects as drawn.

## Measure these before printing

No exact part numbers were in the parts list, so these are sizes of common versions. The cage was designed around them.

| Part | Size used (mm) | Basis | What to check |
| --- | --- | --- | --- |
| ESP32 DevKit V1, 30 pins | 51.8 × 28.3 | [Board listing](https://www.espboards.dev/esp32/esp32doit-devkit-v1/), [measured board](https://forum.fritzing.org/t/doit-esp32-devkit-v1/6158/9) | A 38-pin board does not fit this version. Hole centres are assumed 2.2 mm from each edge. |
| Battery | 50.8 × 31.75 × 7.62 | Measured | Both leads are assumed to leave from one short end. |
| MPU-6500 | 26.2 × 15.6 | [Seller listing](https://easyelecmodule.com/product/gy-6500-6-axis-attitude-acceleration-sensor/) | Some versions are 25 × 15 and need a strip of tape for a tight fit. |
| BME280 | 15.3 × 11.5 | [Seller listing](https://www.berrybase.de/en/gy-bme280-breakout-board-3in1-sensor-for-temperature-humidity-and-air-pressure) | Six pins along the long side. |
| NEO-6M board | 36 × 26 | [Seller listing](https://temperosystems.com.au/?p=13168) | Board thickness (1.2 assumed) and parts height (2.4 assumed). |
| GPS antenna | 25 × 25 × 8 | Width from the same listing; height assumed | One listing gives 10 mm height, which adds 2 mm to the length. |
| microSD module | 20 × 18 | [Seller listing](https://protosupplies.com/product/microsd-card-module/) | The common 42 × 24 mm module with a 5 V regulator does not fit. |
| Battery plug | 13 × 6 × 4.4 | Assumed | Small two-pin JST type. |

## Print settings

Use PETG, because PLA softens in a hot car or a rocket left in the sun. Print at 0.2 mm layers with 4 walls and a 0.4 mm nozzle. The STL files are already turned the right way up.

| File | Supports |
| --- | --- |
| Cage | Yes: side windows and the two upper ESP32 posts |
| Sensor\_deck | No |
| Antenna\_cap | Yes: under the floor, 1.6 mm high |
| SD\_lock | No |

You also need four M2 × 12 screws for the cap and four M2 × 5 screws for the ESP32. Do not use longer screws under the ESP32, because the battery is behind them.

## Assembly order

1. Trim the ESP32 header pins to 1.5 mm below the black plastic. Remove the headers from the other boards. Wires are soldered directly, because jumper plugs do not fit.
2. Solder the four GPS wires, then slide the GPS board in from the top, antenna socket up.
3. Slide in the SD module, then the SD lock behind it. Solder its six wires through the open side.
4. Pass the wires through the side windows and solder them to the ESP32 pins. Screw the ESP32 down.
5. Feed the battery plug through the slot at the bottom and slide the battery in, leads first.
6. Seat the MPU-6500 and BME280 on the sensor deck with the chips facing the nose, then solder their wires.
7. Fit the cap, tighten the four long screws, and stick the GPS antenna in its pocket with thin foam tape.

## Wires

Lengths are the modelled route. Cut each about 25 mm longer. Use 28 AWG silicone wire (1.2 mm outside) for signals and a 1.5 mm outside wire for battery power. Pin labels on your boards decide the connection if their order differs from the model.

| From | To | Colour | Route (mm) |
| --- | --- | --- | --- |
| Battery plug + | ESP32 VIN | Red | 27 |
| Battery plug − | ESP32 GND, left row | Black | 27 |
| ESP32 VIN | GPS VCC | Red | 42 |
| ESP32 GND, left row | GPS GND | Black | 31 |
| ESP32 RX2 (GPIO 16) | GPS TX | Cyan | 67 |
| ESP32 TX2 (GPIO 17) | GPS RX | Blue | 60 |
| ESP32 3V3 | SD 3V3 | Red | 77 |
| ESP32 GND, right row | SD GND | Black | 88 |
| ESP32 D5 | SD CS | Orange | 34 |
| ESP32 D23 | SD MOSI | Green | 61 |
| ESP32 D18 | SD CLK | Yellow | 42 |
| ESP32 D19 | SD MISO | Purple | 47 |
| ESP32 3V3 | MPU-6500 VCC | Red | 62 |
| ESP32 GND, left row | MPU-6500 GND | Black | 64 |
| ESP32 D22 | MPU-6500 SCL | Yellow | 20 |
| ESP32 D21 | MPU-6500 SDA | Green | 30 |
| MPU-6500 VCC, GND, SCL, SDA | The same four BME280 pins | Matching | 7 each |

## Rocket body

The barometer sits in the open gap below the antenna. Drill three or four small vent holes in the body tube at that height, about 57 mm above the bottom of the cage. Keep metal and carbon fibre away from the nose end, where the GPS antenna looks out.
