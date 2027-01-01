# Flight computer PCB, revision 2

One 32 x 61 mm, 4-layer board that replaces the separate modules. KiCad 9 project. Parts are on one side only.

**Not built or tested yet.** It passes KiCad's electrical and layout checks with 0 errors.

![Board](board-top.png)

## What is on it

| Part | Used for |
|---|---|
| ESP32-C3-WROOM-02-N4 | Microcontroller and Wi-Fi, 4 MB flash, programmed over USB-C |
| DL-LLCC68-S-915S | LoRa radio, 915 MHz (works with SX1262 receivers) |
| ATGM336H-5N31 | GPS, with power for an active antenna |
| HP203B | Barometer, I2C 0x76 |
| LSM6DSVETR | Accelerometer (up to 16 g) and gyroscope, I2C 0x6A |
| QMC6309 | Compass, I2C 0x7C |
| Molex 104031-0811 | microSD socket |
| MLT-5030 | Buzzer |
| TP4054, AP2112K-3.3 | USB battery charger, 3.3 V regulator |

## Pins (ESP32-C3 GPIO)

| Function | GPIO |
|---|---|
| I2C | SDA 0, SCL 2 |
| GPS | 21 to GPS RX, 20 from GPS TX |
| microSD and LoRa (shared bus) | SCK 10, MOSI 7, MISO 3 |
| microSD | CS 9 |
| LoRa | NSS 8, BUSY 5, DIO1 6, reset tied to the board's reset |
| Buzzer | 1 (needs a tone) |
| Battery voltage | 4 (reads half the battery voltage) |
| USB | 18, 19 |
| BOOT button | 9 |

Motion sensor and compass: +Y points to the nose, +X to the right, +Z out of the parts side. The LoRa module needs DIO2 set as its antenna switch.

## Ordering two boards

JLCPCB makes the boards and fits the small parts. The larger parts come loose from LCSC and you solder them.

**JLCPCB**

1. Upload `order/n1-flight-computer-gerbers.zip`. Keep 4 layers, 5 pieces, 1.6 mm, 0.3 mm vias.
2. Turn on PCB Assembly: Economic, top side, 2 pieces. Upload `JLCPCB-BOM.csv` and `JLCPCB-CPL.csv`.
3. The ten parts in the LCSC list (U1, U3, U6, U7, J2 to J5, BZ1, SW1) are left out on purpose.
4. In the placement preview, check that pin 1 of U2, U4, U5 and U8 is at the dot or arrow on the board, and that the USB socket faces the edge. D2 (the charge light) was the one part whose direction could not be confirmed. If it is backwards, only that light is affected.
5. Apply the coupons, choose the cheapest shipping (Global Standard Direct Line) and read the tax line before paying.

**LCSC**

Upload `order/LCSC-parts-to-solder.csv` in its BOM tool and choose the cheapest shipping. Some small parts have a minimum quantity, so you get spares.

## Soldering

Use a fine tip, flux and thin solder. Work in this order:

1. U3 (regulator) and the two antenna sockets J3 and J4.
2. U6 (GPS), then U7 (LoRa). Match the pin 1 mark on each.
3. U1 (ESP32), antenna end toward the nose. Fill the hole under it with solder from the back; that is its ground and heat path.
4. J5 (microSD), SW1 (switch), BZ1 (buzzer), and J2 (battery) last.
5. Check for shorts between + and -, and between 3.3 V and ground, before connecting a battery. Power it from USB first.

## Before you use it

- Battery: single-cell 3.7 V LiPo with a JST PH 2.0 mm plug. Compare the + and - marks with your plug before you connect it, because sellers wire them both ways. The board has reverse-polarity protection.
- Always connect the LoRa antenna before transmitting.
- Use the flight code in this repository with Tools > Board set to ESP32C3 Dev Module. The other settings are listed in the main README. It has not run on real hardware yet.
- Steel rods near the board disturb the compass. Use brass, aluminium or nylon, and calibrate it in the finished cage.
- There is no output for firing an ejection charge, and no extra static protection on the USB port.
