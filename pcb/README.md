# Flight computer PCB, revision 1

One 32 x 58 mm, 4-layer board that replaces the separate modules. KiCad 9 project. Parts are on one side only.

**Not built or tested yet.** It passes KiCad's electrical and layout checks with 0 errors.

![Board](board-top.png)

## What is on it

| Part | Used for |
|---|---|
| ESP32-S3-MINI-1-N8 | Microcontroller and Wi-Fi, programmed over USB-C |
| DL-LLCC68-S-915S | LoRa radio, 915 MHz (works with SX1262 receivers) |
| ATGM336H-5N31 | GPS, with power for an active antenna |
| SPA06-003 | Barometer, I2C 0x76 |
| LSM6DS3TR-C | Accelerometer (up to 16 g) and gyroscope, I2C 0x6A |
| Molex 104031-0811 | microSD socket |
| MLT-5030 | Buzzer |
| TP4054, AP2112K-3.3 | 500 mA USB battery charger, 3.3 V regulator |

## Pins (ESP32 GPIO)

| Function | GPIO |
|---|---|
| I2C | SDA 16, SCL 15, IMU interrupt 14 |
| GPS | 13 to GPS RX, 12 from GPS TX |
| microSD | CS 38, MOSI 39, SCK 40, MISO 41 |
| LoRa | NSS 21, MOSI 47, MISO 33, SCK 34, RST 48, BUSY 35, DIO1 36 |
| Buzzer, LED | 42, 2 |
| Battery voltage | 1 (reads half the battery voltage) |
| BOOT button | 0 |

The motion sensor's +Y axis points to the nose. The LoRa module needs DIO2 set as its antenna switch.

## Before you use it

- Battery: single-cell 3.7 V LiPo with a JST PH 2.0 mm plug. Compare the + and - marks with your plug before you connect it, because sellers wire them both ways. The board has reverse-polarity protection.
- Always connect the LoRa antenna before transmitting.
- The current firmware does not run on this board. Its pins, sensors and GPS commands are different.
- There is no output for firing an ejection charge, and no extra static protection on the USB port.

## Ordering

Files are in `order/`: `n1-flight-computer-gerbers.zip`, `BOM.csv` (parts) and `CPL.csv` (positions). NextPCB takes the two `NextPCB-` Excel files instead of the CSVs.
Choose 4 layers, 1.6 mm, 1 oz, 0.3 mm minimum hole, 5/5 mil spacing, assembly on the top side, and let the maker add panel rails because the board is small.
