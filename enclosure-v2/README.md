# Cage v2, for the custom flight computer board

Fits board revision 2 (32 x 61 mm).

37.6 mm in diameter and 72.3 mm long, including the rod ends. Give the rocket a 38.5 mm inside diameter for a sliding fit. The cable of the LoRa antenna comes out of the tail.

Not test-printed yet. Parts were checked for overlaps in the model. The circuit board's larger parts are simple shapes drawn from datasheets, so wait for the real board before you commit to a tight rocket body.

![Assembly](Assembly.png)

![Wiring](Wiring.png)

## Files

- `N1_Cage_v2_Assembly.step`: cage, rods, battery, board, antennas and wires, for Fusion
- `Tail_plate.stl`, `Battery_bay.stl`, `Middle_plate.stl`, `Nose_plate.stl`: one of each to print
- `cage.py`: CadQuery source, with the dimensions at the top

## Print

PETG, 0.2 mm layers, 0.4 mm nozzle, 4 walls. The files are already turned the right way up. Use a brim on the battery bay, because it is tall and thin. No supports should be needed.

## Buy

- **Brass** M3 threaded rod, two pieces cut to 72.3 mm, and eight **brass** M3 nuts. Aluminium also works. Steel, including most stainless, can disturb the board's compass
- Battery: 103450, 3.7 V, 10 x 34 x 50 mm, JST PH 2.0 plug
- GPS antenna: 18.6 x 18.6 x 7.1 mm active patch with a u.FL plug, such as Inventek ACTPAT182-01-IP (63 mm cable)
- LoRa antenna: 915 MHz with a u.FL plug, such as the SparkFun 69 x 20 mm flexible antenna, stuck inside the body tube below the cage

## Assemble

1. Put a nut on the end of each rod, push the rods up through the tail plate and seat the nuts in their pockets.
2. Stand the battery bay on the tail plate. Lay the battery wires in the trough, then slide the battery in, wires first and on the same side as the board's battery plug. Twist the two wires together where there is room, to keep their magnetic field off the compass.
3. Set the board's tail edge in the tail plate, parts facing out. Check + and - on the battery plug against the board's marks before you plug it in.
4. Plug in both antenna cables. The LoRa cable goes out through the round hole.
5. Lower the middle plate over the rods and board, then add two nuts.
6. Place the GPS antenna in the middle plate, patch facing up. Tuck the spare cable beside the Wi-Fi module, not over its antenna.
7. Add two nuts to the rods, then the nose plate, then the last two nuts. The nose plate's two feet hold the board down. Tighten gently.

## Flight notes

- The Wi-Fi antenna is in the top 6 mm of the board. The GPS antenna sits close behind it to keep the cage short, so Wi-Fi range may be shorter than normal. Check it on the bench, and keep other metal away.
- Calibrate the compass in the finished cage, with the battery in place.
- The power switch is on the side, about 53 mm above the underside of the tail plate. A small hole in the body tube there lets you reach it.
- The barometer needs three or four small vent holes in the body tube.
- The tail plate must not take the ejection charge directly. Put a bulkhead between them.
