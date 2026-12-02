# Hardware — mechanical CAD and wiring schematic

Owner: Enrico Ganora (Hardware & Integration). This is the same design the team received as `Design_e1r0.zip` on 2026-11-10; the firmware already lives in `firmware/enrico_esp32_e0r0/`.

## Mechanism (2-DOF tilting platform)

- **Central joint:** a column, a double fork and a top bracket under the platform, with two orthogonal pin axes 36 mm apart. The pins are printed Ø5 mm and run in Ø6.4 mm holes.
- **Actuation:** two TowerPro MG945 servos held in L brackets (two per servo) with zip ties. Each servo drives a printed 25T horn (r = 20 mm, integrated Ø5 pin) and a pushrod with two eyes (57 mm between centres). The pushrod connects to an L attachment glued under the platform, which also has an integrated Ø5 pin. The pins are retained with wire.
- **Boards:** base 275 × 275 × 6 mm and platform 220 × 220 × 6 mm, both in fibreboard.

### Key dimensions [mm]

Origin midway between the two joint axes, Z up. These are the same values as the IK geometry in Contract B (`CONTEXT.md` §4).

| Item | Value |
| :--- | :--- |
| Base top face | Z −100 |
| Lower joint axis (pitch) / upper joint axis (roll) | Z −18 / +18 |
| Platform underside / top surface | Z +46 / +52 |
| Servo shaft | Z −21 (79 above the base), 80 from the centre in plan |
| Platform attachment (upper pushrod pin) | Z +36, 100 from the centre in plan |
| Horn radius / pushrod length | 20 / 57 |

Servo stroke required by this geometry (closed-form IK, same as `Labirinto_ESP32.ino`): ±6° of platform needs about 31° of servo (30.9° X, 31.5° Y), ±8° needs 42–44° and ±10° needs 56–62°, with minimum transmission 0.36 (close to the dead centre). The ±15° target of D1 has not been verified with this geometry. The MATLAB simulation of the earlier 70 mm pushrod variant found it unreachable, and at ±10° this geometry is already near the dead centre.

### Validated by printing

All parts were printed on an Artillery Hornet (0.4 mm nozzle, SUNLU PLA+).
- Ø5 pins in Ø6.4 holes fit well; Ø6 was too large and Ø4 too small.
- The 25T horn seat fits the MG945 spline after enlarging it by 0.20 mm on the diameter.

### Not validated

- No strength, load or durability test has been done. Backlash measured on 2026-12-02 with a phone inclinometer: about 2° peak-to-peak of platform tilt (axis not recorded; `docs/test_log.md`).
- The servo shaft offsets (10 mm along the body, centring in the 20 mm thickness) are nominal and must be checked on the bench.
- Maze wall layout and cutting are illustrative, not a final cutting plan.
- On 2026-11-28 the servos and horns were mounted with the platform detached. The full linkage has not been tested yet.

## Wiring (schematic e0r1, KiCad 10)

- **ESP32 DEVKIT V1:** powered and connected through USB.
- **Servo supply:** Philips 5.5 V / 1.5 A on J1, with switch SW1 on the servo rail (`SERVO_5V5`).
- **Signals:** GPIO25 → 220 Ω → servo 0 and GPIO26 → 220 Ω → servo 1, each with a 10 kΩ pull-down on the servo side.
- **Capacitors:** C1 1000 µF at the distribution point; C2/C3 470 µF and C4/C5 100 nF at each servo.
- **Ground:** common ground, with power returns wired as a star at the supply negative.
- **Checks:** ERC 0 violations and netlist checked (7 nets). U1 is a functional symbol of the board (GPIO25, GPIO26, GND only), not a footprint, and there is no PCB layout.

Known limits:
- 1.5 A does not cover two stalled servos (1.2 A each according to TowerPro).
- TowerPro does not publish the logic threshold of the servo input, so driving it from the 3.3 V ESP32 output works on the bench but is not guaranteed by the datasheet.

## Files

| Path | Content |
| :--- | :--- |
| `mechanical/Full_Structure_e1r0.f3d` | Full assembly, 37 components (Fusion archive of separate meshes, no parametric history) |
| `mechanical/Struttura_completa_e1r0.glb` | Same assembly for quick viewing (any glTF viewer) |
| `mechanical/Assieme_completo.png`, `Meccanismo_sotto_piano.png` | Full view, and view of the mechanism with the platform hidden |
| `mechanical/central_joint/` | Central joint sub-assembly. **This F3D still has the original Ø6 pins: print Ø5 pins** |
| `mechanical/servo_joints/` | Horns with pins, pushrods and platform attachments (e0r1) |
| `mechanical/servo_supports/` | L brackets for the servos (e0r0) |
| `electrical/schematic_e0r1/` | KiCad project (`.kicad_pro`), schematic, local symbol library and PDF |

Printable STL files are not included yet; they can be exported from the F3D files.
