# hardware/cad

CAD of the rig, exported from SolidWorks 2026 as STEP AP203 (units mm). STEP holds shape only: no materials, no masses. Stored with Git LFS.

## FurutaRig.step

Full assembly, 12 parts, 426 solid bodies (most of them inside the vendor models of the electronics).

| Part (name in the file) | What it is | Size and position |
|---|---|---|
| `Base` | Printed housing, square with cut corners | 124 × 124 mm, 87 mm tall, corners reach 67.3 mm from the motor axis |
| `Cover` | Top plate of the base | 8 mm thick, motor shaft through the centre |
| `Dong co JGB37-3530` | Gear motor (library model of the JGB37 family; the rig uses the JGB37-520) | Ø37 mm gearbox, hangs under the cover, shaft up |
| `MOTOR COUPLER CONNECTOR` | Shaft coupler, motor to arm | Ø12 × 20 mm |
| `Arm` | Printed arm with Ø30 mm hub on the motor shaft | Reaches 70 mm from the motor axis (35 mm behind it). Holds the bearing at 62 to 70 mm |
| `608 2RS` | Pendulum bearing, 8 × 22 × 7 mm, rubber seals on both sides. **Replaced by a 609ZZ (9 × 24 × 7 mm, metal shields) on 2026-11-18; the CAD still shows the 608.** Its friction was measured after the change (`analysis/pendulumFreeSwing.m`) | Its axis is radial: it meets the motor axis |
| `Pendulum222222` | Printed pendulum, one body: Ø8 mm shaft, Ø18 mm hub, rod, Ø32 mm end disc | 6 mm plate, 72 to 78 mm from the motor axis. 9 mm above the joint axis, 90 mm below it. The coin is not modelled |
| `DT-Y6593 AITRIP ESP32 38P DEVELOPMENT BOARD`, `ESP32-WROOM-32` | ESP32 board (vendor models) | Inside the base |
| `Cytron` | MD10C motor driver (vendor model) | Inside the base; some bodies of the vendor model reach outside it |
| `XL4015 StepDown DC-DC 5A` | 12 V to 5 V buck converter | Inside the base. Not in `hardware/wiring.md` yet |
| `Switch` | Switch, likely the planned emergency or power switch | In the base wall |

## Numbers from the CAD, against `params/furutaParams.m`

Measured in a rig frame: z up along the motor shaft, x along the arm towards the pendulum, origin where the pendulum axis meets the motor axis.

| Quantity | CAD | Parameter file |
|---|---|---|
| Motor axis to pendulum mid-plane (`L0`) | 75 mm | 77 mm, measured, about |
| Pendulum full length | 99 mm | 97 mm, measured (`Lp`) |
| Joint to end-disc centre | 74 mm | 77 mm (comment on `l1`) |
| Joint to centre of mass (`l1`) | 61.2 mm with the coin added (`analysis/PendulumMassProperties.slx`) | 61.2 mm, from the CAD |
| Pendulum inertia about its centre of mass (`J1`) | 1.04e-5 kg·m² with the coin added | 1.04e-5 kg·m², from the CAD |
| Clearance, hanging pendulum to base corner | 4.7 mm | |

To get `l1` and `J1` from the CAD, the pendulum and the coin must be separate bodies with the real densities, or the printed density must be scaled so the mass matches the scale reading (15 g).

## FurutaPendulum.step

The pendulum body alone, cut out of `FurutaRig.step` by a script (geometry unchanged, only moved). Use it in a Simscape Multibody File Solid block.

Its frame is the pendulum joint frame:

- origin on the joint axis, in the mid-plane of the 6 mm plate (75 mm from the motor axis in the CAD)
- X along the joint axis, pointing away from the motor
- Z from the joint towards the end-disc centre (disc centre at Z = 74 mm)
- Y = Z × X

So the centre of mass comes out as `[~0 ~0 l1]`, and the inertia about X through the origin is `beta = J1 + m1*l1^2`.

The coin (8 g, inside the end disc) is not in the file. Add it as a separate solid at Z = 74 mm. The scale reads 15 g for pendulum and coin together, so the plastic is 7 g.
