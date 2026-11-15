# Wiring

How the ESP32, the Cytron MD10C driver, the JGB37-520 motor, the encoders and the XL4015 buck converter connect. Pin numbers are ESP32 GPIO numbers. Depending on the seller, the board silkscreen shows them as `18`, `G18`, `IO18` or `D18`.

**Status (2026-10-29).** The motor, driver and motor encoder are wired and were tested in the motor identification runs of 2026-10-22. The pendulum sensor is an MT6701 magnetic angle sensor, wired to the ESP32 and tested on the bench (2026-10-24), not yet mounted on the arm. The emergency stop is planned and not wired yet. The XL4015 buck converter (2026-11-14, in the CAD model `cad/FurutaRig.step`) is planned: it will power the ESP32 from the 12 V supply so the rig can run without the laptop.

![Wiring diagram](wiring-diagram.svg)

## Parts

| Part | Role | Notes |
|---|---|---|
| ESP32 DevKit, 38-pin, USB-C (ESP32-WROOM-32, CP2102 USB, DevKitC pinout) | Real-time controller | 3.3 V logic. Inputs are **not** 5 V tolerant. Simulink board "ESP32-WROOM (Arduino Compatible)", COM3 on the lab PC |
| Cytron MD10C | H-bridge motor driver | 5 to 30 V, 10 A. Sign-magnitude input: PWM sets the magnitude, DIR sets the direction. Works with the ESP32's 3.3 V logic (tested) |
| JGB37-520 gear motor with Hall encoder | Drives the arm | 12 V, gear ratio Ng = 56, 11 PPR encoder on the motor shaft, encoder supply 3.3 V |
| 12 V DC supply | Motor power | 12.1 V measured at the motor at duty 1.0. Must deliver the stall current |
| MT6701 magnetic angle sensor, 5-pin module (GND, SDA, SCL, VCC, OUT) | Measures θ1 | 14-bit absolute angle (16384 counts per turn) over I2C, address 0x06. Needs a diametric magnet on the pendulum shaft |
| Emergency stop (planned) | Cuts motor power | Physical switch in the +12 V line to the MD10C (FP-58, FP-60) |
| XL4015 buck converter module, 5 A (planned) | 5 V for the ESP32 from the 12 V supply | Adjustable output, 1.25 to 32 V, set to 5.0 V. Input taken before the emergency stop, so the ESP32 stays powered when the stop is pressed |
| Laptop with MATLAB R2026a | Build, deploy, Monitor & Tune | The USB cable also powers the ESP32 when the buck is not connected |

## Pin map

Header positions count from the antenna end (pin 1) towards the USB-C connector (pin 19), with the antenna pointing up.

| ESP32 pin | Header position | Function | Connects to | Status |
|---|---|---|---|---|
| 3V3 | left 1 | 3.3 V supply | Motor encoder VCC (blue), MT6701 VCC | Wired |
| GPIO34 | left 5 | MT6701 analog angle, ADC1 (optional) | MT6701 `OUT` | Optional |
| GPIO25 | left 9 | Motor encoder A, PCNT unit 0 | Motor encoder C1 (yellow) | Wired |
| GPIO26 | left 10 | Motor encoder B, PCNT unit 0 | Motor encoder C2 (green) | Wired |
| GND | left 14 | Common ground | Motor encoder GND (black), XL4015 `OUT−` | Wired (XL4015 planned) |
| 5V | left 19 | 5 V input to the board's 3.3 V regulator | XL4015 `OUT+` | Planned |
| GPIO22 | right 3 | I2C SCL | MT6701 `SCL` | Bench-tested |
| GPIO21 | right 6 | I2C SDA | MT6701 `SDA` | Bench-tested |
| GND | right 7 | Common ground | MD10C `GND`, MT6701 `GND` | Wired |
| GPIO19 | right 8 | DIR | MD10C `DIR` | Wired |
| GPIO18 | right 9 | PWM, 20 kHz requested | MD10C `PWM` | Wired |

The board joins all its GND pins together, so any GND pin works. The table shows the nearest one for each connection.

## Connections by part

### Power

1. Supply `+` → emergency stop (when fitted) → MD10C `POWER +`.
2. Supply `−` → MD10C `POWER −`.
3. Supply `+` (before the emergency stop) → XL4015 `IN+`. Supply `−` → XL4015 `IN−`. Planned.
4. XL4015 `OUT+` → ESP32 `5V`. XL4015 `OUT−` → ESP32 GND. Planned.
5. Until the XL4015 is fitted, the ESP32 runs from the laptop's USB and the 12 V supply does not power it.

### XL4015 buck converter (planned)

| XL4015 terminal | Connects to |
|---|---|
| `IN+` | Supply `+`, before the emergency stop |
| `IN−` | Supply `−` |
| `OUT+` | ESP32 `5V` (left 19) |
| `OUT−` | ESP32 GND (left 14) |

- **Set the output first.** The module's output is adjustable and may arrive set to any voltage. With nothing on the output, turn the CV potentiometer until a multimeter reads 5.0 V at `OUT+`/`OUT−`. Only then connect it to the ESP32. More than about 6 V on the `5V` pin can destroy the board's regulator.
- **One 5 V source at a time.** The ESP32 DevKitC documentation allows only one supply at a time: USB, the `5V` pin or the `3V3` pin. If the board has no diode between the USB connector and the `5V` pin, the buck and the laptop would feed each other. Unplug the buck's `OUT+` wire while the USB cable is connected, or fit a Schottky diode (for example 1N5819, anode at the buck) in the `OUT+` wire. The diode drops about 0.3 V, which the 3.3 V regulator tolerates.
- `IN−` and `OUT−` are joined on the module, so it also ties the supply's negative to the ESP32 ground, which the common ground needs anyway.
- The input is taken **before** the emergency stop on purpose: the stop must cut the motor only, so the ESP32 keeps running, keeps logging and sees the stop.

### Cytron MD10C

| MD10C terminal | Connects to |
|---|---|
| `POWER +`, `POWER −` | 12 V supply, through the emergency stop |
| `MOTOR A`, `MOTOR B` | Motor leads: red M+, white M− |
| `PWM` | ESP32 GPIO18 |
| `DIR` | ESP32 GPIO19 |
| `GND` (input header) | ESP32 GND |

The diagram places the terminals for clarity. Follow the labels printed on the board.

### JGB37-520 motor connector

The motor has one 6-wire cable (150 mm) from the encoder board. It carries both the motor leads and the encoder. Colours and order are from the seller's sheet, in connector order:

| Pin | Colour | Function | Connects to |
|---|---|---|---|
| 1 | red | Motor power M+ | MD10C `MOTOR A` |
| 2 | black | Encoder GND | ESP32 GND |
| 3 | yellow | Encoder C1 / A, 11 pulses per motor turn | ESP32 GPIO25 |
| 4 | green | Encoder C2 / B | ESP32 GPIO26 |
| 5 | blue | Encoder VCC | ESP32 3V3 |
| 6 | white | Motor power M− | MD10C `MOTOR B` |

- The encoder runs from 3.3 V, so its outputs are safe for the ESP32 without a level shifter. Do not move blue to 5 V.
- C1 is next to black on the connector, but GPIO25 is above GPIO26 on the header, so yellow and green cross once in the diagram.
- Swapping red and white reverses the motor. The DIR sign below (`P.dirPositive = 0`) was identified with the leads as connected on 2026-10-31; it was 1 in the motor tests of 2026-10-22, before the leads were reversed. If you swap them again, change `P.dirPositive` to match.

### MT6701 pendulum sensor

The module has 5 pins, in this order: GND, SDA, SCL, VCC, OUT.

| Module pin | Connects to | Notes |
|---|---|---|
| GND | ESP32 GND | |
| SDA | ESP32 GPIO21 | Default I2C data pin |
| SCL | ESP32 GPIO22 | Default I2C clock pin |
| VCC | ESP32 3V3 | **Never 5 V**: the module's I2C pull-ups go to VCC, so 5 V would reach GPIO21/22 |
| OUT | ESP32 GPIO34 (optional) | Analog angle, 0 to VCC over one turn. For checks only; the controller uses I2C |

- **Reading:** read register 0x03, then 0x04. Angle = (r03 << 6) | (r04 >> 2), 14 bits, 16384 counts per turn. The I2C clock may be up to 1 MHz; the bench test uses 400 kHz.
- **Magnet:** diametrically magnetised (N and S on the two halves of the face), 6 mm × 2.5 mm, fixed to the end of the pendulum shaft, centred over the chip, 0.5 to 2 mm gap. Keep steel away from the sensor. The pendulum shaft needs its own bearings at the arm tip.
- **MODE** (chip pin 2) is not on the header, so the module works in I2C mode. A/B quadrature output would need MODE tied to GND and the A/B resolution programmed into the EEPROM first, which needs VDD above 4.5 V (do that with the Arduino Nano, not the ESP32).
- **Cable:** I2C is not designed for long, moving cables near a switching motor. The wires from the arm tip twist as the arm turns. Keep them short, twist SDA and SCL each with a GND wire, route them away from the motor leads, and check for read errors with the motor running (local MT6701 test T04/T05). Decide between arm soft limits with slack cable and a slip ring before building.

## Ground

All grounds are common: supply `−`, MD10C `GND`, ESP32 GND, the motor encoder ground, the MT6701 ground and the XL4015 `IN−`/`OUT−`. Without the shared ground the PWM and DIR levels have no reference and the encoder counts are noisy. The MD10C joins its logic `GND` to `POWER −` on the board, so the supply's negative also reaches the laptop through USB.

## Signs and scaling

Identified on 2026-10-22 and stored in [params/furutaParams.m](../params/furutaParams.m):

| Quantity | Value | Parameter |
|---|---|---|
| DIR level that turns the arm CCW seen from above (positive θ0) | 0 | `P.dirPositive` |
| Motor encoder sign: counts fall when the arm turns CCW | −1 | `P.encoderSignArm` |
| Motor encoder counts per output turn: 4 × 11 × 56 | 2464 | `P.countsArm` |
| Motor voltage | `duty × Vmax − 0.12 V`, Vmax = 12.1 V | `P.Vmax`, `P.driverOffset` |
| Pendulum counts per turn: MT6701, 14 bits (still 2400 in the parameter file, from the old optical-encoder estimate) | 16384 | `P.countsPendulum` |

The motor encoder is read by the ESP32 pulse-counter (PCNT) hardware with a 5 µs glitch filter. The Arduino Encoder block miscounted under motor power and is not used.

## Pins to keep free

- GPIO6 to 11 (`CLK`, `SD0`, `SD1`, `SD2`, `SD3`, `CMD` at the USB end of the 38-pin headers): connected to the flash chip. Never connect anything to them.
- GPIO0, 2, 5, 12, 15: strapping pins that set the boot mode. GPIO2 also drives the on-board LED.
- GPIO34 to 39: input only, with no internal pull-ups. Usable for encoders only with external pull-ups.
- GPIO1 and 3 (TX0, RX0): the USB serial link used by Monitor & Tune.

## Test-only instrumentation

During the motor identification (M2, M4), a 0.994 Ω, 0.5 W shunt sat in one motor lead to measure current. Remove it for normal operation. If it stays fitted, never run a stalled motor above duty 0.3.

## Before powering up

1. Check every GPIO wire against the pin map. Nothing above 3.3 V may reach a GPIO.
2. Check that the ground is common.
3. Connect USB first and confirm that the encoder counts by hand. Then switch on the 12 V supply with Enable = 0.
4. Before the XL4015 is first connected to the ESP32: set and measure 5.0 V on its output with the ESP32 disconnected.
5. When the emergency stop is fitted, press it while the motor runs. The motor must stop and the ESP32 must stay powered.
