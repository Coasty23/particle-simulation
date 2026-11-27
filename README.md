# Particle Simulation

A tilt-controlled particle simulation running on an **Arduino Uno R4 WiFi**, drawn on a 128×64 SSD1306 OLED and steered by an **MPU-9250** motion sensor. Tilt the board and the particles respond.

There are two sketches:

| Sketch | What it does |
| --- | --- |
| `liquid_sim/liquid_sim.ino` | A liquid made of particles with pressure and viscosity. It pools, sloshes and climbs the walls as you tilt. |
| `phase_sim/phase_sim.ino` | The same particles, but the button cycles **solid → liquid → gas**. |

## Hardware

- Arduino Uno R4 WiFi
- 1.3" / 0.96" SSD1306 OLED, 128×64, SPI version (pins: GND, VCC, SCK, SDA, RES, DC, CS)
- MPU-9250 breakout (10-pin board marked MPU-9250/6500/9255)
- Push button
- Breadboard and jumper wires

## Wiring

### OLED (SPI)

| OLED pin | Arduino pin |
| --- | --- |
| GND | GND |
| VCC | 5V (via the breadboard + rail) |
| SCK | D13 |
| SDA (this is MOSI) | D11 |
| RES | D6 |
| DC | D8 |
| CS | D10 |

### MPU-9250 (I2C)

| MPU-9250 pin | Arduino pin |
| --- | --- |
| VCC | 5V (via the breadboard + rail) |
| GND | GND (via the breadboard − rail) |
| SDA | SDA |
| SCL | SCL |
| AD0 | GND (I2C address 0x68) |

FSYNC, NCS, INT, ECL and EDA stay unconnected. If AD0 is tied to VCC the address becomes `0x69`, so change `MPU9250_ADDR` in the sketch to match.

### Button

| Button | Arduino pin |
| --- | --- |
| One leg | D2 |
| Other leg | GND |

The sketch uses the internal pull-up, so no resistor is needed.

### Sharing power pins

The Uno R4 has only one 5V pin and one 3.3V pin, so connect 5V and GND to the breadboard power rails and power both modules from the rails. Both boards together draw far less than the pin can supply.

## Software setup

1. Install the Arduino IDE and the **Arduino UNO R4 Boards** package.
2. Install these libraries from the Library Manager:
   - **U8g2** (by olikraus)
   - **MPU9250_WE** (by Wolfgang Ewald)
3. Select **Arduino UNO R4 WiFi** as the board.
4. Put each sketch in a folder with the same name as the `.ino` file (for example `phase_sim/phase_sim.ino`), open it, and upload.

Keep the board **flat and still for the first second after power-up** so the sensor can calibrate its offsets.

## How it works

### Liquid

The liquid uses the *double density relaxation* method (Clavet et al., 2005). Each particle checks its neighbours inside a small radius and then:

- **pressure** pushes particles apart when they are squeezed too closely,
- **near-pressure** stops them clumping into a single point,
- **viscosity** makes neighbouring particles move together.

Gravity comes only from the accelerometer, so the liquid flows toward whichever side is "down".

### Solid, liquid, gas (`phase_sim`)

| Phase | Behaviour |
| --- | --- |
| Solid | Each particle is held to a slot in a hexagonal lattice by a damped spring. It keeps its shape, vibrates slightly and slides as a block when tilted. |
| Liquid | The fluid above. Pressing the button melts the block. |
| Gas | Free-flying particles with elastic bounces off the walls and each other. A thermostat keeps them moving at a steady speed and tilt barely affects them. |

Press the button (D2) to move to the next phase. The phase name appears in the corner for 1.5 seconds.

## Tuning

All the knobs are constants at the top of the physics section.

| Constant | Effect |
| --- | --- |
| `VISC_SIGMA`, `VISC_BETA` | Higher is thick like honey, lower is thin like water |
| `STIFFNESS`, `REST_DENSITY` | How tightly the liquid packs |
| `GRAVITY_SCALE` | How strongly tilt pushes the liquid |
| `WALL_DAMPING` | How much the liquid splashes off walls |
| `SOLID_SPRING`, `SOLID_JITTER` | How stiff the solid is and how much it vibrates |
| `GAS_SPEED` | How fast the gas particles move |
| `SOLID_COLS`, `SOLID_ROWS` | Shape of the solid block (their product is the particle count) |

## Troubleshooting

- **The particles move toward the wrong side:** flip the signs on `gx` and `gy` in `loop()`.
- **Serial Monitor prints "MPU9250 init() returned false":** check the SDA/SCL wires and the AD0 pin, and run an I2C scanner to confirm the address.
- **The OLED stays blank:** check the DC, CS and RES wires against the table above.
- **The simulation feels slow:** reduce the particle count (`SOLID_COLS` × `SOLID_ROWS` in `phase_sim`, `MAX_PARTICLES` in `liquid_sim`).

## Project layout

```
particle-simulation/
├── README.md
├── liquid_sim/
│   └── liquid_sim.ino
└── phase_sim/
    └── phase_sim.ino
```
