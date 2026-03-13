## Mine Navigation Search and Rescue: Project Report

### Problem Statement

An autonomous buggy must navigate a maze of **black walls** using **coloured cards** on the walls as navigation instructions. The buggy must:

- Drive forward until it detects a coloured card.
- Read and identify the card colour.
- Execute the corresponding navigation instruction.
- Record the path taken.
- Upon reaching a white card, retrace the entire path back to the starting position.

The system is built around a **PIC18F67K40** microcontroller running at 64 MHz, with a **TCS34725** colour sensor, an RGB illumination LED, two DC motors driven by an H-bridge, and a single-cell battery monitored via an ADC “VSENSE” input.

---

### Objectives

1. **Colour detection**: Reliably distinguish 9 colours (red, green, blue, yellow, pink, orange, light blue, white, black) under controlled LED illumination, using calibrated profiles stored in EEPROM.
2. **Motor control**: Drive straight and perform precise 45/90/135/180 degree turns and fixed reverse distances using calibrated open-loop timing.
3. **Path recording and retrace**: Record every forward leg and turn onto a stack so the full maze path can be replayed in reverse when white is detected.
4. **Dead-end handling**: Treat black as a wall, reverse out, and recover using the recorded path instead of getting stuck.
5. **Calibration and diagnostics**: Provide interactive calibration routines for motors and colours, plus a simple battery monitor, so behaviour is repeatable and easier to debug.

---

### Toolchain and Build Instructions

The project is built with **MPLAB X IDE** and the **XC8** compiler, targeting the **PIC18F67K40** at 64 MHz (external oscillator with 4× PLL: `FEXTOSC = HS`, `RSTOSC = EXTOSC_4PLL`).

Three separate programs each provide their own `main()`. Only one can be included in a build at a time. The other two must be excluded from the MPLAB X project source list:

- `**main.c`**: Deployed maze-solving application.
- `**calibration/calibrate_motors.c**`: Interactive motor timing calibration (forward and 180° turn).
- `**calibration/calibrate_colors.c**`: Interactive colour profile calibration.

Test programs in the `**tests/**` folder also each have their own `main()` and are built the same way: include only the desired test file and exclude the others.

You need a **UART terminal at 19200 baud** for calibration prompts and debug output. Typical workflow: flash `calibrate_motors.c`, tune forward and turn times, then save to EEPROM. Flash `calibrate_colors.c`, present each colour card in order and save profiles. Then flash `main.c` to run the maze.

---

### Colour-to-Instruction Mapping

Navigation actions are determined by the detected card colour according to the following table:


| Colour     | Action                                                          |
| ---------- | --------------------------------------------------------------- |
| Red        | Reverse 1/4 square, turn right 90°                              |
| Green      | Reverse 1/4 square, turn left 90°                               |
| Blue       | Reverse 1/4 square, turn 180°                                   |
| Yellow     | Reverse 1 square, turn right 90°                                |
| Pink       | Reverse 1 square, turn left 90°                                 |
| Orange     | Reverse 1/4 square, turn right 135°                             |
| Light blue | Reverse 1/4 square, turn left 135°                              |
| White      | Record final forward segment, retrace entire path back to start |
| Black      | Dead-end: reverse out, undo last turn+move via `path_recover()` |


The reverse distance is expressed in quarter-squares. The formula is `rev_ms = (one_sq_ms * rev_mult) >> 2`. The short reverse re-centres the buggy at the card before turning.

---

### Control Architecture

The buggy runs a **sense–decide–act** loop: at startup we initialise peripherals and load calibration data, then the main loop drives forward, detects cards, identifies colours, and executes the matching action while updating the path stack.

```mermaid
flowchart TD
    subgraph init [Initialisation]
        A[UART init] --> B[Colour sensor init]
        B --> C[LED init]
        C --> D[Motor PWM init]
        D --> E[Load motor & colour calib from EEPROM]
        E --> F[Set 45deg turn timing]
        F --> G[Sample ambient Clear channel]
        G --> H[Init colour interrupt threshold]
        H --> I[Init path stack]
    end

    subgraph loop [Main Loop]
        J["Drive forward"] --> K{"INT0 card\ndetected?"}
        K -->|No| J
        K -->|Yes| L["Stop & settle"]
        L --> M["Sequential RGB reads\n(Clear under R,G,B LEDs)"]
        M --> N["Normalise to 0-255 ratios"]
        N --> O["Nearest-neighbour\ncolour match"]
        O --> P{"Colour?"}
    end

    subgraph actions [Colour Actions]
        P -->|WHITE| Q["Push final forward leg"]
        Q --> R["Retrace path\n(pop, invert, replay)"]
        R --> S["Halt near start"]

        P -->|BLACK| T["Dead-end recovery\nreverse + undo last turn"]
        T --> J

        P -->|Other colour| U["Push forward leg"]
        U --> V["Reverse + calibrated turn\nper colour table"]
        V --> W["Push reverse + turn"]
        W --> J
    end

    I --> J
```



---

### Hardware and Pin Assignments


| Function                                        | PIC18F67K40 pin | Notes                              |
| ----------------------------------------------- | --------------- | ---------------------------------- |
| **Motor PWM** (Timer 2, 10 kHz, CCP1–4 via PPS) |                 |                                    |
| Left motor forward                              | RE2             | CCP1                               |
| Left motor reverse                              | RE4             | CCP2                               |
| Right motor forward                             | RC7             | CCP3                               |
| Right motor reverse                             | RG6             | CCP4                               |
| **I²C** (MSSP2, 100 kHz, open-drain)            |                 |                                    |
| SDA                                             | RD5             |                                    |
| SCL                                             | RD6             |                                    |
| **UART** (EUSART4, 19200 baud via PPS)          |                 |                                    |
| TX                                              | RC0             |                                    |
| RX                                              | RC1             |                                    |
| **Colour click RGB LEDs** (digital outputs)     |                 |                                    |
| Red LED                                         | RG0             |                                    |
| Green LED                                       | RE7             |                                    |
| Blue LED                                        | RA3             |                                    |
| **Colour sensor interrupt**                     | RB0             | INT0, falling edge, card detection |
| **Battery sense**                               | RF7             | ADC channel, 1/3 resistor divider  |


---

### EEPROM Layout

- **Motor calibration region (addresses 0–4)**  
  - Addr 0: magic byte (`0xCA` when valid).  
  - Addr 1–2: `one_square_ms` (uint16, little-endian), forward drive time for one grid square.  
  - Addr 3–4: `arc_duration_ms` (uint16, little-endian), 180° turn duration.
- **Colour calibration region (addresses 16–45)**  
  - Addr 16: magic byte (`0xCB` when valid).  
  - Addr 17–18: clear-channel interrupt threshold (uint16, little-endian).  
  - Addr 19–45: nine 3-byte colour profiles (`seq_r`, `seq_g`, `seq_b`), in order: Red, Green, Blue, Yellow, Pink, Orange, Light blue, White, Black.

---

### Main Functions and Files

#### Core Drivers


| File                          | Description                                                                                                                                                                                                                                                                                                                                          |
| ----------------------------- | ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `uart.c` / `uart.h`           | UART initialisation and send/receive routines at 19200 baud. Used for debug output, calibration prompts, and battery readout.                                                                                                                                                                                                                        |
| `i2c.c` / `i2c.h`             | I²C master driver for the TCS34725 colour sensor. Provides start, stop, read, and write primitives.                                                                                                                                                                                                                                                  |
| `eeprom.c` / `eeprom.h`       | Read/write access to internal EEPROM. Stores motor timing, colour profiles, thresholds, and magic values.                                                                                                                                                                                                                                            |
| `color.c` / `color.h`         | TCS34725 driver and colour classification. Performs sequential single-LED measurements (Clear under R/G/B LEDs), normalises to 0–255 ratios, and nearest-neighbour classification over 9 profiles. The main application (`main.c`) uses Manhattan distance in its own `match_profile()`. The `color.c`’s `identify_colour()` uses squared Euclidean. |
| `color_led.c` / `color_led.h` | Controls the RGB illumination LEDs via GPIO, supporting red-only, green-only, blue-only, all-on, and all-off modes.                                                                                                                                                                                                                                  |
| `color_int.c` / `color_int.h` | Configures the colour sensor’s Clear-channel interrupt relative to ambient (ambient + margin), sets up INT0, and exposes simple “card detected” and “clear” functions.                                                                                                                                                                               |
| `dc_motor.c` / `dc_motor.h`   | 4-channel PWM motor driver and movement primitives. Provides ramped start/stop, timed straight segments, reverse arcs, and point turns at 45/90/135/180 degrees using a calibrated 45° time base.                                                                                                                                                    |


#### Navigation and Application Logic


| File                            | Description                                                                                                                                                                                                                           |
| ------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `path_stack.c` / `path_stack.h` | Path recording and retrace engine. Encodes forward segments and turns on a stack, maps colours to motion scripts (`execute_instruction`), and implements retrace by popping, inverting, and replaying entries when white is detected. |
| `main.c`                        | Main application. Orchestrates the sense–decide–act loop: drive forward, wait for INT0, stop and settle, measure and classify colour, execute the mapped reverse/turn action, update the path stack, and trigger retrace on white.    |


#### Calibration and Test Utilities


| File                             | Description                                                                                                                                                                                                                     |
| -------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `calibration/calibration.h`      | Central header for calibration constants and EEPROM layout (motor timings, power levels and biases, colour profile region, and magic bytes).                                                                                    |
| `calibration/calibrate_motors.c` | Stand-alone motor calibration. Interactive UART prompts: adjust forward time and 180° turn time with +/-, test with `t`, save to EEPROM with `s`. Build as sole main (exclude `main.c` and `calibrate_colors.c`).               |
| `calibration/calibrate_colors.c` | Interactive colour calibration. For each of the 9 card colours, prompts over UART, performs sequential RGB measurements, normalises to 0–255 ratios, and writes 3-byte profiles to EEPROM. Build as sole main when calibrating. |
| `test_manual_color.c`            | Manual test (root-level). Waits for Enter, reads a single card, prints the detected colour, and executes the corresponding reverse + turn. Same role as `tests/test_manual_color.c`. One may be a duplicate.                    |
| `tests/test_uart.c`              | Sends "UART OK: NNNNN" (5-digit counter) every 500 ms to verify UART transmit.                                                                                                                                                  |
| `tests/test_led.c`               | Cycles the RGB colour LED through red, green, blue (1 s each), then all on (2 s) and off (1 s). Repeats indefinitely.                                                                                                           |
| `tests/test_i2c.c`               | I²C diagnostic: tests address ACK, bus collision flag, device ID read, and clear-channel value. Prints results over UART every 2 s.                                                                                             |
| `tests/test_colour_detection.c`  | Tests sensing and classification only: press Enter to read a card, prints raw/normalised values and identified colour over UART without moving the buggy.                                                                       |
| `tests/test_drive_detect.c`      | Drives forward until the colour interrupt fires, then stops and reads the colour. Verifies interrupt-based detection during motion.                                                                                             |
| `tests/test_colour_motion.c`     | Full pipeline integration: drive forward, detect card, reverse-arc, execute colour-mapped turn. Useful for tuning turn timing and verifying the pipeline.                                                                       |
| `tests/test_manual_color.c`      | Press Enter to read one card, print colour over UART, and run the corresponding motor action (reverse + turn).                                                                                                                  |
| `tests/test_arc.c`               | Tests reverse arcs and combined arc+turn sequences (e.g. red = arc right + R90, green = arc left + L90).                                                                                                                        |
| `tests/test_compound_turns.c`    | Tests 45/90/135/180° turns and verifies opposite turns cancel. Includes full card-sequence simulation.                                                                                                                          |
| `tests/test_motor_threshold.c`   | Drives forward and stops when the TCS34725 Clear channel exceeds the detection threshold (card reflects light).                                                                                                                 |
| `tests/test_battery_vsense.c`    | Configures the VSENSE ADC channel, converts ADC counts to battery voltage using the known divider and Vref, and prints `Vbat=x.xxV` every second as a simple battery monitor.                                                   |


---

### Key Design Choices and Limitations


| Limitation                          | What happened                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                      | Video                                                                         |
| ----------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------ | ----------------------------------------------------------------------------- |
| **Turn calibration**                | Only the 180° turn duration is calibrated; the 45° base is derived as one quarter and scaled for 90°, 135°, and 180°. Testing showed non-deterministic turn behaviour (frequent overshoot on 90°). Higher turn power increased non-linearity; lower power sometimes failed to overcome floor friction. Calibrating each angle separately in EEPROM would capture the real non-linearity.                                                                                                                                                                           | [135° turns](https://youtube.com/shorts/DRGSNW18pEk?feature=share)            |
| **Colour classification**           | The main application uses Manhattan distance in `main.c`'s `match_profile()` (cheap to compute). The buggy showed consistent misclassifications that shifted between calibration sessions (e.g. pink/light blue read as white, orange as red before hand-in; on testing day, orange as white and red as orange). Different lighting between calibration and test likely contributed; the paper hood was not used. Other groups achieved adequate colour reading with white-LED-only. A different distance metric or confidence threshold could improve robustness. | [RGB precise movements](https://youtube.com/shorts/iRtOdFrNVXA?feature=share) |
| **Interrupt threshold**             | The card-detection threshold is ambient plus a fixed margin (e.g. 25%). In practice it was often too low: the buggy sometimes failed to stop on angled or black walls. Lowering it further caused stopping at varying distances and hurt colour read quality. The threshold was kept biased toward reliable colour reads over stopping at black. Adaptive or dual-threshold tuning would help both.                                                                                                                                                                | See maze runs in the Appendix.                                                |
| **Battery compensation**            | Battery voltage can be read via VSENSE, but the application does not adjust motor power or timing when below calibration level. As the pack drained during long runs, turn and forward timing drifted noticeably. Scaling motor power up as voltage drops would keep behaviour more consistent.                                                                                                                                                                                                                                                                    | See maze runs in the Appendix.                                                |
| **Lost mode (three-black retrace)** | The design retraces to start after three consecutive black detections. This did not trigger reliably. Causes include black misclassification (see above) and the recovery logic: the consecutive-black counter resets when the post-recovery re-read is not black, and when the re-read is still black but the count is below three, the code still drives forward. Fixing it would require not resetting the counter on that re-read and handling the "still black after recovery" case explicitly.                                                               | Refer to the maze videos (RGB / maze runs).                                   |


### Future Improvements

1. **Per-angle turn calibration**: Calibrate 45°, 90°, 135°, and 180° turns independently and store each duration in EEPROM instead of deriving them from a single 180° value, to account for non-linear motor response.
2. **Colour detection**: Use the paper hood to normalise lighting. Shorten or replace the sequential R/G/B cycle (e.g. try white-LED-only like other groups). Experiment with alternative distance metrics and a confidence threshold to reject ambiguous reads.
3. **Interrupt threshold**: Implement an adaptive or dual-threshold scheme so the buggy stops reliably on approach (including non-perpendicular and black walls) without stopping too early and degrading colour reads.
4. **Battery-aware compensation**: Scale motor power (and optionally timing) from VSENSE so that behaviour stays consistent as the battery discharges relative to calibration voltage.
5. **Lost-mode logic**: Avoid resetting the consecutive-black counter on the post-recovery re-read. When the re-read is still black, re-enter the recovery path (e.g. count it as another black) instead of driving forward.
6. **Closed-loop motion**: Add wheel encoders or a low-cost IMU to close the loop on distance and angle, reducing drift and improving retrace accuracy.

### Appendix – Maze Scenarios

- **Maze 1 – Baseline Navigation**  
Simple maze used as an initial validation of the full pipeline: **drive → detect card → classify colour → execute motion → record path → retrace**. The buggy completes the maze and retrace with only motor calibration errors. 
Video: [Maze 1](https://youtube.com/shorts/Nqm_wb8tXuc?feature=share)
- **Maze 2 – Longer Path**  
More complex maze (run in two short videos) designed to stress path length and accumulated error. It shows that the buggy can follow a long sequence of colour instructions and that the path stack logic scales to larger mazes, while small open-loop errors gradually shift the final pose.
Videos: [Maze 2 – Part 1](https://youtube.com/shorts/Pzhn7jgRUT0?feature=share), [Maze 2 – Part 2](https://youtube.com/shorts/dj0gWOc-dLk)
- **Maze 3 – Stress Test for Retrace**  
Stress-test maze where the buggy still follows the colour logic and the path stack retrace is logically correct, but undershooting and overshooting of turns cause the final physical position and heading to drift. This directly illustrates the limitations of open-loop timing and motivates closed-loop improvements.
Video: [Maze](https://youtube.com/shorts/IjS16OyQaV0?feature=share) 

