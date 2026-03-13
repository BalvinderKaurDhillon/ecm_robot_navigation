## Mine Navigation Search and Rescue — Project Report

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

### Control Architecture

The buggy follows a **sense–decide–act** loop. Initialisation prepares all peripherals and calibration data; the main loop then drives, detects cards, identifies colours, and executes actions while updating a path stack.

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
        J[Drive forward] --> K{INT0 card\ndetected?}
        K -->|No| J
        K -->|Yes| L[Stop & settle]
        L --> M[Sequential RGB reads\n(Clear under R,G,B LEDs)]
        M --> N[Normalise to 0-255 ratios]
        N --> O[Nearest-neighbour\ncolour match]
        O --> P{Colour?}
    end

    subgraph actions [Colour Actions]
        P -->|WHITE| Q[Push final forward leg]
        Q --> R[Retrace path\n(pop, invert, replay)]
        R --> S[Halt near start]

        P -->|BLACK| T[Dead-end recovery\nreverse + undo last turn]
        T --> J

        P -->|Other colour| U[Push forward leg]
        U --> V[Reverse + calibrated turn\nper colour table]
        V --> W[Push reverse + turn]
        W --> J
    end

    I --> J
```

---

### Main Functions and Files

#### Core Drivers

| File | Description |
|------|-------------|
| `uart.c` / `uart.h` | UART initialisation and send/receive routines at 19200 baud. Used for debug output, calibration prompts, and battery readout. |
| `i2c.c` / `i2c.h` | I²C master driver for the TCS34725 colour sensor. Provides start, stop, read, and write primitives. |
| `eeprom.c` / `eeprom.h` | Read/write access to internal EEPROM. Stores motor timing, colour profiles, thresholds, and magic values. |
| `color.c` / `color.h` | TCS34725 driver and colour classification. Performs sequential single-LED measurements (Clear under R/G/B LEDs), normalises to 0–255 ratios, and uses nearest-neighbour classification with squared Euclidean distance over 9 calibrated profiles. |
| `color_led.c` / `color_led.h` | Controls the RGB illumination LEDs via GPIO, supporting red-only, green-only, blue-only, all-on, and all-off modes. |
| `color_int.c` / `color_int.h` | Configures the colour sensor’s Clear-channel interrupt relative to ambient (ambient + margin), sets up INT0, and exposes simple “card detected” and “clear” functions. |
| `dc_motor.c` / `dc_motor.h` | 4-channel PWM motor driver and movement primitives. Provides ramped start/stop, timed straight segments, reverse arcs, and point turns at 45/90/135/180 degrees using a calibrated 45° time base. |

#### Navigation and Application Logic

| File | Description |
|------|-------------|
| `path_stack.c` / `path_stack.h` | Path recording and retrace engine. Encodes forward segments and turns on a stack, maps colours to motion scripts (`execute_instruction`), and implements retrace by popping, inverting, and replaying entries when white is detected. |
| Main application (e.g. `tests/test_colour_motion_integrate.c`) | Orchestrates the sense–decide–act loop: drive forward, wait for INT0, stop and settle, measure and classify colour, execute the mapped reverse/turn action, update the path stack, and trigger retrace on white. |

#### Calibration and Test Utilities

| File | Description |
|------|-------------|
| `calibration/calibration.h` | Central header for calibration constants and EEPROM layout (motor timings, power levels and biases, colour profile region, and magic bytes). |
| `calibration/calibrate_colors.c` | Interactive colour calibration. For each card colour, prompts over UART, performs sequential RGB measurements, normalises the Clear readings to 0–255 ratios, and writes 3-byte profiles plus a threshold to EEPROM. |
| `test_manual_color.c` | Manual test that waits for Enter, reads a single card, prints the detected colour, and executes the corresponding reverse + turn motion. Demonstrates the full pipeline in a controlled way. |
| `tests/test_colour_detection.c` | Tests sensing and classification only, printing detected colours over UART without moving the buggy. |
| `tests/test_drive_detect.c` | Drives forward until the colour interrupt fires, then stops and reads the colour. Verifies interrupt-based detection during motion. |
| `tests/test_battery_vsense.c` | Configures the VSENSE ADC channel, converts ADC counts to battery voltage using the known divider and Vref, and prints `Vbat=x.xxV` every second as a simple battery monitor. |

---

### Key Design Choices and Limitations

- **Sequential RGB using the Clear channel**: The system reads the Clear channel under red, green, and blue LED illumination separately, then normalises to a 3-byte (R,G,B) ratio. This greatly improves separation between colours compared to a single white-light reading, and is reasonably robust to ambient brightness, but still depends on sensor–card distance and similar lighting conditions between calibration and runs.

- **Nearest-neighbour classification in RGB space**: For runtime classification, each measured (R,G,B) ratio is compared to 9 stored profiles using **squared Euclidean (Pythagorean) distance**, and the smallest distance is chosen. This is simple, fast, and works well for the small number of classes, but does not provide a confidence score or adapt automatically if profiles drift.

- **Open-loop motion control**: All distances and angles are time-based (no encoders or IMU). The 45° turn duration is derived from an interactive 180° calibration and reused for 90°, 135°, and 180° turns. As a result, motion is sensitive to battery voltage, surface friction, and mechanical asymmetry, and small errors accumulate over multiple segments.

- **Interrupt-based card detection**: The colour sensor’s Clear-channel interrupt is configured relative to an ambient baseline so the buggy can drive without polling. This keeps the main loop simple and responsive, but the fixed threshold is a trade-off between false triggers and missed detections.

- **Battery monitoring via VSENSE**: A resistor divider and ADC channel provide an estimate of battery voltage (e.g. 4.26–4.30 V when near full) without extra hardware. This is sufficient to distinguish “full vs low” and to observe voltage droop under load, but it is not a full state-of-charge model.

---

### Future Improvements

1. **Closed-loop motion**: Add wheel encoders or a low-cost IMU to close the loop on distance and angle, reducing drift and improving path retrace accuracy.
2. **Battery-aware control**: Use VSENSE readings in the main application to adapt motor power and timing as the battery discharges, making behaviour more consistent across charge levels.
3. **Asymmetric turn calibration**: Calibrate left and right turns independently (and possibly 45/90/135/180 degrees separately) and store these values in EEPROM, instead of assuming perfect linearity from a single 180° measurement.
4. **Path simplification**: Simplify the recorded path before retrace (for example, by merging consecutive forwards and cancelling opposite turns) to reduce error accumulation and improve efficiency.
5. **Improved calibration UX**: Replace UART key-based calibration for turning with on-board buttons or a host-side UI so extra cables do not affect the mechanical behaviour and calibration is easier for users.
6. **Richer colour metrics**: Further investigate colour metrics in RGB space, including explicitly comparing squared Euclidean (“Pythagorean”) distance with other simple metrics under different ambient conditions and card distances, to improve classification robustness.

