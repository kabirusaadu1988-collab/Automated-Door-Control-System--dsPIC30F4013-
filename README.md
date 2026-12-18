Automated Door Control System (dsPIC30F4013)

# Case Study 03: Automated Door Control System (dsPIC30F4013)

Firmware implementation of an automated sliding door controller built on a **Microchip dsPIC30F4013** microcontroller. The project uses digital GPIO, a 16-bit Timer1 interrupt time base, a five-state finite state machine (FSM), and an external SPI-connected LCD driver to manage door motion, safety reopening, and live status display.

---

## Table of Contents

* [Overview](#overview)
* [Hardware & Toolchain Requirements](#hardware--toolchain-requirements)
* [Pin Mapping](#pin-mapping)
* [Timing & Timer1 Configuration](#timing--timer1-configuration)
* [Finite State Machine (FSM)](#finite-state-machine-fsm)
* [Project Structure](#project-structure)
* [Build, Flash & Run Instructions](#build-flash--run-instructions)
* [Hardware Verification Checklist](#hardware-verification-checklist)
* [Known Limitations & Future Enhancements](#known-limitations--future-enhancements)

---

## Overview

The system models a commercial automatic door with the following behavior:

1. Starts in **System OFF** with all outputs disabled.
2. Pressing the **ON/OFF key selector (`RD9`)** toggles the system between **OFF** and **Ready** (debounced with a 20 ms software filter).
3. In **Ready**, triggering the **radar motion sensor (`RA11`)** opens the door for **10 seconds**, holds it open for **5 seconds**, and closes it for **10 seconds** before returning to **Ready**.
4. During **Closing**, triggering the **infrared (IR) obstacle sensor (`RD8`)** immediately overrides closing and restarts the **10-second opening** cycle.
5. While the door is moving (**Opening** or **Closing**), a **heartbeat LED (`RB0`)** blinks with a **500 ms period** (250 ms ON / 250 ms OFF).
6. An external SPI LCD updates **only on state transitions** to display the active operating mode without flicker.

---

## Hardware & Toolchain Requirements

* **Microcontroller:** Microchip `dsPIC30F4013` (5 V device)
* **Programmer / Debugger:** MPLAB PICkit 4 (verified with firmware application `02.05.15`, Device ID `0x1410000`, Revision ID `0x1002`)
* **IDE:** MPLAB X IDE v6.30
* **Compiler:** MPLAB C30
* **Oscillator Configuration:** `_FOSC(CSW_FSCM_OFF & XT_PLL8)`
  * Assuming a `7.3728 MHz` crystal with `8x PLL`:
    * $F_{OSC} = 58.9824\text{ MHz}$
    * $F_{CY} = F_{OSC} / 4 = 14.7456\text{ MHz}$

---

## Pin Mapping

All push-button and sensor inputs on the laboratory board are **active-low** (logic `0` when triggered/pressed). All LED and motor indicator outputs are **active-high** (logic `1` turns the output ON).

| Signal Name | Port / Pin | Direction | Active Level | Description |
| :--- | :--- | :--- | :--- | :--- |
| `RADAR_SENSOR` | `RA11` | Input | Active-Low | Detects motion to initiate door opening |
| `IR_SENSOR` | `RD8` | Input | Active-Low | Detects obstacle while closing; triggers reopen |
| `ON_OFF_KEY` | `RD9` | Input | Active-Low | Toggles system between `STATE_OFF` and `STATE_IDLE` |
| `HEARTBEAT_LED` | `RB0` | Output | Active-High | Blinks at 500 ms period during door motion |
| `MOTOR_OUT` | `RB1` | Output | Active-High | Active while driving the motor open or closed |
| `READY_LED` | `RB3` | Output | Active-High | ON when system is enabled; OFF when disabled |

> **Note:** `ADPCFG = 0xFFFF` is written during `ioconfig()` so shared analog pins on `PORTB` operate as digital I/O.

---

## Timing & Timer1 Configuration

Timer1 is configured as a 16-bit internal Type A timer (`TCS = 0`, `TGATE = 0`) with a **1:256 prescaler** (`TCKPS<1:0> = 0b11`) to generate a **250 ms** periodic interrupt (`_T1Interrupt`).

### `PR1` Calculation

$$
PR1 = \frac{T_{\text{tick}} \cdot F_{CY}}{\text{Prescaler}} - 1
$$

$$
PR1 = \frac{0.25 \times 14,745,600}{256} - 1 = 14,400 - 1 = 14,399 \quad (\text{0x383F})
$$

### Timing Parameters

| Parameter | Required Duration | Timer1 Ticks (250 ms/tick) |
| :--- | :--- | :--- |
| Timer1 Interrupt Tick | 250 ms | 1 tick |
| Heartbeat LED Period | 500 ms (250 ms ON / 250 ms OFF) | Toggles every 1 tick |
| Door Opening Duration | 10 seconds | 40 ticks |
| Door Open Hold Duration | 5 seconds | 20 ticks |
| Door Closing Duration | 10 seconds | 40 ticks |

---

## Finite State Machine (FSM)

Both `current_state` and `tick_count` are declared `volatile` because they are shared between `main()` and `_T1Interrupt()`.

| State | LCD Display | `READY_LED` (`RB3`) | `MOTOR_OUT` (`RB1`) | `HEARTBEAT_LED` (`RB0`) | Transition Condition |
| :--- | :--- | :--- | :--- | :--- | :--- |
| `STATE_OFF` | `System OFF      ` | OFF | OFF | OFF | `RD9` falling edge → `STATE_IDLE` |
| `STATE_IDLE` | `Ready           ` | ON | OFF | OFF | `RA11` active-low → `STATE_OPENING` |
| `STATE_OPENING` | `Opening...      ` | ON | ON | Blink (500 ms) | `tick_count >= 40` (10 s) → `STATE_OPEN_HOLD` |
| `STATE_OPEN_HOLD` | `Door Open       ` | ON | OFF | OFF | `tick_count >= 20` (5 s) → `STATE_CLOSING` |
| `STATE_CLOSING` | `Closing...      ` | ON | ON | Blink (500 ms) | `RD8` active-low → `STATE_OPENING`; `tick_count >= 40` → `STATE_IDLE` |

---

## Project Structure

```text
Myproject_test.X/
├── Main.c          # Case Study 03 application code, Timer1 ISR, and FSM
├── system.h        # Provided project header definitions
├── Delay.s         # Assembly delay routines: Delay5us(), Delay5ms()
├── SPI.c           # SPI LCD driver: LCD_Init(), Write2LCD()
└── traps.c         # Default dsPIC30F interrupt trap handlers
```

---

## Build, Flash & Run Instructions

1. **Open the Project:** Launch **MPLAB X IDE v6.30** and open `Myproject_test.X`.
2. **Verify Device & Compiler:** Confirm the target device is **dsPIC30F4013** and the toolchain is **MPLAB C30**.
3. **Clean and Build:** Click **Clean and Build Main Project** (`Shift + F11`) and confirm **`BUILD SUCCESSFUL`** in the Output window.
4. **Select Programmer:** Connect the **MPLAB PICkit 4** via USB to your laptop and target board. If prompted with *Tool not found*, select **PICkit 4** and click **OK**.
5. **Confirm Target Voltage:** When the 5 V device ID warning appears, verify the physical chip is `dsPIC30F4013` and click **OK**.
6. **Flash the Device:** Click **Production → Make and Program Device Main Project** (green downward arrow icon) and wait for **`Programming/Verify complete`**.

> **Troubleshooting Note:** Avoid accented characters or spaces in project folder paths if you encounter linker issues with legacy MPLAB C30 builds.

---

## Hardware Verification Checklist

* \[ \] **Power-On Reset:** LCD displays `System OFF`; `RB0`, `RB1`, and `RB3` are all OFF.
* \[ \] **Enable System (`RD9`):** LCD switches to `Ready`; `RB3` turns ON.
* \[ \] **Full Open/Hold/Close Cycle (`RA11`):**
  * LCD shows `Opening...`, `RB1` turns ON, and `RB0` blinks at 500 ms for **10 s**.
  * LCD shows `Door Open`, `RB1` and `RB0` turn OFF for **5 s**.
  * LCD shows `Closing...`, `RB1` turns ON, and `RB0` resumes blinking for **10 s**, then returns to `Ready`.
* \[ \] **Obstacle Safety Reopen (`RD8`):** Triggering `RD8` while closing immediately switches the LCD back to `Opening...` and restarts the **10 s** opening cycle.
* \[ \] **Disable System (`RD9`):** Pressing `RD9` again returns the LCD to `System OFF` and turns `RB0`, `RB1`, and `RB3` OFF.

---

## Known Limitations & Future Enhancements

* **Polled Inputs:** `RD8` (IR obstacle) and `RD9` (ON/OFF key) are currently polled inside `while(1)`. They can be migrated to external hardware interrupts (`_INT1Interrupt` and `_INT2Interrupt`) for immediate asynchronous response.
* **Single Motor Output:** `RB1` indicates motor activity for both opening and closing. Adding a second GPIO pin for motor direction would distinguish forward (opening) from reverse (closing) rotation on the hardware board.
