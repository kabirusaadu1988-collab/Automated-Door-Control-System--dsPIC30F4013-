/**
 * @file    Main.c
 * @brief   Case Study 03: Automated Door Control System (dsPIC30F4013)
 *KABIRU SAADU & IRFAN IBRAHIM
 * Implements a finite state machine (FSM) to automate a sliding door using:
 *  - GPIO inputs for radar motion detection, IR obstacle detection, and ON/OFF key
 *  - GPIO outputs for motor status, heartbeat LED, and system-ready LED
 *  - Timer1 interrupt (250 ms tick) for non-blocking timing and LED blinking
 *  - External SPI LCD driver to display the current operating state
 *
 * Hardware setup:
 *  - MCU: dsPIC30F4013
 *  - Oscillator: XT_PLL8 (assuming 7.3728 MHz crystal -> Fosc = 58.9824 MHz, Fcy = 14.7456 MHz)
 *  - Timer1 Prescaler: 1:256, PR1 = 14399 -> 250 ms interrupt period
 */

#include "p30f4013.h"
#include "system.h"
#include <stdio.h>
#include <math.h>
#include <stdlib.h>

/* ============================================================================
 * 1. Device Configuration Bits
 * Implementation Steps:
 *   Step 1: Disable clock switching & fail-safe clock monitor; select external
 *           crystal with 8x PLL (XT_PLL8) to match the laboratory board clock.
 *   Step 2: Disable the Watchdog Timer so the MCU does not reset during idle waits.
 *   Step 3: Enable the MCLR reset pin and disable Power-up Timer delay.
 *   Step 4: Disable code protection to allow debugging and verification.
 * ============================================================================ */
_FOSC(CSW_FSCM_OFF & XT_PLL8);      // External crystal with 8x PLL; clock switching disabled
_FWDT(WDT_OFF);                     // Watchdog Timer disabled
_FBORPOR(MCLR_EN & PWRT_OFF);       // Master Clear pin enabled; Power-up Timer disabled
_FGS(CODE_PROT_OFF);                // Code protection disabled

/* ============================================================================
 * 2. External Driver Function Prototypes
 * Implementation Steps:
 *   Step 1: Declare the assembly delay routines provided by Delay.s.
 *   Step 2: Declare the LCD initialization and string-writing routines
 *           provided by SPI.c so Main.c can call them at runtime.
 * ============================================================================ */
extern void Delay5us(int);              // Blocking delay in multiples of 5 microseconds
extern void Delay5ms(int);              // Blocking delay in multiples of 5 milliseconds
extern void Write2LCD(unsigned char *); // Writes a null-terminated string to the LCD
extern void LCD_Init(void);             // Initializes the SPI-connected LCD module

/* ============================================================================
 * 3. Pin Definitions
 * Implementation Steps:
 *   Step 1: Map sensor and key inputs to their PORT registers (active-low:
 *           logic '0' when triggered or pressed on the lab board).
 *   Step 2: Map LED and motor indicator outputs to their LAT registers
 *           (writing to LAT avoids read-modify-write glitches on dsPIC).
 * ============================================================================ */
// Inputs (active-low: logic '0' when triggered/pressed)
#define RADAR_SENSOR    PORTAbits.RA11   // Detects approaching person to open door
#define IR_SENSOR       PORTDbits.RD8    // Detects obstacle during closing to reopen door
#define ON_OFF_KEY      PORTDbits.RD9    // Toggles system between OFF and Ready (IDLE)

// Outputs (active-high: logic '1' turns LED/output ON)
#define HEARTBEAT_LED   LATBbits.LATB0   // Blinks at 500 ms period while door is moving
#define MOTOR_OUT       LATBbits.LATB1   // High when motor is driving door open or closed
#define READY_LED       LATBbits.LATB3   // High when system is powered ON/active

/* ============================================================================
 * 4. Timing Constants
 * Implementation Steps:
 *   Step 1: Determine instruction cycle clock: Fcy = Fosc / 4 = 14,745,600 Hz.
 *   Step 2: Choose a 1:256 prescaler so a 250 ms tick fits in 16-bit PR1 (< 65535).
 *   Step 3: Compute PR1 = (T_tick * Fcy / Prescaler) - 1
 *                       = (0.25 * 14,745,600 / 256) - 1 = 14399 (0x383F).
 * ============================================================================ */
#define PR1_250MS       14399

/* ============================================================================
 * 5. State Machine Definition & Shared Globals
 * Implementation Steps:
 *   Step 1: Enumerate all five operating states of the automated door.
 *   Step 2: Declare current_state and tick_count as volatile so the compiler
 *           always reloads them from RAM (both main() and _T1Interrupt() use them).
 * ============================================================================ */
typedef enum {
    STATE_OFF,          // System disabled; all outputs OFF
    STATE_IDLE,         // System enabled and waiting for radar trigger
    STATE_OPENING,      // Door opening for 10 s (40 ticks)
    STATE_OPEN_HOLD,    // Door held open for 5 s (20 ticks)
    STATE_CLOSING       // Door closing for 10 s (40 ticks); monitors IR sensor
} DoorState;

volatile DoorState current_state = STATE_OFF;
volatile unsigned int tick_count = 0;    // Increments every 250 ms inside Timer1 ISR

/* ============================================================================
 * Function: ioconfig
 * Purpose:  Configures digital I/O pin directions and initial output states.
 * Implementation Steps:
 *   Step 1: Write 0xFFFF to ADPCFG so shared analog pins on PORTB act as digital I/O.
 *   Step 2: Clear TRISB bits (0 = output) for RB0, RB1, and RB3.
 *   Step 3: Clear LATB to 0x0000 so all outputs start in a safe OFF state.
 *   Step 4: Set TRIS bits (1 = input) for RA11, RD8, and RD9.
 * ============================================================================ */
void ioconfig(void)
{
    ADPCFG = 0xFFFF;          // Configure all PORTB/analog-shared pins as digital I/O

    // Set RB0 (Heartbeat), RB1 (Motor), and RB3 (Ready LED) as outputs
    TRISBbits.TRISB0 = 0;
    TRISBbits.TRISB1 = 0;
    TRISBbits.TRISB3 = 0;
    LATB = 0x0000;            // Ensure all PORTB outputs start LOW (OFF)

    // Set RA11 (Radar), RD8 (IR sensor), and RD9 (ON/OFF key) as inputs
    TRISAbits.TRISA11 = 1;
    TRISDbits.TRISD8  = 1;
    TRISDbits.TRISD9  = 1;
}

/* ============================================================================
 * Function: init_Timer1
 * Purpose:  Configures Timer1 to generate an interrupt every 250 ms.
 * Implementation Steps:
 *   Step 1: Stop Timer1 and clear T1CON to start from a known reset state.
 *   Step 2: Clear the counter register TMR1 to 0.
 *   Step 3: Load PR1 with PR1_250MS (14399) to define the 250 ms period.
 *   Step 4: Select internal clock (TCS = 0), disable gated mode (TGATE = 0),
 *           and set prescaler to 1:256 (TCKPS = 0b11).
 *   Step 5: Assign non-zero priority (T1IP = 1), clear the interrupt flag
 *           (T1IF = 0), and enable the interrupt (T1IE = 1).
 *   Step 6: Start Timer1 by setting TON = 1.
 * ============================================================================ */
void init_Timer1(void)
{
    T1CON = 0x0000;           // Stop Timer1 and clear all control bits
    TMR1  = 0x0000;           // Reset counter register to 0
    PR1   = PR1_250MS;        // Load period register for 250 ms match

    T1CONbits.TCS   = 0;      // Use internal instruction clock (Fcy = Fosc / 4)
    T1CONbits.TGATE = 0;      // Disable gated time accumulation mode
    T1CONbits.TCKPS = 0b11;   // Select 1:256 prescaler

    IPC0bits.T1IP = 1;        // Set interrupt priority to 1 (non-zero enables ISR)
    IFS0bits.T1IF = 0;        // Clear Timer1 interrupt flag before enabling
    IEC0bits.T1IE = 1;        // Enable Timer1 interrupt

    T1CONbits.TON = 1;        // Start Timer1
}

/* ============================================================================
 * Interrupt Service Routine: _T1Interrupt
 * Purpose:  Executes automatically every 250 ms when TMR1 matches PR1.
 * Implementation Steps:
 *   Step 1: Clear IFS0bits.T1IF immediately in software to prevent re-entry.
 *   Step 2: Check current_state:
 *           - In STATE_OPENING or STATE_CLOSING: toggle HEARTBEAT_LED (creates
 *             a 500 ms blink period) and increment tick_count (40 ticks = 10 s).
 *           - In STATE_OPEN_HOLD: keep HEARTBEAT_LED OFF and increment
 *             tick_count (20 ticks = 5 s).
 *           - In STATE_OFF or STATE_IDLE: keep HEARTBEAT_LED OFF.
 * ============================================================================ */
void __attribute__((__interrupt__, no_auto_psv)) _T1Interrupt(void)
{
    IFS0bits.T1IF = 0;        // Clear interrupt flag in software to avoid re-entry

    if (current_state == STATE_OPENING || current_state == STATE_CLOSING)
    {
        HEARTBEAT_LED ^= 1;   // Toggle LED: 250 ms ON + 250 ms OFF = 500 ms period
        tick_count++;         // Track elapsed time (40 ticks = 10 s)
    }
    else if (current_state == STATE_OPEN_HOLD)
    {
        HEARTBEAT_LED = 0;    // Keep heartbeat OFF while door is stationary
        tick_count++;         // Track elapsed time (20 ticks = 5 s)
    }
    else
    {
        HEARTBEAT_LED = 0;    // Keep heartbeat OFF in OFF/IDLE states
    }
}

/* ============================================================================
 * Function: updateLCD
 * Purpose:  Writes the 16-character status string for the active door state.
 * Implementation Steps:
 *   Step 1: Match the passed DoorState with a switch statement.
 *   Step 2: Pad each message with trailing spaces to 16 characters so leftover
 *           characters from a previous longer message are overwritten cleanly.
 * ============================================================================ */
void updateLCD(DoorState state)
{
    switch (state)
    {
        case STATE_OFF:       Write2LCD((unsigned char *)"System OFF      "); break;
        case STATE_IDLE:      Write2LCD((unsigned char *)"Ready           "); break;
        case STATE_OPENING:   Write2LCD((unsigned char *)"Opening...      "); break;
        case STATE_OPEN_HOLD: Write2LCD((unsigned char *)"Door Open       "); break;
        case STATE_CLOSING:   Write2LCD((unsigned char *)"Closing...      "); break;
    }
}

/* ============================================================================
 * Function: main
 * Purpose:  Initializes peripherals and executes the continuous control loop.
 * Implementation Steps:
 *   Step 1: Initialize local edge-tracking variables (prev_key = 1 for active-low
 *           released state; last_state != current_state to force first LCD draw).
 *   Step 2: Call ioconfig(), LCD_Init(), and init_Timer1() in sequence.
 *   Step 3: Inside while(1), perform three non-blocking tasks on every pass:
 *           (a) Poll ON_OFF_KEY (RD9) for a falling edge, debounce for 20 ms,
 *               confirm the press, toggle OFF/IDLE, and reset tick_count.
 *           (b) Execute the current state in the FSM switch statement to drive
 *               outputs and evaluate timer/sensor transitions.
 *           (c) Call updateLCD() only when current_state != last_state to avoid
 *               flicker and unnecessary SPI writes.
 * ============================================================================ */
int main(void)
{
    unsigned char prev_key = 1;          // Previous ON/OFF key level (1 = released)
    DoorState last_state = STATE_IDLE;   // Differs from initial STATE_OFF to force first LCD draw

    // Initialize hardware modules
    ioconfig();
    LCD_Init();
    init_Timer1();

    while (1)
    {
        /* --- 1. Handle ON/OFF Key Selector (falling-edge + debounce) --- */
        unsigned char curr_key = ON_OFF_KEY;
        if (curr_key == 0 && prev_key == 1)     // Detect button press (high -> low)
        {
            Delay5ms(4);                        // Wait 20 ms to filter switch bounce
            if (ON_OFF_KEY == 0)                // Confirm button is still pressed
            {
                if (current_state == STATE_OFF)
                {
                    current_state = STATE_IDLE; // Power system ON
                }
                else
                {
                    current_state = STATE_OFF;  // Power system OFF from any state
                }
                tick_count = 0;                 // Reset state timer on transition
            }
        }
        prev_key = curr_key;

        /* --- 2. Door Automation State Machine --- */
        switch (current_state)
        {
            case STATE_OFF:
                // Ensure all outputs are disabled while system is OFF
                READY_LED     = 0;
                MOTOR_OUT     = 0;
                HEARTBEAT_LED = 0;
                break;

            case STATE_IDLE:
                // System ready; wait for motion from radar sensor
                READY_LED = 1;
                MOTOR_OUT = 0;
                if (!RADAR_SENSOR)              // Active-low motion detection
                {
                    tick_count = 0;
                    current_state = STATE_OPENING;
                }
                break;

            case STATE_OPENING:
                // Drive motor to open door for 10 seconds
                READY_LED = 1;
                MOTOR_OUT = 1;
                if (tick_count >= 40)           // 40 ticks * 250 ms = 10 s
                {
                    tick_count = 0;
                    current_state = STATE_OPEN_HOLD;
                }
                break;

            case STATE_OPEN_HOLD:
                // Stop motor and hold door open for 5 seconds
                READY_LED = 1;
                MOTOR_OUT = 0;
                if (tick_count >= 20)           // 20 ticks * 250 ms = 5 s
                {
                    tick_count = 0;
                    current_state = STATE_CLOSING;
                }
                break;

            case STATE_CLOSING:
                // Drive motor to close door for 10 seconds unless obstacle detected
                READY_LED = 1;
                MOTOR_OUT = 1;
                if (!IR_SENSOR)                 // Active-low obstacle detection
                {
                    tick_count = 0;
                    current_state = STATE_OPENING; // Safety override: reopen immediately
                }
                else if (tick_count >= 40)      // 40 ticks * 250 ms = 10 s
                {
                    tick_count = 0;
                    current_state = STATE_IDLE; // Return to ready state
                }
                break;
        }

        /* --- 3. Event-Driven LCD Update --- */
        if (current_state != last_state)
        {
            updateLCD(current_state);
            last_state = current_state;
        }
    }

    return 0;
}
