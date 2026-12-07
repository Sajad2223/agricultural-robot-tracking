/* ===========================================================================
 *  ACC 2027 - Caster-Aware Tracking Control of Heavy Agricultural Robots
 *  SINGLE-FILE firmware for an STM32 Nucleo-F722ZE (STM32F722ZET6, 216 MHz)
 *
 *  Pairs with acc_robot.py on a Raspberry Pi 5.
 *
 *  This board does the 1 kHz hard-real-time work and nothing else:
 *      - x4 quadrature decoding of the wheel encoders, in hardware timers
 *      - wheel angular velocity estimation
 *      - wheel torque -> motor current -> PWM duty
 *      - safety interlocks that do NOT depend on the Pi being alive
 *      - binary telemetry with its own microsecond timestamps
 *  There is deliberately no trajectory tracking here: the paper's controller
 *  needs the pose, which only the Pi has, and runs there at 100 Hz.
 *
 *  LEDs   LD1 green  1 Hz heartbeat, firmware alive
 *         LD2 blue   on while commands are arriving
 *         LD3 red    a fault is latched (fast blink at boot = init failed)
 *
 * ===========================================================================
 *  PROGRAMMING THE BOARD
 * ===========================================================================
 *  Option A - STM32CubeIDE (easiest, no toolchain setup)
 *    1. File > New > STM32 Project. Board selector -> NUCLEO-F722ZE.
 *       Project name: acc2027. Language C. Targeted project type: STM32Cube.
 *    2. When it asks "Initialize all peripherals with their default Mode?"
 *       answer **NO**. This file configures every peripheral itself, and a
 *       CubeMX-generated MSP would fight it over pin settings.
 *    3. DELETE these generated files from the project:
 *           Core/Src/main.c
 *           Core/Src/stm32f7xx_it.c
 *           Core/Src/stm32f7xx_hal_msp.c      (if present)
 *           Core/Inc/main.h
 *       Everything they contained is in THIS file.
 *    4. Copy acc_firmware.c into Core/Src/.
 *    5. Open Core/Inc/stm32f7xx_hal_conf.h and make sure these are NOT
 *       commented out:
 *           HAL_MODULE_ENABLED   HAL_CORTEX_MODULE_ENABLED
 *           HAL_RCC_MODULE_ENABLED   HAL_GPIO_MODULE_ENABLED
 *           HAL_DMA_MODULE_ENABLED   HAL_TIM_MODULE_ENABLED
 *           HAL_ADC_MODULE_ENABLED   HAL_UART_MODULE_ENABLED
 *           HAL_PWR_MODULE_ENABLED   HAL_FLASH_MODULE_ENABLED
 *           HAL_IWDG_MODULE_ENABLED      <-- often commented out by default
 *       and that HSE_VALUE is 8000000 (the ST-LINK MCO feeds 8 MHz).
 *    6. Project > Properties > C/C++ Build > Settings > MCU Settings:
 *       Floating-point unit = FPv5-SP-D16, Floating-point ABI = Hardware.
 *    7. Build (Ctrl+B), then Run (the green arrow). LD1 blinks at 1 Hz.
 *
 *  Option B - command line
 *    Generate the skeleton once with STM32CubeMX (same answers as above), then:
 *        arm-none-eabi-gcc -mcpu=cortex-m7 -mthumb -mfpu=fpv5-sp-d16 \
 *          -mfloat-abi=hard -DUSE_HAL_DRIVER -DSTM32F722xx -DHSE_VALUE=8000000 \
 *          -ICore/Inc -IDrivers/CMSIS/Include \
 *          -IDrivers/CMSIS/Device/ST/STM32F7xx/Include \
 *          -IDrivers/STM32F7xx_HAL_Driver/Inc \
 *          -O2 -Wall -ffunction-sections -fdata-sections \
 *          Core/Src/acc_firmware.c Core/Src/system_stm32f7xx.c \
 *          Drivers/STM32F7xx_HAL_Driver/Src/stm32f7xx_hal*.c \
 *          Core/Startup/startup_stm32f722zetx.s \
 *          -TSTM32F722ZETX_FLASH.ld -specs=nano.specs -specs=nosys.specs \
 *          -Wl,--gc-sections -lm -o acc2027.elf
 *        arm-none-eabi-objcopy -O binary acc2027.elf acc2027.bin
 *
 *  Flashing, any of these:
 *        STM32_Programmer_CLI -c port=SWD -w acc2027.bin 0x08000000 -v -rst
 *        st-flash --reset write acc2027.bin 0x08000000
 *        cp acc2027.bin /media/$USER/NOD_F722ZE/     (drag-and-drop mass storage)
 *
 *  Verify:  on the Pi,  python3 acc_robot.py mcu -t 5
 *  You should see  hello: {'version': 3, 'n_motors': 2, ...}  and telemetry.
 *
 * ===========================================================================
 *  WIRING
 * ===========================================================================
 *  ---- 1. THE ENCODER IS OPEN COLLECTOR. Read this before anything else. ----
 *  Taiss 600 P/R optical incremental, DC 5-24 V, NPN OPEN COLLECTOR A/B,
 *  6 mm shaft.  RED = V+,  BLACK = 0 V,  WHITE = A,  GREEN = B.
 *
 *  An open-collector output is the collector of a transistor whose emitter is
 *  at 0 V. It can pull the line LOW; when it is off the line FLOATS. It cannot
 *  drive high. So:
 *    (a) a PULL-UP RESISTOR IS MANDATORY. Without one the timer input sees an
 *        undriven wire, picks up motor noise and counts garbage - which shows
 *        up as random encoder jumps, not as an obvious failure.
 *    (b) PULL UP TO 3.3 V, NOT 5 V. Because the output only sinks, the HIGH
 *        level is set entirely by where you pull it. Pull to 3V3 and the
 *        signal swings 0-3.3 V: directly STM32-compatible, NO LEVEL SHIFTER.
 *  The datasheet warning "the AB outputs must not be connected directly to
 *  VCC or the output transistor will burn" is the same fact.
 *
 *        Encoder                                   Nucleo-F722ZE
 *        -------                                   -------------
 *        RED   V+  ---------------------------->   +5V / +12V (robot bus)
 *        BLACK 0V  ---------------------------->   GND (common with the Nucleo)
 *
 *                         3V3 (CN8 pin 7)
 *                           |
 *                          [ ] 2.2 kohm
 *                           |
 *        WHITE A  ----------+------------------>   TIMx_CH1   (e.g. PE9)
 *                           |
 *                         [ ] 100 pF   (optional, see below)
 *                           |
 *                          GND
 *                   ... and the same again for GREEN B -> TIMx_CH2
 *
 *  Pull-up value. The LOW->HIGH edge is an RC rise into the cable capacitance
 *  (~100 pF/m):   10k -> 2.2 us,  4.7k -> 1.0 us,  2.2k -> 0.5 us,  1k -> 0.2 us.
 *  Your worst-case edge rate: 600 PPR x4 = 2400 counts/rev on the MOTOR shaft,
 *  times G = 20 -> 48000 counts per wheel revolution. At 1 m/s with r = 0.1 m
 *  that is 76 kcount/s, an edge every 13 us. 2.2 kohm gives ~25x margin, which
 *  is what you want on a machine that also carries a 25 A PWM current loop.
 *  USE 2.2 kohm. The internal STM32 pull-up (~40 kohm) is enabled in software
 *  as a safety net but is far too weak on its own.
 *
 *  Powering the encoder: from the robot's 12/24 V bus through its own fused
 *  feed is best. The Nucleo's 5V pin works only if the board is powered from
 *  E5V/VIN, not from USB - four encoders at ~50 mA each is 200 mA, beyond the
 *  ST-LINK's USB budget. Whatever you choose, the encoder ground, the Nucleo
 *  ground, the driver ground and the battery negative must meet at ONE point.
 *  A ground loop through the motor return is the classic cause of "the encoder
 *  counts fine until the motors run".
 *
 *  If you still see miscounts, in order of effectiveness:
 *    1. twisted pair per channel (A with GND, B with GND), shield to GND at
 *       the Nucleo end only;
 *    2. raise CFG_ENC_FILTER (0-15) below - the timer's own glitch filter;
 *    3. add the 100 pF to GND shown above;
 *    4. route the encoder cable away from the motor leads, cross at 90 deg.
 *  FAULT_ENC_FAULT in the telemetry means a per-tick count delta that is
 *  physically impossible: almost always a broken or noisy A/B line.
 *
 *  ---- 2. Encoder pins ----
 *   ENC0  right rear (driven)      TIM1  A=PE9  (D6)   B=PE11 (D5)
 *   ENC1  left  rear (driven)      TIM8  A=PC6  (D16)  B=PC7  (D21)
 *   ENC2  right front (optional)   TIM3  A=PB4  (D25)  B=PB5  (D22)
 *   ENC3  left  front (optional)   TIM2  A=PA15 (D20)  B=PB3  (D23)
 *   PB3 is also SWO. Plain SWD debugging still works; you only lose SWO trace,
 *   and only when CFG_NUM_ENCODERS == 4.
 *
 *  ---- 3. Motor driver (default: PWM magnitude + direction pin) ----
 *   PWM right      PD12   TIM4_CH1, 20 kHz
 *   PWM left       PD13   TIM4_CH2
 *   PWM front R/L  PD14 (D10) / PD15 (D9)          optional
 *   DIR right      PF12 (D8)      high = forward
 *   DIR left       PF13 (D7)
 *   DIR front R/L  PF14 (D4) / PF15 (D2)
 *   Driver enable  PE13 (D3)      high = bridges live; LOW at reset
 *   Brake          PE14
 *   Suits Cytron MDDS/MD, Pololu G2, and most industrial bridges. For
 *   BTS7960/IBT-2 style set CFG_DRIVER_TYPE = DRV_PWM_PWM: motor 0 then uses
 *   PD12/PD13 as IN1/IN2 and motor 1 uses PD14/PD15 (two motors maximum).
 *   The driver's LOGIC ground goes to the Nucleo; its POWER ground goes
 *   straight to the battery, not through the Nucleo.
 *
 *  ---- 4. Analogue (ADC1 scans all seven into a circular DMA buffer) ----
 *   rank 1  PA3  (A0)  motor 0 current
 *   rank 2  PC0  (A1)  motor 1 current
 *   rank 3  PC3  (A2)  motor 2 current
 *   rank 4  PC2        motor 3 current
 *   rank 5  PB1        bus voltage divider
 *   rank 6  PA6  (D12) caster pivot pot 1   (optional, ground truth only)
 *   rank 7  PA4  (D24) caster pivot pot 2   (optional)
 *
 *   Bus-voltage divider - the pin tolerates at most 3.3 V.  AS FITTED on UGV1:
 *       V_bus ---[ 47k ]---+---[ 10k ]--- GND
 *                          +---[ 100nF ]--- GND
 *                          +-------------> PB1
 *   Ratio 10/(47+10) = 0.1754, so a 12.0 V bus reads 2.105 V at the pin and
 *   the pin only reaches 3.3 V at 18.8 V of bus - clear of a 14.4 V charge
 *   cycle.  The 47k is the one that goes to the BATTERY and the 10k to GND;
 *   swapping them puts 9.9 V on the pin.  CFG_VBUS_DIV_R1/R2 below must say
 *   what is actually on the board.
 *
 *   Current sensing: AS FITTED, an ACS712-30A hall module, V_OFFSET = 2.5,
 *   V_PER_A = 0.066.  (The -20A part is 0.100; a shunt + INA240 is
 *   V_OFFSET = 0, V_PER_A = Rshunt*gain.)  Read the CFG_ISENSE_DIV block
 *   below before wiring a 30 A part straight to the pin: it swings to 4.48 V
 *   and the analog pin is not 5 V tolerant.
 *   Optional for CFG_INNER_MODE = INNER_TORQUE_FF, but E0 NEEDS it: the bore
 *   torque identification reads motor current as the torque proxy.
 *
 *   Caster pivot pots are read for LOGGING ONLY. The controller is sensorless
 *   by design and never uses them; they exist so the E2 figure can show the
 *   observer tracking the real caster angle through a flip.
 *
 *  ---- 5. Emergency stop: EXTERNAL, not wired to the STM32 ----
 *   This robot uses a separate whole-system E-stop, so the firmware reads no
 *   E-stop input: CFG_USE_HW_ESTOP is 0, and PG2 and PC13 are free pins.
 *
 *   One thing to get right. If your E-stop opens a contactor in the MOTOR
 *   supply while the Nucleo and the Pi stay powered, the firmware keeps
 *   running and keeps commanding a duty cycle into a dead bridge. Closing the
 *   contactor again would reconnect the motors to whatever was last
 *   commanded, and the robot lurches.
 *
 *   Take the V_bus divider from DOWNSTREAM of the E-stop contactor:
 *
 *      battery + --[ E-STOP contactor ]--+------------> motor drivers
 *                                        |
 *                                        +--[47k]--+--[10k]-- GND
 *                                                  |
 *                                                  +--------> PB1
 *
 *   Opening the E-stop then collapses the sensed bus, the firmware latches
 *   FAULT_UNDERVOLT, disables the bridges, and REFUSES TO ARM until the Pi
 *   sends CMD_ESTOP(0). Your external stop becomes a latched stop instead of a
 *   resume-on-release hazard, and it costs nothing.
 *
 *   If your E-stop instead kills everything including the Pi and the Nucleo,
 *   that is safe too: the STM32 comes up with the bridges disabled and in
 *   MODE_IDLE, and the Pi has to arm it again deliberately.
 *
 *   What still protects you inside the firmware, with no help from the Pi and
 *   none from your E-stop: the IWDG, the command watchdog, and the current,
 *   bus-voltage, overspeed and encoder-plausibility limits. CMD_ESTOP from the
 *   Pi is a SOFTWARE stop (fault bit FAULT_SW_STOP); it is also the only way
 *   to clear latched faults, which is deliberate - somebody should look at the
 *   robot first.
 *
 *  ---- 6. Link to the Pi ----
 *   TWO transports, chosen by CFG_LINK_UART in the CONFIGURATION block. The
 *   Pi picks the matching port from MCU_LINK in acc_robot.py. Set both ends
 *   to the same thing; if you do not, the board comes up talking to a header
 *   nobody is listening to and the Pi reports "the STM32 sent NOTHING", which
 *   reads like a dead board. To make that failure name itself, the firmware
 *   prints its link in the boot banner and `linkcheck` reports the mismatch.
 *
 *   (a) LINK_USART6_HDR - GPIO UART, THE DEFAULT.  USART6 on the Arduino
 *       header, straight into the Pi's 40-pin header. Three wires:
 *
 *         Nucleo-F722ZE                            Raspberry Pi (40-pin)
 *         silkscreen  MCU pin  function            pin  name   function
 *         --------------------------------------   -------------------------
 *         D1          PG14     USART6_TX    ---->  29   GPIO5  uart2 RXD
 *         D0          PG9      USART6_RX    <----   7   GPIO4  uart2 TXD
 *         GND         -        ground       <--->   6   GND
 *
 *       NOTE THE PI PINS. This is uart2, NOT the GPIO14/GPIO15 UART on pins
 *       8/10 that most Raspberry Pi documentation means by "the serial port".
 *       On this robot GPIO14/15 is uart0 and the WT901C IMU has it, and the
 *       Pi's UARTs cannot be shared - two readers on one tty split the byte
 *       stream, so the IMU and the Nucleo would BOTH look like they were
 *       producing garbage rather than either looking broken. The header
 *       therefore carries two independent links:
 *
 *           uart0  pins 8 / 10   GPIO14 / GPIO15  ->  WT901C IMU
 *           uart2  pins 7 / 29   GPIO4  / GPIO5   ->  this board
 *
 *       Find D0/D1 by the SILKSCREEN, not by counting connector pins: they
 *       are printed on the board, next to each other, on the CN10 side (the
 *       Arduino digital header). ST's own tables put them at CN10 pin 16 and
 *       CN10 pin 14 respectively - useful as a cross-check, but the label is
 *       the thing to trust, because the numbering differs between Nucleo-144
 *       variants while the D-numbers do not. Any GND pin on the Nucleo works;
 *       the ones on CN8 in the power group are the easiest to reach.
 *       On the Pi, pin 7 is the 4th on the INNER row (the row with pin 1 =
 *       3.3 V) and pin 29 is the 15th on that same row; pin 6 is the 3rd on
 *       the OUTER row (the one with pin 2 = 5 V). Pin 7 and pin 29 are not
 *       adjacent - count carefully, or use pin 9 (GND, directly beside pin 7)
 *       for the ground instead of pin 6 so all three wires stay together.
 *
 *       CROSS TX and RX - that is the single commonest mistake here, and it
 *       presents as total silence, not as garbage. The ground wire is not
 *       optional: without a common return the two UARTs have no shared
 *       reference and you get intermittent framing errors that look like a
 *       baud mismatch. Both ends are 3.3 V CMOS, so no level shifter; do NOT
 *       put the Pi's 5 V pin anywhere near this. Keep the wires short
 *       (< 20 cm) - at 921600 baud on unshielded jumpers, length is what
 *       eventually costs you CRC errors.
 *
 *       Pi 5 (this robot): uart2 is an RP1 PL011 and is OFF by default. Turn
 *       it on and reboot:
 *           echo 'dtoverlay=uart2-pi5' | sudo tee -a /boot/firmware/config.txt
 *       It then appears as /dev/ttyAMA2 (MCU_PORT resolves this from
 *       MCU_GPIO_PORTS; no edit needed). Take `console=serial0,115200` and
 *       any `console=ttyAMA*` OUT of /boot/firmware/cmdline.txt, or the
 *       kernel prints boot messages into a UART stream - serial0 is uart0,
 *       so leaving it in place corrupts the IMU's port rather than this one.
 *       Disable the login consoles on both:
 *           sudo systemctl disable --now serial-getty@ttyAMA0.service
 *           sudo systemctl disable --now serial-getty@ttyAMA2.service
 *       /dev/ttyAMA10 is the Pi 5's separate 3-pin debug connector and is
 *       neither of these.
 *
 *       Pi 4 / Pi 3: the extra UARTs are different hardware with different
 *       overlays, and the GPIO4/GPIO5 mapping above is RP1-specific - do not
 *       carry these pin numbers over to an older Pi without re-checking them.
 *       `linkcheck` warns when it is not running on a Pi 5.
 *
 *       No ST-LINK in the path, no USB stack, no ModemManager, and nothing
 *       that can re-enumerate mid-trial. You still need the USB cable for
 *       flashing and for power, or power the board from its own 5 V feed.
 *
 *   (b) LINK_USART3_VCP - USB micro-B on the ST-LINK, which is USART3 on
 *       PD8/PD9 internally. Appears on the Pi as a /dev/serial/by-id path
 *       containing STM32. One cable, zero wiring, and the right choice on the
 *       bench.
 *
 *       Two things about that path are worth knowing before you debug it. The
 *       ST-LINK/V2-1 is itself an STM32F103 bridging UART to USB through a
 *       small ring, so it, not the 921600-baud UART, sets the real rate
 *       ceiling - see the bandwidth note over the LINK section. And on the Pi
 *       it enumerates as CDC-ACM, which on Raspberry Pi OS Bookworm means
 *       ModemManager probes it with AT commands for several seconds each time
 *       it appears. Run
 *           python3 acc_robot.py linkcheck --write-udev
 *       once on the Pi and install the rule it writes; without it the first
 *       handshake after every replug is a coin flip, and it looks like a
 *       firmware fault rather than a host one.
 *
 *  ---- 7. Power ----
 *   Give the Pi its OWN regulator off the battery, never a rail shared with
 *   the motor drivers. A brown-out during a caster flip resets the Pi exactly
 *   during the measurement you care about.
 * =========================================================================== */

#include "stm32f7xx_hal.h"
#include <string.h>
#include <math.h>
#include <stdint.h>

/* ###########################################################################
 * #                                                                         #
 * #   CONFIGURATION - everything you may need to change is in this block    #
 * #   Values shared with the Pi (kt, R, gear, tau_max, CPR, ...) are        #
 * #   OVERWRITTEN at every startup by acc_robot.py, so its CONFIG block     #
 * #   wins. These only need to be right enough to bring the board up safely.#
 * #                                                                         #
 * ########################################################################### */

/* ---- topology ---- */
#define CFG_NUM_MOTORS        2       /* 2 = rear drive only, or 4           */
#define CFG_NUM_ENCODERS      2       /* 2 (rear) or 4 (+ passive front)     */

/* ---- motor driver ---- */
#define DRV_PWM_DIR           0       /* one PWM + one DIR pin per motor     */
#define DRV_PWM_PWM           1       /* IN1/IN2 style (BTS7960, IBT-2)      */
#define CFG_DRIVER_TYPE       DRV_PWM_DIR
#define CFG_PWM_HZ            20000u  /* above audio; check your driver      */
#define CFG_DUTY_MAX          0.95f   /* leave bootstrap-charge headroom     */
#define CFG_DUTY_SLEW_PER_S   8.0f    /* max d(duty)/dt, bounds di/dt        */
/* MEASURED 2026-09-08 with deadband_id.py: both motors break away at duty
 * 0.100 and both keep turning down to 0.100, forward and reverse, over three
 * passes each with no spread. Static and kinetic land in the same 0.01 bin,
 * so the "ratio 1.00" that tool printed is its resolution, not a claim that
 * the gearbox has no stiction - resolve it with --d-fine if you ever need
 * the difference. `acc_robot.py calib deadband` agreed on the right motor and
 * returned nan on the left: its motion gate is 0.5 rad/s at the wheel, and at
 * duty 0.100 that wheel only creeps.                                       */
#define CFG_DEADBAND_DUTY     0.100f  /* from `deadband_id.py sweep`         */
#define CFG_DEADBAND_BLEND    0.10f  /* duty window over which the deadband
                                      * compensation ramps in, rather than
                                      * stepping by 2*delta at every zero
                                      * crossing - which is exactly what E3
                                      * exists to measure.
                                      *
                                      * Set equal to CFG_DEADBAND_DUTY on
                                      * 2026-09-08, which makes the applied
                                      * duty continuous with slope 2 through
                                      * zero:  |u| <= 0.10 maps to 2u, and
                                      * above it to u + 0.10. At the old
                                      * 0.02 the small-signal slope was 6,
                                      * a near-step in all but name.
                                      *
                                      * THE COST, since it is not free: the
                                      * blend deliberately under-compensates
                                      * inside the window, so a command only
                                      * breaks the wheel loose once 2u > the
                                      * 0.10 deadband, i.e. at u > 0.05. That
                                      * residual deadband was 0.017 at the
                                      * old 0.02. E3 lives in exactly that
                                      * band, so if its reversals come out
                                      * sluggish rather than jerky, this
                                      * number is the first thing to halve. */
#define CFG_MOTOR_INVERT_0    0
#define CFG_MOTOR_INVERT_1    0
#define CFG_MOTOR_INVERT_2    0
#define CFG_MOTOR_INVERT_3    0

/* ---- inner loop ---- */
#define INNER_TORQUE_FF       0  /* duty = (R i + ke w)/vbus; no sensor needed */
#define INNER_CURRENT_PI      1  /* PI on measured current; removes R drift    */
#define INNER_VELOCITY_PI     2  /* BRING-UP ONLY: breaks the torque interface */
#define INNER_RAW_DUTY        3  /* pass CMD_DUTY straight through             */
#define CFG_INNER_MODE        INNER_TORQUE_FF

/* ---- drivetrain (initial values; the Pi overwrites them at startup) ---- */
/* IDENTIFIED on UGV1 2026-09-07 with motor_id.py, run 20260907_190616, and
 * kept in step with the CONFIG block of acc_robot.py.  The Pi pushes its own
 * copies at startup, so these only govern the window between boot and the
 * first PARAM write - but that window contains the pre-arm current-zero
 * capture, so keeping them right is not cosmetic.                          */
#define CFG_MOTOR_KT          0.03979f /* [N m / A]   at the motor shaft     */
#define CFG_MOTOR_KE          0.03979f /* [V s / rad] at the motor shaft     */
#define CFG_MOTOR_R           0.209f  /* [ohm], measured (per motor 0.2227 /
                                       * 0.1954). On a 12 V bus, TAU_MAX at
                                       * V_MAX needs R <= 0.22 ohm, so this
                                       * is just inside. The Pi overwrites
                                       * it at startup.                     */
#define CFG_GEAR_RATIO        13.0f   /* motor rev per wheel rev (13:1)      */
#define CFG_GEAR_ETA          0.85f
#define CFG_TAU_MAX_NM        11.0f   /* per wheel; = I_MAX*KT*GEAR*ETA when
                                       * the current limit binds:
                                       * 25*0.03979*13*0.85 = 11.0 N m. It
                                       * was 15.2 while k_t was assumed to
                                       * be the datasheet's 0.055. The Pi
                                       * overwrites this at startup.        */

/* ---- encoders ---- */
#define CFG_ENC_PPR           600u    /* Taiss: 600 pulses per revolution    */
#define CFG_ENC_QUAD          4u      /* TIM encoder mode counts x4          */
#define CFG_ENC_ON_MOTOR      1       /* 1 -> CPR multiplied by the gear     */
#define CFG_ENC_CPR           ((float)(CFG_ENC_PPR * CFG_ENC_QUAD) * \
                               (CFG_ENC_ON_MOTOR ? CFG_GEAR_RATIO : 1.0f))
#define CFG_ENC_INVERT_0      0
#define CFG_ENC_INVERT_1      0
#define CFG_ENC_INVERT_2      0
#define CFG_ENC_INVERT_3      0
#define CFG_ENC_FILTER        8u      /* timer input filter, 0..15           */
#define CFG_VEL_WINDOW        10u     /* counts summed over 10 ticks = 10 ms  */
#define CFG_VEL_TAU_S         0.010f  /* extra IIR smoothing                 */
#define CFG_ENC_STRIKES       5u      /* plausibility failures needed to latch */
#define CFG_ENC_STRIKE_LATCH  20u     /* each strike decays over this many ticks,
                                       * so 5 strikes inside ~100 ms latch but a
                                       * lone spike does not                  */
#define CFG_ENC_MAX_DELTA     2000    /* superseded at runtime; see enc_update.
                                       * Legitimate maximum is
                                       * 15 rad/s * 31200/(2pi) / 1000 = 75
                                       * counts/ms, so this is 27x margin and
                                       * still far below the 32767 wrap limit */

/* ---- rates ---- */
#define CFG_CONTROL_HZ        1000u   /* TIM6 ISR                            */
#define CFG_TELEM_HZ          200u    /* telemetry frames per second         */

/* ---- link ----
 * ONE line switches the transport. Nothing else in this file needs editing,
 * and acc_robot.py picks the matching port on its side from MCU_LINK.
 *
 *   LINK_USART3_VCP  USART3 -> on-board ST-LINK -> USB micro-B -> /dev/ttyACM*
 *                    One cable, no wiring, but an STM32F103 bridge with a
 *                    small ring sits in the path and it, not the UART, is what
 *                    drops bytes first. See the bandwidth note over LINK.
 *
 *   LINK_USART6_HDR  USART6 on PG14 (D1, TX) / PG9 (D0, RX), wired straight to
 *                    the Pi's GPIO4/GPIO5 - uart2, header pins 7 and 29, NOT
 *                    the GPIO14/15 pair, which the IMU has. Three jumper
 *                    wires, no bridge, no USB stack, no ModemManager. This is
 *                    the default.
 *
 * Both are 3.3 V CMOS at both ends, so they connect directly - no level
 * shifter. Section 6 of the header has the pin table and the Pi-side setup. */
#define LINK_USART3_VCP       0       /* ST-LINK virtual COM port over USB   */
#define LINK_USART6_HDR       1       /* PG14/PG9 = D1/D0, 3V3 UART          */
#define CFG_LINK_UART         LINK_USART6_HDR
/* No `u` suffix: this gets stringified into the boot banner, and 921600 is
 * assigned to a uint32_t field either way. */
#define CFG_LINK_BAUD         921600
#define CFG_STR_(x)           #x
#define CFG_STR(x)            CFG_STR_(x)

/* Printed in the boot banner so the Pi can tell which transport this build
 * actually drives. Getting this wrong is otherwise SILENT: the board comes up
 * happily talking to a header nobody is listening to, and the Pi reports
 * "the STM32 sent NOTHING", which reads like a dead board. acc_robot.py
 * parses this line and says so in as many words. */
#if (CFG_LINK_UART == LINK_USART3_VCP)
#  define CFG_LINK_NAME       "USART3 PD8/PD9 via ST-LINK VCP (USB)"
#else
#  define CFG_LINK_NAME       "USART6 PG14/PG9 = D1/D0 (GPIO header)"
#endif

/* ---- safety ---- */
#define CFG_WATCHDOG_MS       50u     /* no CMD for this long -> coast       */
#define CFG_I_MAX_A           25.0f   /* per motor; needs
                                       * I_MAX*KT*GEAR*ETA >= TAU_MAX        */
#define CFG_I_TRIP_MS         50u     /* how long I may exceed the trip level */
#define CFG_I_TRIP_MARGIN     1.25f   /* trip level = I_MAX * this. The clamp
                                       * and the trip must not be the same
                                       * number: in open-loop torque mode the
                                       * achieved current wanders around the
                                       * commanded one as R warms up.        */
#define CFG_VBUS_MIN_V        6.0f    /* Bench / low-bus setting, as requested.
                                       * NOTE this is far below AGM territory:
                                       * a 12 V AGM at 10.5 V resting is already
                                       * being damaged and 12.1 V is 50% charge,
                                       * so at 6 V this no longer protects the
                                       * battery. What it still does is catch a
                                       * bus that has collapsed toward zero,
                                       * which is what the external-E-stop
                                       * detection in WIRING section 5 relies
                                       * on. acc_robot.py keeps its own,
                                       * stricter preflight check at
                                       * 0.8 * V_BUS = 9.6 V.                */
#define CFG_VBUS_NOMINAL_V    12.0f   /* 12 V AGM automotive battery         */
#define CFG_WHEEL_OMEGA_MAX   20.0f   /* [rad/s] at the wheel. This is a runaway
                                       * detector, so it must sit clear of any
                                       * motion the Pi permits. On the MEASURED
                                       * track and wheel the Pi's own limits
                                       * combine to (V_MAX + B_HALF*W_MAX)/
                                       * R_WHEEL = 14.0 rad/s, so 15 would
                                       * leave only 7% margin; 20 rad/s is
                                       * 3.43 m/s, 1.42x that worst case.    */
#define CFG_USE_HW_ESTOP      0       /* 0 = the E-stop is external to this
                                       * board (see WIRING 5). 1 = read a
                                       * normally-closed loop on ESTOP_PIN and
                                       * the PC13 user button.               */
#define CFG_ESTOP_ACTIVE_LOW  1       /* only used when CFG_USE_HW_ESTOP     */
#define CFG_OVERRUN_STRIKES   20u     /* late ticks before FAULT_OVERRUN      */
#define CFG_USE_IWDG          1       /* independent watchdog, ~200 ms       */

/* ---- analogue front end ---- */
#define CFG_USE_CURRENT_SENSE 1
#define CFG_USE_VBUS_SENSE    1
#define CFG_USE_CASTER_POT    0       /* 2 pots on the caster pivot axes     */
#define CFG_ISENSE_V_OFFSET   2.5f    /* ACS712 quiescent = VCC/2 = 2.5 V.
                                       * Re-captured at every arm anyway.    */
#define CFG_ISENSE_V_PER_A    0.066f  /* ACS712-30A: 66 mV/A                 */
/* Attenuation between the sensor output and the ADC pin. 1.0 = wired direct.
 *
 * !! READ THIS. The ACS712-30A swings 0.52 to 4.48 V. The STM32 analog pin
 * !! takes 3.3 V and is NOT 5 V tolerant in analog mode.  Wired direct:
 * !!    below +12.1 A   fine
 * !!    +12.1 .. +16.7 A   the reading saturates at full scale, no damage
 * !!    above ~+16.7 A  the pin's protection diode conducts into VDDA. The
 * !!                    ACS712 output stage is low impedance, so the injected
 * !!                    current far exceeds the +/-5 mA the datasheet allows.
 * !! With 30 A sensors on a robot whose motors stall, that WILL happen.
 * !!
 * !! Cheapest fix, one resistor per channel: 10 kohm in SERIES between the
 * !! ACS712 output and the pin. Injected current becomes about 90 uA, safe.
 * !! The reading still saturates above +12.1 A but the MCU is protected.
 * !! (144-cycle sampling handles source impedance up to ~270 kohm, so 10 k
 * !! costs nothing in accuracy.)
 * !!
 * !! Proper fix, two resistors per channel: a divider, 10 kohm from the
 * !! ACS712 output to the pin and 20 kohm from the pin to GND. Then set
 * !! CFG_ISENSE_DIV to 0.6667f. The full +/-30 A range maps to 0.35-2.99 V,
 * !! 44 mV/A at the pin, 18 mA per ADC count.                              */
/* AS FITTED ON UGV1, 2026-09-07: 10 kohm in SERIES per channel, no resistor
 * to ground. That is the "cheapest fix" above, so 1.0f is the correct value
 * here - a series resistor divides nothing, it only limits the injected
 * current to ~90 uA and protects the pin.
 *
 * !! WHAT IT DOES NOT FIX: the reading still saturates at +12.1 A, because
 * !! 2.5 V + 12.1 A * 0.066 V/A = 3.30 V is where the pin runs out of range.
 * !! CFG_I_MAX_A is 25 A and the trip is 31 A, so on any hard acceleration
 * !! or stall the measured current PEGS at 12.1 A while the real current
 * !! keeps climbing. Consequences, in order of how much they matter:
 * !!   - E0 identifies bore friction from current as a torque proxy. Above
 * !!     12.1 A that proxy is a flat line, so E0 must stay under it.
 * !!   - INNER_CURRENT_PI would wind up against a reading that cannot rise.
 * !!     CFG_INNER_MODE is INNER_TORQUE_FF today, so this is latent.
 * !!   - the software overcurrent trip cannot fire: it never sees 31 A.
 * !! Fit 20 kohm from each pin to GND and set this to 0.6667f to get the
 * !! full +/-30 A back (44 mV/A at the pin, 18 mA per ADC count).         */
#define CFG_ISENSE_DIV        1.0f    /* 1.0 = direct or series-R only;
                                       * 0.6667f for the 10k/20k divider    */
#define CFG_ISENSE_AUTOZERO   1       /* Re-capture the current-sense zero at
                                       * every arm. Set to 0 to keep only the
                                       * boot-time capture. Note this is NOT
                                       * the cause of a motor that will not
                                       * turn: a bad offset shows as a large
                                       * CONSTANT current at rest, not as
                                       * zero.                              */
#define CFG_ISENSE_ZERO_TOL_A 2.5f   /* how far the pre-arm reading may sit from
                                      * the sensor's quiescent point before the
                                      * zero capture is refused. ACS712 offset
                                      * spread on a 5 V +/-5% supply is about
                                      * +/-1.9 A at 66 mV/A.                */
#define CFG_ISENSE_INVERT_0   0
#define CFG_ISENSE_INVERT_1   0
/* V_bus divider: R1 from the battery to the pin, R2 from the pin to GND.
 * 47k top / 10k bottom gives 0.1754, so 12.0 V reads 2.105 V and the pin
 * only reaches 3.3 V at 18.8 V input - safe through a 14.4 V charge cycle.
 * REVERSING THESE (10k top, 47k bottom) puts 9.9 V on the pin and destroys it.
 * CONFIRMED on UGV1 2026-09-07: 47k to the battery, 10k to GND, as below. */
#define CFG_VBUS_DIV_R1       47000.0f
#define CFG_VBUS_DIV_R2       10000.0f
#define CFG_ADC_VREF          3.30f
#define CFG_ADC_IIR_TAU_S     0.002f
#define CFG_POT_RAD_PER_V     2.0944f /* 3.3 V across a 270 deg pot          */
#define CFG_POT_V_AT_ZERO     1.65f

/* ---- inner-loop gains ---- */
#define CFG_CUR_KP            2.0f    /* V per A                             */
#define CFG_CUR_KI            800.0f  /* V per A per s                       */
#define CFG_VEL_KP            0.30f   /* duty per (rad/s) at the wheel        */
#define CFG_VEL_KI            2.0f

/* ---- pin map (see the WIRING section above) ---- */
#define DIR0_PORT  GPIOF
#define DIR0_PIN   GPIO_PIN_12
#define DIR1_PORT  GPIOF
#define DIR1_PIN   GPIO_PIN_13
#define DIR2_PORT  GPIOF
#define DIR2_PIN   GPIO_PIN_14
#define DIR3_PORT  GPIOF
#define DIR3_PIN   GPIO_PIN_15
#define DRV_EN_PORT    GPIOE
#define DRV_EN_PIN     GPIO_PIN_13
#define DRV_BRAKE_PORT GPIOE
#define DRV_BRAKE_PIN  GPIO_PIN_14
#define ESTOP_PORT GPIOG
#define ESTOP_PIN  GPIO_PIN_2
#define LED_HB_PORT   GPIOB
#define LED_HB_PIN    GPIO_PIN_0     /* LD1 green */
#define LED_LINK_PORT GPIOB
#define LED_LINK_PIN  GPIO_PIN_7     /* LD2 blue  */
#define LED_FLT_PORT  GPIOB
#define LED_FLT_PIN   GPIO_PIN_14    /* LD3 red   */

#define ADC_RANK_I0 0
#define ADC_RANK_I1 1
#define ADC_RANK_I2 2
#define ADC_RANK_I3 3
#define ADC_RANK_VBUS 4
#define ADC_RANK_POT0 5
#define ADC_RANK_POT1 6
#define ADC_N_CH      7
#define ADC_OVERSAMPLE 8

/* ###########################################################################
 * #                       END OF CONFIGURATION                              #
 * ########################################################################### */

#if (CFG_NUM_MOTORS != 2) && (CFG_NUM_MOTORS != 4)
#error "CFG_NUM_MOTORS must be 2 or 4"
#endif
#if (CFG_NUM_ENCODERS != 2) && (CFG_NUM_ENCODERS != 4)
#error "CFG_NUM_ENCODERS must be 2 or 4"
#endif
#if (CFG_DRIVER_TYPE == DRV_PWM_PWM) && (CFG_NUM_MOTORS > 2)
#error "DRV_PWM_PWM needs two TIM4 channels per motor: at most 2 motors"
#endif
#if (CFG_INNER_MODE == INNER_CURRENT_PI) && (!CFG_USE_CURRENT_SENSE)
#error "INNER_CURRENT_PI requires CFG_USE_CURRENT_SENSE"
#endif
#if (CFG_TELEM_HZ > CFG_CONTROL_HZ)
#error "CFG_TELEM_HZ cannot exceed CFG_CONTROL_HZ"
#endif

/* ===========================================================================
 *  WIRE PROTOCOL - byte-identical to the same section of acc_robot.py
 *  frame = COBS(msg_id:u8 | seq:u16 | len:u8 | payload | crc16:u16) + 0x00
 * =========================================================================== */
#define PROTOCOL_VERSION 5
#define PROTO_MAX_PAYLOAD 128
#define PROTO_NMOT 4

enum { CMD_HELLO = 0x01, CMD_TORQUE, CMD_DUTY, CMD_WHEELSPEED, CMD_ESTOP,
       CMD_RESET_ENC, CMD_PARAM_SET, CMD_PARAM_GET, CMD_PING, CMD_ARM,
       TLM_STATE = 0x81, TLM_PARAM, TLM_PONG, TLM_TEXT, TLM_HELLO };
enum { MODE_IDLE = 0, MODE_TORQUE, MODE_DUTY, MODE_WHEELSPEED, MODE_FAULT };
enum { FAULT_WATCHDOG = 1u << 0, FAULT_SW_STOP = 1u << 1,
       FAULT_OVERCURRENT = 1u << 2, FAULT_UNDERVOLT = 1u << 3,
       FAULT_OVERSPEED = 1u << 4, FAULT_ENC_FAULT = 1u << 5,
       FAULT_LINK_CRC = 1u << 6, FAULT_PROTO_VER = 1u << 7,
       FAULT_OVERRUN = 1u << 8 };
enum { FLAG_ARMED = 1u << 0, FLAG_SATURATED = 1u << 1,
       FLAG_CURRENT_LIM = 1u << 2, FLAG_ADC_CLIP = 1u << 3,
       FLAG_OVERRUN = 1u << 4 };
enum { PARAM_TELEM_HZ = 1, PARAM_WATCHDOG_MS, PARAM_TAU_MAX, PARAM_I_MAX,
       PARAM_VBUS_MIN, PARAM_KT, PARAM_KE, PARAM_R_OHM, PARAM_GEAR, PARAM_ETA,
       PARAM_DUTY_MAX, PARAM_DUTY_SLEW, PARAM_INNER_MODE, PARAM_CUR_KP,
       PARAM_CUR_KI, PARAM_VEL_KP, PARAM_VEL_KI, PARAM_VEL_TAU, PARAM_ENC_CPR,
       PARAM_DEADBAND,
       /* v4. The encoder and motor direction signs live HERE and nowhere else.
        * They used to exist independently on both sides (ENC_SIGN / INVERT_TAU
        * on the Pi, CFG_ENC_INVERT / CFG_MOTOR_INVERT here) and only the
        * firmware's copy feeds the back-EMF feedforward - so acting on the
        * Pi-side advice printed by `calib deadband` fixed the Pi's view of the
        * world and left the feedforward inverted. That is a k_e*omega term of
        * the wrong sign, which saturates the current clamp above roughly
        * 0.5 rad/s. One owner now. */
       PARAM_ENC_SIGN0, PARAM_ENC_SIGN1, PARAM_ENC_SIGN2, PARAM_ENC_SIGN3,
       PARAM_MOT_SIGN0, PARAM_MOT_SIGN1, PARAM_MOT_SIGN2, PARAM_MOT_SIGN3,
       /* v4. Separate from I_MAX, which is the command clamp. In open-loop
        * torque mode the achieved current is (d*vbus - ke*w)/R and R drifts
        * ~16% over a 40 K rise, so the achieved value wanders around the
        * commanded one; tripping at the same number faults during perfectly
        * nominal operation. */
       PARAM_I_TRIP,
       /* read-only diagnostics: the captured current-sense zero in volts at
        * the ADC pin, and a bitmask of channels whose capture was refused */
       PARAM_ISENSE_OFF0, PARAM_ISENSE_OFF1,
       PARAM_ISENSE_OFF2, PARAM_ISENSE_OFF3,
       PARAM_ISENSE_ZERO_BAD,
       /* read-only hardware read-backs. duty_reported in telemetry is only a
        * software variable; these come from the timer registers and from the
        * GPIO INPUT registers, so they read the actual pin state - including
        * a pin being held down by whatever is connected to it. */
       PARAM_PWM_ARR, PARAM_PWM_CCR0, PARAM_PWM_CCR1,
       PARAM_PWM_CCR2, PARAM_PWM_CCR3,
       PARAM_DIR_PIN0, PARAM_DIR_PIN1, PARAM_DIR_PIN2, PARAM_DIR_PIN3,
       PARAM_DRV_EN_PIN, PARAM_MOT_ENABLED };

#pragma pack(push, 1)
typedef struct { uint16_t version, n_motors; uint32_t mcu_us; } msg_hello_t;
typedef struct { uint32_t t_pi_us; float v[PROTO_NMOT]; }       msg_vec4_t;
typedef struct { uint16_t id; float value; }                    msg_param_t;
typedef struct { uint32_t t_pi_us, mcu_us; }                    msg_pong_t;
typedef struct {
  uint32_t t_mcu_us, t_pi_us_echo;
  uint16_t flags, faults;
  int32_t  enc[PROTO_NMOT];       /* accumulated quadrature counts     */
  float    omega_w[PROTO_NMOT];   /* wheel angular velocity   [rad/s]  */
  float    duty[PROTO_NMOT];      /* applied duty, signed              */
  float    i_meas[PROTO_NMOT];    /* motor current                [A]  */
  float    v_bus;
  float    caster_pot[2];         /* [rad], ground truth only          */
  uint8_t  mode, n_motors;
  uint16_t isr_load_permille;
  uint16_t link_errors;           /* MCU-side CRC/COBS/UART rejects     */
  uint16_t telem_dropped;         /* TLM_STATE frames skipped for
                                   * freshness - was the padding word.
                                   * The Pi subtracts this from what it
                                   * expected, so a shortfall it does NOT
                                   * explain is the ST-LINK bridge or the
                                   * Pi losing frames, not the MCU.     */
} msg_state_t;                    /* 96 bytes                          */
#pragma pack(pop)

_Static_assert(sizeof(msg_state_t) == 96, "msg_state_t must be 96 bytes");
_Static_assert(sizeof(msg_vec4_t) == 20, "msg_vec4_t must be 20 bytes");

/* CRC-16/CCITT-FALSE, bitwise: 6 bytes of RAM instead of a 512-byte table,
 * and at 216 MHz a 92-byte frame costs ~3 us, 0.3% of the tick. */
static uint16_t crc16(const uint8_t *d, size_t n, uint16_t crc)
{
  for (size_t i = 0; i < n; i++) {
    crc ^= (uint16_t)d[i] << 8;
    for (int b = 0; b < 8; b++)
      crc = (crc & 0x8000u) ? (uint16_t)((crc << 1) ^ 0x1021u)
                            : (uint16_t)(crc << 1);
  }
  return crc;
}

static size_t cobs_encode(const uint8_t *src, size_t len, uint8_t *dst)
{
  size_t rd = 0, wr = 1, code_i = 0;
  uint8_t code = 1;
  while (rd < len) {
    if (src[rd] == 0) { dst[code_i] = code; code_i = wr++; code = 1; }
    else {
      dst[wr++] = src[rd];
      if (++code == 0xFF) { dst[code_i] = code; code_i = wr++; code = 1; }
    }
    rd++;
  }
  dst[code_i] = code;
  return wr;
}

static size_t cobs_decode(const uint8_t *src, size_t len, uint8_t *dst, size_t cap)
{
  size_t rd = 0, wr = 0;
  while (rd < len) {
    uint8_t code = src[rd];
    if (code == 0) return 0;                    /* a 0 inside a block */
    rd++;
    if (rd + (size_t)code - 1u > len) return 0;
    for (uint8_t i = 1; i < code; i++) {
      if (wr >= cap) return 0;
      dst[wr++] = src[rd++];
    }
    if (code != 0xFF && rd < len) {
      if (wr >= cap) return 0;
      dst[wr++] = 0;
    }
  }
  return wr;
}

/* ===========================================================================
 *  GLOBALS
 * =========================================================================== */
static TIM_HandleTypeDef  htim_enc[4], htim_pwm, htim_us, htim_ctl;
static ADC_HandleTypeDef  hadc1;
static DMA_HandleTypeDef  hdma_adc, hdma_rx, hdma_tx;
static UART_HandleTypeDef huart;
#if CFG_USE_IWDG
static IWDG_HandleTypeDef hiwdg;
#endif

/* runtime parameters, overwritten by the Pi at startup */
static struct {
  float kt, ke, R, gear, eta, tau_max, i_max, vbus_min;
  float duty_max, duty_slew, deadband, cpr;
  float cur_kp, cur_ki, vel_kp, vel_ki;
  float i_trip;
  int8_t enc_sign[4], mot_sign[4];
  uint8_t inner_mode;
  uint32_t watchdog_us, telem_div;
} P = {
  CFG_MOTOR_KT, CFG_MOTOR_KE, CFG_MOTOR_R, CFG_GEAR_RATIO, CFG_GEAR_ETA,
  CFG_TAU_MAX_NM, CFG_I_MAX_A, CFG_VBUS_MIN_V,
  CFG_DUTY_MAX, CFG_DUTY_SLEW_PER_S, CFG_DEADBAND_DUTY, CFG_ENC_CPR,
  CFG_CUR_KP, CFG_CUR_KI, CFG_VEL_KP, CFG_VEL_KI,
  CFG_I_MAX_A * CFG_I_TRIP_MARGIN,
  { CFG_ENC_INVERT_0 ? -1 : 1, CFG_ENC_INVERT_1 ? -1 : 1,
    CFG_ENC_INVERT_2 ? -1 : 1, CFG_ENC_INVERT_3 ? -1 : 1 },
  { CFG_MOTOR_INVERT_0 ? -1 : 1, CFG_MOTOR_INVERT_1 ? -1 : 1,
    CFG_MOTOR_INVERT_2 ? -1 : 1, CFG_MOTOR_INVERT_3 ? -1 : 1 },
  CFG_INNER_MODE, CFG_WATCHDOG_MS * 1000u, CFG_CONTROL_HZ / CFG_TELEM_HZ
};

static struct {
  int64_t  count;
  int32_t  delta, window[CFG_VEL_WINDOW], wsum;
  float    omega_wheel, omega_raw;
  uint16_t last_cnt;
  uint16_t strikes;                     /* debounce for the plausibility check */
  uint8_t  widx, fault;
} ENC[4];

static volatile uint16_t adc_dma[ADC_N_CH * ADC_OVERSAMPLE];
static float adc_v[ADC_N_CH], adc_i[4], adc_pot[2];
static float adc_i_off[4] = { CFG_ISENSE_V_OFFSET, CFG_ISENSE_V_OFFSET,
                              CFG_ISENSE_V_OFFSET, CFG_ISENSE_V_OFFSET };
static float adc_vbus = CFG_VBUS_NOMINAL_V;
static uint8_t adc_clip;
static uint8_t adc_zero_rejected;  /* bitmask of refused offset captures */

static float mot_duty[PROTO_NMOT], mot_cur_i[PROTO_NMOT], mot_vel_i[PROTO_NMOT];
static int   mot_enabled;

static volatile struct {
  uint8_t mode, armed;
  uint16_t flags, faults, isr_permille;
  float demand[PROTO_NMOT];
  uint32_t t_pi_us, last_cmd_us;
} CTL;

static volatile uint16_t sfy_latched;
static volatile uint16_t sfy_pending;   /* raised outside sfy_check, e.g. the
                                         * ISR overrun; consumed on the next
                                         * pass so it latches like the rest   */
static volatile int      sfy_sw_estop;
static uint32_t          sfy_over_i_ms[4];

#define RX_RING 1024u
#define TX_RING 4096u
static uint8_t  rx_buf[RX_RING];
static uint16_t rx_read;
static uint8_t  tx_buf[TX_RING];
static volatile uint16_t tx_head, tx_tail;
static volatile uint8_t  tx_busy;
static uint16_t tx_dma_len;
static uint8_t  dec_buf[PROTO_MAX_PAYLOAD + 16];
static uint16_t dec_len;
static uint16_t seq_tx;
static volatile uint32_t rx_count;
static volatile uint16_t link_errors;   /* CRC/COBS rejects + UART errors,
                                         * reported so the Pi can see the
                                         * MCU side of the link too      */
static volatile uint16_t telem_dropped; /* frames skipped by the high-water
                                         * mark below                    */
/* Above this many bytes queued, stop producing telemetry. 512 bytes is about
 * five TLM_STATE frames, so the Pi's newest state is never more than ~25 ms
 * behind at 200 Hz - well clear of its 0.2 s staleness abort - while still
 * leaving room for a burst of TLM_PARAM during push_params. */
#define TX_HIGH_WATER (TX_RING / 8u)

static const int8_t I_INV[4] = { CFG_ISENSE_INVERT_0 ? -1 : 1,
                                 CFG_ISENSE_INVERT_1 ? -1 : 1, 1, 1 };
static const uint32_t TIMCH[4] = { TIM_CHANNEL_1, TIM_CHANNEL_2,
                                   TIM_CHANNEL_3, TIM_CHANNEL_4 };
#if (CFG_DRIVER_TYPE == DRV_PWM_DIR)
static GPIO_TypeDef *const DIR_PORT[4] = { DIR0_PORT, DIR1_PORT, DIR2_PORT, DIR3_PORT };
static const uint16_t      DIR_PIN[4]  = { DIR0_PIN,  DIR1_PIN,  DIR2_PIN,  DIR3_PIN };
#endif

static void link_send(uint8_t msg_id, const void *payload, uint8_t len);
static void link_text(const char *s);

static inline float clampf(float v, float lo, float hi)
{
  return v < lo ? lo : (v > hi ? hi : v);
}

/* Written this way round so a NaN fails both comparisons and is rejected. */
#define ACCEPT(v, lo, hi)  ((v) >= (lo) && (v) <= (hi))

static inline uint32_t micros(void) { return htim_us.Instance->CNT; }

static void die(const char *where)
{
  (void)where;
  __disable_irq();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  GPIO_InitTypeDef g = {0};
  g.Pin = LED_FLT_PIN; g.Mode = GPIO_MODE_OUTPUT_PP; g.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LED_FLT_PORT, &g);
  for (;;) {                                  /* fast red blink = init failed */
    HAL_GPIO_TogglePin(LED_FLT_PORT, LED_FLT_PIN);
    for (volatile uint32_t i = 0; i < 2000000; i++) { __NOP(); }
#if CFG_USE_IWDG
    /* Any die() reached after sfy_init() would otherwise be a 200 ms reset
     * loop rather than the documented steady fast blink, which looks like a
     * boot failure of a completely different kind. */
    if (hiwdg.Instance) HAL_IWDG_Refresh(&hiwdg);
#endif
  }
}

/* ===========================================================================
 *  BOARD SUPPORT
 *  HSE 8 MHz (ST-LINK MCO, bypass) -> PLL /4 x216 /2 -> 216 MHz
 *    AHB 216   APB1 54 (TIMs 108)   APB2 108 (TIMs 216)   flash 7 wait states
 *
 *  D-Cache is deliberately LEFT OFF. On a Cortex-M7 every DMA buffer would
 *  otherwise need explicit clean/invalidate around each transfer, which is the
 *  commonest source of silent corruption in ADC + UART DMA designs. With
 *  I-Cache on, the 1 kHz loop uses a few percent of the budget, so there is
 *  nothing to buy. To enable it later, move the DMA buffers into DTCM
 *  (0x20000000, never cached) via the linker script.
 * =========================================================================== */
static void clock_config(void)
{
  RCC_OscInitTypeDef osc = {0};
  RCC_ClkInitTypeDef clk = {0};
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);
  osc.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  osc.HSEState       = RCC_HSE_BYPASS;      /* 8 MHz from the ST-LINK MCO */
  osc.PLL.PLLState   = RCC_PLL_ON;
  osc.PLL.PLLSource  = RCC_PLLSOURCE_HSE;
  osc.PLL.PLLM = 4; osc.PLL.PLLN = 216;
  osc.PLL.PLLP = RCC_PLLP_DIV2; osc.PLL.PLLQ = 9;
  if (HAL_RCC_OscConfig(&osc) != HAL_OK) die("osc");
  if (HAL_PWREx_EnableOverDrive() != HAL_OK) die("overdrive");
  clk.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
                  RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
  clk.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
  clk.AHBCLKDivider  = RCC_SYSCLK_DIV1;
  clk.APB1CLKDivider = RCC_HCLK_DIV4;
  clk.APB2CLKDivider = RCC_HCLK_DIV2;
  if (HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_7) != HAL_OK) die("clk");
}

static void gpio_init(void)
{
  __HAL_RCC_GPIOA_CLK_ENABLE(); __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE(); __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOE_CLK_ENABLE(); __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOG_CLK_ENABLE();
  GPIO_InitTypeDef g = {0};

  g.Mode = GPIO_MODE_OUTPUT_PP; g.Pull = GPIO_NOPULL; g.Speed = GPIO_SPEED_FREQ_LOW;
  g.Pin = LED_HB_PIN;   HAL_GPIO_Init(LED_HB_PORT, &g);
  g.Pin = LED_LINK_PIN; HAL_GPIO_Init(LED_LINK_PORT, &g);
  g.Pin = LED_FLT_PIN;  HAL_GPIO_Init(LED_FLT_PORT, &g);

  g.Speed = GPIO_SPEED_FREQ_HIGH;
#if (CFG_DRIVER_TYPE == DRV_PWM_DIR)
  for (int i = 0; i < CFG_NUM_MOTORS; i++) {
    g.Pin = DIR_PIN[i]; HAL_GPIO_Init(DIR_PORT[i], &g);
    HAL_GPIO_WritePin(DIR_PORT[i], DIR_PIN[i], GPIO_PIN_RESET);
  }
#endif
  g.Pin = DRV_EN_PIN;    HAL_GPIO_Init(DRV_EN_PORT, &g);
  g.Pin = DRV_BRAKE_PIN; HAL_GPIO_Init(DRV_BRAKE_PORT, &g);
  HAL_GPIO_WritePin(DRV_EN_PORT, DRV_EN_PIN, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(DRV_BRAKE_PORT, DRV_BRAKE_PIN, GPIO_PIN_RESET);

#if CFG_USE_HW_ESTOP
  /* NC loop to GND with a pull-up. Loop intact -> LOW -> running. Broken wire
   * or pressed button -> HIGH -> stop: fail-safe by construction. */
  g.Mode = GPIO_MODE_INPUT;
  g.Pull = CFG_ESTOP_ACTIVE_LOW ? GPIO_PULLUP : GPIO_PULLDOWN;
  g.Pin = ESTOP_PIN; HAL_GPIO_Init(ESTOP_PORT, &g);
  g.Pull = GPIO_NOPULL; g.Pin = GPIO_PIN_13; HAL_GPIO_Init(GPIOC, &g);  /* B1 */
#endif
}

static void enc_timers_init(void)
{
  struct { TIM_TypeDef *tim; uint8_t af; GPIO_TypeDef *pa; uint16_t pina;
           GPIO_TypeDef *pb; uint16_t pinb; } M[4] = {
    { TIM1, GPIO_AF1_TIM1, GPIOE, GPIO_PIN_9,  GPIOE, GPIO_PIN_11 },
    { TIM8, GPIO_AF3_TIM8, GPIOC, GPIO_PIN_6,  GPIOC, GPIO_PIN_7  },
    { TIM3, GPIO_AF2_TIM3, GPIOB, GPIO_PIN_4,  GPIOB, GPIO_PIN_5  },
    { TIM2, GPIO_AF1_TIM2, GPIOA, GPIO_PIN_15, GPIOB, GPIO_PIN_3  },
  };
  __HAL_RCC_TIM1_CLK_ENABLE(); __HAL_RCC_TIM8_CLK_ENABLE();
  __HAL_RCC_TIM3_CLK_ENABLE(); __HAL_RCC_TIM2_CLK_ENABLE();
  for (int i = 0; i < CFG_NUM_ENCODERS; i++) {
    GPIO_InitTypeDef g = {0};
    g.Mode = GPIO_MODE_AF_PP;
    /* External 2.2k to 3V3 is REQUIRED (open collector, see WIRING). The
     * internal ~40k pull-up is far too weak alone but keeps the line defined
     * if one is forgotten. */
    g.Pull = GPIO_PULLUP;
    g.Speed = GPIO_SPEED_FREQ_HIGH; g.Alternate = M[i].af;
    g.Pin = M[i].pina; HAL_GPIO_Init(M[i].pa, &g);
    g.Pin = M[i].pinb; HAL_GPIO_Init(M[i].pb, &g);

    TIM_Encoder_InitTypeDef e = {0};
    htim_enc[i].Instance = M[i].tim;
    htim_enc[i].Init.Prescaler = 0;
    htim_enc[i].Init.CounterMode = TIM_COUNTERMODE_UP;
    htim_enc[i].Init.Period = 0xFFFF;        /* 16-bit wrap, handled in SW */
    htim_enc[i].Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    htim_enc[i].Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
    e.EncoderMode = TIM_ENCODERMODE_TI12;    /* x4: both edges, both channels */
    e.IC1Polarity = TIM_ICPOLARITY_RISING; e.IC1Selection = TIM_ICSELECTION_DIRECTTI;
    e.IC1Prescaler = TIM_ICPSC_DIV1; e.IC1Filter = CFG_ENC_FILTER;
    e.IC2Polarity = TIM_ICPOLARITY_RISING; e.IC2Selection = TIM_ICSELECTION_DIRECTTI;
    e.IC2Prescaler = TIM_ICPSC_DIV1; e.IC2Filter = CFG_ENC_FILTER;
    if (HAL_TIM_Encoder_Init(&htim_enc[i], &e) != HAL_OK) die("enc");
    if (HAL_TIM_Encoder_Start(&htim_enc[i], TIM_CHANNEL_ALL) != HAL_OK) die("encstart");
    __HAL_TIM_SET_COUNTER(&htim_enc[i], 0);
  }
}

static void pwm_init(void)
{
  __HAL_RCC_TIM4_CLK_ENABLE();
  GPIO_InitTypeDef g = {0};
  g.Mode = GPIO_MODE_AF_PP; g.Pull = GPIO_NOPULL;
  g.Speed = GPIO_SPEED_FREQ_HIGH; g.Alternate = GPIO_AF2_TIM4;
  g.Pin = GPIO_PIN_12 | GPIO_PIN_13;
#if (CFG_NUM_MOTORS == 4) || (CFG_DRIVER_TYPE == DRV_PWM_PWM)
  g.Pin |= GPIO_PIN_14 | GPIO_PIN_15;
#endif
  HAL_GPIO_Init(GPIOD, &g);

  htim_pwm.Instance = TIM4;                  /* APB1 timers run at 108 MHz */
  htim_pwm.Init.Prescaler = 0;
  htim_pwm.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim_pwm.Init.Period = (108000000u / CFG_PWM_HZ) - 1u;   /* 5399 at 20 kHz */
  htim_pwm.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim_pwm.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_PWM_Init(&htim_pwm) != HAL_OK) die("pwm");
  TIM_OC_InitTypeDef oc = {0};
  oc.OCMode = TIM_OCMODE_PWM1; oc.Pulse = 0;
  oc.OCPolarity = TIM_OCPOLARITY_HIGH; oc.OCFastMode = TIM_OCFAST_DISABLE;
#if (CFG_DRIVER_TYPE == DRV_PWM_PWM)
  const int nch = 2 * CFG_NUM_MOTORS;
#else
  const int nch = CFG_NUM_MOTORS;
#endif
  for (int i = 0; i < nch; i++) {
    if (HAL_TIM_PWM_ConfigChannel(&htim_pwm, &oc, TIMCH[i]) != HAL_OK) die("pwmch");
    if (HAL_TIM_PWM_Start(&htim_pwm, TIMCH[i]) != HAL_OK) die("pwmstart");
    __HAL_TIM_SET_COMPARE(&htim_pwm, TIMCH[i], 0);
  }
}

static void timebase_init(void)
{
  /* TIM5: 32-bit, 1 MHz free running. Wraps every 4295 s; the Pi's clock-sync
   * fit handles the wrap. */
  __HAL_RCC_TIM5_CLK_ENABLE();
  htim_us.Instance = TIM5;
  htim_us.Init.Prescaler = (108000000u / 1000000u) - 1u;
  htim_us.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim_us.Init.Period = 0xFFFFFFFFu;
  htim_us.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  if (HAL_TIM_Base_Init(&htim_us) != HAL_OK) die("tim5");
  if (HAL_TIM_Base_Start(&htim_us) != HAL_OK) die("tim5start");
}

static void control_timer_init(void)
{
  __HAL_RCC_TIM6_CLK_ENABLE();
  htim_ctl.Instance = TIM6;
  htim_ctl.Init.Prescaler = (108000000u / 1000000u) - 1u;
  htim_ctl.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim_ctl.Init.Period = (1000000u / CFG_CONTROL_HZ) - 1u;
  htim_ctl.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&htim_ctl) != HAL_OK) die("tim6");
  /* Highest application priority: the control tick must never be delayed by
   * the UART or ADC ISRs. */
  HAL_NVIC_SetPriority(TIM6_DAC_IRQn, 1, 0);
  HAL_NVIC_EnableIRQ(TIM6_DAC_IRQn);
  if (HAL_TIM_Base_Start_IT(&htim_ctl) != HAL_OK) die("tim6start");
}

static void adc_init(void)
{
  __HAL_RCC_ADC1_CLK_ENABLE(); __HAL_RCC_DMA2_CLK_ENABLE();
  GPIO_InitTypeDef g = {0};
  g.Mode = GPIO_MODE_ANALOG; g.Pull = GPIO_NOPULL;
  g.Pin = GPIO_PIN_3 | GPIO_PIN_4 | GPIO_PIN_6; HAL_GPIO_Init(GPIOA, &g);
  g.Pin = GPIO_PIN_1;                           HAL_GPIO_Init(GPIOB, &g);
  g.Pin = GPIO_PIN_0 | GPIO_PIN_2 | GPIO_PIN_3; HAL_GPIO_Init(GPIOC, &g);

  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV8;   /* 13.5 MHz */
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.ScanConvMode = ENABLE;
  hadc1.Init.ContinuousConvMode = ENABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = ADC_N_CH;
  hadc1.Init.DMAContinuousRequests = ENABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  if (HAL_ADC_Init(&hadc1) != HAL_OK) die("adc");

  static const uint32_t CH[ADC_N_CH] = {           /* order = ADC_RANK_* */
    ADC_CHANNEL_3, ADC_CHANNEL_10, ADC_CHANNEL_13, ADC_CHANNEL_12,
    ADC_CHANNEL_9, ADC_CHANNEL_6,  ADC_CHANNEL_4 };
  for (int i = 0; i < ADC_N_CH; i++) {
    ADC_ChannelConfTypeDef c = {0};
    c.Channel = CH[i]; c.Rank = i + 1;
    c.SamplingTime = ADC_SAMPLETIME_144CYCLES;   /* ~10k source impedance */
    if (HAL_ADC_ConfigChannel(&hadc1, &c) != HAL_OK) die("adcch");
  }
  hdma_adc.Instance = DMA2_Stream0; hdma_adc.Init.Channel = DMA_CHANNEL_0;
  hdma_adc.Init.Direction = DMA_PERIPH_TO_MEMORY;
  hdma_adc.Init.PeriphInc = DMA_PINC_DISABLE;
  hdma_adc.Init.MemInc = DMA_MINC_ENABLE;
  hdma_adc.Init.PeriphDataAlignment = DMA_PDATAALIGN_HALFWORD;
  hdma_adc.Init.MemDataAlignment = DMA_MDATAALIGN_HALFWORD;
  hdma_adc.Init.Mode = DMA_CIRCULAR;
  hdma_adc.Init.Priority = DMA_PRIORITY_LOW;
  hdma_adc.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
  if (HAL_DMA_Init(&hdma_adc) != HAL_OK) die("adcdma");
  __HAL_LINKDMA(&hadc1, DMA_Handle, hdma_adc);
  if (HAL_ADC_Start_DMA(&hadc1, (uint32_t *)adc_dma,
                        ADC_N_CH * ADC_OVERSAMPLE) != HAL_OK) die("adcstart");
}

static void uart_init(void)
{
  IRQn_Type uart_irq, tx_irq;
#if (CFG_LINK_UART == LINK_USART3_VCP)
  __HAL_RCC_USART3_CLK_ENABLE(); __HAL_RCC_DMA1_CLK_ENABLE();
  GPIO_InitTypeDef g = {0};
  g.Pin = GPIO_PIN_8 | GPIO_PIN_9;              /* PD8 TX, PD9 RX -> ST-LINK */
  g.Mode = GPIO_MODE_AF_PP; g.Pull = GPIO_PULLUP;
  g.Speed = GPIO_SPEED_FREQ_VERY_HIGH; g.Alternate = GPIO_AF7_USART3;
  HAL_GPIO_Init(GPIOD, &g);
  huart.Instance = USART3;
  hdma_rx.Instance = DMA1_Stream1; hdma_rx.Init.Channel = DMA_CHANNEL_4;
  hdma_tx.Instance = DMA1_Stream3; hdma_tx.Init.Channel = DMA_CHANNEL_4;
  uart_irq = USART3_IRQn; tx_irq = DMA1_Stream3_IRQn;
#else
  __HAL_RCC_USART6_CLK_ENABLE(); __HAL_RCC_DMA2_CLK_ENABLE();
  GPIO_InitTypeDef g = {0};
  g.Pin = GPIO_PIN_14 | GPIO_PIN_9;             /* PG14 TX (D1), PG9 RX (D0) */
  g.Mode = GPIO_MODE_AF_PP; g.Pull = GPIO_PULLUP;
  g.Speed = GPIO_SPEED_FREQ_VERY_HIGH; g.Alternate = GPIO_AF8_USART6;
  HAL_GPIO_Init(GPIOG, &g);
  huart.Instance = USART6;
  hdma_rx.Instance = DMA2_Stream1; hdma_rx.Init.Channel = DMA_CHANNEL_5;
  hdma_tx.Instance = DMA2_Stream6; hdma_tx.Init.Channel = DMA_CHANNEL_5;
  uart_irq = USART6_IRQn; tx_irq = DMA2_Stream6_IRQn;
#endif
  huart.Init.BaudRate = CFG_LINK_BAUD;
  huart.Init.WordLength = UART_WORDLENGTH_8B;
  huart.Init.StopBits = UART_STOPBITS_1;
  huart.Init.Parity = UART_PARITY_NONE;
  huart.Init.Mode = UART_MODE_TX_RX;
  huart.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart.Init.OverSampling = UART_OVERSAMPLING_16;
  huart.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  /* Turn OFF overrun detection, and keep the DMA running if the receiver does
   * hit a framing or noise error.
   *
   * RX is a circular DMA that empties RDR every character time, so the
   * hardware overrun flag here does not mean "a byte was lost" - it means the
   * flag got set in a race the DMA had already won. With ORE left enabled that
   * non-event raises HAL_UART_ErrorCallback, which stopped the DMA and threw
   * away the whole TX ring: ~39 queued telemetry frames, a 100+ ms hole in the
   * stream, and st.age walking straight into the Pi's 0.2 s staleness abort.
   * The link's real integrity check is the CRC, which drops a damaged frame
   * and costs one frame instead of two hundred milliseconds. */
  huart.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_RXOVERRUNDISABLE_INIT
                                    | UART_ADVFEATURE_DMADISABLEONERROR_INIT;
  huart.AdvancedInit.OverrunDisable = UART_ADVFEATURE_OVERRUN_DISABLE;
  huart.AdvancedInit.DMADisableonRxError = UART_ADVFEATURE_DMA_ENABLEONRXERROR;
  if (HAL_UART_Init(&huart) != HAL_OK) die("uart");

  hdma_rx.Init.Direction = DMA_PERIPH_TO_MEMORY;
  hdma_rx.Init.PeriphInc = DMA_PINC_DISABLE; hdma_rx.Init.MemInc = DMA_MINC_ENABLE;
  hdma_rx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
  hdma_rx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
  hdma_rx.Init.Mode = DMA_CIRCULAR; hdma_rx.Init.Priority = DMA_PRIORITY_HIGH;
  hdma_rx.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
  if (HAL_DMA_Init(&hdma_rx) != HAL_OK) die("rxdma");
  __HAL_LINKDMA(&huart, hdmarx, hdma_rx);

  hdma_tx.Init.Direction = DMA_MEMORY_TO_PERIPH;
  hdma_tx.Init.PeriphInc = DMA_PINC_DISABLE; hdma_tx.Init.MemInc = DMA_MINC_ENABLE;
  hdma_tx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
  hdma_tx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
  hdma_tx.Init.Mode = DMA_NORMAL; hdma_tx.Init.Priority = DMA_PRIORITY_MEDIUM;
  hdma_tx.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
  if (HAL_DMA_Init(&hdma_tx) != HAL_OK) die("txdma");
  __HAL_LINKDMA(&huart, hdmatx, hdma_tx);

  /* Below the control tick: telemetry may never preempt the loop. */
  HAL_NVIC_SetPriority(uart_irq, 6, 0); HAL_NVIC_EnableIRQ(uart_irq);
  HAL_NVIC_SetPriority(tx_irq, 6, 1);   HAL_NVIC_EnableIRQ(tx_irq);
}

/* ===========================================================================
 *  ENCODERS
 *  x4 quadrature in hardware. The counters are 16 bit; taking the difference
 *  as a SIGNED 16-bit value makes the wrap transparent as long as fewer than
 *  32767 counts arrive per tick, i.e. 32 Mcount/s at 1 kHz - three orders of
 *  magnitude above any real wheel speed.
 *
 *  Velocity from a sliding window rather than one tick's difference: at low
 *  speed a single 1 ms window holds a handful of counts and the quantisation
 *  noise would swamp the signal. A 10 ms window divides that by ten for 5 ms
 *  of group delay, which the 100 Hz outer loop cannot see.
 * =========================================================================== */
static void enc_init(void)
{
  memset(ENC, 0, sizeof(ENC));
  for (int i = 0; i < CFG_NUM_ENCODERS; i++)
    ENC[i].last_cnt = (uint16_t)__HAL_TIM_GET_COUNTER(&htim_enc[i]);
}

/* ENC[].fault is sticky by design: one bad tick should not be forgotten on the
 * next. But that made it unclearable - CMD_ESTOP(0) wiped sfy_latched and the
 * very next sfy_check re-raised FAULT_ENC_FAULT from the still-set flag, so
 * the board could never be armed again without a reboot. Clearing the flags is
 * now part of clearing faults. */
static void enc_clear_faults(void)
{
  for (int i = 0; i < CFG_NUM_ENCODERS; i++) {
    ENC[i].fault = 0;
    ENC[i].strikes = 0;
  }
}

static void enc_reset(void)
{
  /* Called from CMD_RESET_ENC in main context while the 1 kHz ISR is reading
   * and writing the same structures. */
  uint32_t prim = __get_PRIMASK();
  __disable_irq();
  for (int i = 0; i < CFG_NUM_ENCODERS; i++) {
    __HAL_TIM_SET_COUNTER(&htim_enc[i], 0);
    memset(&ENC[i], 0, sizeof(ENC[i]));
  }
  if (!prim) __enable_irq();
}

static void enc_update(float dt)
{
  const float win_s = (float)CFG_VEL_WINDOW * dt;
  const float two_pi_over_cpr = 6.28318530718f / P.cpr;
  const float alpha = (CFG_VEL_TAU_S > 0.0f) ? dt / (CFG_VEL_TAU_S + dt) : 1.0f;
  for (int i = 0; i < CFG_NUM_ENCODERS; i++) {
    uint16_t now = (uint16_t)__HAL_TIM_GET_COUNTER(&htim_enc[i]);
    int32_t d = (int32_t)(int16_t)(now - ENC[i].last_cnt);   /* wrap-safe */
    ENC[i].last_cnt = now;
    /* Derived from the overspeed trip and the RUNTIME cpr, not a compile-time
     * constant. The old fixed 2000 counts/tick was 403 rad/s at the wheel
     * against a 20 rad/s overspeed trip, so everything between the two - which
     * is exactly where open-collector noise lands - passed the plausibility
     * check and reported as OVERSPEED instead of the wiring fault it was. */
    const int32_t max_d =
        (int32_t)(CFG_WHEEL_OMEGA_MAX * 3.0f * P.cpr * dt / 6.28318530718f) + 4;
    if (d > max_d || d < -max_d) {
      /* Debounced: one noise spike is not a broken wire. Strikes decay, so a
       * genuinely broken line accumulates and a lone glitch does not. */
      d = 0;
      const uint16_t latch_at = CFG_ENC_STRIKE_LATCH * CFG_ENC_STRIKES;
      ENC[i].strikes += CFG_ENC_STRIKE_LATCH;
      if (ENC[i].strikes > latch_at) ENC[i].strikes = latch_at;
      if (ENC[i].strikes >= latch_at) ENC[i].fault = 1;
    } else if (ENC[i].strikes) {
      ENC[i].strikes--;
    }
    d *= P.enc_sign[i];
    ENC[i].delta = d;
    ENC[i].count += d;
    ENC[i].wsum -= ENC[i].window[ENC[i].widx];
    ENC[i].window[ENC[i].widx] = d;
    ENC[i].wsum += d;
    ENC[i].widx = (uint8_t)((ENC[i].widx + 1u) % CFG_VEL_WINDOW);
    ENC[i].omega_raw = (float)ENC[i].wsum * two_pi_over_cpr / win_s;
    ENC[i].omega_wheel += alpha * (ENC[i].omega_raw - ENC[i].omega_wheel);
  }
}

/* ===========================================================================
 *  ANALOGUE FRONT END
 *  ADC1 free-runs a 7-channel scan into a circular DMA buffer of
 *  ADC_OVERSAMPLE sweeps. Averaging them once per tick oversamples away the
 *  PWM switching noise (the scan is asynchronous to the 20 kHz carrier and the
 *  8-sweep average spans many carrier periods) without needing a timer-
 *  triggered ADC.
 * =========================================================================== */
static void adc_update(float dt)
{
  const float alpha = (CFG_ADC_IIR_TAU_S > 0.0f)
                    ? dt / (CFG_ADC_IIR_TAU_S + dt) : 1.0f;
  const float lsb = CFG_ADC_VREF / 4095.0f;
  for (int c = 0; c < ADC_N_CH; c++) {
    uint32_t acc = 0;
    for (int s = 0; s < ADC_OVERSAMPLE; s++) acc += adc_dma[s * ADC_N_CH + c];
    adc_v[c] = ((float)acc / (float)ADC_OVERSAMPLE) * lsb;
  }
#if CFG_USE_CURRENT_SENSE
  const int rk[4] = { ADC_RANK_I0, ADC_RANK_I1, ADC_RANK_I2, ADC_RANK_I3 };
  const float sens = CFG_ISENSE_V_PER_A * CFG_ISENSE_DIV;
  adc_clip = 0;
  for (int m = 0; m < CFG_NUM_MOTORS; m++) {
    /* Within 1% of the reference means the sensor has run off the top of the
     * ADC range and the current reading is a floor, not a measurement. Say so
     * rather than silently under-reporting - the overcurrent trip depends on
     * this number. */
    if (adc_v[rk[m]] > 0.99f * CFG_ADC_VREF) adc_clip = 1;
    float a = (adc_v[rk[m]] - adc_i_off[m]) / sens;
    adc_i[m] += alpha * ((float)I_INV[m] * a - adc_i[m]);
  }
#endif
#if CFG_USE_VBUS_SENSE
  {
    const float div = (CFG_VBUS_DIV_R1 + CFG_VBUS_DIV_R2) / CFG_VBUS_DIV_R2;
    adc_vbus += alpha * (adc_v[ADC_RANK_VBUS] * div - adc_vbus);
  }
#else
  adc_vbus = CFG_VBUS_NOMINAL_V;
#endif
#if CFG_USE_CASTER_POT
  adc_pot[0] = (adc_v[ADC_RANK_POT0] - CFG_POT_V_AT_ZERO) * CFG_POT_RAD_PER_V;
  adc_pot[1] = (adc_v[ADC_RANK_POT1] - CFG_POT_V_AT_ZERO) * CFG_POT_RAD_PER_V;
#endif
}

static void adc_zero_current(void)
{
  /* Hall modules drift tens of mV with temperature, which is 0.2 A on a
   * 100 mV/A part - worth re-zeroing at every arm rather than trusting the
   * datasheet midpoint.
   *
   * But only when the reading actually looks quiescent. This runs from
   * ctl_arm(), and if anything is already drawing current at that instant - a
   * driver left in its own test mode, a wheel being turned under load - that
   * live current silently becomes the new zero, and every later reading is
   * measured relative to it. The symptom is a motor that visibly spins while
   * the telemetry reports a few milliamps. Refuse the capture and keep the
   * previous offset (the boot-time one, taken with everything off). */
#if !CFG_ISENSE_AUTOZERO
  static int done;
  if (done) return;                 /* boot-time capture only */
  done = 1;
#endif
  const int rk[4] = { ADC_RANK_I0, ADC_RANK_I1, ADC_RANK_I2, ADC_RANK_I3 };
  const float expect = CFG_ISENSE_V_OFFSET * CFG_ISENSE_DIV;
  const float sens   = CFG_ISENSE_V_PER_A * CFG_ISENSE_DIV;
  adc_zero_rejected = 0;
  for (int m = 0; m < CFG_NUM_MOTORS; m++) {
    float v = adc_v[rk[m]];
    float off_a = (sens > 1e-9f) ? (v - expect) / sens : 0.0f;
    if (fabsf(off_a) > CFG_ISENSE_ZERO_TOL_A) {
      adc_zero_rejected |= (uint8_t)(1u << m);
      continue;
    }
    adc_i_off[m] = v;
  }
  if (adc_zero_rejected)
    link_text("current-sense zero REFUSED: sensor not at its quiescent point. "
              "Something is already drawing current, and readings would have "
              "been taken relative to it and looked like zero.");
}

/* ===========================================================================
 *  TORQUE -> PWM
 *  The paper's controller commands a WHEEL TORQUE; this turns it into a duty.
 *
 *  INNER_TORQUE_FF (default, no current sensor needed):
 *      i_cmd = tau_wheel / (k_t G eta)
 *      V_cmd = R i_cmd + k_e omega_motor
 *      duty  = V_cmd / v_bus
 *  The k_e term is essential, not a refinement: at 1 m/s with G = 20 and
 *  k_e = 0.055 the back-EMF is ~11 V of a 24 V bus, so omitting it halves the
 *  achieved torque at speed, in a speed-dependent way the outer loop would
 *  read as a modelling error.
 *
 *  INNER_CURRENT_PI closes a loop on the measured current, removing the
 *  dependence on R. Winding resistance rises ~0.4%/K, so a motor 40 K warmer
 *  after a loaded E1 run has 16% more R than the cold identified value - a
 *  systematic torque error a current loop simply does not have.
 * =========================================================================== */
static void mot_write(int m, float duty)
{
  const uint32_t arr = htim_pwm.Instance->ARR + 1u;
  /* Belt and braces: nothing non-finite may reach the compare register, even
   * if some future arithmetic upstream produces one. */
  if (!ACCEPT(duty, -1.5f, 1.5f)) duty = 0.0f;
  duty *= (float)P.mot_sign[m];
  float mag = fabsf(duty);
  if (mag > 1.0f) mag = 1.0f;
#if (CFG_DRIVER_TYPE == DRV_PWM_DIR)
  HAL_GPIO_WritePin(DIR_PORT[m], DIR_PIN[m],
                    (duty >= 0.0f) ? GPIO_PIN_SET : GPIO_PIN_RESET);
  __HAL_TIM_SET_COMPARE(&htim_pwm, TIMCH[m], (uint32_t)(mag * (float)arr));
#else                                       /* IN1 = ch 2m, IN2 = ch 2m+1 */
  uint32_t c = (uint32_t)(mag * (float)arr);
  __HAL_TIM_SET_COMPARE(&htim_pwm, TIMCH[2 * m],     (duty >= 0.0f) ? c : 0);
  __HAL_TIM_SET_COMPARE(&htim_pwm, TIMCH[2 * m + 1], (duty >= 0.0f) ? 0 : c);
#endif
}

static void mot_coast(void)
{
  for (int m = 0; m < CFG_NUM_MOTORS; m++) {
    mot_duty[m] = mot_cur_i[m] = mot_vel_i[m] = 0.0f;
    mot_write(m, 0.0f);
  }
  HAL_GPIO_WritePin(DRV_BRAKE_PORT, DRV_BRAKE_PIN, GPIO_PIN_RESET);
}

static void mot_enable(int on)
{
  mot_enabled = on ? 1 : 0;
  HAL_GPIO_WritePin(DRV_EN_PORT, DRV_EN_PIN, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
  if (!on) mot_coast();
}

static int mot_update(uint8_t mode, const float *demand, const float *omega,
                      const float *imeas, float vbus, float dt)
{
  if (!mot_enabled || mode == MODE_IDLE || mode == MODE_FAULT) {
    mot_coast();
    return 0;
  }
  if (vbus < 1.0f) vbus = CFG_VBUS_NOMINAL_V;      /* no sensor fitted */
  int sat = 0;
  float integ_pending[PROTO_NMOT] = {0};
  const float kG = P.kt * P.gear * P.eta;
  const float max_step = P.duty_slew * dt;

  for (int m = 0; m < CFG_NUM_MOTORS; m++) {
    float u = 0.0f;
    switch (mode == MODE_DUTY ? INNER_RAW_DUTY : P.inner_mode) {
    case INNER_RAW_DUTY:
      u = demand[m];
      break;
    case INNER_TORQUE_FF: {
      float tau = clampf(demand[m], -P.tau_max, P.tau_max);
      float i = clampf((kG > 1e-6f) ? tau / kG : 0.0f, -P.i_max, P.i_max);
      u = (P.R * i + P.ke * omega[m] * P.gear) / vbus;
      break;
    }
    case INNER_CURRENT_PI: {
      float tau = clampf(demand[m], -P.tau_max, P.tau_max);
      float i = clampf((kG > 1e-6f) ? tau / kG : 0.0f, -P.i_max, P.i_max);
      float err = i - imeas[m];
      u = (P.ke * omega[m] * P.gear + P.cur_kp * err + mot_cur_i[m]) / vbus;
      /* Conditional integration: stop winding up on the limit, otherwise
       * recovery from a stall takes seconds. */
      if (fabsf(u) < P.duty_max) mot_cur_i[m] += P.cur_ki * err * dt;
      mot_cur_i[m] = clampf(mot_cur_i[m], -vbus, vbus);
      break;
    }
    case INNER_VELOCITY_PI: {
      float err = demand[m] - omega[m];
      u = P.vel_kp * err + mot_vel_i[m] + P.ke * demand[m] * P.gear / vbus;
      integ_pending[m] = P.vel_ki * err * dt;
      break;
    }
    default: u = 0.0f; break;
    }

    /* Deadband, saturation, slew - in that order, but none of them naive.
     *
     * The deadband used to be a hard +/-delta applied whenever |u| > 1e-4, so a
     * torque command of essentially zero produced a full deadband of duty and
     * every zero crossing became a step of 2*delta. That lands precisely on E3,
     * whose entire subject is the anatomy of a transversal v_r zero crossing.
     * Blend it in over a small window instead, so the compensation grows with
     * the command rather than appearing all at once. */
    if (P.deadband > 0.0f) {
      const float w = CFG_DEADBAND_BLEND;
      float b = (u > w) ? 1.0f : (u < -w ? -1.0f : u / w);
      u += P.deadband * b;
    }
    if (fabsf(u) > P.duty_max) { u = (u > 0.0f) ? P.duty_max : -P.duty_max; sat = 1; }

    /* The slew limiter is a limit too. Reporting saturation only from the
     * clamp above meant a slew-limited command never showed as saturated, so
     * sat_frac in the trial metadata under-reported exactly when the bridge
     * could not follow. */
    float step = u - mot_duty[m];
    if (step > max_step)  { u = mot_duty[m] + max_step; sat = 1; }
    if (step < -max_step) { u = mot_duty[m] - max_step; sat = 1; }

    /* Anti-windup on the APPLIED duty, not the raw one. The integrators above
     * were conditioned on |u| < duty_max, which stays true for the whole time
     * the slew limiter is holding - so during a 125 ms zero-to-full transient
     * with cur_ki = 800 the integrator charged against a limit that was not
     * the one actually binding, and dumped it the moment the limiter caught
     * up. */
    if (integ_pending[m] && !sat) {
      if (mode != MODE_DUTY && P.inner_mode == INNER_CURRENT_PI)
        mot_cur_i[m] = clampf(mot_cur_i[m] + integ_pending[m], -vbus, vbus);
      else if (P.inner_mode == INNER_VELOCITY_PI)
        mot_vel_i[m] = clampf(mot_vel_i[m] + integ_pending[m], -1.0f, 1.0f);
    }

    mot_duty[m] = u;
    mot_write(m, u);
  }
  return sat;
}

/* ===========================================================================
 *  SAFETY - independent of the Pi. If the control program is killed, the cable
 *  falls out, or the Pi wedges, the robot must stop by itself.
 *    1. the EXTERNAL whole-system E-stop (not read by this board; see WIRING
 *       section 5 for why the V_bus divider should sit downstream of it)
 *    2. IWDG: an LSI-clocked timer that resets the MCU if the main loop stops
 *       kicking it - survives a hung ISR
 *    3. command watchdog
 *    4. current, bus voltage, overspeed, encoder plausibility
 *  Faults LATCH until an explicit CMD_ESTOP(0), which means an operator has
 *  looked at the robot.
 * =========================================================================== */
static void sfy_init(void)
{
  sfy_latched = 0; sfy_pending = 0; sfy_sw_estop = 0;
  memset(sfy_over_i_ms, 0, sizeof(sfy_over_i_ms));
#if CFG_USE_IWDG
  /* LSI is nominally 32 kHz: /32 -> 1 kHz, reload 200 -> ~200 ms. The LSI is
   * only +/-50% accurate, so the real window is 100-400 ms - fine for a
   * backstop whose job is to catch a hang, not to time anything. */
  hiwdg.Instance = IWDG;
  hiwdg.Init.Prescaler = IWDG_PRESCALER_32;
  hiwdg.Init.Reload = 200;
  hiwdg.Init.Window = IWDG_WINDOW_DISABLE;
  if (HAL_IWDG_Init(&hiwdg) != HAL_OK) die("iwdg");
#endif
}

/* With CFG_USE_HW_ESTOP == 0 this is only the Pi's CMD_ESTOP. The physical
 * emergency stop is external to this board - see WIRING section 5. */
static int sfy_stop_asserted(void)
{
#if CFG_USE_HW_ESTOP
  GPIO_PinState p = HAL_GPIO_ReadPin(ESTOP_PORT, ESTOP_PIN);
#if CFG_ESTOP_ACTIVE_LOW
  int hw = (p == GPIO_PIN_SET);          /* pulled up = loop open = stop */
#else
  int hw = (p == GPIO_PIN_RESET);
#endif
  if (hw || HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_13) == GPIO_PIN_SET) return 1;
#endif
  return sfy_sw_estop;
}

/* True when the bus reading is high enough to run motors on. Separate from the
 * fault so ctl_arm can refuse politely instead of latching. */
static int bus_ok(void)
{
#if CFG_USE_VBUS_SENSE
  return adc_vbus >= P.vbus_min;
#else
  return 1;
#endif
}

static uint16_t sfy_check(float dt)
{
  uint16_t f = sfy_pending;
  sfy_pending = 0;
  const uint32_t dt_ms = (uint32_t)(dt * 1000.0f + 0.5f);
  if (sfy_stop_asserted()) f |= FAULT_SW_STOP;
  if (CTL.armed && (micros() - CTL.last_cmd_us) > P.watchdog_us)
    f |= FAULT_WATCHDOG;
#if CFG_USE_CURRENT_SENSE
  /* Only meaningful while the bridges are live. With them off any reading is
   * sensor offset drift, and latching on that would block arming with no way
   * to clear it (CMD_ESTOP(0) cannot fix a drifted offset - only the re-zero
   * inside ctl_arm can, and that never runs because arming is refused). */
  for (int m = 0; m < CFG_NUM_MOTORS && mot_enabled && CTL.armed; m++) {
    if (fabsf(adc_i[m]) > P.i_trip) {
      sfy_over_i_ms[m] += dt_ms;
      /* momentary overshoot on a reversal is normal; only a SUSTAINED
       * overcurrent means something is jammed or shorted */
      if (sfy_over_i_ms[m] >= CFG_I_TRIP_MS) f |= FAULT_OVERCURRENT;
    } else if (sfy_over_i_ms[m] > 0) {
      sfy_over_i_ms[m] -= (sfy_over_i_ms[m] > dt_ms) ? dt_ms : sfy_over_i_ms[m];
    }
  }
#endif
#if CFG_USE_VBUS_SENSE
  /* Also how the external E-stop reaches this board: with the divider taken
   * downstream of the contactor, opening it collapses the sensed bus and
   * latches here, so the motors cannot resume when it is closed again. */
  if (CTL.armed && adc_vbus < P.vbus_min) f |= FAULT_UNDERVOLT;
#endif
  /* Both of these are only faults while we are driving. Pushing the robot
   * across the shop by hand, or a noise burst on a disconnected input, would
   * otherwise latch and block the next arm with no way to clear it. ctl_arm
   * re-runs this function live, so a condition still present at arming time is
   * still caught. */
  if (CTL.armed) {
    for (int i = 0; i < CFG_NUM_ENCODERS; i++) {
      if (ENC[i].fault) f |= FAULT_ENC_FAULT;
      if (fabsf(ENC[i].omega_wheel) > CFG_WHEEL_OMEGA_MAX) f |= FAULT_OVERSPEED;
    }
  }
  sfy_latched |= f;
  return sfy_latched;
}

/* ===========================================================================
 *  LINK
 *  RX: the DMA runs a circular transfer into a ring forever; link_poll()
 *      compares its NDTR against a read index and feeds what is new into the
 *      frame decoder. Nothing blocks; a burst arriving during the control ISR
 *      simply waits in the ring.
 *  TX: a byte ring plus one in-flight DMA transfer of the largest contiguous
 *      run. Telemetry is produced in the 1 kHz ISR and drains here, so the ISR
 *      never touches the UART.
 *  Bandwidth: a TLM_STATE frame is ~105 bytes on the wire. At 921600 baud 8N1
 *  (92160 byte/s) the UART alone would carry ~880 frames/s, and the default
 *  200 Hz uses 23% of it.
 *
 *  Do not read that as headroom. On the default link the UART is not the
 *  bottleneck: PD8/PD9 go to the on-board ST-LINK/V2-1, an STM32F103 running
 *  a UART-to-USB bridge with a small ring, and THAT is what drops bytes first
 *  under a sustained stream. Treat ~200 Hz as the practical ceiling over the
 *  VCP and watch `python3 acc_robot.py mcu`: if it reports frames missing in
 *  flight while telem_dropped stays at zero, the bridge is losing them, and
 *  raising CFG_TELEM_HZ makes it worse rather than better. The escape is
 *  CFG_LINK_UART = LINK_USART6_HDR, which takes the ST-LINK out of the path
 *  entirely and runs the same 921600 into the Pi's own UART.
 * =========================================================================== */
/* Called from link_poll (main), from link_send inside the 1 kHz control ISR,
 * and from HAL_UART_TxCpltCallback at priority 6. The test-and-set on tx_busy
 * has to be atomic: the control ISR preempting main between the test and the
 * assignment gave two callers one transfer, the loser cleared tx_busy, and
 * tx_dma_len was whichever was written last - so TxCplt advanced tx_tail by
 * the wrong amount and the telemetry ring desynchronised. The Pi aborts on
 * st.age > 0.2, so that took the trial with it. */
/* Bytes waiting in the TX ring. Read without a critical section on purpose:
 * this only feeds a threshold, and the worst a torn read can do is move the
 * decision by one DMA transfer. It is called from the 1 kHz control ISR. */
static uint16_t tx_pending(void)
{
  return (uint16_t)((tx_head - tx_tail) & (TX_RING - 1u));
}

static void tx_kick(void)
{
  uint32_t prim = __get_PRIMASK();
  __disable_irq();
  if (tx_busy || tx_head == tx_tail) { if (!prim) __enable_irq(); return; }
  uint16_t tail = tx_tail, head = tx_head;
  uint16_t run = (head > tail) ? (uint16_t)(head - tail)
                               : (uint16_t)(TX_RING - tail);
  tx_busy = 1; tx_dma_len = run;
  if (!prim) __enable_irq();
  if (HAL_UART_Transmit_DMA(&huart, &tx_buf[tail], run) != HAL_OK) tx_busy = 0;
}

static void link_send(uint8_t msg_id, const void *payload, uint8_t len)
{
  if (len > PROTO_MAX_PAYLOAD) return;
  uint8_t body[PROTO_MAX_PAYLOAD + 6], out[PROTO_MAX_PAYLOAD + 16];
  body[0] = msg_id;
  body[1] = (uint8_t)(seq_tx & 0xFF);
  body[2] = (uint8_t)(seq_tx >> 8);
  body[3] = len;
  seq_tx++;
  if (len && payload) memcpy(&body[4], payload, len);
  uint16_t crc = crc16(body, (size_t)len + 4u, 0xFFFF);
  body[4 + len] = (uint8_t)(crc & 0xFF);
  body[5 + len] = (uint8_t)(crc >> 8);
  size_t n = cobs_encode(body, (size_t)len + 6u, out);
  out[n++] = 0x00;

  uint32_t prim = __get_PRIMASK();
  __disable_irq();
  uint16_t head = tx_head;
  uint16_t free_ = (uint16_t)(TX_RING - 1u -
                   (uint16_t)((head - tx_tail) & (TX_RING - 1u)));
  if (n <= free_) {
    for (size_t i = 0; i < n; i++) {
      tx_buf[head] = out[i];
      head = (uint16_t)((head + 1u) & (TX_RING - 1u));
    }
    tx_head = head;
  }
  /* If the ring is full the frame is dropped rather than blocking the control
   * ISR; the Pi sees it as a sequence gap. */
  if (!prim) __enable_irq();
  tx_kick();
}

static void link_text(const char *s)
{
  uint8_t n = 0;
  while (s[n] && n < PROTO_MAX_PAYLOAD - 1) n++;
  link_send(TLM_TEXT, s, n);
}

static void ctl_arm(int on);
static void ctl_estop(int engage);

static void link_handle(uint8_t id, const uint8_t *pl, uint8_t len)
{
  switch (id) {
  case CMD_HELLO: {
    msg_hello_t r = { PROTOCOL_VERSION, CFG_NUM_MOTORS, micros() };
    link_send(TLM_HELLO, &r, sizeof r);
    if (len >= sizeof(msg_hello_t) &&
        ((const msg_hello_t *)pl)->version != PROTOCOL_VERSION) {
      { uint32_t pr = __get_PRIMASK(); __disable_irq();
        sfy_pending |= FAULT_PROTO_VER;  /* latches, and names itself */
        if (!pr) __enable_irq(); }
      ctl_estop(1);
      link_text("protocol version mismatch: refusing to arm");
    }
    break;
  }
  case CMD_TORQUE: case CMD_DUTY: case CMD_WHEELSPEED: {
    if (len < sizeof(msg_vec4_t)) break;
    const msg_vec4_t *v = (const msg_vec4_t *)pl;
    /* Never trust the link with a non-finite number. clampf() cannot catch a
     * NaN - both of its comparisons are false, so it would pass straight
     * through to i_cmd, to duty, and finally to (uint32_t)(NaN * ARR), which
     * is undefined behaviour writing an arbitrary value into a live PWM
     * compare register. Drop the whole frame; the watchdog handles a
     * persistent source. */
    for (int i = 0; i < PROTO_NMOT; i++) {
      if (!ACCEPT(v->v[i], -1e6f, 1e6f)) {
        link_text("command rejected: value not finite");
        return;
      }
    }
    uint32_t prim = __get_PRIMASK();
    __disable_irq();
    for (int i = 0; i < PROTO_NMOT; i++) CTL.demand[i] = v->v[i];
    CTL.mode = (id == CMD_TORQUE) ? MODE_TORQUE
             : (id == CMD_DUTY)   ? MODE_DUTY : MODE_WHEELSPEED;
    CTL.t_pi_us = v->t_pi_us;
    CTL.last_cmd_us = micros();
    if (!prim) __enable_irq();
    break;
  }
  case CMD_ESTOP:   if (len >= 1) ctl_estop(pl[0]); CTL.last_cmd_us = micros(); break;
  case CMD_ARM:     if (len >= 1) ctl_arm(pl[0]);   CTL.last_cmd_us = micros(); break;
  case CMD_RESET_ENC: enc_reset(); break;
  case CMD_PING: {
    if (len < 4) break;
    msg_pong_t r; memcpy(&r.t_pi_us, pl, 4); r.mcu_us = micros();
    link_send(TLM_PONG, &r, sizeof r);
    break;
  }
  case CMD_PARAM_SET: {
    if (len < sizeof(msg_param_t)) break;
    /* Not while driving. push_params sends KT, then GEAR, then ETA one frame
     * at a time, so kG is briefly mixed-generation; harmless before arming,
     * not something to allow mid-trial. */
    if (CTL.armed) { link_text("parameter rejected: armed"); return; }
    const msg_param_t *p = (const msg_param_t *)pl;
    const float v = p->value;
    int ok = 1;
    /* Every one of these is pushed from acc_robot.py at startup, so a typo in
     * its CONFIG block lands here. Unvalidated they are dangerous rather than
     * merely wrong: a negative R or k_e inverts the sign of the duty and drives
     * the motor the wrong way, and a duty_max above 1 defeats the saturation
     * limit. The comparison form also rejects NaN. */
    switch (p->id) {
    case PARAM_TELEM_HZ:
      ok = ACCEPT(v, 1.0f, (float)CFG_CONTROL_HZ);
      if (ok) { uint32_t d = (uint32_t)((float)CFG_CONTROL_HZ / v + 0.5f);
                P.telem_div = d ? d : 1u; }
      break;
    case PARAM_WATCHDOG_MS:
      ok = ACCEPT(v, 5.0f, 2000.0f);
      if (ok) P.watchdog_us = (uint32_t)(v * 1000.0f);
      break;
    case PARAM_TAU_MAX:   ok = ACCEPT(v, 0.0f,    500.0f);  if (ok) P.tau_max = v;  break;
    case PARAM_I_MAX:     ok = ACCEPT(v, 0.1f,    200.0f);  if (ok) P.i_max = v;    break;
    case PARAM_VBUS_MIN:  ok = ACCEPT(v, 0.0f,    100.0f);  if (ok) P.vbus_min = v; break;
    case PARAM_KT:        ok = ACCEPT(v, 1e-4f,   10.0f);   if (ok) P.kt = v;       break;
    case PARAM_KE:        ok = ACCEPT(v, 1e-4f,   10.0f);   if (ok) P.ke = v;       break;
    case PARAM_R_OHM:     ok = ACCEPT(v, 1e-3f,   100.0f);  if (ok) P.R = v;        break;
    case PARAM_GEAR:      ok = ACCEPT(v, 1e-3f,   1000.0f); if (ok) P.gear = v;     break;
    case PARAM_ETA:       ok = ACCEPT(v, 0.05f,   1.0f);    if (ok) P.eta = v;      break;
    /* Never above CFG_DUTY_MAX: that headroom exists so the bootstrap
     * capacitors on the high-side gate drivers keep charging. */
    case PARAM_DUTY_MAX:
      ok = ACCEPT(v, 0.05f, CFG_DUTY_MAX);
      if (ok) P.duty_max = v;
      break;
    case PARAM_DUTY_SLEW: ok = ACCEPT(v, 0.1f,    1e7f);    if (ok) P.duty_slew = v;break;
    case PARAM_DEADBAND:  ok = ACCEPT(v, 0.0f,    0.5f);    if (ok) P.deadband = v; break;
    case PARAM_INNER_MODE: {
      ok = ACCEPT(v, 0.0f, 3.0f);
      uint8_t im = (uint8_t)v;
      /* The compile-time #error guards the build; this is the runtime path
       * that used to walk straight around it. INNER_CURRENT_PI without a
       * sensor leaves adc_i at zero, so err == i_cmd every tick, the
       * integrator charges to +/-vbus and the bridge goes to full duty. */
#if !CFG_USE_CURRENT_SENSE
      if (ok && im == INNER_CURRENT_PI) {
        link_text("inner_mode rejected: this build has no current sensing");
        return;
      }
#endif
      if (ok) P.inner_mode = im;
      break;
    }
    case PARAM_CUR_KP:    ok = ACCEPT(v, 0.0f, 1000.0f);  if (ok) P.cur_kp = v; break;
    case PARAM_CUR_KI:    ok = ACCEPT(v, 0.0f, 1e5f);     if (ok) P.cur_ki = v; break;
    case PARAM_VEL_KP:    ok = ACCEPT(v, 0.0f, 1000.0f);  if (ok) P.vel_kp = v; break;
    case PARAM_VEL_KI:    ok = ACCEPT(v, 0.0f, 1e5f);     if (ok) P.vel_ki = v; break;
    case PARAM_ENC_CPR:   ok = ACCEPT(v, 1.0f, 1e7f);     if (ok) P.cpr = v;    break;
    case PARAM_I_TRIP:    ok = ACCEPT(v, 0.1f, 400.0f);   if (ok) P.i_trip = v; break;
    case PARAM_ENC_SIGN0: case PARAM_ENC_SIGN1:
    case PARAM_ENC_SIGN2: case PARAM_ENC_SIGN3:
      ok = (v == 1.0f || v == -1.0f);
      if (ok) P.enc_sign[p->id - PARAM_ENC_SIGN0] = (int8_t)v;
      break;
    case PARAM_MOT_SIGN0: case PARAM_MOT_SIGN1:
    case PARAM_MOT_SIGN2: case PARAM_MOT_SIGN3:
      ok = (v == 1.0f || v == -1.0f);
      if (ok) P.mot_sign[p->id - PARAM_MOT_SIGN0] = (int8_t)v;
      break;
    default: link_text("unknown parameter id"); return;
    }
    if (!ok) {
      /* No acknowledgement: acc_robot.py can see the missing TLM_PARAM echo. */
      link_text("parameter rejected: out of range or not finite");
      return;
    }
    link_send(TLM_PARAM, p, sizeof *p);            /* echo = acknowledgement */
    break;
  }
  case CMD_PARAM_GET: {
    if (len < 2) break;
    msg_param_t r; memcpy(&r.id, pl, 2); r.value = 0.0f;
    switch (r.id) {
    case PARAM_TAU_MAX: r.value = P.tau_max; break;
    case PARAM_I_MAX:   r.value = P.i_max;   break;
    case PARAM_KT:      r.value = P.kt;      break;
    case PARAM_KE:      r.value = P.ke;      break;
    case PARAM_R_OHM:   r.value = P.R;       break;
    case PARAM_GEAR:    r.value = P.gear;    break;
    case PARAM_ETA:     r.value = P.eta;     break;
    case PARAM_ENC_CPR: r.value = P.cpr;     break;
    case PARAM_I_TRIP:  r.value = P.i_trip;  break;
    case PARAM_ISENSE_OFF0: case PARAM_ISENSE_OFF1:
    case PARAM_ISENSE_OFF2: case PARAM_ISENSE_OFF3:
      r.value = adc_i_off[r.id - PARAM_ISENSE_OFF0]; break;
    case PARAM_ISENSE_ZERO_BAD: r.value = (float)adc_zero_rejected; break;
    case PARAM_PWM_ARR:   r.value = (float)htim_pwm.Instance->ARR;  break;
    case PARAM_PWM_CCR0:  r.value = (float)htim_pwm.Instance->CCR1; break;
    case PARAM_PWM_CCR1:  r.value = (float)htim_pwm.Instance->CCR2; break;
    case PARAM_PWM_CCR2:  r.value = (float)htim_pwm.Instance->CCR3; break;
    case PARAM_PWM_CCR3:  r.value = (float)htim_pwm.Instance->CCR4; break;
#if (CFG_DRIVER_TYPE == DRV_PWM_DIR)
    case PARAM_DIR_PIN0: case PARAM_DIR_PIN1:
    case PARAM_DIR_PIN2: case PARAM_DIR_PIN3: {
      int i = r.id - PARAM_DIR_PIN0;
      r.value = (i < CFG_NUM_MOTORS)
              ? (float)HAL_GPIO_ReadPin(DIR_PORT[i], DIR_PIN[i]) : -1.0f;
      break;
    }
#endif
    case PARAM_DRV_EN_PIN:
      r.value = (float)HAL_GPIO_ReadPin(DRV_EN_PORT, DRV_EN_PIN); break;
    case PARAM_MOT_ENABLED: r.value = (float)mot_enabled; break;
    case PARAM_ENC_SIGN0: case PARAM_ENC_SIGN1:
    case PARAM_ENC_SIGN2: case PARAM_ENC_SIGN3:
      r.value = (float)P.enc_sign[r.id - PARAM_ENC_SIGN0]; break;
    case PARAM_MOT_SIGN0: case PARAM_MOT_SIGN1:
    case PARAM_MOT_SIGN2: case PARAM_MOT_SIGN3:
      r.value = (float)P.mot_sign[r.id - PARAM_MOT_SIGN0]; break;
    case PARAM_DUTY_MAX: r.value = P.duty_max; break;
    case PARAM_INNER_MODE: r.value = P.inner_mode; break;
    default: break;
    }
    link_send(TLM_PARAM, &r, sizeof r);
    break;
  }
  default: break;
  }
}

static void link_poll(void)
{
  uint16_t dma_pos = (uint16_t)(RX_RING - __HAL_DMA_GET_COUNTER(&hdma_rx));
  while (rx_read != dma_pos) {
    uint8_t b = rx_buf[rx_read];
    rx_read = (uint16_t)((rx_read + 1u) % RX_RING);
    if (b != 0x00) {
      if (dec_len < sizeof(dec_buf)) dec_buf[dec_len++] = b;
      else dec_len = 0;
      continue;
    }
    uint16_t n = dec_len; dec_len = 0;
    if (!n) continue;
    uint8_t body[PROTO_MAX_PAYLOAD + 16];
    size_t m = cobs_decode(dec_buf, n, body, sizeof body);
    if (m < 6) { link_errors++; continue; }
    uint8_t len = body[3];
    if ((size_t)len + 6u != m) { link_errors++; continue; }
    uint16_t rx_crc = (uint16_t)body[4 + len] | ((uint16_t)body[5 + len] << 8);
    if (crc16(body, (size_t)len + 4u, 0xFFFF) != rx_crc) { link_errors++; continue; }
    rx_count++;
    link_handle(body[0], &body[4], len);
  }
  tx_kick();
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *h)
{
  if (h->Instance != huart.Instance) return;
  tx_tail = (uint16_t)((tx_tail + tx_dma_len) & (TX_RING - 1u));
  tx_busy = 0;
  tx_kick();
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *h)
{
  if (h->Instance != huart.Instance) return;
  /* Framing / noise / parity: losing a frame is fine (the CRC catches it);
   * losing the RX stream is not. Overrun no longer reaches here at all - see
   * the AdvancedInit block in uart_init. */
  __HAL_UART_CLEAR_OREFLAG(h); __HAL_UART_CLEAR_NEFLAG(h);
  __HAL_UART_CLEAR_FEFLAG(h);  __HAL_UART_CLEAR_PEFLAG(h);
  if (link_errors < 0xFFFFu) link_errors++;

  /* TX side. A DMA transfer error leaves tx_busy set with no TxCplt coming,
   * which wedges telemetry permanently. Release it, and drop the ring rather
   * than resending the head of a frame the Pi has already half-received:
   * HAL_UART_DMAStop aborts TX along with RX, so tx_tail still points at a
   * partially transmitted frame and the next kick would send its opening bytes
   * a second time. Losing a few telemetry frames is invisible; a
   * desynchronised stream is not. */
  if (tx_busy && hdma_tx.State != HAL_DMA_STATE_BUSY) {
    tx_busy = 0; tx_dma_len = 0; tx_head = tx_tail;
  }

  /* RX side. DMADisableonRxError is set to ENABLEONRXERROR, so the transfer
   * normally survives and there is nothing to do - which is the point: the
   * rebuild below costs every queued frame, and it used to run on errors that
   * had cost nothing. Only rebuild if the DMA has genuinely stopped. */
  if (hdma_rx.State != HAL_DMA_STATE_BUSY) {
    HAL_UART_DMAStop(h);
    rx_read = 0; dec_len = 0;
    tx_head = tx_tail = 0; tx_busy = 0; tx_dma_len = 0;
    if (HAL_UART_Receive_DMA(h, rx_buf, RX_RING) != HAL_OK) {
      /* The link is the only way to report anything, so there is nowhere to
       * send this. Coast the motors: the Pi's command watchdog would do it a
       * few tens of milliseconds later anyway, and that is the whole point of
       * having one. */
      ctl_estop(1);
    }
  }
  tx_kick();
}

/* ===========================================================================
 *  CONTROL TICK - 1 kHz, from TIM6
 *  Order matters and is the same every time:
 *    1. encoders FIRST, so the velocity sample is taken at a fixed phase of
 *       the tick - jitter here shows up directly as velocity noise
 *    2. average the ADC sweeps
 *    3. safety
 *    4. inner loop -> PWM compare registers
 *    5. every telem_div ticks, pack and queue telemetry
 *  The ISR times itself from TIM5 and reports isr_load_permille, so the Pi can
 *  see the loop running out of budget rather than discovering it as jitter.
 * =========================================================================== */
static void ctl_arm(int on)
{
  if (!on) {
    CTL.armed = 0; CTL.mode = MODE_IDLE; mot_enable(0); link_text("disarmed");
    return;
  }
  /* Re-run the checks LIVE. CMD_ESTOP(0) and CMD_ARM arrive in the same
   * link_poll pass, microseconds apart, so no control tick runs between them
   * and the cached CTL.faults that estop(0) just zeroed says nothing about the
   * present state. Reading the cache meant arming could succeed with the
   * condition still physically there - an open E-stop contactor being the
   * case that matters. */
  if (sfy_latched || sfy_stop_asserted()) {
    link_text("arm refused: stop asserted or faults latched, "
              "send CMD_ESTOP(0) first");
    return;
  }
  if (!bus_ok()) {
    link_text("arm refused: bus voltage below the minimum");
    return;
  }
  for (int i = 0; i < CFG_NUM_ENCODERS; i++) {
    if (ENC[i].fault) {
      link_text("arm refused: encoder plausibility fault still present");
      return;
    }
    if (fabsf(ENC[i].omega_wheel) > CFG_WHEEL_OMEGA_MAX) {
      link_text("arm refused: a wheel is still turning too fast");
      return;
    }
  }
  adc_zero_current();
  memset(sfy_over_i_ms, 0, sizeof(sfy_over_i_ms));   /* no stale accumulation */
  /* Arm atomically with respect to the control ISR, and start from a known
   * demand: without this the previous run's last torque would be applied for
   * a tick if CMD_ESTOP(0) had not reset the mode. */
  uint32_t prim = __get_PRIMASK();
  __disable_irq();
  for (int i = 0; i < PROTO_NMOT; i++) CTL.demand[i] = 0.0f;
  CTL.mode = MODE_IDLE;
  CTL.last_cmd_us = micros();
  CTL.armed = 1;
  if (!prim) __enable_irq();
  mot_enable(1);
  link_text("armed");
}

static void ctl_estop(int engage)
{
  sfy_sw_estop = engage ? 1 : 0;
  if (engage) {
    CTL.armed = 0; CTL.mode = MODE_FAULT; mot_coast();
  } else {
    /* Clear every STICKY source, not just the latch word, or the next
     * sfy_check re-raises from the source and the board can never be armed. */
    enc_clear_faults();
    sfy_latched = 0; sfy_pending = 0;
    memset(sfy_over_i_ms, 0, sizeof(sfy_over_i_ms));
    CTL.faults = 0; CTL.mode = MODE_IDLE;
    for (int i = 0; i < PROTO_NMOT; i++) CTL.demand[i] = 0.0f;
  }
}

static void control_tick(void)
{
  static uint32_t telem_ctr, tick, isr_peak, overrun_strikes;
  const float DT = 1.0f / (float)CFG_CONTROL_HZ;
  const uint32_t t_in = micros();
  tick++;

  enc_update(DT);
  adc_update(DT);

  uint16_t faults = sfy_check(DT);
  CTL.faults = faults;

  float omega[PROTO_NMOT] = {0}, imeas[PROTO_NMOT] = {0};
  for (int i = 0; i < CFG_NUM_ENCODERS && i < PROTO_NMOT; i++)
    omega[i] = ENC[i].omega_wheel;
  for (int m = 0; m < CFG_NUM_MOTORS; m++) imeas[m] = adc_i[m];

  uint16_t flags = 0;
  if (adc_clip) flags |= FLAG_ADC_CLIP;
  if (faults) {
    CTL.mode = MODE_FAULT; CTL.armed = 0;
    if (mot_enabled) mot_enable(0);   /* mot_enable(0) already coasts */
    else mot_coast();
  } else if (CTL.armed) {
    float demand[PROTO_NMOT];
    for (int i = 0; i < PROTO_NMOT; i++) demand[i] = CTL.demand[i];
    if (mot_update(CTL.mode, demand, omega, imeas, adc_vbus, DT))
      flags |= FLAG_SATURATED;
    flags |= FLAG_ARMED;
  } else {
    mot_coast();
  }
  CTL.flags = flags;

  if (++telem_ctr >= P.telem_div) {
    telem_ctr = 0;
    /* Freshness beats completeness.
     *
     * The old code always built the frame and let link_send drop it if the
     * ring was full - which drops the NEWEST state and leaves the Pi draining
     * a backlog of stale ones. With a 4 kB ring that backlog is ~39 frames,
     * so under a host stall the Pi's "current" wheel speeds were up to 200 ms
     * old while st.age crept toward its 0.2 s abort and the observer was
     * integrating history.
     *
     * The ST-LINK/V2-1 VCP bridge stalls long before the UART does, so this is
     * the normal failure, not an exotic one. Skip the sample instead and keep
     * the ring shallow: the Pi then gets fewer frames, all of them current,
     * and telem_dropped tells it that the shortfall was this and not
     * corruption somewhere in the bridge. */
    if (tx_pending() > TX_HIGH_WATER) {
      if (telem_dropped < 0xFFFFu) telem_dropped++;
    } else {
      msg_state_t st;
      memset(&st, 0, sizeof st);
      st.t_mcu_us = t_in;
      st.t_pi_us_echo = CTL.t_pi_us;
      st.flags = flags; st.faults = faults;
      for (int i = 0; i < PROTO_NMOT; i++) {
        st.enc[i]     = (i < CFG_NUM_ENCODERS) ? (int32_t)ENC[i].count : 0;
        st.omega_w[i] = (i < CFG_NUM_ENCODERS) ? ENC[i].omega_wheel : 0.0f;
        st.duty[i]    = (i < CFG_NUM_MOTORS)   ? mot_duty[i] : 0.0f;
        st.i_meas[i]  = (i < CFG_NUM_MOTORS)   ? imeas[i] : 0.0f;
      }
      st.v_bus = adc_vbus;
      st.caster_pot[0] = adc_pot[0]; st.caster_pot[1] = adc_pot[1];
      st.mode = CTL.mode; st.n_motors = CFG_NUM_MOTORS;
      st.isr_load_permille = CTL.isr_permille;
      st.link_errors = link_errors;
      st.telem_dropped = telem_dropped;
      link_send(TLM_STATE, &st, sizeof st);
    }
  }

  uint32_t used = micros() - t_in;              /* one tick = 1000 us at 1 kHz */
  if (used > isr_peak) isr_peak = used;
  if ((tick & 0xFF) == 0) {
    CTL.isr_permille = (uint16_t)((isr_peak * CFG_CONTROL_HZ) / 1000u);
    isr_peak = 0;
  }
  /* Queue it rather than writing CTL.faults directly: this runs AFTER the
   * telemetry for this tick is packed, and the next sfy_check overwrites
   * CTL.faults wholesale, so a direct write was invisible to the Pi. It is
   * also strike-counted - one late tick is a hiccup, a persistent overrun is
   * a design problem worth stopping for. FLAG_OVERRUN reports every single
   * one without latching. */
  if (used > (1000000u / CFG_CONTROL_HZ)) {
    CTL.flags |= FLAG_OVERRUN;
    if (++overrun_strikes >= CFG_OVERRUN_STRIKES) sfy_pending |= FAULT_OVERRUN;
  } else if (overrun_strikes) {
    overrun_strikes--;
  }
}

/* ===========================================================================
 *  INTERRUPT HANDLERS  (these replace the generated stm32f7xx_it.c)
 * =========================================================================== */
void NMI_Handler(void)        { }
void HardFault_Handler(void)  { die("hardfault"); }
void MemManage_Handler(void)  { die("memmanage"); }
void BusFault_Handler(void)   { die("busfault"); }
void UsageFault_Handler(void) { die("usagefault"); }
void SVC_Handler(void)        { }
void DebugMon_Handler(void)   { }
void PendSV_Handler(void)     { }
void SysTick_Handler(void)    { HAL_IncTick(); }

void TIM6_DAC_IRQHandler(void)
{
  if (__HAL_TIM_GET_FLAG(&htim_ctl, TIM_FLAG_UPDATE) &&
      __HAL_TIM_GET_IT_SOURCE(&htim_ctl, TIM_IT_UPDATE)) {
    __HAL_TIM_CLEAR_IT(&htim_ctl, TIM_IT_UPDATE);
    control_tick();
  }
}

#if (CFG_LINK_UART == LINK_USART3_VCP)
void USART3_IRQHandler(void)
{
  if (__HAL_UART_GET_FLAG(&huart, UART_FLAG_IDLE)) __HAL_UART_CLEAR_IDLEFLAG(&huart);
  HAL_UART_IRQHandler(&huart);
}
void DMA1_Stream1_IRQHandler(void) { HAL_DMA_IRQHandler(&hdma_rx); }
void DMA1_Stream3_IRQHandler(void) { HAL_DMA_IRQHandler(&hdma_tx); }
#else
void USART6_IRQHandler(void)
{
  if (__HAL_UART_GET_FLAG(&huart, UART_FLAG_IDLE)) __HAL_UART_CLEAR_IDLEFLAG(&huart);
  HAL_UART_IRQHandler(&huart);
}
void DMA2_Stream1_IRQHandler(void) { HAL_DMA_IRQHandler(&hdma_rx); }
void DMA2_Stream6_IRQHandler(void) { HAL_DMA_IRQHandler(&hdma_tx); }
#endif

void DMA2_Stream0_IRQHandler(void) { HAL_DMA_IRQHandler(&hdma_adc); }

/* ===========================================================================
 *  MAIN
 * =========================================================================== */
int main(void)
{
  SCB_EnableICache();                    /* D-Cache stays OFF: see clock_config */
  HAL_Init();
  HAL_NVIC_SetPriority(SysTick_IRQn, 2, 0);   /* below the control tick */
  clock_config();
  gpio_init();
  timebase_init();
  enc_timers_init();
  pwm_init();
  adc_init();
  uart_init();

  memset((void *)&CTL, 0, sizeof(CTL));
  CTL.mode = MODE_IDLE;
  CTL.last_cmd_us = micros();
  enc_init();
  mot_coast();
  sfy_init();

  rx_read = 0; tx_head = tx_tail = 0; tx_busy = 0; dec_len = 0; seq_tx = 0;
  if (HAL_UART_Receive_DMA(&huart, rx_buf, RX_RING) != HAL_OK) die("rxstart");
  __HAL_UART_ENABLE_IT(&huart, UART_IT_IDLE);

  /* Zero the current sensors BEFORE the control ISR starts. With the ISR
   * running first, 50 ms of readings were judged against offsets that had not
   * been captured yet - and with no sensor fitted at all a floating pin reads
   * (0 - 2.5)/0.066 = -38 A, which reached CFG_I_TRIP_MS exactly on the
   * boundary and latched overcurrent before the board had finished booting. */
  HAL_Delay(50);                         /* let the ADC ring fill */
  adc_update(0.05f);
  adc_zero_current();

  control_timer_init();                  /* started LAST, once all else exists */
  /* One-shot configuration check: can the current sensor's full output
   * actually reach the ADC? With a 30 A ACS712 wired direct this is false,
   * and the reading floors out well below I_MAX. */
  if ((CFG_ISENSE_V_OFFSET + CFG_ISENSE_V_PER_A * P.i_max) * CFG_ISENSE_DIV
      > CFG_ADC_VREF) {
    link_text("WARNING current sense saturates below I_MAX; readings above "
              "the clip point are a floor, not a measurement. FLAG_ADC_CLIP "
              "marks affected samples. See CFG_ISENSE_DIV.");
  }
  link_text("ACC2027 F722ZE firmware ready; link=" CFG_LINK_NAME
            " @ " CFG_STR(CFG_LINK_BAUD) " baud");

  uint32_t t_led = HAL_GetTick(), last_rx = 0;
  for (;;) {
    link_poll();
#if CFG_USE_IWDG
    HAL_IWDG_Refresh(&hiwdg);
#endif
    uint32_t now = HAL_GetTick();
    if (now - t_led >= 500u) {
      t_led = now;
      HAL_GPIO_TogglePin(LED_HB_PORT, LED_HB_PIN);
      uint32_t rx = rx_count;
      HAL_GPIO_WritePin(LED_LINK_PORT, LED_LINK_PIN,
                        (rx != last_rx) ? GPIO_PIN_SET : GPIO_PIN_RESET);
      last_rx = rx;
      HAL_GPIO_WritePin(LED_FLT_PORT, LED_FLT_PIN,
                        CTL.faults ? GPIO_PIN_SET : GPIO_PIN_RESET);
    }
  }
}
