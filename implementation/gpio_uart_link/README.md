# GPIO-UART link variant (saved 2026-09-04)

The STM32 link over the Raspberry Pi's **GPIO UART** instead of the ST-LINK's
USB virtual COM port. Snapshot of `acc_firmware.c` and `acc_robot.py` at the
point where this worked end to end in review; the files in `implementation/`
were reverted to the all-USB version afterwards.

**Nothing here has been run against hardware.** It passes `check`, `selftest`
and the unit tests written alongside it, and the diagnostics were exercised
against simulated Pi configurations — but no byte has crossed the wire.

## Why it exists

The ST-LINK/V2-1 is an STM32F103 bridging UART to USB through a small ring
buffer. It, not the 921600-baud UART, is the bottleneck and the source of the
flaky-link symptoms on this robot: under a sustained 200 Hz telemetry stream it
is the first thing to drop bytes. The GPIO UART has no bridge, no USB stack, no
ModemManager, and nothing in the path that can re-enumerate mid-trial.

## Wiring

The Nucleo end is USART6 either way. The Pi end is **uart2**, not the GPIO14/15
pair most Raspberry Pi documentation means by "the serial port" — GPIO14/15 is
uart0 and the WT901C IMU has it on this robot.

| Nucleo-F722ZE | | Raspberry Pi 5 |
|---|---|---|
| **D1** = PG14 (USART6_TX) | ──→ | pin **29** — GPIO5, uart2 RXD |
| **D0** = PG9 (USART6_RX) | ←── | pin **7** — GPIO4, uart2 TXD |
| any **GND** | ←──→ | pin **9** (GND) |

TX and RX are **crossed**. The ground wire is not optional. Both ends are 3.3 V
CMOS, so no level shifter — keep the Pi's 5 V pins away from it. Wires under
~20 cm; at 921600 baud on unshielded jumpers, length is what eventually costs
CRC errors.

Pins 7 and 29 are **not adjacent**: both are on the odd row (the one with
pin 1 = 3.3 V), pin 7 is 4th along and pin 29 is 15th. Pin 9 is GND and sits
directly beside pin 7, which is why it is the ground to use rather than pin 6.

Find D0/D1 on the Nucleo by the **silkscreen**, not by counting connector pins.
ST's tables put them at CN10 pin 16 and CN10 pin 14, useful as a cross-check,
but the printed labels are what to trust — connector numbering differs between
Nucleo-144 variants while the D-numbers do not.

**The IMU stays on pins 8/10** (GPIO14/15), pin 6 GND, pin 4 5 V. Unchanged.

## Pi setup (once, then reboot)

```bash
echo 'dtoverlay=uart2-pi5' | sudo tee -a /boot/firmware/config.txt
```

```bash
sudo systemctl disable --now serial-getty@ttyAMA0.service serial-getty@ttyAMA2.service
```

Remove `console=serial0,115200` from `/boot/firmware/cmdline.txt`; leave
`console=tty1` alone. That token matters for the **IMU's** port, not the
Nucleo's — `serial0` is uart0.

`python3 acc_robot.py linkcheck` checks all of the above and prints the exact
edit for whichever is missing.

## Identifying the motor constants

`calib motor` inside `acc_robot.py` prints `nan` for `MOTOR_KE` often enough to
be unusable, and never says why. Use **`motor_id.py`** instead — a stand-alone
tool that imports only the link layer from `acc_robot.py`, drives one motor at
a time in raw duty mode, and fits R and k_e rather than dividing point by
point:

```bash
python3 motor_id.py check     # link, current sensors, encoders — no motion
python3 motor_id.py all       # locked rotor -> R, then free spin -> k_e = k_t
python3 motor_id.py selftest  # validates the fitting maths, no robot needed
```

The dominant cause of `calib motor`'s `nan` is that `_arm()` never checks
`FLAG_ARMED`. `ctl_arm()` in the firmware refuses silently — it only writes a
line into the text queue — so a latched fault, a low bus or an encoder fault
leaves the routine driving a disarmed board, collecting nothing, and reporting
an empty list at the end. `motor_id.py` verifies the arm, prints whatever the
firmware said about it, and stops. It exits non-zero when it identifies
nothing.

Its `run_*.json` files hold every point, so a fit can be redone later with
`motor_id.py replay <file>`.

## Restoring this version

Copy both files back over `implementation/`, and keep the firmware's two copies
in sync — `implementation/acc_firmware.c` and
`implementation/cube_project/acc2027/Core/Src/acc_firmware.c` must stay
byte-identical:

```bash
cd "$(dirname "$0")/.." && cp gpio_uart_link/acc_firmware.c gpio_uart_link/acc_robot.py gpio_uart_link/motor_id.py . && cp acc_firmware.c cube_project/acc2027/Core/Src/acc_firmware.c
```

Then reflash the Nucleo — `CFG_LINK_UART` is compile-time.

## What differs from the USB version

**Firmware** — three functional changes; the USART6 driver path (GPIO init, DMA
streams, IRQ handlers) already existed and was correct, just unselected.

- `CFG_LINK_UART` = `LINK_USART6_HDR`.
- `CFG_LINK_BAUD` loses its `u` suffix so it can be stringified. Single use,
  assigned to a `uint32_t` field, so the value is unchanged.
- The boot banner reports the transport: `link=USART6 PG14/PG9 = D1/D0 (GPIO
  header) @ 921600 baud`. Without it a firmware/port mismatch is silent — the
  board talks to a header nobody is listening to, and the Pi reports "sent
  NOTHING", which reads like a dead board.

**Pi** — `MCU_LINK` (`"gpio"` / `"usb"` / `"auto"`) selects the transport;
`MCU_GPIO_PORTS` lists the candidate ttys; `linkcheck` gained the whole GPIO
failure set (uart2 overlay missing, kernel console, serial-getty, mini-UART at
921600) and its remedies are now transport-specific — the USB version's
ST-LINK solder-bridge procedure is actively wrong advice on three jumper wires.

## The one trap worth remembering

`MCU_GPIO_PORTS` is `("/dev/ttyAMA2",)` and deliberately does **not** list
`ttyAMA0` or `serial0` as fallbacks, and `MCU_LINK="gpio"` does not fall back
to USB. Both omissions are load-bearing.

`ttyAMA0` is the IMU's port. Listing it would let the Nucleo quietly open it
whenever uart2 was missing, and the result is not a clean failure — two readers
halve each other's byte stream, so the IMU and the STM32 **both** look like
they are producing garbage and neither looks like the culprit. A missing
`/dev/ttyAMA2` must be an error that names the absent `config.txt` line.

`check` fails if `IMU_PORT` and the STM32 link ever resolve to the same device.
It compares resolved paths rather than "are both on GPIO UARTs" — both being on
GPIO UARTs is the correct configuration here, so the naive test would fire on
every run.
