# R3 controller contract (PCB <-> firmware <-> host <-> CAD)

Revision 3 ("production prototype") replaces the 24 DYNAMIXEL servos with 24 brushed N20
gearmotors with hall quadrature encoders, driven by one custom controller board ("HandCtl").
This file is the interface every other piece is built against. Change it here first.

## Motors (one per joint, actuator id N = board channel N = `actuators[N-1]` in design/hand_spec.json)

- Waveshare DCGM-N20-12V-EN-200RPM: 12 V, 1:150 metal gearbox, 200 rpm no-load,
  locked-rotor torque >= 1.2 kg*cm (0.118 N*m), 3 mm D shaft, magnetic hall encoder 7 PPR on
  the motor shaft -> 1050 pulses = 4200 quadrature counts per output revolution (verify on the
  first motor received: vendors disagree, 7 vs 8 PPR; firmware constant COUNTS_PER_REV).
- Cable: 6-pin JST ZH 1.5 mm, both ends (the motor board carries a ZH 6-pin header). Pin order
  from the Waveshare pin-definition drawing (read 2026-12-19): M1, GND, ENC_A, ENC_B, VCC, M2.
  Double-ended ZH leads come straight and reversed: use straight (pin 1 to pin 1). Encoder powered from 3.3 V on this board.
- Capstan drum pitch radius 4.0 mm on every motor (was 6.0 on the servos).

## Board ("HandCtl", electronics/handctl/)

- MCU: Raspberry Pi RP2350B (QFN-80, 48 GPIO), 12 MHz crystal, W25Q128JV QSPI flash,
  USB-C (USB 2.0 FS device, CDC serial), BOOTSEL button, RUN button, SWD header.
- Drivers: 24 x TI DRV8876PWPR (HTSSOP-16), PH/EN mode (PMODE tied for PH/EN), all nSLEEP
  tied to DRV_SLEEP_N, all nFAULT wired-OR to DRV_FAULT_N. IPROPI of each driver -> its own
  resistor to GND sets ITRIP with a shared VREF (hardware cycle-by-cycle current limit, default
  ITRIP ~0.5 A per motor) and is also read through analog muxes for current/force sensing.
- Power in: 12 V, up to 10 A, XT30. Reverse-polarity protection, 10 A mini blade fuse, TVS,
  bulk capacitance. 3.3 V from a buck (AP63203) fed from 12 V, diode-OR'd with USB VBUS so the
  logic and encoders run from USB alone for flashing and bench tests (motors need 12 V).
- Hardware E-stop: a normally-closed E-stop connector that, when opened, forces DRV_SLEEP_N
  low independent of the firmware, and is also read by firmware on ESTOP_N.
- Form factor: 160 x 70 mm, 4-layer, 1.6 mm, JLCPCB rules. 4 x M3 mounting holes at (4,4),
  (156,4), (4,66), (156,66) mm from the lower-left corner. Components on the top side only,
  max height 12 mm. Motor connectors: 24 x JST ZH 6-pin vertical (B6B-ZR), 12 along each
  long edge (channels 1-12 on the bottom edge y=0 side, 13-24 on the top edge, left to right).
  USB-C on the left short edge, XT30 power and E-stop connector on the right short edge.

## RP2350B pin map (firmware must use exactly this)

| GPIO | Net | Notes |
|---|---|---|
| 0-15 | EN1-EN16 | PWM slices 0-7 A/B -> DRV8876 EN (channel n on GPIO n-1) |
| 16 | ENC_DATA | 74HC165 chain serial out (QH of the last chip) |
| 17 | ENC_CLK | 74HC165 CLK (all chips) |
| 18 | ENC_LOAD_N | 74HC165 SH/LD (all chips), low = parallel load |
| 19 | DIR_DATA | 74HC595 chain SER |
| 20 | DIR_CLK | 74HC595 SRCLK |
| 21 | DIR_LATCH | 74HC595 RCLK |
| 22 | DIR_OE_N | 74HC595 OE, 10k pull-up (outputs off at reset) |
| 23,24,25 | IMUX_S0..S2 | select lines shared by the three 74HC4051 current muxes |
| 26 | SLEEP_CMD | drives the shared DRV_SLEEP_N net through 1k (100k pull-down on DRV_SLEEP_N: drivers asleep until firmware sets GPIO26 high); the E-stop transistor pulls DRV_SLEEP_N low through the 1k and always wins. Firmware cannot read the real sleep state on this pin: read ESTOP_N (GPIO30) |
| 27 | DRV_FAULT_N | open-drain wired-OR, 10k pull-up |
| 28,29 | UART0 TX/RX | aux header (3.3 V) |
| 30 | ESTOP_N | high = E-stop open (stop), 10k pull-up, NC switch to GND |
| 31 | LED_STATUS | active-high LED |
| 32-39 | EN17-EN24 | PWM slices 8-11 A/B (channel n on GPIO n+15) |
| 40 | ADC0 IMUX0 | 74HC4051 #0 COM: channels 1-8 (mux input k-1 = channel k) |
| 41 | ADC1 IMUX1 | 74HC4051 #1 COM: channels 9-16 |
| 42 | ADC2 IMUX2 | 74HC4051 #2 COM: channels 17-24 |
| 43 | ADC3 VM_SENSE | 12 V rail through 10k/2.2k divider (x 5.545) |
| 44 | ADC4 IBUS_SENSE | INA180A2 (gain 50) on a 5 mOhm shunt in the 12 V feed: 0.25 V/A |
| 45 | spare | to aux header |
| 46,47 | I2C1 SDA/SCL | Qwiic expansion connector |

Shift-register bit orders (one sample = 48 encoder bits, one update = 24 direction bits):

- Encoders: after ENC_LOAD_N pulses low, the first bit read on ENC_DATA is bit 0 and each
  ENC_CLK rising edge advances one bit. Bit 2(n-1) = channel n ENC_A, bit 2(n-1)+1 = ENC_B.
- Directions: shift 24 bits MSB-first starting with channel 24, so after 24 SRCLKs and a
  latch, 595 output k (chip k/8, Q(k%8)) = channel k+1 PH. PH = 1 -> motor terminal M1 high ->
  drum turns in the "flex" (positive) direction. Firmware has a per-channel sign to fix wiring.

## Host protocol (USB CDC, 115200 nominal, newline-terminated ASCII, one reply line per command)

Replies start with `ok` or `err <reason>`; `Q` replies with one JSON object.

| Command | Meaning |
|---|---|
| `HOME [joint\|ALL]` | find each joint's extension hard stop at low current, set zero |
| `J <joint> <deg> [<deg_per_s>]` | move one joint (joint names as in hand_spec.json) |
| `M <joint>=<deg> ...` | move several joints together, synchronised to finish together |
| `P <pose> [<seconds>]` | go to a named pose from design/gestures.json |
| `GRIP <0..1>` | close toward the fist pose with a current ceiling set by strength |
| `LIMIT <joint> <mA>` | per-joint software current ceiling |
| `Q` | state: joint angles, targets, currents, faults, homed flags, bus V and A |
| `STOP` | hold current position; `ESTOP` disables drivers until `ENABLE` |
| `ENABLE` / `DISABLE` | driver sleep control |
| `SEQ <pose>:<s>,<pose>:<s>,...` | play a pose sequence |
| `CAL SAVE` / `CAL LOAD` | store/load per-joint signs, offsets, limits in flash |
| `VER` | firmware version, contract revision |
