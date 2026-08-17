# ezgoBridge

Raspberry Pi Pico firmware for a bridge controller between a picoControl RS485 animatronic vehicle network and a 2008–2011 E-Z-GO RXV golf cart drivetrain (Danaher 83A21102A motor controller).

Used in professional animatronic vehicles for live performance. Replaces an aging ATmega168-based system with full galvanic isolation, dual-core architecture, OLED status display, and a serial CLI for bench testing.

Disclaimer: Needless to say, this project and sources are not fit for any purpose. Don't try this at home. Making golf carts (or other vehicles) remote controlled can be bad for your health (and others) cause injuries, death, void warranties, brake laws etc. So, don't. Don't use in public, don't use this on public roads. 

---

## Hardware overview

### Platform

- **MCU**: Raspberry Pi Pico (RP2040), EarlePhilhower Arduino core, PlatformIO
- **Framework**: Arduino via `platform-raspberrypi` + `earlephilhower` board core
- **Dual-core**: Core 0 = all vehicle control (RS485, SPI, SSRs, steering). Core 1 = UI (CLI, OLED, LED updates)

### Isolation architecture

The board maintains three galvanically isolated domains:

| Domain | Ground reference | Powered by |
|---|---|---|
| Logic | LOGIC_GND (isolated) | TRN 3-1211 isolated DC-DC from CAT5 bus |
| EZGo / Danaher | GND_EZGO (chassis) | Danaher P3 (+5V reference output) |
| Steering motor | GND_MOTOR (floating) | EM-243C internal 5V (pin 11) |

Key isolation components:
- **ADM2587E** — isolated RS485 transceiver (isoPower, no external DC-DC needed on bus side)
- **ADUM241D** — quad digital isolator for MCP4251 SPI (3 forward + 1 reverse channel)
- **ADUM241D** — second instance for EM-243C steering control (3 forward + 1 reverse for FAULT)
- **AQY212GS** — PhotoMOS SSRs ×4 for Danaher signal inputs (60V/1A, SOP4)
- **AQY232S** — PhotoMOS SSR ×1 for EM brake bypass (60V/2A, SOP4)
- **TLP181 / PC817** — optocoupler for Danaher 5V presence detection (GP28)

### Danaher controller interface

The Danaher 83A21102A uses ratiometric potentiometer inputs and dry-contact switch inputs — **not** CAN bus or serial. All signals are low-voltage and low-current.

| Danaher pin | Function | Interface |
|---|---|---|
| P1 | Key switch (pull to GND = key on) | SSR_KEY (AQY212GS) |
| P3 | +5V reference output | MCP4251 VDD + ADUM241D VCC2 |
| P4 | GND reference | MCP4251 VSS + ADUM241D GND2 |
| P7 | Brake wiper voltage input | MCP4251 W1 (brake channel) |
| P9 | Throttle wiper voltage input | MCP4251 W0 (throttle channel) |
| P12 | Forward switch (pull to GND) | SSR_FORWARD (AQY212GS) |
| P19 | Pedal switch (pull to GND = throttle pedal pressed) | SSR_DRIVE (AQY212GS) |
| P20 | Reverse switch (pull to GND) | SSR_BACK (AQY212GS) |

The electromagnetic parking brake coil is controlled entirely by the Danaher internally via P2. The board does not switch the brake coil directly. The EM brake bypass circuit (SSR_EMBRAKE, AQY232S) is in series with a physical NC emergency stop button, outside the control box.

### MCP4251-503 digipots

Dual 5kΩ / 128-step digipots. Driven by bit-bang SPI (not hardware SPI — avoids RP2040 Core 0 lockup risk). Both pots share the same CS line.

| Channel | Wiper | Idle position | Active position |
|---|---|---|---|
| W0 (pot 0) | Throttle | 117 (TOPVALUE, ~4.65V at P9) | 10 (~0.39V, full throttle) |
| W1 (pot 1) | Brake | 117 (idle, brake off) | 50 (active regen brake) |

TOPVALUE = 117 was empirically determined for this specific cart. Stored as a constant in `config.h`. Both `/SHDN` and `/WP` pins are pulled high to VDD (Danaher P3) — never assert these.

### EM-243C steering motor driver

Electromen EM-243C, 12–48V, up to 50A. Controlled via FW + BW + PWM (sign/magnitude). Pico GPIO drives the EM-243C directly (3.3V logic is within the EM-243C's threshold — confirmed working in field).

FAULT output (pin 10) is NPN open-collector, pulled up to EM-243C pin 11 (+5V, 10mA) on the motor side of the isolation barrier.

### CAT5 wiring convention

| Pin | Pair | Signal |
|---|---|---|
| 1 | Pair 3 | RS485 B |
| 2 | Pair 3 | RS485 A |
| 3 | Pair 2 | VCC (bus power, ~12V) |
| 4 | Pair 1 | Spare |
| 5 | Pair 1 | Spare |
| 6 | Pair 2 | GND |
| 7 | Pair 4 | Spare |
| 8 | Pair 4 | Spare |

Dual RJ45 sockets wired in parallel for daisy-chain. Power selection jumper (JP1) allows switching between CAT5 bus power and an external terminal block.

---

## Pin assignments

| GP | Physical | Function | Notes |
|---|---|---|---|
| GP0 | 1 | UART0 TX → ADM2587E TXD | RS485 transmit |
| GP1 | 2 | UART0 RX ← ADM2587E RXD | RS485 receive |
| GP2 | 4 | RS485 DE/~RE | LOW = receive (default) |
| GP3 | 5 | spare | |
| GP4 | 6 | I2C0 SDA | OLED SSD1306 |
| GP5 | 7 | I2C0 SCL | OLED SSD1306 |
| GP6 | 9 | LED green | RS485 link activity |
| GP7 | 10 | LED yellow | Drive mode active |
| GP8 | 11 | UART1 RX | CRSF/ELRS option (header only) |
| GP9 | 12 | UART1 TX | CRSF/ELRS option (header only) |
| GP10 | 14 | SPI0 SCK (bit-bang) | → ADUM241D ch1 → MCP4251 SCK |
| GP11 | 15 | SPI0 MOSI (bit-bang) | → ADUM241D ch2 → MCP4251 SDI |
| GP12 | 16 | SPI0 MISO (bit-bang) | ← ADUM241D ch4 ← MCP4251 SDO |
| GP13 | 17 | SPI0 CS (bit-bang) | → ADUM241D ch3 → MCP4251 /CS |
| GP14 | 19 | SSR_KEY | Danaher P1 (key on) |
| GP15 | 20 | SSR_FORWARD | Danaher P12 (forward) |
| GP16 | 21 | SSR_BACK | Danaher P20 (reverse) |
| GP17 | 22 | SSR_DRIVE | Danaher P19 (throttle pedal switch) |
| GP18 | 24 | SSR_EMBRAKE | EM brake bypass (AQY232S, 2A) |
| GP19 | 25 | STEER_PWM | → ADUM241D → EM-243C pin 9 |
| GP20 | 26 | STEER_DIR | → ADUM241D → EM-243C pin 6/7 |
| GP21 | 27 | STEER_EN | → ADUM241D → EM-243C enable |
| GP22 | 29 | STEER_FAULT | ← ADUM241D ← EM-243C pin 10 |
| GP26 | 31 | LED red | Fault / timeout |
| GP27 | 32 | LED blue | Steering active |
| GP28 | 34 | PWR_DETECT | Optocoupler: LOW = Danaher 5V present |
| VSYS | 39 | 5V in | From TRN 3-1211 isolated DC-DC |
| 3V3 | 36 | 3.3V out | Powers ADM2587E, ADUM241D ×2, OLED |

---

## Control logic

### RS485 protocol

Dynamixel-compatible packet format:

```
FF FF [id] [length] [instruction] [channel] [value] [checksum]
checksum = ~(id + length + instruction + channel + value) & 0xFF
```

| Address | Purpose |
|---|---|
| 18 (0x12) | Drive commands |
| 22 (0x16) | Steering commands |

Baud rate: 57600. Packets arrive at 20Hz. Timeout: 500ms without valid packet → safe state.

### Drive command mapping (ID 18)

| Channel | Value | FWD SSR | BACK SSR | DRIVE SSR | EMBRAKE SSR | Throttle wiper | Brake wiper |
|---|---|---|---|---|---|---|---|
| 03 | 1–255 | ON | OFF | ON | ON | 117→10 (ramp) | 117 |
| 01 | 1–255 | OFF | ON | ON | ON | 117→10 (ramp) | 117 |
| 02 | any | OFF | OFF | OFF | OFF | 117 (ramp to idle) | 117 |
| other | any | OFF | OFF | OFF | OFF | 117 (ramp to idle) | 50 |

KEY SSR is always ON after startup. Throttle wiper ramps 1 step/ms (soft start/stop).

### Steering command mapping (ID 22)

| Channel | Value | Result |
|---|---|---|
| 03 | 0–255 | Mapped to −255..+255; deadband ±5; drives EM-243C FW/BW/PWM |

### HPD protection sequence

The Danaher performs a High Pedal Disable (HPD) check at startup. Violating this causes a silent latch fault (rapid LED flash on the Danaher). The firmware enforces:

1. Throttle wiper set to TOPVALUE (idle) **before** key SSR closes
2. Direction SSR (FWD or BACK) closes **before** DRIVE or EMBRAKE SSR
3. DRIVE and EMBRAKE SSRs will **not** close unless a direction SSR is already active

### Timeout / fault behaviour

On 500ms RS485 timeout: throttle ramps to idle, brake wiper → 50, all drive SSRs open, fault LED on. Recovery is automatic when link is re-established and PWM has ramped to zero.

### SSR polarity

SSRs are **active HIGH** (opposite of the original ATmega relay board which was active LOW via optocoupler). `HIGH` on GPIO = SSR conducts = Danaher input pulled to GND_EZGO.

### EZGo power detection and MCP init

GP28 reads an optocoupler output. When Danaher P3 (+5V) is present, the optocoupler conducts and GP28 reads LOW. The MCP4251 init sequence is non-blocking:

1. **WAIT_SETTLE** (100ms) — allow ADUM241D VCC2 to stabilise
2. **WRITE_VERIFY** — bit-bang probe: write 64 to both wipers, read back, verify match
3. **SET_WIPERS** — set both wipers to TOPVALUE
4. **WAIT_KEY** (80ms) — settle before asserting KEY SSR
5. **SET_DIRECTION** — assert FWD SSR, set `v_ezgoPresent = true`

On failure: up to 3 retries with 100ms settle between each. On max retries: `MCP_FAILED` state, system continues running for RS485 and steering.

**All SPI is bit-bang** — hardware SPI (`SPI.begin()` / `SPI.transfer()`) has been found to block Core 0 indefinitely when the ADUM241D VCC2 is not stable. Bit-bang at ~50kHz is used throughout and is reliable.

---

## Dual-core architecture

| Core | Responsibilities | Must not |
|---|---|---|
| Core 0 | RS485 poll, MCP4251 SPI, SSR outputs, steering PWM, state machine, safety watchdog | Call Serial, Wire (I2C), delay() |
| Core 1 | CLI (USB serial), OLED updates, LED blink animations, self-test | Touch SPI or SSR pins directly |

Inter-core communication:
- **Core 1 → Core 0**: commands via `rp2040.fifo.push()` (packed uint32, upper byte = command type)
- **Core 0 → Core 1**: debug messages via `rp2040.fifo.push()` from Core 0 (upper byte `0xDB`)
- **Status**: `volatile` shared variables (single-word writes, atomic on RP2040)

Core 0 signals readiness to Core 1 by pushing `0xFFFFFFFF` to the FIFO. Core 1 blocks on this before starting Serial and OLED.

---

## File structure

```
ezgoBridge/
├── platformio.ini          board = rpico, earlephilhower core
├── README.md               this file
├── CONTEXT.md              design decisions, discussion history, handoff notes
├── src/
│   └── main.cpp            all firmware — Core 0 + Core 1 + CLI + state machine
└── include/
    ├── config.h            all pin definitions and tuning constants
    ├── mcp4251.h           bit-bang MCP4251 driver (no hardware SPI)
    ├── dynamixel.h         RS485 Dynamixel packet parser (UART0 = Serial1)
    └── display.h           SSD1306 128×32 OLED wrapper
```

---

## CLI commands

Connect via USB serial at 115200 baud. Available from first boot regardless of EZGo power state.

| Command | Description |
|---|---|
| `?` | Help |
| `s` | Full status dump |
| `v` | GP28 voltage detect status + MCP init state |
| `t <0-127>` | Set throttle wiper directly |
| `b <0-127>` | Set brake wiper directly |
| `f` | Assert forward SSR |
| `r` | Assert reverse SSR |
| `n` | Neutral (both direction SSRs off, brake idle) |
| `d` | Active brake (brake wiper → 50) |
| `k <0\|1>` | Key SSR off/on |
| `e <0\|1>` | EM brake SSR off/on |
| `p <0-255>` | Steer PWM value |
| `l <0\|1>` | Steer direction (0=rev, 1=fwd) |
| `x` | Steer stop |
| `L` | Blink all LEDs (self-test) |
| `T` | Run full self-test sequence |
| `M` | RS485 raw monitor mode (any key to exit) |
| `R` | Force safe state |

---

## LED indicators

| LED | Colour | Meaning |
|---|---|---|
| GP6 | Green | Toggles on every received drive packet (ID 18). Off on timeout |
| GP7 | Yellow | Drive mode active (DRIVE SSR closed) |
| GP26 | Red | Fault / RS485 timeout / steer fault |
| GP27 | Blue | Steering motor active |
| GP25 | — | Pico onboard LED (heartbeat / not currently used) |

RJ45 sockets have built-in LEDs driven by PNP transistors from TX/RX signal lines — flash briefly on RS485 bit activity.

---

## OLED display layout (128×32)

```
485:OK EZ:OK
DRIVE  FW
PWM:128 ST:0
TH:117 BR:50
```

Line 1: RS485 link status + EZGo 5V presence + timeout flag
Line 2: Drive mode + active direction SSRs
Line 3: PWM ramp value + steering value
Line 4: Throttle and brake wiper positions (or `NO EZGO PWR` if Danaher not powered)

---

## Tuning constants (config.h)

| Constant | Default | Description |
|---|---|---|
| `TOPVALUE` | 117 | Throttle/brake wiper idle position — empirically tuned for this cart |
| `BRAKE_ACTIVE_VALUE` | 50 | Brake wiper position for active regen braking |
| `TIMEOUT_MS` | 500 | RS485 link timeout in milliseconds |
| `STEER_DEADBAND` | 5 | ±counts deadband on steering value |
| `STEER_PWM_FREQ` | 20000 | EM-243C PWM frequency (Hz) |
| `MCP_SETTLE_MS` | 100 | Wait after EZGo power detected before SPI probe |
| `MCP_KEY_SETTLE_MS` | 80 | Wait after SPI ready before asserting KEY SSR |
| `MCP_MAX_RETRIES` | 3 | Max SPI probe retries before MCP_FAILED |
| `BB_HALF_US` | 10 | Bit-bang SPI half-period (µs) → ~50kHz |

---

## Dependencies

```ini
lib_deps =
    adafruit/Adafruit SSD1306 @ ^2.5.7
    adafruit/Adafruit GFX Library @ ^1.11.9
```

No external library for MCP4251 — driven directly via bit-bang SPI in `mcp4251.h`.

---

## Known issues and notes

- **Hardware SPI blocks Core 0**: `SPI.begin()` and `SPI.transfer()` hang indefinitely when the ADUM241D VCC2 is not powered. All MCP4251 communication uses bit-bang SPI only.
- **TOPVALUE must be set before Danaher powers up**: violating the HPD sequence causes a silent latch fault. The MCP init state machine enforces this.
- **SSR polarity is inverted** from the original ATmega relay board: `HIGH` = SSR on (original was `LOW` = relay on).
- **Brake resistor integrity**: the Danaher brake resistor (~10–15Ω ceramic wirewound) must be intact. A broken connector caused extended debugging in a previous system. Monitor P21 continuity at startup if unexplained throttle faults occur.
- **CRSF/ELRS input** (GP8/GP9) is provisioned as a header but not implemented in firmware. Could replace or supplement RS485 for direct radio control.