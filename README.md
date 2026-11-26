# ezgoBridge

Raspberry Pi Pico firmware for a bridge controller between a picoControl RS485 animatronic vehicle network and a 2008–2011 E-Z-GO RXV golf cart drivetrain (Danaher 83A21102A motor controller).

Used in professional animatronic vehicles for live performance. Replaces an aging ATmega168-based system with full galvanic isolation, dual-core architecture, OLED status display, and a serial CLI for bench testing.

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
| P19 | Pedal switch (pull to GND = pedal switch closed while driving) | SSR_THROTTLE (AQY212GS, GP17) |
| P20 | Reverse switch (pull to GND) | SSR_BACK (AQY212GS) |

The electromagnetic parking brake coil is controlled entirely by the Danaher internally via P2. The board does not switch the brake coil directly. The EM brake bypass circuit (SSR_EMBRAKE, AQY232S) is in series with a physical NC emergency stop button, outside the control box.

### MCP4251 digipots (throttle + brake)

Dual digipot on the shared bit-bang SPI bus (one CS). Total resistance 5 kΩ. Powered from Danaher P3 (+5 V, measured 4.93 V stable, no sag), so **it only exists once the Danaher is awake** — see [start-up sequence](#start-up-sequence).

**Measured on the bench (important, differs from first assumptions):**

- The fitted part is marked MCP4251 but **behaves as 8-bit** (wiper 0..256): 127 → 2.45 V, 256 → 4.9 V at a 4.93 V reference. `MCP_BITS 8` in `config.h`.
- The new board is wired **opposite to the original throttle board** (A = +5 V, B = GND, so V rises with code). The original board had B = +5 V, A = GND (V falls with code). `MCP_OUTPUT_INVERT 1` makes the driver write `N − code`, so every value in the firmware, CLI and logs keeps the **original meaning**.
- The Danaher wants *low* volts at rest and *high* volts when pressed (Curtis RXV guide): throttle 0.35–0.5 V at rest to ≤ 4.8 V; brake 0.38–0.56 V at rest to 4.5–4.8 V. Wiper below 0.35 V or above 4.8 V is a wiper fault. Wrong polarity was the root cause of the Danaher fault states during bring-up.

| Name | Original sketch (0–127 scale) | Now (0–256 wiper) | Volts at P9/P7 (4.93 V ref) | Meaning |
|---|---|---|---|---|
| `TOPVALUE` | 117 | 236 | ≈ 0.39 V | throttle idle, brake released |
| `BRAKE_ACTIVE_VALUE` | 50 | 101 | ≈ 3.0 V | brake "pressed" (active brake) |
| `THROTTLE_FULL_VALUE` | 10 | 20 | ≈ 4.55 V | full throttle |

`ORIG_TO_WIPER(c) = (c·256 + 63) / 127` maps original-sketch values onto the chip range, exactly as the original library did with `scale = 127`.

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
| GP3 | 5 | PIN_SWITCH_IN | NC emergency / spare switch, INPUT_PULLUP |
| GP4 | 6 | I2C0 SDA | OLED SSD1306 |
| GP5 | 7 | I2C0 SCL | OLED SSD1306 |
| GP6 | 9 | LED green | RS485 link activity |
| GP7 | 10 | LED yellow | Drive mode active |
| GP8 | 11 | UART1 RX | CRSF/ELRS option (header only) |
| GP9 | 12 | UART1 TX | CRSF/ELRS option (header only) |
| GP10 | 14 | SCK (bit-bang) | → ADUM241D ch1 → MCP4251 SCK |
| GP11 | 15 | MOSI (bit-bang) | → ADUM241D ch2 → MCP4251 SDI |
| GP12 | 16 | MISO (bit-bang) | ← ADUM241D ch4 ← MCP4251 SDO |
| GP13 | 17 | CS (bit-bang) | → ADUM241D ch3 → MCP4251 /CS |
| GP14 | 19 | SSR_KEY | Danaher P1 (key on) |
| GP15 | 20 | SSR_FORWARD | Danaher P12 (forward) |
| GP16 | 21 | SSR_BACK | Danaher P20 (reverse) |
| GP17 | 22 | SSR_THROTTLE | Danaher P19 (throttle pedal switch) |
| GP18 | 24 | SSR_EMBRAKE | EM brake bypass (AQY232S, 2A) |
| GP19 | 25 | STEER_PWM | → ADUM241D → EM-243C pin 9 |
| GP20 | 26 | STEER_DIR | → ADUM241D → EM-243C pin 6/7 |
| GP21 | 27 | STEER_EN | → ADUM241D → EM-243C enable (active LOW, `STEER_EN_ACTIVE_LOW`) |
| GP22 | 29 | STEER_FAULT | ← ADUM241D ← EM-243C pin 10 |
| GP26 | 31 | LED red | Fault / timeout |
| GP27 | 32 | LED blue | Steering active |
| GP28 | 34 | PWR_DETECT | Optocoupler: LOW = Danaher 5V present (also read as ADC for the `v` command) |
| VSYS | 39 | 5V in | From TRN 3-1211 isolated DC-DC |
| 3V3 | 36 | 3.3V out | Powers ADM2587E, ADUM241D ×2, OLED |

---

---

## Start-up sequence

![Start-up timing](figures/startup_timing.svg)

Principles (all verified on the cart):

1. **The RS485 link owns the KEY SSR.** First valid packet → BACK off, KEY on, FORWARD on (the original sketch started "in reverse option 1" for the same reason: to be in a defined direction when the Danaher wakes). KEY only opens on a 500 ms RS485 timeout. It never depends on the Danaher 5 V, because that 5 V only exists *after* KEY is closed and the EZGo main power is on (chicken-and-egg found on the bench).
2. **The 5 V detect only (re)initialises the digipot.** GP28 LOW (P3 present) while the digipot is not initialised → `triggerMcpInit()`. Loss of 5 V only marks the digipot as uninitialised; it never switches anything off.
3. **Init is non-blocking** (`tickMcpInit`, Core 0):

| State | Time | Action |
|---|---|---|
| `MCP_WAIT_SETTLE` | 15 ms (`MCP_SETTLE_MS`) | let P3 / ADUM VCC2 settle |
| `MCP_WRITE_VERIFY` | ~1 ms | `probe(TOPVALUE, TOPVALUE)`: write the idle value to both wipers, read each back (bit-bang, up to `MCP_MAX_RETRIES` = 3) |
| `MCP_SET_WIPERS` | 1 tick | set both wipers to idle again, update mirrors |
| `MCP_WAIT_KEY` | 100 ms (`MCP_KEY_SETTLE_MS`) | settle, **KEY not touched** (original: `delay(100)`) |
| `MCP_SET_DIRECTION` | 1 tick | `setDirection(1)` only if KEY is on; `v_ezgoPresent = true` |
| `MCP_FAILED` | retry after 2 s (`START_RETRY_MS`) | RS485 + steering keep running; drive stays disabled |

Detect → first idle write ≈ 18–21 ms. Between P3 appearing and the first write, the MCP sits at its power-up mid-scale (~2.5 V on both channels). The original board had the same window (≥ 100 ms) and the Danaher tolerated it; the Danaher start-up checks (Curtis guide p. 90) run over the first second of key-on: brake clunk, reverse alarm 100 ms, charger inhibit, **throttle switch must be open**, **throttle position sensor must read 0 %**.

---

## Control logic

### RS485 protocol

Dynamixel-compatible packet format:

```
FF FF [id] [length] [instruction] [channel] [value] [checksum]
checksum = ~(id + length + instruction + channel + value) & 0xFF
```

Baud 57600, packets at ~20 Hz, timeout 500 ms (`TIMEOUT_MS`).

### Command structure

#### 1. RS485 packets (instruction 0x03 = write, `data[1]` = channel, `data[2]` = value)

| ID | Channel | Value | Direction SSR | P19 pedal SSR | EMBRAKE SSR | Throttle wiper | Brake wiper |
|---|---|---|---|---|---|---|---|
| 18 | 3 | 1–255 | FORWARD on (`setDirection(1)`) | on | on | idle → full, ramp 1 step/ms | idle (released) |
| 18 | 1 | 1–255 | REVERSE on (`setDirection(-1)`) | on | on | idle → full, ramp 1 step/ms | idle (released) |
| 18 | 2 | >0 | both off | off | off | ramp to idle | idle (released) |
| 18 | other / 0 | any | unchanged | off | off | ramp to idle | `BRAKE_ACTIVE_VALUE` (active brake) |
| 22 | 3 | 0–255 | – | – | – | – | steering setpoint = map(v, 0..255, −255..255), deadband ±5 |

Each drive packet toggles the green LED. Original-sketch naming: channel 3 = "backwards" → `reverseRelay(1)` → FORWARD relay on; the firmware keeps that mapping. The idle state of the sender is the active-brake command. The role of SSR_EMBRAKE (GP18) is currently "mirrors drive"; its original purpose is not fully confirmed.

#### 2. Core 1 → Core 0 FIFO commands (`rp2040.fifo`, uint32: upper byte = type, lower 24 bits = argument)

| Code | Command | Argument |
|---|---|---|
| 0x01 | `CMD_SET_THROTTLE_WIPER` | wiper 0..256 |
| 0x02 | `CMD_SET_BRAKE_WIPER` | wiper 0..256 |
| 0x03 | `CMD_SET_DIRECTION` | 1 fwd, 0xFF rev, 0 neutral |
| 0x04 | `CMD_SET_BRAKE_MODE` | 0 neutral, 1 drive, 0xFF active brake |
| 0x05 | `CMD_SET_STEER` | steer value + 512 offset |
| 0x06 | `CMD_SET_STEER_PWM` | 0–255 |
| 0x07 | `CMD_SET_STEER_DIR` | 0 / 1 |
| 0x08 | `CMD_SET_STEER_EN` | 0 / 1 |
| 0x09 | `CMD_SSR_KEY` | 0 / 1 |
| 0x0A | `CMD_SSR_EMBRAKE` | 0 / 1 |
| 0x0B | `CMD_SAFE_STATE` | – |
| 0x0C | `CMD_INIT_MCP` | – (force digipot init) |
| 0x0D | `CMD_ADC_GP28` | – (result in `v_gp28_mV`/`v_gp28_done`) |
| 0x0E | `CMD_MANUAL_HOLD` | 1 hold manual wiper values, 0 release |
| 0x0F | `CMD_READ_WIPERS` | – (result in `v_rbW0/v_rbW1/v_rb_done`) |

#### 3. Core 0 → Core 1 debug words (upper byte 0xDB)

`DBG_MCP_START 01`, `SPI_OK 02`, `SPI_FAIL 03`, `WIPER0/1_OK/FAIL 04–07`, `MCP_DONE 08`, `MCP_TIMEOUT 09`, `EZGO_DETECTED 10`, `EZGO_LOST 11`, `STATE_ACTIVE 20`, `STATE_FAULT 21`, `STATE_RECOVER 22`, `SETTLE_DONE 30`, `START_SEQ 40` ("RS485 data valid -> KEY SSR + start direction ON"). Printed on Core 1 as `[C0]` lines with ms timestamps.

#### 4. USB CLI (115200 baud, Core 1)

| Cmd | Description |
|---|---|
| `?` | help |
| `s` | full status dump |
| `v` | GP28 analog mV (bar graph + raw) and MCP init state (0..8) |
| `t <0-256>` | set throttle wiper (sets manual hold) |
| `b <0-256>` | set brake wiper (sets manual hold) |
| `w` | read both wipers back from the chip (logical values) |
| `m <0\|1>` | manual hold off/on (stops ramp/brake writes overwriting `t`/`b`) |
| `g [ms]` | periodic log line, `g` alone toggles; format below |
| `f` / `r` / `n` | forward / reverse / neutral |
| `d` | active brake |
| `k <0\|1>` | KEY SSR |
| `e <0\|1>` | EMBRAKE SSR |
| `p <0-255>` / `l <0\|1>` / `x` | steer PWM / direction / stop |
| `L` / `T` | LED blink / full self-test sweep (releases hold afterwards) |
| `M` | RS485 raw monitor (stub, not implemented) |
| `R` | force safe state |

Log line: `[LOG ms] link to GP28 5V init | KEY FWD REV THR EMB | TH BR pwm mode hold`.

### Drive state machine

`v_state`: 0 idle (waiting for first packet) → 1 active → 2 fault/timeout. On timeout the setpoint is forced to 0 and `safeStateCore0()` runs once the PWM has ramped to 0. Recovery is automatic when the link returns and PWM is 0.

### SSR polarity

SSRs are **active HIGH** (original relay board was active LOW). All SSR pins are driven LOW before `pinMode(OUTPUT)` at boot.

### Bit-bang SPI only

Hardware SPI blocks Core 0 indefinitely when the ADUM241D VCC2 is unpowered. Bit-bang at ~50 kHz (`BB_HALF_US` = 10) is used throughout; a write takes ≈ 0.3 ms, a stuck MISO only produces a failed probe.

---

## Dual-core architecture

![Core mapping](figures/core_mapping.svg)

| Core | Responsibilities | Must not |
|---|---|---|
| Core 0 | RS485 poll, MCP4251 SPI, SSR outputs, steering PWM, state machine, safety timeout, GP28 ADC | Serial, Wire (I²C), delay(), blocking waits |
| Core 1 | CLI (USB), OLED, LEDs, logging, self-test | touch SPI or SSR pins directly |

Core 0 signals readiness with `0xFFFFFFFF`; Core 1 blocks on it before starting Serial and OLED.

## Software structure

![Software structure](figures/software_structure.svg)

```
ezgoBridge/
├── platformio.ini          env pico, board rpico, earlephilhower core
├── README.md               this file
├── CONTEXT.md              findings, history and handover notes
├── figures/
│   ├── startup_timing.svg
│   ├── core_mapping.svg
│   └── software_structure.svg
├── src/
│   └── main.cpp            Core 0 + Core 1 + CLI + state machines
└── include/
    ├── config.h            pins, MCP polarity/resolution, tuned values, timeouts
    ├── mcp4251.h           bit-bang MCP4251 driver (logical <-> physical mapping)
    ├── dynamixel.h         RS485 Dynamixel packet parser (Serial1)
    └── display.h           SSD1306 128×32 wrapper
```

---

## Safety and critical-path analysis (failures)

**Critical path (RS485 byte → motion):** UART0 byte → `DynamixelPoll` (1 ms tick) → `onDynamixelPacket` → `setDirection`/`setBrakeMode` (SSR) → ramp (1 ms/step) → `setThrottleWiper` → bit-bang SPI (~0.3 ms) → MCP → Danaher P9. Nothing on this path blocks (no Serial, I²C, delay); all UI work is on Core 1.

**Stop path:** 500 ms without a valid packet → throttle setpoint 0 → ramp to 0 (≤ 256 ms) → `safeStateCore0()`: wipers idle/active brake, direction + pedal + EMBRAKE off, steering 0, **KEY off**. Worst case from last packet to KEY off ≈ 0.75 s.

| # | Failure | Detection | Software response | Residual risk / note |
|---|---|---|---|---|
| 1 | RS485 link lost (cable, picoControl down) | `rs485.isTimedOut()` (500 ms) | ramp down, safe state, KEY off, red LED, state 2; auto recovery when data returns and PWM = 0 | Up to ~0.75 s of last command; steering also ramped to 0 |
| 2 | Corrupt / foreign packets | checksum + ID filter in `DynamixelReader` | ignored; timeout continues to run | – |
| 3 | EZGo main power off, our logic on | GP28 stays HIGH | KEY still closes on valid data; digipot never initialised, `v_ezgoPresent` false → drive commands do not write wipers or close drive SSRs | Safe: no drive without a verified digipot |
| 4 | Danaher 5V appears later / returns after loss | GP28 LOW & digipot not initialised | `triggerMcpInit()` (does not touch KEY) | MCP sits at mid-scale ≈ 20 ms before first write (hardware window) |
| 5 | 5V lost while running | GP28 HIGH | digipot marked uninitialised, nothing switched off; mid-init → abort to IDLE | Drive disabled until re-init |
| 6 | Digipot probe fails (bad SPI, ADUM VCC2) | readback mismatch | 3 retries, then `MCP_FAILED`; retry every 2 s; RS485 + steering continue | Cart stays undriveable; check `v`, `w` |
| 7 | Wrong wiper polarity / range | Danaher fault LED (not detectable by firmware) | config: `MCP_OUTPUT_INVERT`, `MCP_BITS` | Re-verify after any hardware change (see CONTEXT.md) |
| 8 | Danaher HPD / sequencing fault (pedal switch closed at power-up) | not detectable by firmware | P19 SSR stays open at init and in neutral/brake; closed only in drive mode, which needs `v_ezgoPresent` and a direction SSR | Recovers when switch open ≥ 250 ms (Curtis guide) |
| 9 | Throttle zero-check fault (TPS > 9 % with switch open) | not detectable | wipers written to idle in probe and set step | Wrong `TOPVALUE` shows up here |
| 10 | Steering driver FAULT (GP22 low) | `v_steerFault` (GP22) | **reported only** (red LED, status); steering output is not cut | Open item: decide whether to zero steering on fault |
| 11 | ADUM241D VCC2 lost (EM-243C side) | – | outputs default HIGH (CS deselected = safe; FW/BW/PWM all high, check EM-243C behaviour) | Unverified on real motor |
| 12 | Core 0 firmware hang / crash | **none (no hardware watchdog)** | – | Open item: enable RP2040 watchdog fed only by Core 0 loop; SSR outputs stay in last state |
| 13 | Pico reset / brown-out | boot | SSR pins LOW before OUTPUT → all open → Danaher off | Safe by default |
| 14 | Manual CLI hold left on | `hold` in log line | `safeStateCore0()` clears hold; self-test releases it | Bench use only |
| 15 | Broken brake-resistor connector | not monitored | – | Open item: continuity check on Danaher P21 |

---

## LED indicators

| LED | Colour | Meaning |
|---|---|---|
| GP6 | Green | Toggles on every received drive packet (ID 18). Off on timeout |
| GP7 | Yellow | Drive mode active (P19 pedal SSR closed) |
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

## OLED display layout (128×32)

```
485:OK EZ:OK
DRIVE  FW
PWM:128 ST:0
TH:236 BR:236
```

Line 1: RS485 link + EZGo 5 V presence + timeout flag. Line 2: drive mode + direction SSRs. Line 3: PWM ramp + steering. Line 4: throttle / brake wiper (logical, 0..256) or `NO EZGO PWR`.

---

## Tuning constants (`config.h` / `main.cpp`)

| Constant | Default | Description |
|---|---|---|
| `MCP_BITS` | 8 | digipot resolution (8 → wiper 0..256; measured) |
| `MCP_OUTPUT_INVERT` | 1 | A=+5V/B=GND wiring; keeps original value meaning |
| `TOPVALUE` | 236 (orig 117) | idle, ≈ 0.39 V |
| `BRAKE_ACTIVE_VALUE` | 101 (orig 50) | active brake, ≈ 3.0 V |
| `THROTTLE_FULL_VALUE` | 20 (orig 10) | full throttle, ≈ 4.55 V |
| `TIMEOUT_MS` | 500 | RS485 timeout |
| `LOOP_INTERVAL_MS` | 1 | Core 0 tick |
| `STEER_DEADBAND` | 5 | steering deadband |
| `STEER_PWM_FREQ` | 20000 | EM-243C PWM (Hz) |
| `STEER_EN_ACTIVE_LOW` | 1 | GP21 LOW enables EM-243C |
| `THROTTLE_SW_INVERT` | 0 | test option only; inverted P19 did not help |
| `MCP_SETTLE_MS` | 15 | wait after 5 V detected |
| `MCP_KEY_SETTLE_MS` | 100 | wait after wipers set |
| `MCP_MAX_RETRIES` | 3 | probe retries |
| `START_RETRY_MS` | 2000 | retry after failed init |
| `BB_HALF_US` | 10 | bit-bang half period (µs) |

---

## Dependencies

```ini
lib_deps =
    adafruit/Adafruit SSD1306 @ ^2.5.7
    adafruit/Adafruit GFX Library @ ^1.11.9
```

---

## Status and known issues

- **System tested and fully working on the cart** (Nov 2026) with the configuration above.
- Danaher LED flash codes (slow vs rapid) are not documented in the Curtis guide; the mapping to HPD / throttle-zero faults is an unconfirmed reading.
- SSR_EMBRAKE (GP18): currently mirrors drive; original role not confirmed.
- No hardware watchdog (analysis row 12).
- Not implemented: runtime-adjustable `TOPVALUE`, brake-resistor continuity check, CRSF/ELRS input (GP8/GP9), WiFi panel, RS485 monitor (`M` is a stub).
- See `CONTEXT.md` for history, lessons and rejected ideas.
