# ezgoBridge — Design Context, Findings and Handover

This document records the design decisions, reasoning, and lessons learned during the development of the ezgoBridge system. It is intended to accompany the source files and README to give a future developer (or a returning developer) full context on *why* things are done the way they are.


**Status (26 Nov 2026): tested and fully working on the cart.** Part A below = findings and history of the bring-up (newest knowledge, read this first). Part B = original design context (still valid except where marked superseded). The README holds the current specification, figures and failure analysis.

---

# Part A — Bring-up findings and history

## A1. Final working configuration (the "golden" settings)

| Item | Value | Why |
|---|---|---|
| Digipot | behaves as 8-bit, wiper 0..256 (`MCP_BITS 8`) | measured: 127 → 2.45 V, 256 → 4.9 V at 4.93 V ref |
| Polarity | `MCP_OUTPUT_INVERT 1` | new board has A=+5V/B=GND, original had B=+5V/A=GND |
| Idle (`TOPVALUE`) | 236 → ≈ 0.39 V on throttle and brake | = original 117 on 0–127 scale |
| Active brake | 101 → ≈ 3.0 V | = original 50 |
| Full throttle | 20 → ≈ 4.55 V | = original 10 |
| Key | owned by RS485 link, off after 500 ms timeout | see A2 |
| Digipot init | triggered by GP28 (5 V present), 15 ms settle, probe writes idle to both wipers | see A3 |
| SSRs | active HIGH; `THROTTLE_SW_INVERT 0` | inverted P19 test failed |
| Steering enable | `STEER_EN_ACTIVE_LOW 1` | requested during bring-up |

## A2. Power order discovery (chicken and egg)

The Danaher 5 V (P3) only exists after **KEY SSR closed AND the EZGo main power on**. The digipot (VDD) and the ADUM241D VCC2 are powered from P3, so the digipot cannot be touched before the Danaher is awake. Earlier firmware tried "init digipot, then key" and "key first, wait 1 s for 5 V, else give up/open key": both failed (key was opened when main power was off, or `allSSROff()` in the init path killed the 5 V). Final rule (user's wording): *valid data → turn on KEY SSR; 5 V back and not initialised → initialise digipot; never turn the cart off because of 5 V loss, only on prolonged missing messages.*

## A3. Wiper polarity — root cause of the Danaher fault state

Symptoms: Danaher in fault immediately after start; throttle read 2.18 V, brake 0.96 V (code 117/50 on the chip read as 8-bit); later idle read 4.4 V and brake 4.9 V (> 4.8 V limit).
Analysis steps:
1. Original `throttleboard.sch`: P?B = +5V, P?A = GND, W = output → V = Vref·(1 − code/N). New board is the reverse.
2. Curtis RXV troubleshooting guide: throttle ≥ 0.35 V (≈ 0.4–0.5 V) at rest, ≤ 4.8 V full; brake 0.38–0.56 V at rest, 4.5–4.8 V pressed; wiper < 0.35 V or > 4.8 V → wiper fault. Hence rest = low volts.
3. Chip is 8-bit (my first assumption of 7 bits, from the part marking, was wrong; and my "MCP4251-503 = 5 kΩ" was wrong, -503 is 50 kΩ; the user's 5 kΩ measurement stands).
4. Fix: `MCP_BITS 8`, `MCP_OUTPUT_INVERT 1`, `ORIG_TO_WIPER()` mapping so all tuned values stay in original meaning.

## A4. Start-up checks of the Danaher (Curtis guide p. 90)

During the first second of key-on: EM brake check (clunk), reverse alarm 100 ms, charger inhibit, throttle switch must be open, throttle position sensor must read 0 %.
- HPD / sequencing fault: pedal switch high at power-up; recovers when switch open 250 ms.
- Throttle zero check: switch open but TPS > 9 % (or switch closed and < 0 %).
- Throttle/brake wiper fault: wiper < 0.35 V or > 4.8 V.
The guide gives no LED flash patterns (Danaher manual 611103 page was blocked by anti-bot protection, not circumvented). Observed: with P19 closed at start-up → normal start-up sounds then slow flash; P19 open (mid position) → rapid flash. The mapping slow ↔ one fault, rapid ↔ another is **unconfirmed**.
Original sketch start-up: key relay + direction relay together, `delay(100)`, wipers to TOPVALUE, `delay(100)`; the pot sat at power-up mid-scale (~2.5 V) for ≥ 100 ms and the Danaher tolerated it. We keep a 15 ms window (settle) — `MCP_SETTLE_MS` can be raised if a cart ever objects.

## A5. Original sketch facts worth keeping

- Relay board active LOW; `reverseRelay(1)` (channel 3, "backwards") switches the FORWARD relay on; `setDirection(1)` keeps this mapping.
- Channels: 3 → reverseRelay(1)+drive; 1 → reverseRelay(-1)+drive; 2 → neutral (release brake wiper); other → active brake (brake wiper 50).
- Library scale 127: value 117 → ≈ 236, 50 → ≈ 101, 10 → ≈ 20 on the 8-bit chip.
- Sender's idle state = active brake command.
- Original loop 500 Hz, ramp 1 step/loop, restart only when PWM zero.

## A6. Debug tooling added during bring-up (use it again)

`v` shows GP28 analog mV (the optocoupler LED can't be probed directly) and init state; `w` reads the wipers back from the chip; `t`/`b` with `m 1` manual hold; `g [ms]` periodic log (`link 5V init | KEY FWD REV THR EMB | TH BR pwm mode hold`); `[C0]` events with ms timestamps. Bench method that found the 8-bit issue: send 127 and 256 with the load cable to the Danaher disconnected and measure the wiper pin.

## A7. Chronology of bugs and fixes

| # | Problem | Fix |
|---|---|---|
| 1 | Steering enable polarity | `STEER_EN_ACTIVE_LOW` |
| 2 | 5 V never detected with key off | power-order analysis (A2) |
| 3 | `v` said "no voltage" while meter showed 5 V | `v` now shows analog GP28 mV |
| 4 | Detection kicked the key out again | key no longer depends on GP28 |
| 5 | Init FAILED state never re-armed | 2 s retry, abort handling |
| 6 | Manual `t`/`b` overwritten by ramp loop | manual hold, write-on-change |
| 7 | Self-test left hold on | release after sweep |
| 8 | Voltage range 0..2.4 V only | 8-bit discovery |
| 9 | Fault state: wrong polarity | A3 |
| 10 | P19 inversion test | no effect, reverted |
| 11 | Edit failed (file not read first) | process only |

## A8. Open items / backlog

1. Watchdog (RP2040) fed by Core 0 loop only — none today.
2. Decide steering behaviour on EM-243C FAULT (currently reported only).
3. SSR_EMBRAKE (GP18) role: mirrors drive; confirm intended function.
4. Danaher LED code meanings (manual 611103) — obtain manually.
5. Runtime-adjustable `TOPVALUE` (flash) and optionally an on-bench "learn idle" command.
6. Brake-resistor (Danaher P21) continuity check.
7. RS485 monitor (`M` stub), CRSF/ELRS input, WiFi panel, temperature monitoring.
8. Shorter power-up mid-scale window: only possible in hardware (e.g. hold SHDN/WP, or pull wipers to idle with resistors); firmware settle is already 15 ms.
9. Verify ADUM241D fail-high behaviour on the EM-243C with both FW/BW high.

## A9. Handover checklist (new cart / new board)

1. Measure wiper volts with load disconnected: code 128 ≈ half of P3. If not ≈ 2.45 V → `MCP_BITS`; if idle (236) gives ≈ 4.5 V → toggle `MCP_OUTPUT_INVERT`.
2. Idle should read 0.35–0.56 V; full throttle ≤ 4.8 V.
3. Start with the cart's pedal switch open; watch `g` log for `link=1 5V=1 init=DONE`.
4. If the Danaher flashes after start-up: check TOPVALUE, P19 state, brake resistor.

---

# Part B — Original design context

## System origin

The ezgoBridge replaces a ~20-year-old ATmega168-based bridge box that interfaced a picoControl RS485 animatronic vehicle network with an E-Z-GO RXV golf cart drivetrain. The original system used a MAX485 (non-isolated), mechanical relays, and TLP281 optocouplers with no galvanic isolation between the RS485 bus and the 48V golf cart chassis.

The new design was motivated by:
- Reliability failures in the old optoisolator board
- Ground loop issues through the 48V chassis
- No OLED or status feedback — HPD faults were silent and very hard to diagnose
- A broken brake resistor connector caused hours of debugging because there was no monitoring
- Moving to the RP2040 Pico to match the rest of the picoControl platform

---

## The E-Z-GO RXV / Danaher controller

The cart uses a **Danaher 83A21102A** motor controller (documented in EZ-GO service manual 611103, covering 2008–2011 RXV Fleet/Freedom/Shuttle). This is not a Curtis controller as sometimes referenced in older picoControl documentation.

### Critical Danaher behaviour

**HPD (High Pedal Disable):** The Danaher checks at startup that the throttle potentiometer is at idle resistance before allowing drive. If the throttle wiper is not at idle when the key is first applied, the controller latches a fault and shows a rapid LED flash. This fault is silent (no serial output) and can only be cleared by cycling power with the throttle at idle.

(Superseded: the digipot is powered from the Danaher 5 V, so it cannot be set before KEY closes. See Part A2.)

**TOPVALUE:** 117 on the original sketch's 0–127 scale (= 236 on the 0–256 wiper range now). With the polarity of the original board that is ≈ 0.4 V at P9, the Danaher's "throttle at rest" (see Part B; an earlier version of this file wrongly said ≈ 4.65 V). Stored as a constant; it should become adjustable via CLI.

**Potentiometer architecture:** The Danaher supplies its own +5V reference (P3) and GND (P4) for the potentiometers. The MCP4251 wiper pins connect between P3 and P4, and the wiper voltage is read at P9 (throttle) and P7 (brake). The controller also monitors the total pot resistance (expects ~5kΩ end-to-end) — total pot resistance is 5 kΩ (note: -502 = 5 kΩ, -503 = 50 kΩ; the measured behaviour is consistent with 5 kΩ).

**Switch inputs (P1, P12, P19, P20):** These are all pull-to-chassis-GND inputs. The Danaher supplies an internal pull-up and reads the switch as closed when the input is pulled low. The original mechanical relays are replaced by AQY212GS PhotoMOS SSRs. SSR output is bidirectional so polarity of the output pins does not matter.

**Brake pedal switch:** The original brake pedal microswitch was bypassed with a normally-closed emergency stop switch. The brake switch is NOT controlled by the firmware. Braking is done entirely through the brake wiper (regen brake via Danaher) and the EM brake engages automatically via Danaher P2 when the throttle pedal switch (P19) is released.

**EM brake:** Spring-applied, electrically released. Requires ~1.78A at 48V (coil resistance ~27Ω) to release. The Danaher controls this via P2 internally — the board does not switch the brake coil. An AQY232S PhotoMOS SSR (60V/2A) in series with a physical NC emergency stop provides a bypass circuit that can release the EM brake independently of the Danaher, for towing or emergency repositioning. A flyback diode (1N4007) across the brake coil is mandatory.

---

## Isolation architecture decisions

### Why full galvanic isolation

The 48V golf cart chassis is a significant noise source. Motor switching transients, the brake coil, and the main solenoid all create ground potential differences. Using optoisolation alone (as in the original design) is insufficient if any ground path exists through the 48V chassis — which it does via the CAT5 cable shield and any shared mechanical ground.

The new design maintains three completely separate ground domains:
- LOGIC_GND (isolated from everything, referenced to TRN 3-1211 secondary)
- GND_EZGO (Danaher chassis ground = cart B-)
- GND_MOTOR (EM-243C signal ground, which may or may not be chassis — designed to be floating-tolerant)

### ADM2587E RS485 transceiver

The ADM2587E contains an integrated isoPower DC-DC converter (same technology as the isoPower in Analog Devices' isolation products). The bus side (RS485 A/B) is self-powered from this internal converter — VISOOUT and VISOIN must be shorted together externally with a 100nF bypass cap to GND2. No external power supply is needed on the RS485 bus side. This simplifies the power tree significantly.

### Why bit-bang SPI instead of hardware SPI

During development, `SPI.begin()` followed by `SPI.transfer()` on the RP2040 was found to block Core 0 indefinitely when the ADUM241D VCC2 was absent or not yet stable. The EarlePhilhower hardware SPI peripheral does not expose a timeout mechanism.

The fix was to use bit-bang SPI throughout. At 50kHz (BB_HALF_US = 10µs) a 2-byte MCP4251 transfer takes ~320µs, well within the 1ms Core 0 tick budget. The bit-bang is completely immune to MISO line state — if the line is stuck, we read garbage, the probe fails gracefully, and we retry.

The MCP4251 init is a non-blocking state machine (settle 15 ms, probe, set, 100 ms wait; see README).

### ADUM241D vs ISO7741

The ADUM241D1BRIZ was chosen over the TI ISO7741 for several reasons:
- 5kVrms isolation (vs 3kVrms for ISO7741)
- Default-HIGH output on power loss — CS line stays high (deselected) when VCC1 is lost, which is the safe state
- Same iCoupler technology family as ADM2587E — consistent vendor
- Pin-compatible with ADUM1401 which may already be in KiCad libraries

### PhotoMOS selection

**AQY212GS** (60V/1A, SOP4) — used for four Danaher signal inputs (P1, P12, P19, P20). The cart uses lead-acid batteries (max ~52V fully charged), leaving ~8V margin on the 60V rating. Signal-level current only (milliamps) — well within 1A rating.

**AQY232S** (60V/2A, SOP4) — used for EM brake bypass. Brake coil draws ~1.78A at 48V nominal. Rated at 2A but thermal derating at elevated ambient temperature is a concern. If the coil is switched frequently (e.g. repeated stop/start), consider a small relay instead. For the intended use case (one-time release for towing), the AQY232S is adequate.

Both types use the same SOP4 footprint — the board can be populated with either part interchangeably if needed.

### EZGo 5V detection optocoupler

The Danaher P3 (+5V reference) is present whenever the controller is powered. A TLP181 or PC817 optocoupler with a 1kΩ series resistor detects this — LED conducts at ~3.8mA when P3 is present, GP28 reads LOW. This is the trigger for the MCP4251 init state machine.

---

## Firmware architecture decisions

### Dual-core split

The intermittent RS485 reception problems in the original single-core firmware were traced to the OLED I2C update (2–5ms blocking) and other non-deterministic operations starving the `rs485.poll()` call. At 57600 baud, the Pico's UART FIFO (32 bytes) fills in ~4.4ms — any blocking operation longer than this risks dropping bytes.

The fix was to move all time-critical operations to Core 0 (which runs a tight loop with no blocking calls) and all non-deterministic UI operations to Core 1.

Core 1 communicates with Core 0 via the RP2040's hardware FIFO (`rp2040.fifo`). Commands are packed into a single uint32 (upper byte = command type, lower 3 bytes = argument) to keep the FIFO push atomic. Status flows the other way via volatile shared variables — single-word writes are atomic on RP2040 so no mutex is needed.

Core 0 pushes `0xFFFFFFFF` to the FIFO when hardware init is complete. Core 1 blocks on this before starting Serial and OLED, preventing both cores from touching the same hardware simultaneously during startup.

Debug messages from Core 0 use the upper byte `0xDB` as a sentinel — Core 1's FIFO read loop distinguishes commands (from CLI) from debug messages (from Core 0 state machine) by this byte.

### State machine

Three states on Core 0:
- **IDLE (0)**: waiting for first valid RS485 packet; `v_rs485Link` set by `onDynamixelPacket()` triggers transition
- **ACTIVE (1)**: normal operation; timeout check runs each 1ms tick
- **FAULT (2)**: timeout or hardware fault; recovers automatically when link re-established and PWM ramped to zero

The state transition from IDLE to ACTIVE was changed from a `getTimeout() < 100` gate (which failed if boot took more than 100ms, e.g. during ELRS link acquisition) to a `v_rs485Link` flag set by the first valid packet regardless of timing.

### Throttle ramping

`pwmSetpoint` is set by incoming RS485 packets. `pwmValue` ramps toward `pwmSetpoint` at 1 step per millisecond in the 1ms tick. `setThrottleWiper(pwmValue)` maps this to the wiper position. This gives a soft start/stop with ~107ms full-range ramp time.

On timeout, `pwmSetpoint` is forced to 0 and the safe state is applied only when `pwmValue` reaches 0 — preventing a sudden stop mid-movement.

### SSR polarity inversion

The original ATmega system used an active-low relay board: `LOW` on Arduino pin = relay energised = contact closed. The new PhotoMOS SSRs are active-high: `HIGH` on Pico GPIO = SSR on = contact closed.

All SSR pins are written `LOW` before `pinMode(OUTPUT)` in `setup()` to prevent glitches during GPIO initialisation. This is a critical safety requirement — a momentary `HIGH` on SSR_DRIVE at boot would assert the throttle pedal switch before the Danaher is ready.

---

## Schematic design decisions

### Input protection (CAT5 side)

From CAT5 input to VIN_PROT:
- **D1 SS14** (series Schottky) — reverse polarity protection
- **F1 500mA polyfuse** — resettable overcurrent protection
- **D2 SMAJ15A** (TVS) — clamps transients at ~24V peak, protects DC-DC input
- **C2 100µF + C1 100nF** — bulk and bypass decoupling

LED indicators on this block:
- **D3 green** (VIN_PROT to GND via R1 2k2) — power good
- **D4 red** (across F1 via R2 2k2) — polyfuse tripped
- **D5 red** (GND to VBUS via R3 2k2, anode on GND side) — reverse polarity

### Power architecture

```
CAT5 VCC (12V)
    → D1 (reverse polarity) → F1 (polyfuse) → VIN_PROT
    → TRN 3-1211 (isolated DC-DC, 9-18V in, 5V/400mA out, SIP-4 on 7-pin footprint)
        → 5V_LOGIC → Pico VSYS
                   → Pico 3V3 out → ADM2587E VCC1, ADUM241D ×2 VCC1, OLED
Danaher P3 (+5V)
    → MCP4251 VDD, ADUM241D VCC2 (EZGo isolator)
EM-243C pin 11 (+5V, 10mA max)
    → ADUM241D VCC2 (motor isolator), FAULT pull-up
```

The TRN 3-1211 was chosen over cheaper alternatives (TMH 1205S etc.) for its 9–18V input range, which tolerates bus voltage variation without risking undervoltage cutout.

### RS485 bus termination

A solder jumper across a 120Ω resistor between RS485 A and B on the bus side. Open by default (board is not at end of line). Close if this board is the terminal node.

### H-bridge (steering)

The EM-243C connects via a 5-pin signal header on the carrier board (FW, BW, PWM, GND, FAULT). Motor power wiring goes direct to EM-243C screw terminals — not through the carrier PCB. Pico GPIO drives the EM-243C control inputs directly at 3.3V (confirmed working — EM-243C CMOS inputs accept 3.3V despite 4V spec minimum at room temperature).

---

## What was explicitly removed or rejected

| Idea | Reason rejected |
|---|---|
| CTM8451T for RS485 isolation | ADM2587E provides signal+power isolation in one chip; CTM8451T would be redundant |
| Non-isolated DC-DC for EZGo domain | Danaher P3 (+5V) powers the EZGo side of isolators directly — no separate supply needed |
| Hardware SPI for MCP4251 | Blocks Core 0 indefinitely when ADUM241D VCC2 not stable |
| PhotoMOS for EM brake coil | AQY212GS only rated 1A; brake coil draws 1.78A at 48V |
| 74AHCT1G125 buffers for EM-243C | 3.3V Pico GPIO drives EM-243C directly — buffers unnecessary |
| Pololu H2 36v11 for steering | Not rated for 48V nominal battery — use EM-243C |
| Separate STEER_DISABLE to ADUM241D VE1 | Dropped to save a GPIO; VE1 tied permanently high |
| MISO not connected initially | Later connected to enable wiper readback for CLI `v` command and future diagnostics |
| Tow switch SSR | Decided against — tow switch remains a physical manual switch on cart |
| LDO from motor supply for steering isolator VCC2 | EM-243C pin 11 (+5V, 10mA) provides VCC2 directly — no LDO needed |

---

## Outstanding items / future work

- **TOPVALUE runtime adjustment**: currently a compile-time constant. Should be storable in RP2040 flash (LittleFS or raw flash) and settable via CLI `$SET TOPVALUE <n>` command without reflashing.
- **CRSF/ELRS input** (GP8/GP9): header provisioned but not implemented. Could replace or supplement RS485 for direct radio control — useful for testing without picoControl.
- **48V bus monitoring**: not implemented. Options discussed: threshold optocouplers (UV/OV), or simply reading the Danaher 5V presence as a proxy for "48V bus alive." The latter is already implemented via GP28.
- **Brake resistor continuity check**: the Danaher P21 (Resistor Ground Output) provides a monitoring point. A startup continuity check would catch the broken-connector failure mode that caused extended debugging in the previous system.
- **Temperature monitoring**: DS18B20 headers provisioned in original design discussion but not on the current board. GP22 is spare and suitable for 1-Wire.
- **WiFi configuration panel**: discussed but deferred. Would require Pico W. Currently using plain Pico.
- **Self-test steering output**: the steering test in `selfTest1()` sends commands via FIFO — the EM-243C may not be connected during bench testing. Consider adding a flag to skip if steer fault is asserted.

---

## Lessons learned

1. **Hardware SPI on RP2040 can block Core 0** — the SPI peripheral waits for the bus to be free and has no hardware timeout exposed to the Arduino framework. Always check whether the peripheral is powered before touching hardware SPI. Bit-bang is safer for peripherals that may be unpowered.

2. **Core 0 must never call delay()** — any blocking call in the Core 0 tight loop starves the RS485 parser. The MCP4251 init sequence needed three separate state machine states to replace three delay() calls.

3. **Volatile variable discipline** — every `digipot.setWiper()` call must be paired with updating the corresponding `v_throttleWiper` or `v_brakeWiper` volatile. Missing this causes the OLED to show stale values. Pattern: always update the volatile immediately after the hardware write.

4. **SSR output is bidirectional** — PhotoMOS MOSFET output (pins 3/4) has no polarity requirement. Only the LED input side (pins 1/2) has polarity.

5. **ADUM241D fail-safe HIGH on VCC2 loss** — when VCC2 is absent, all outputs go high. For the CS line this means the MCP4251 is deselected (safe). For FW/BW/PWM this means the EM-243C sees high on all inputs — verify this is safe for your EM-243C configuration (both FW and BW high simultaneously may cause a fault — check EM-243C datasheet).

6. **GP28 pull-up timing** — allow at least 10ms after `pinMode(INPUT_PULLUP)` before reading GP28. The pull-up settles slowly enough to give a false LOW reading if read immediately on some Pico batches.

7. **Core 1 startup must wait for Core 0** — if Core 1 starts Serial and OLED before Core 0 finishes hardware init (especially `digipot.beginPins()`), the I2C and GPIO state is undefined. The `0xFFFFFFFF` FIFO handshake is mandatory.

8. **Active-low relay to active-high SSR inversion** — document this prominently. Every place in firmware that was `LOW` for "on" becomes `HIGH`. Getting this wrong causes all outputs to be asserted at boot, which triggers HPD and may damage the cart.
