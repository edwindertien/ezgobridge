#pragma once

// =============================================================
// ezgoBridge — Pico W pin assignments
// Hardware: RS485 + MCP4251 digipots + SSRs + EM-243C steering
// =============================================================

// --- RS485 (UART0, ADM2587E) ---
#define PIN_RS485_TX        0
#define PIN_RS485_RX        1
#define PIN_RS485_SR        2   // HIGH = transmit, LOW = receive

// --- General input ---
#define PIN_SWITCH_IN       3   // NC emergency / spare switch, INPUT_PULLUP

// --- I2C (OLED SSD1306 128x32) ---
#define PIN_SDA             4
#define PIN_SCL             5

// --- Status LEDs ---
#define PIN_LED_GREEN       6   // RS485 link / comms activity
#define PIN_LED_YELLOW      7   // Drive mode active
// GP8, GP9 = CRSF/ELRS optional (UART1), leave as header

// --- SPI0 remapped — MCP4251 digipots (via ADUM241D) ---
#define PIN_SPI_SCK         10
#define PIN_SPI_MOSI        11
#define PIN_SPI_MISO        12
#define PIN_SPI_CS          13

// --- SSRs (AQY212GS / AQY232S) — active HIGH = SSR on = contact closed ---
#define PIN_SSR_KEY         14  // Danaher P1  — key on
#define PIN_SSR_FORWARD     15  // Danaher P12 — forward
#define PIN_SSR_BACK        16  // Danaher P20 — reverse
#define PIN_SSR_THROTTLE    17  // Danaher P19 — throttle pedal switch
#define PIN_SSR_EMBRAKE     18  // EM brake bypass (AQY232S, 2A)

// --- EM-243C steering (via ADUM241D) ---
#define PIN_STEER_PWM       19  // speed (0-100% duty)
#define PIN_STEER_DIR       20  // direction
#define PIN_STEER_EN        21  // enable (polarity: see STEER_EN_ACTIVE_LOW)
#define STEER_EN_ACTIVE_LOW 1   // 1 = GP21 LOW enables the EM-243C, 0 = GP21 HIGH enables
#if STEER_EN_ACTIVE_LOW
  #define STEER_EN_ON       LOW
  #define STEER_EN_OFF      HIGH
#else
  #define STEER_EN_ON       HIGH
  #define STEER_EN_OFF      LOW
#endif
#define PIN_STEER_FAULT     22  // fault input (low = fault, pull-up on EM-243C side)

// --- More status LEDs ---
#define PIN_LED_RED         26  // fault / timeout
#define PIN_LED_BLUE        27  // steering active

// --- Analog input ---
#define PIN_PWR_DETECT      28  // external power / EZGo 5V present (optocoupler)

// =============================================================
// MCP4251 channels
// =============================================================
#define THROTTLE_CHANNEL    0
#define BRAKE_CHANNEL       1
// Digipot resolution — the fitted chip is marked MCP4251 but, measured on the bench,
// it behaves as an 8-bit part: wiper volts = code/256 x Vref (4.93 V reference):
//   code 50 -> 0.96 V, 117 -> 2.18 V, 127 -> 2.45 V, 256 -> 4.9 V.
// So it is treated as 8-bit (wiper 0..256). Use 7 only for a true 7-bit part (0..128).
#define MCP_BITS            8
#if MCP_BITS == 8
  #define MCP_WIPER_MAX     256
  #define WIPER_SCALE       2
#else
  #define MCP_WIPER_MAX     128
  #define WIPER_SCALE       1
#endif
#define MCP_SCALE           MCP_WIPER_MAX

// --- Wiper polarity -------------------------------------------------------
// ORIGINAL board (throttleboard.sch): per pot P?B = +5V, P?A = GND, P?W = output, so
//     Vout = Vref x (1 - code/N)      code UP  -> voltage DOWN
// The Danaher/Curtis wants LOW volts at rest and HIGH volts when pressed:
//   throttle: rest ~0.35-0.5 V ... full 4.6-4.8 V;  brake: rest 0.38-0.56 V ... pressed 4.5-4.8 V
//   (RXV troubleshooting guide, pp. 45, 122, 124). Valid wiper range 0.35 V .. 4.8 V.
// NEW board (as measured): A = +5V, B = GND -> Vout = Vref x code/N (code UP -> voltage UP),
// i.e. the opposite polarity. MCP_OUTPUT_INVERT hides that: all values in the firmware
// (TOPVALUE, CLI t/b, `w` readback, log) stay in ORIGINAL-code meaning, and the driver
// writes N - code. So  Vout = Vref x (1 - code/N)  as in the original, whichever way the
// chip is wired. Set to 0 if the A/B terminals are wired like the original board.
#define MCP_OUTPUT_INVERT   1

// Tuned positions from the original sketch are on its 0..127 input scale (scale = 127);
// the library mapped that onto the chip's 0..N wiper range (N = 256). Same mapping here:
#define ORIG_TO_WIPER(c)    (((c) * MCP_WIPER_MAX + 63) / 127)
#define TOPVALUE            ORIG_TO_WIPER(117)   // idle:        236 -> ~0.39 V
#define BRAKE_ACTIVE_VALUE  ORIG_TO_WIPER(50)    // brake "pressed": 101 -> ~3.0 V
#define THROTTLE_FULL_VALUE ORIG_TO_WIPER(10)    // full throttle: 20 -> ~4.55 V

// =============================================================
// Dynamixel / RS485 protocol
// =============================================================
#define RS485_BAUD          57600
#define ID_DRIVE            18
#define ID_STEER            22
#define TIMEOUT_MS          500     // safe-state timeout
#define LOOP_INTERVAL_MS    1       // 1ms = 1kHz main loop (was 500Hz on ATmega)
#define RS485_INTERPACKET_US 500   // inter-packet gap before transmit

// =============================================================
// Steering
// =============================================================
#define STEER_DEADBAND      5       // ±5 counts deadband on steer value
#define STEER_PWM_FREQ      20000   // 20kHz PWM for EM-243C (inaudible)

// =============================================================
// SSR logic — inverted from old relay board
// Old board: LOW = relay on. New SSRs: HIGH = SSR on.
// =============================================================
#define SSR_ON              HIGH
#define SSR_OFF             LOW

// P19 pedal switch polarity (TEST option).
//   0 = normal  : P19 closed while driving (forward/back), open in neutral / brake / timeout
//   1 = inverted: P19 closed (pedal "pressed") when NOT driving, opened when driving
#define THROTTLE_SW_INVERT  0
#if THROTTLE_SW_INVERT
  #define THR_DRIVE_LEVEL   SSR_OFF
  #define THR_IDLE_LEVEL    SSR_ON
#else
  #define THR_DRIVE_LEVEL   SSR_ON
  #define THR_IDLE_LEVEL    SSR_OFF
#endif

// =============================================================
// OLED
// =============================================================
#define OLED_ADDRESS        0x3C
#define OLED_WIDTH          128
#define OLED_HEIGHT         32
#define OLED_RESET          -1      // no reset pin