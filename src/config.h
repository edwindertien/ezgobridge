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
#define PIN_STEER_EN        21  // enable (high = enabled)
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
#define TOPVALUE            117     // empirically tuned idle wiper position
#define BRAKE_ACTIVE_VALUE  50      // brake pedal "pressed" wiper position
#define MCP_SCALE           128     // MCP4251 = 128-step (7-bit)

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

// =============================================================
// OLED
// =============================================================
#define OLED_ADDRESS        0x3C
#define OLED_WIDTH          128
#define OLED_HEIGHT         32
#define OLED_RESET          -1      // no reset pin
