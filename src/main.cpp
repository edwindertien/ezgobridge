// =============================================================
// ezgoBridge — Pico dual-core firmware
//
// Core 0: RS485 receive, MCP4251 SPI, SSRs, steering, state machine
//         Tight loop, no blocking calls, no I2C, no USB Serial
//
// Core 1: CLI (USB Serial), OLED display, LED updates, self-test
//         Non-deterministic, can block freely
//
// Inter-core: RP2040 hardware FIFO (rp2040.fifo)
//   Core1 → Core0: commands (packed uint32)
//   Core0 → Core1: status struct via shared volatile vars
// =============================================================

#include <Arduino.h>
#include "hardware/adc.h"
#include "config.h"
#include "mcp4251.h"
#include "dynamixel.h"
#include "display.h"

// =============================================================
// Inter-core command encoding
// Upper byte = command type, lower 3 bytes = argument
// =============================================================
#define CMD_SET_THROTTLE_WIPER  0x01000000UL  // arg = wiper 0-127
#define CMD_SET_BRAKE_WIPER     0x02000000UL  // arg = wiper 0-127
#define CMD_SET_DIRECTION       0x03000000UL  // arg: 1=fwd, 0xFF=rev, 0=neutral
#define CMD_SET_BRAKE_MODE      0x04000000UL  // arg: 0=neutral, 1=drive, 0xFF=active brake
#define CMD_SET_STEER           0x05000000UL  // arg = steer value + 512 offset (signed)
#define CMD_SET_STEER_PWM       0x06000000UL  // arg = 0-255
#define CMD_SET_STEER_DIR       0x07000000UL  // arg = 0 or 1
#define CMD_SET_STEER_EN        0x08000000UL  // arg = 0 or 1
#define CMD_SSR_KEY             0x09000000UL  // arg = 0 or 1
#define CMD_SSR_EMBRAKE         0x0A000000UL  // arg = 0 or 1
#define CMD_SAFE_STATE          0x0B000000UL  // no arg
#define CMD_INIT_MCP            0x0C000000UL  // init SPI/MCP (EZGo power appeared)
#define CMD_ADC_GP28            0x0D000000UL  // measure GP28 with ADC (result in v_gp28_mV / v_gp28_done)
#define CMD_MANUAL_HOLD         0x0E000000UL  // arg = 1 hold manual wiper values, 0 release
#define CMD_READ_WIPERS         0x0F000000UL  // read both wipers back from the MCP4251
#define CMD_TYPE_MASK           0xFF000000UL
#define CMD_ARG_MASK            0x00FFFFFFUL

// Inter-core debug channel — Core 0 pushes debug codes, Core 1 prints them
// Upper byte 0xDB = debug message, lower 3 bytes = code
#define DBG_MCP_START           0xDB000001UL
#define DBG_MCP_SPI_OK          0xDB000002UL
#define DBG_MCP_SPI_FAIL        0xDB000003UL
#define DBG_MCP_WIPER0_OK       0xDB000004UL
#define DBG_MCP_WIPER0_FAIL     0xDB000005UL
#define DBG_MCP_WIPER1_OK       0xDB000006UL
#define DBG_MCP_WIPER1_FAIL     0xDB000007UL
#define DBG_MCP_DONE            0xDB000008UL
#define DBG_MCP_TIMEOUT         0xDB000009UL
#define DBG_EZGO_DETECTED       0xDB000010UL
#define DBG_EZGO_LOST           0xDB000011UL
#define DBG_STATE_ACTIVE        0xDB000020UL
#define DBG_STATE_FAULT         0xDB000021UL
#define DBG_STATE_RECOVER       0xDB000022UL
#define DBG_SETTLE_DONE         0xDB000030UL
#define DBG_START_SEQ           0xDB000040UL  // key-first start sequence begun
#define DBG_START_TIMEOUT       0xDB000041UL  // no 5V after key-on, aborted
#define DBG_START_GIVEUP        0xDB000042UL  // max start attempts reached
#define DBG_TYPE_MASK           0xFF000000UL

inline void dbg(uint32_t code) {
    rp2040.fifo.push(code);
}

inline void sendCmd(uint32_t cmd, uint32_t arg = 0) {
    rp2040.fifo.push(cmd | (arg & CMD_ARG_MASK));
}

// =============================================================
// Shared volatile status (Core 0 writes, Core 1 reads)
// No mutex needed for these — all are single-word atomic on RP2040
// =============================================================
volatile bool   v_rs485Link     = false;
volatile bool   v_ezgoPresent   = false;
volatile bool   v_steerFault    = false;
volatile bool   v_timedOut      = false;
volatile int    v_driveMode     = 0;
volatile int    v_throttleWiper = TOPVALUE;
volatile int    v_brakeWiper    = TOPVALUE;
volatile int    v_steerValue    = 0;
volatile int    v_pwmValue      = 0;
volatile uint8_t v_state        = 0; // 0=idle, 1=active, 2=fault
volatile uint16_t v_gp28_mV     = 0; // last ADC reading of GP28 (optocoupler collector node)
volatile bool   v_gp28_done     = false;
volatile bool   v_manualHold    = false; // CLI t/b wiper values are held (RS485 ramp/brake writes suppressed)
volatile int    v_rbW0          = -1;    // MCP readback, wiper 0 (throttle)
volatile int    v_rbW1          = -1;    // MCP readback, wiper 1 (brake)
volatile bool   v_rb_done       = false;

// =============================================================
// Objects (each only used on one core)
// =============================================================
MCP4251        digipot(PIN_SPI_CS);   // Core 0 only
DynamixelReader rs485;                 // Core 0 only
Display        oled;                   // Core 1 only

// =============================================================
// ============================================================
// CORE 0 — vehicle control
// =============================================================
// =============================================================

// --- SSR helpers ---
void allSSROff() {
    digitalWrite(PIN_SSR_KEY,      SSR_OFF);
    digitalWrite(PIN_SSR_FORWARD,  SSR_OFF);
    digitalWrite(PIN_SSR_BACK,     SSR_OFF);
    digitalWrite(PIN_SSR_THROTTLE, THR_IDLE_LEVEL);
    digitalWrite(PIN_SSR_EMBRAKE,  SSR_OFF);
}

void setDirection(int dir) {
    if (dir > 0) {
        digitalWrite(PIN_SSR_BACK,    SSR_OFF);
        digitalWrite(PIN_SSR_FORWARD, SSR_ON);
    } else if (dir < 0) {
        digitalWrite(PIN_SSR_FORWARD, SSR_OFF);
        digitalWrite(PIN_SSR_BACK,    SSR_ON);
    } else {
        digitalWrite(PIN_SSR_FORWARD, SSR_OFF);
        digitalWrite(PIN_SSR_BACK,    SSR_OFF);
    }
}

void setBrakeMode(int value) {
    if (value == 0) {
        digitalWrite(PIN_SSR_THROTTLE, THR_IDLE_LEVEL);
        digitalWrite(PIN_SSR_EMBRAKE,  SSR_OFF);
        if (v_ezgoPresent && !v_manualHold) {
            digipot.setWiper(BRAKE_CHANNEL, TOPVALUE);
            v_brakeWiper = TOPVALUE;
        }
        v_driveMode = 0;
    } else if (value < 0) {
        digitalWrite(PIN_SSR_THROTTLE, THR_IDLE_LEVEL);
        digitalWrite(PIN_SSR_EMBRAKE,  SSR_OFF);
        if (v_ezgoPresent && !v_manualHold) {
            digipot.setWiper(BRAKE_CHANNEL, BRAKE_ACTIVE_VALUE);
            v_brakeWiper = BRAKE_ACTIVE_VALUE;
        }
        v_driveMode = -1;
    } else {
        if (!v_ezgoPresent) return;
        bool dirSet = digitalRead(PIN_SSR_FORWARD) || digitalRead(PIN_SSR_BACK);
        if (!dirSet) return;
        if (!v_manualHold) {
            digipot.setWiper(BRAKE_CHANNEL, TOPVALUE);
            v_brakeWiper = TOPVALUE;
        }
        digitalWrite(PIN_SSR_EMBRAKE,  SSR_ON);
        digitalWrite(PIN_SSR_THROTTLE, THR_DRIVE_LEVEL);
        v_driveMode = 1;
    }
}

void setThrottleWiper(int value) {
    if (!v_ezgoPresent || v_manualHold) return;
    int wiper = map(constrain(value, 0, 255), 0, 255, TOPVALUE, THROTTLE_FULL_VALUE);
    if (wiper == v_throttleWiper) return;   // only write on change (a write is ~0.4 ms of bit-bang)
    digipot.setWiper(THROTTLE_CHANNEL, wiper);
    v_throttleWiper = wiper;
}

void setSteering(int value) {
    v_steerFault = !digitalRead(PIN_STEER_FAULT);
    if (abs(value) <= STEER_DEADBAND) {
        analogWrite(PIN_STEER_PWM, 0);
        digitalWrite(PIN_STEER_EN, STEER_EN_OFF);
        v_steerValue = 0;
        return;
    }
    bool fwd = (value > 0);
    int  spd = constrain(abs(value) - STEER_DEADBAND, 0, 255);
    digitalWrite(PIN_STEER_DIR, fwd ? HIGH : LOW);
    digitalWrite(PIN_STEER_EN,  STEER_EN_ON);
    analogWrite(PIN_STEER_PWM,  spd);
    v_steerValue = value;
}

void safeStateCore0() {
    v_manualHold = false;   // safe state always overrides manual wiper values
    if (v_ezgoPresent) {
        digipot.setWiper(THROTTLE_CHANNEL, TOPVALUE);
        digipot.setWiper(BRAKE_CHANNEL,    BRAKE_ACTIVE_VALUE);
        v_throttleWiper = TOPVALUE;
        v_brakeWiper    = BRAKE_ACTIVE_VALUE;
    }
    setBrakeMode(-1);
    setDirection(0);
    setSteering(0);
    digitalWrite(PIN_SSR_KEY, SSR_OFF);   // prolonged RS485 loss: switch the EZGo off
    v_timedOut = true;
    v_state = 2;
}

// =============================================================
// MCP init state machine — fully non-blocking
// =============================================================
enum McpInitState {
    MCP_IDLE,
    MCP_WAIT_SETTLE,    // wait for ADUM241D VCC2 to stabilise
    MCP_SPI_BEGIN,      // start SPI peripheral
    MCP_WRITE_VERIFY,   // write + readback test
    MCP_SET_WIPERS,     // set both wipers to TOPVALUE
    MCP_WAIT_KEY,       // wait before asserting KEY SSR
    MCP_SET_DIRECTION,  // assert direction
    MCP_DONE,
    MCP_FAILED
};

volatile McpInitState mcpInitState  = MCP_IDLE;
static uint32_t     mcpInitTimer  = 0;
static uint8_t      mcpRetries    = 0;
#define MCP_MAX_RETRIES     3
// The MCP4251 is powered by the Danaher 5V, so its wipers sit at mid-scale (~2.5 V on
// throttle AND brake) from the moment the Danaher wakes until we write them. Keep the
// settle short to minimise that window (was 100 ms; the probe retries if the supply
// was not yet stable).
#define MCP_SETTLE_MS       15    // wait after 5V appears
#define MCP_KEY_SETTLE_MS   100   // wait after wipers are set (original: delay(100))
#define START_RETRY_MS      2000  // retry an init that failed, while 5V is present

// Key logic (loop): valid RS485 data -> KEY SSR on (+ start direction), kept on
// until the RS485 timeout. It never depends on the EZGo 5V (which only exists
// once the key is on, and may be absent if the EZGo main power is off).
// 5V detect (GP28) only (re)initialises the digipot, via triggerMcpInit().

// Init failed: stay as is (key stays on), retry later while 5V is present
static void failStartup() {
    v_ezgoPresent = false;
    mcpInitState  = MCP_FAILED;
}

void triggerMcpInit() {
    mcpInitState = MCP_WAIT_SETTLE;
    mcpInitTimer = millis();
    mcpRetries   = 0;
    digipot.invalidate();  // re-asserts pin control, clears ready flag
    // Do NOT open the KEY SSR here: the key is what powers the Danaher, and
    // the Danaher is where our 5V comes from. Opening it kills the supply.
    digitalWrite(PIN_SSR_FORWARD,  SSR_OFF);
    digitalWrite(PIN_SSR_BACK,     SSR_OFF);
    digitalWrite(PIN_SSR_THROTTLE, THR_IDLE_LEVEL);
    digitalWrite(PIN_SSR_EMBRAKE,  SSR_OFF);
    dbg(DBG_MCP_START);
}

bool tickMcpInit() {
    uint32_t now = millis();

    switch (mcpInitState) {
        case MCP_IDLE:
        case MCP_DONE:
        case MCP_FAILED:
            return true;

        case MCP_WAIT_SETTLE:
            // Wait for ADUM241D VCC2 to stabilise before any bus activity
            if (now - mcpInitTimer >= MCP_SETTLE_MS) {
                mcpInitState = MCP_WRITE_VERIFY;   // straight to the probe (it writes idle)
                dbg(DBG_MCP_SPI_OK);
            }
            break;

        case MCP_SPI_BEGIN:
            // No hardware SPI yet — just note we're about to probe
            // Bit-bang probe happens in WRITE_VERIFY, completely safe
            mcpInitTimer = millis();
            mcpInitState = MCP_WRITE_VERIFY;
            break;

        case MCP_WRITE_VERIFY: {
            // Bit-bang probe — cannot hang, fully timeout-safe
            bool ok = digipot.probe(TOPVALUE, TOPVALUE);   // writes idle on both wipers + verifies
            if (ok) {
                dbg(DBG_MCP_WIPER0_OK);
                digipot.setReady(); // bit-bang confirmed — mark ready, stay in bit-bang mode
                mcpInitState = MCP_SET_WIPERS;
            } else {
                dbg(DBG_MCP_WIPER0_FAIL);
                mcpRetries++;
                if (mcpRetries >= MCP_MAX_RETRIES) {
                    dbg(DBG_MCP_TIMEOUT);
                    failStartup();
                } else {
                    // Retry after settle
                    mcpInitTimer = millis();
                    mcpInitState = MCP_WAIT_SETTLE;
                }
            }
            break;
        }

        case MCP_SET_WIPERS: {
            bool ok0 = digipot.setWiper(THROTTLE_CHANNEL, TOPVALUE);
            bool ok1 = digipot.setWiper(BRAKE_CHANNEL,    TOPVALUE);
            if (ok0 && ok1) {
                v_throttleWiper = TOPVALUE;
                v_brakeWiper    = TOPVALUE;
                dbg(DBG_MCP_DONE);
                mcpInitTimer = millis();
                mcpInitState = MCP_WAIT_KEY;
            } else {
                dbg(DBG_MCP_WIPER1_FAIL);
                failStartup();
            }
            break;
        }

        case MCP_WAIT_KEY:
            // Final 100 ms wait (original: delay(100)). The key is NOT touched here:
            // it is owned by the RS485 link logic.
            if (now - mcpInitTimer >= MCP_KEY_SETTLE_MS) {
                dbg(DBG_SETTLE_DONE);
                mcpInitState = MCP_SET_DIRECTION;
            }
            break;

        case MCP_SET_DIRECTION:
            // Restore the start direction (a re-init clears the direction SSRs)
            if (digitalRead(PIN_SSR_KEY) == SSR_ON) setDirection(1);
            v_ezgoPresent = true;
            mcpInitState  = MCP_DONE;
            break;
    }
    return false;
}

// triggerMcpInit() replaces old initMCP()

// Measure GP28 (ADC input 2) in millivolts. Runs on Core 0 so the digital
// edge detection on the same pin cannot see the pad while it is in ADC mode.
// The internal pull-up is kept ON during the measurement, so with the
// optocoupler off the node reads ~3.3V; with it on, close to 0V.
static uint16_t measureGp28mV() {
    adc_init();
    adc_gpio_init(PIN_PWR_DETECT);        // ADC function, disables digital input + pulls
    gpio_pull_up(PIN_PWR_DETECT);         // restore the pull-up for the measurement
    adc_select_input(PIN_PWR_DETECT - 26); // GP26..29 = ADC0..3
    delayMicroseconds(50);                // let the node settle
    (void)adc_read();                     // dummy read (high source impedance)
    uint32_t sum = 0;
    for (int i = 0; i < 16; i++) sum += adc_read();
    pinMode(PIN_PWR_DETECT, INPUT_PULLUP);   // back to digital detect
    return (uint16_t)((sum / 16) * 3300UL / 4095UL);
}

// Process one command from the FIFO
void processCommand(uint32_t cmd) {
    uint32_t type = cmd & CMD_TYPE_MASK;
    int32_t  arg  = (int32_t)(cmd & CMD_ARG_MASK);

    switch (type) {
        case CMD_ADC_GP28:
            v_gp28_mV   = measureGp28mV();
            v_gp28_done = true;
            break;
        case CMD_SET_THROTTLE_WIPER:
            if (v_ezgoPresent) {
                v_manualHold = true;      // keep the manual value until 'm 0' or safe state
                digipot.setWiper(THROTTLE_CHANNEL, (uint16_t)arg);
                v_throttleWiper = (int)arg;
            }
            break;
        case CMD_SET_BRAKE_WIPER:
            if (v_ezgoPresent) {
                v_manualHold = true;
                digipot.setWiper(BRAKE_CHANNEL, (uint16_t)arg);
                v_brakeWiper = (int)arg;
            }
            break;
        case CMD_MANUAL_HOLD:
            v_manualHold = (arg != 0);
            break;
        case CMD_READ_WIPERS:
            v_rbW0 = digipot.ready() ? (int)digipot.readWiper(THROTTLE_CHANNEL) : -1;
            v_rbW1 = digipot.ready() ? (int)digipot.readWiper(BRAKE_CHANNEL)    : -1;
            v_rb_done = true;
            break;
        case CMD_SET_DIRECTION:
            if (arg == 0xFF) setDirection(-1);
            else setDirection((int)arg);
            break;
        case CMD_SET_BRAKE_MODE:
            if (arg == 0xFF) setBrakeMode(-1);
            else setBrakeMode((int)arg);
            break;
        case CMD_SET_STEER:
            // steer value encoded with +512 offset to handle signed in uint32
            setSteering((int)arg - 512);
            break;
        case CMD_SET_STEER_PWM:
            analogWrite(PIN_STEER_PWM, (uint8_t)arg);
            break;
        case CMD_SET_STEER_DIR:
            digitalWrite(PIN_STEER_DIR, arg ? HIGH : LOW);
            break;
        case CMD_SET_STEER_EN:
            digitalWrite(PIN_STEER_EN, arg ? STEER_EN_ON : STEER_EN_OFF);  // arg 1 = enabled
            break;
        case CMD_SSR_KEY:
            digitalWrite(PIN_SSR_KEY, arg ? SSR_ON : SSR_OFF);
            break;
        case CMD_SSR_EMBRAKE:
            digitalWrite(PIN_SSR_EMBRAKE, arg ? SSR_ON : SSR_OFF);
            break;
        case CMD_SAFE_STATE:
            safeStateCore0();
            break;
        case CMD_INIT_MCP:
            triggerMcpInit();
            break;
    }
}

// Dynamixel callback — runs on Core 0 from rs485.poll()
// Drive state variables local to Core 0
static int  pwmSetpoint   = 0;
static int  pwmValue      = 0;
static int  steerSetpoint = 0;
static int  steerValue    = 0;

void onDynamixelPacket(uint8_t id, uint8_t length, const uint8_t* data) {
    // Accept packets in state 0 to trigger state transition,
    // but don't apply drive commands until state 1
    rs485.resetTimeout();
    v_rs485Link = true;
    v_timedOut  = false;

    if (v_state == 0) return; // link established, wait for 1ms tick to promote state

    if (id == ID_DRIVE && data[0] == 0x03) {
        // Toggle green LED on every drive packet — same as original ATmega
        digitalWrite(PIN_LED_GREEN, !digitalRead(PIN_LED_GREEN));

        if (data[1] == 3 && data[2] > 0) {
            setDirection(1);
            setBrakeMode(1);
            pwmSetpoint = min((int)data[2], 255);
        } else if (data[1] == 1 && data[2] > 0) {
            setDirection(-1);
            setBrakeMode(1);
            pwmSetpoint = min((int)data[2], 255);
        } else if (data[1] == 2 && data[2] > 0) {
            setDirection(0);
            setBrakeMode(0);
            pwmSetpoint = 0;
        } else {
            setBrakeMode(-1);
            pwmSetpoint = 0;
        }
    }

    if (id == ID_STEER && data[0] == 0x03) {
        steerSetpoint = map(data[2], 0, 255, -255, 255);
    }
}

// Core 0 setup
void setup() {
    // --- Outputs: safe state before pinMode ---
    digitalWrite(PIN_SSR_KEY,      SSR_OFF);
    digitalWrite(PIN_SSR_FORWARD,  SSR_OFF);
    digitalWrite(PIN_SSR_BACK,     SSR_OFF);
    digitalWrite(PIN_SSR_THROTTLE, THR_IDLE_LEVEL);
    digitalWrite(PIN_SSR_EMBRAKE,  SSR_OFF);
    pinMode(PIN_SSR_KEY,      OUTPUT);
    pinMode(PIN_SSR_FORWARD,  OUTPUT);
    pinMode(PIN_SSR_BACK,     OUTPUT);
    pinMode(PIN_SSR_THROTTLE, OUTPUT);
    pinMode(PIN_SSR_EMBRAKE,  OUTPUT);

    // LEDs — all off
    pinMode(PIN_LED_GREEN,  OUTPUT);
    pinMode(PIN_LED_YELLOW, OUTPUT);
    pinMode(PIN_LED_RED,    OUTPUT);
    pinMode(PIN_LED_BLUE,   OUTPUT);

    // Steering
    analogWriteFreq(STEER_PWM_FREQ);
    analogWrite(PIN_STEER_PWM, 0);
    pinMode(PIN_STEER_DIR, OUTPUT);
    digitalWrite(PIN_STEER_DIR, LOW);
    pinMode(PIN_STEER_EN, OUTPUT);
    digitalWrite(PIN_STEER_EN, STEER_EN_OFF);

    // Inputs
    pinMode(PIN_SWITCH_IN,   INPUT_PULLUP);
    pinMode(PIN_STEER_FAULT, INPUT);
    pinMode(PIN_PWR_DETECT,  INPUT_PULLUP);
    delay(10);

    // SPI pins configured unconditionally — safe, no transfer yet
    digipot.beginPins();

    // Check EZGo power on GP28 — trigger non-blocking init if present
    v_ezgoPresent = false; // will be set true by state machine when ready
    if (digitalRead(PIN_PWR_DETECT) == LOW) {
        triggerMcpInit();
    }

    // RS485
    rs485.begin();

    // Signal Core 1 that Core 0 is ready
    rp2040.fifo.push(0xFFFFFFFFUL);

    v_state = 0; // idle — wait for link
}

// Core 0 main loop — NO blocking, NO Serial, NO I2C
void loop() {
    static unsigned long loopTime = 0;
    unsigned long now = millis();

    // 1ms tick
    if (now - loopTime >= LOOP_INTERVAL_MS) {
        loopTime = now;
        rs485.nudgeTimeout();

        // Tick MCP init state machine if active
        if (mcpInitState != MCP_IDLE && mcpInitState != MCP_DONE && mcpInitState != MCP_FAILED) {
            tickMcpInit();
        }

        // EZGo hot-plug detection
        bool ezgoNow = (digitalRead(PIN_PWR_DETECT) == LOW);

        // After a failed init, retry every 2 s while the 5V is still present
        static uint32_t failSince = 0;
        static bool     wasFailed = false;
        bool failedNow = (mcpInitState == MCP_FAILED);
        if (failedNow && !wasFailed) failSince = now;
        wasFailed = failedNow;
        // Cool-down after a failure, then allow a new attempt (hot-plug or key-first)
        if (failedNow && now - failSince >= START_RETRY_MS) mcpInitState = MCP_IDLE;

        // The key is owned by the RS485 link: ON while the link is good,
        // OFF only after the ~500 ms RS485 timeout (safeStateCore0).
        // The 5V detect only decides when the digipot must be (re)initialised.
        bool keyOn = (digitalRead(PIN_SSR_KEY) == SSR_ON);

        if (!ezgoNow && v_ezgoPresent) {
            // 5V dropped: digipot is no longer powered. Mark it uninitialised,
            // but do NOT touch key / direction / throttle SSRs.
            dbg(DBG_EZGO_LOST);
            v_ezgoPresent = false;
            mcpInitState  = MCP_IDLE;
            digipot.invalidate();
        } else if (!ezgoNow && mcpInitState != MCP_IDLE && mcpInitState != MCP_FAILED) {
            // 5V dropped in the middle of an init: abort, re-arm on the next 5V
            dbg(DBG_EZGO_LOST);
            mcpInitState = MCP_IDLE;
            digipot.invalidate();
        } else if (ezgoNow && !v_ezgoPresent && mcpInitState == MCP_IDLE) {
            // 5V (re)appeared and digipot not initialised: initialise it
            dbg(DBG_EZGO_DETECTED);
            triggerMcpInit();
        }

        // Valid RS485 data -> KEY SSR on, together with the start direction
        // (same moment as the original's RELAY_ON + reverseRelay(1)).
        if (v_rs485Link && !rs485.isTimedOut() && !keyOn) {
            digitalWrite(PIN_SSR_BACK,    SSR_OFF);
            digitalWrite(PIN_SSR_KEY,     SSR_ON);
            digitalWrite(PIN_SSR_FORWARD, SSR_ON);
            dbg(DBG_START_SEQ);
        }

        // Ramp throttle PWM
        if      (pwmSetpoint > pwmValue) pwmValue++;
        else if (pwmSetpoint < pwmValue) pwmValue--;
        setThrottleWiper(pwmValue);
        v_pwmValue = pwmValue;

        // Ramp steering
        if      (steerSetpoint > steerValue) steerValue++;
        else if (steerSetpoint < steerValue) steerValue--;
        setSteering(steerValue);

        // Steer fault
        v_steerFault = !digitalRead(PIN_STEER_FAULT);

        // State machine
        if (v_state == 0) {
            if (v_rs485Link) {
                v_state = 1;
                dbg(DBG_STATE_ACTIVE);
            }
        } else if (v_state == 1) {
            if (rs485.isTimedOut()) {
                pwmSetpoint   = 0;
                steerSetpoint = 0;
                v_rs485Link   = false;
                if (pwmValue == 0) {
                    safeStateCore0();
                    dbg(DBG_STATE_FAULT);
                }
                digitalWrite(PIN_LED_GREEN, LOW);
            }
        } else if (v_state == 2) {
            if (!rs485.isTimedOut() && pwmValue == 0) {
                v_timedOut  = false;
                v_state     = 1;
                v_rs485Link = true;
                dbg(DBG_STATE_RECOVER);
                digitalWrite(PIN_LED_RED, LOW);
            }
        }

        // Drive/fault LEDs
        digitalWrite(PIN_LED_YELLOW, v_driveMode > 0);
        digitalWrite(PIN_LED_RED,    v_state == 2 || v_steerFault);
    }

    // RS485 poll — runs every loop iteration, not just on 1ms tick
    rs485.poll();

    // Process commands from Core 1
    while (rp2040.fifo.available()) {
        processCommand(rp2040.fifo.pop());
    }
}

// =============================================================
// ============================================================
// CORE 1 — UI, CLI, OLED
// =============================================================
// =============================================================

void printHelp() {
    Serial.println(F("\n=== ezgoBridge CLI ==="));
    Serial.println(F("  ?          help"));
    Serial.println(F("  s          status"));
    Serial.print(F("  t <0-")); Serial.print(MCP_WIPER_MAX); Serial.println(F(">  throttle wiper (holds)"));
    Serial.print(F("  b <0-")); Serial.print(MCP_WIPER_MAX); Serial.println(F(">  brake wiper (holds)"));
    Serial.println(F("  f          forward SSR"));
    Serial.println(F("  r          reverse SSR"));
    Serial.println(F("  n          neutral"));
    Serial.println(F("  d          active brake"));
    Serial.println(F("  k <0|1>    key SSR"));
    Serial.println(F("  e <0|1>    EM brake SSR"));
    Serial.println(F("  p <0-255>  steer PWM"));
    Serial.println(F("  l <0|1>    steer direction"));
    Serial.println(F("  x          steer stop"));
    Serial.println(F("  L          blink LEDs"));
    Serial.println(F("  T          self-test"));
    Serial.println(F("  M          RS485 monitor"));
    Serial.println(F("  v          GP28 voltage detect status"));
    Serial.println(F("  w          read both wipers back from the MCP4251"));
    Serial.println(F("  m <0|1>    hold manual t/b values (t/b set hold), m 0 = release"));
    Serial.println(F("  g [ms]     status log on/off (default 100 ms), g 0 = off"));
    Serial.println(F("  R          safe state"));
    Serial.println(F("====================="));
}

void printStatus() {
    Serial.println(F("\n--- Status ---"));
    Serial.print(F("State: "));
    switch (v_state) {
        case 0: Serial.println(F("IDLE")); break;
        case 1: Serial.println(F("ACTIVE")); break;
        case 2: Serial.println(F("FAULT")); break;
    }
    Serial.print(F("RS485 link: "));   Serial.println(v_rs485Link   ? "OK"    : "NO");
    Serial.print(F("EZGo 5V:   "));   Serial.println(v_ezgoPresent ? "YES"   : "NO");
    Serial.print(F("Timed out: "));   Serial.println(v_timedOut    ? "YES"   : "NO");
    Serial.print(F("Drive mode: "));  Serial.println((int)v_driveMode);
    Serial.print(F("PWM value: "));   Serial.println((int)v_pwmValue);
    Serial.print(F("Steer: "));       Serial.println((int)v_steerValue);
    Serial.print(F("TH wiper: "));    Serial.println((int)v_throttleWiper);
    Serial.print(F("BR wiper: "));    Serial.println((int)v_brakeWiper);
    Serial.print(F("Steer fault: ")); Serial.println(v_steerFault ? "FAULT" : "OK");
    Serial.print(F("Switch in: "));   Serial.println(digitalRead(PIN_SWITCH_IN) ? "OPEN" : "CLOSED");
}

void selfTest1() {
    // Self-test runs on Core 1 — commands sent to Core 0 for hardware ops
    Serial.println(F("--- Self-test ---"));
    oled.message("Self-test", "LEDs...", "", "");

    // LED blink sequence (LEDs are driven from Core 0 normally,
    // but during self-test Core 1 drives them directly — acceptable since
    // Core 0 is only writing them in the 1ms tick and self-test is manual)
    uint8_t leds[] = {PIN_LED_GREEN, PIN_LED_YELLOW, PIN_LED_RED, PIN_LED_BLUE};
    for (uint8_t led : leds) { digitalWrite(led, HIGH); delay(150); digitalWrite(led, LOW); delay(100); }
    for (uint8_t led : leds) digitalWrite(led, HIGH); delay(300);
    for (uint8_t led : leds) digitalWrite(led, LOW);

    // SSRs — send commands to Core 0
    const char* ssrNames[] = {"FWD", "BACK", "THROTTLE", "EMBRAKE"};
    uint32_t ssrCmds[] = {
        CMD_SET_DIRECTION | 1,     // forward
        CMD_SET_DIRECTION | 0xFF,  // reverse
        CMD_SET_BRAKE_MODE | 1,    // throttle on (needs direction set)
        CMD_SSR_EMBRAKE | 1
    };
    uint32_t ssrOff[] = {
        CMD_SET_DIRECTION | 0,
        CMD_SET_DIRECTION | 0,
        CMD_SET_BRAKE_MODE | 0xFF,
        CMD_SSR_EMBRAKE | 0
    };
    for (int i = 0; i < 4; i++) {
        Serial.print(F("SSR ")); Serial.print(ssrNames[i]); Serial.println(F(" ON"));
        oled.message("Self-test", "SSR:", ssrNames[i], "");
        rp2040.fifo.push(ssrCmds[i]); delay(250);
        rp2040.fifo.push(ssrOff[i]);  delay(150);
    }

    // MCP4251 sweep via commands
    if (v_ezgoPresent) {
        Serial.println(F("MCP sweep..."));
        oled.message("Self-test", "MCP4251", "Sweep", "");
        for (int w = 0; w <= MCP_WIPER_MAX; w += 8 * WIPER_SCALE) {
            rp2040.fifo.push(CMD_SET_THROTTLE_WIPER | w); delay(20);
        }
        rp2040.fifo.push(CMD_SET_THROTTLE_WIPER | TOPVALUE);
        rp2040.fifo.push(CMD_MANUAL_HOLD | 0);   // release the hold the sweep set
    } else {
        Serial.println(F("MCP skipped — no EZGo power"));
    }

    // Steering test
    Serial.println(F("Steering test..."));
    oled.message("Self-test", "Steering", "FWD 50%", "");
    rp2040.fifo.push(CMD_SET_STEER_DIR | 1);
    rp2040.fifo.push(CMD_SET_STEER_EN  | 1);
    rp2040.fifo.push(CMD_SET_STEER_PWM | 128);
    delay(300);
    rp2040.fifo.push(CMD_SET_STEER_PWM | 0);
    rp2040.fifo.push(CMD_SET_STEER_EN  | 0);

    Serial.println(F("--- Self-test done ---"));
    oled.message("Self-test", "DONE", "", "");
    delay(500);
}

// Periodic status log (Core 1). 0 = off, otherwise interval in ms.
static uint32_t logIntervalMs = 0;

void printLogLine() {
    Serial.print(F("[LOG "));        Serial.print(millis());
    Serial.print(F("] link="));      Serial.print(v_rs485Link ? 1 : 0);
    Serial.print(F(" to="));         Serial.print(v_timedOut ? 1 : 0);
    Serial.print(F(" GP28="));       Serial.print(digitalRead(PIN_PWR_DETECT));
    Serial.print(F(" 5V="));         Serial.print(v_ezgoPresent ? 1 : 0);
    Serial.print(F(" init="));       Serial.print((int)mcpInitState);
    Serial.print(F(" | KEY="));      Serial.print(digitalRead(PIN_SSR_KEY)      == SSR_ON ? 1 : 0);
    Serial.print(F(" FWD="));        Serial.print(digitalRead(PIN_SSR_FORWARD)  == SSR_ON ? 1 : 0);
    Serial.print(F(" REV="));        Serial.print(digitalRead(PIN_SSR_BACK)     == SSR_ON ? 1 : 0);
    Serial.print(F(" THR="));        Serial.print(digitalRead(PIN_SSR_THROTTLE) == SSR_ON ? 1 : 0);   // 1 = P19 contact closed
    Serial.print(F(" EMB="));        Serial.print(digitalRead(PIN_SSR_EMBRAKE)  == SSR_ON ? 1 : 0);
    Serial.print(F(" | TH="));       Serial.print((int)v_throttleWiper);
    Serial.print(F(" BR="));         Serial.print((int)v_brakeWiper);
    Serial.print(F(" pwm="));        Serial.print((int)v_pwmValue);
    Serial.print(F(" mode="));       Serial.print((int)v_driveMode);
    Serial.print(F(" hold="));       Serial.println(v_manualHold ? 1 : 0);
}

void processCLI() {
    static String buf = "";
    static bool monitoring = false;

    if (monitoring) {
        if (Serial.available()) {
            Serial.read(); monitoring = false;
            Serial.println(F("\n[monitor off]"));
            return;
        }
        // In monitor mode, peek at RS485 via shared flag only —
        // we can't read Serial1 from Core 1. Instead show packet count.
        // For raw bytes, use a logic analyser or add a debug UART later.
        return;
    }

    while (Serial.available()) {
        char c = Serial.read();
        if (c == '\n' || c == '\r') {
            buf.trim();
            if (buf.length() == 0) { buf = ""; return; }
            char    cmd = buf[0];
            int32_t arg = (buf.length() > 2) ? buf.substring(2).toInt() : 0;

            switch (cmd) {
                case '?': printHelp(); break;
                case 's': printStatus(); break;
                case 't':
                    rp2040.fifo.push(CMD_SET_THROTTLE_WIPER | constrain(arg, 0, MCP_WIPER_MAX));
                    Serial.print(F("TH wiper -> ")); Serial.println(arg);
                    break;
                case 'b':
                    rp2040.fifo.push(CMD_SET_BRAKE_WIPER | constrain(arg, 0, MCP_WIPER_MAX));
                    Serial.print(F("BR wiper -> ")); Serial.println(arg);
                    break;
                case 'f':
                    rp2040.fifo.push(CMD_SET_DIRECTION | 1);
                    Serial.println(F("FORWARD"));
                    break;
                case 'r':
                    rp2040.fifo.push(CMD_SET_DIRECTION | 0xFF);
                    Serial.println(F("REVERSE"));
                    break;
                case 'n':
                    rp2040.fifo.push(CMD_SET_DIRECTION | 0);
                    rp2040.fifo.push(CMD_SET_BRAKE_MODE | 0);
                    Serial.println(F("NEUTRAL"));
                    break;
                case 'd':
                    rp2040.fifo.push(CMD_SET_BRAKE_MODE | 0xFF);
                    Serial.println(F("ACTIVE BRAKE"));
                    break;
                case 'k':
                    rp2040.fifo.push(CMD_SSR_KEY | (arg ? 1 : 0));
                    Serial.print(F("KEY -> ")); Serial.println(arg ? "ON" : "OFF");
                    break;
                case 'e':
                    rp2040.fifo.push(CMD_SSR_EMBRAKE | (arg ? 1 : 0));
                    Serial.print(F("EMBRAKE -> ")); Serial.println(arg ? "ON" : "OFF");
                    break;
                case 'p':
                    rp2040.fifo.push(CMD_SET_STEER_PWM | constrain(arg, 0, 255));
                    Serial.print(F("STEER PWM -> ")); Serial.println(arg);
                    break;
                case 'l':
                    rp2040.fifo.push(CMD_SET_STEER_DIR | (arg ? 1 : 0));
                    Serial.print(F("STEER DIR -> ")); Serial.println(arg ? "FWD" : "REV");
                    break;
                case 'x':
                    rp2040.fifo.push(CMD_SET_STEER_PWM | 0);
                    rp2040.fifo.push(CMD_SET_STEER_EN  | 0);
                    Serial.println(F("STEER STOP"));
                    break;
                case 'L': {
                    uint8_t leds[] = {PIN_LED_GREEN, PIN_LED_YELLOW, PIN_LED_RED, PIN_LED_BLUE};
                    for (int i = 0; i < 3; i++) {
                        for (uint8_t led : leds) { digitalWrite(led, HIGH); delay(80); digitalWrite(led, LOW); delay(60); }
                    }
                    Serial.println(F("LED blink done"));
                    break;
                }
                case 'T': selfTest1(); break;
                case 'M':
                    monitoring = true;
                    Serial.println(F("[RS485 monitor — link status shows in 's' — any key to stop]"));
                    break;
                case 'v': {
                    // Raw GP28 voltage detection check
                    // Analog level (measured on Core 0, pull-up active)
                    v_gp28_done = false;
                    rp2040.fifo.push(CMD_ADC_GP28);
                    uint32_t t0 = millis();
                    while (!v_gp28_done && millis() - t0 < 100) delay(1);
                    if (v_gp28_done) {
                        uint16_t mv = v_gp28_mV;
                        Serial.print(F("GP28 analog: "));
                        Serial.print(mv);
                        Serial.print(F(" mV  ["));
                        const int bars = 33;                 // 100 mV per char
                        int n = constrain(mv / 100, 0, bars);
                        for (int i = 0; i < bars; i++) Serial.print(i < n ? '#' : '.');
                        Serial.println(F("]  0V..3.3V"));
                        Serial.println(F("  ~3300 = optocoupler OFF (pull-up only), <~800 = optocoupler ON, in between = weak LED current"));
                    } else {
                        Serial.println(F("GP28 analog: no reply from Core 0"));
                    }
                    int raw = digitalRead(PIN_PWR_DETECT);
                    Serial.print(F("GP28 raw: "));
                    Serial.print(raw);
                    Serial.print(F("  ("));
                    Serial.print(raw == LOW ? "LOW = optocoupler ON = EZGo 5V PRESENT"
                                            : "HIGH = optocoupler OFF = no EZGo power");
                    Serial.println(F(")"));
                    Serial.print(F("v_ezgoPresent: "));
                    Serial.println((bool)v_ezgoPresent ? "true" : "false");
                    Serial.print(F("mcpInitState: "));
                    Serial.println((int)mcpInitState);
                    Serial.print(F("  0=IDLE 1=SETTLE 2=SPI 3=VERIFY 4=WIPERS 5=KEY 6=DIR 7=DONE 8=FAIL"));
                    break;
                }
                case 'w': {
                    // Read both wipers back from the MCP4251 over SPI (MISO)
                    v_rb_done = false;
                    rp2040.fifo.push(CMD_READ_WIPERS);
                    uint32_t t0 = millis();
                    while (!v_rb_done && millis() - t0 < 100) delay(1);
                    if (!v_rb_done) { Serial.println(F("wiper readback: no reply from Core 0")); break; }
                    Serial.print(F("MCP readback: throttle(W0)="));
                    if (v_rbW0 < 0) Serial.print(F("n/a")); else Serial.print((int)v_rbW0);
                    Serial.print(F("  brake(W1)="));
                    if (v_rbW1 < 0) Serial.print(F("n/a")); else Serial.print((int)v_rbW1);
                    Serial.print(F("   | commanded TH="));  Serial.print((int)v_throttleWiper);
                    Serial.print(F(" BR="));                 Serial.print((int)v_brakeWiper);
                    Serial.print(F("   hold="));             Serial.println(v_manualHold ? 1 : 0);
                    Serial.print(F("  (0.."));  Serial.print(MCP_WIPER_MAX);
                    Serial.println(F("; expected wiper V = Vref x (1 - code/MAX): 236 = ~0.4 V idle, 20 = ~4.6 V full)"));
                    break;
                }
                case 'm':
                    // m 1 = hold manual t/b values, m 0 = release (RS485 control resumes)
                    rp2040.fifo.push(CMD_MANUAL_HOLD | (arg ? 1 : 0));
                    Serial.println(arg ? F("manual hold ON") : F("manual hold OFF"));
                    break;
                case 'g':
                    // g = toggle at 100 ms, g <ms> = interval (20..5000), g 0 = off
                    if (buf.length() > 2) logIntervalMs = (arg <= 0) ? 0 : constrain(arg, 20, 5000);
                    else                  logIntervalMs = logIntervalMs ? 0 : 100;
                    if (logIntervalMs) { Serial.print(F("log ON, every ")); Serial.print(logIntervalMs); Serial.println(F(" ms")); }
                    else               { Serial.println(F("log OFF")); }
                    break;
                case 'R':
                    rp2040.fifo.push(CMD_SAFE_STATE);
                    Serial.println(F("Safe state sent"));
                    break;
                default:
                    Serial.print(F("Unknown: ")); Serial.println(cmd);
                    break;
            }
            buf = "";
        } else {
            if (buf.length() < 32) buf += c;
        }
    }
}

// Core 1 setup
void setup1() {
    // Wait for Core 0 to finish hardware init
    while (!rp2040.fifo.available()) tight_loop_contents();
    rp2040.fifo.pop(); // consume the ready signal

    Serial.begin(115200);
    delay(500);

    // OLED on Core 1 only
    if (!oled.begin()) {
        Serial.println(F("OLED not found"));
    } else {
        oled.message("ezgoBridge", "Core1 ready",
                     v_ezgoPresent ? "EZGo: OK" : "EZGo: --",
                     "Waiting RS485");
    }

    Serial.println(F("\nezgoBridge ready. Type ? for help."));
    Serial.print(F("GP28 raw: "));
    Serial.print(digitalRead(PIN_PWR_DETECT));
    Serial.print(F("  EZGo 5V: "));
    Serial.println(v_ezgoPresent ? "DETECTED" : "NOT PRESENT");
    printHelp();
}

// Print debug message from Core 0
void printDebug(uint32_t code) {
    Serial.print('[');
    Serial.print(millis());
    Serial.print(F(" C0] "));
    switch (code) {
        case DBG_MCP_START:        Serial.println(F("MCP init start")); break;
        case DBG_MCP_SPI_OK:       Serial.println(F("MCP SPI begin — trying transfer...")); break;
        case DBG_MCP_SPI_FAIL:     Serial.println(F("MCP SPI FAILED — no response")); break;
        case DBG_MCP_WIPER0_OK:    Serial.println(F("MCP wiper verify OK")); break;
        case DBG_MCP_WIPER0_FAIL:  Serial.println(F("MCP wiper verify FAILED")); break;
        case DBG_MCP_WIPER1_FAIL:  Serial.println(F("MCP set wipers FAILED")); break;
        case DBG_MCP_DONE:         Serial.println(F("MCP wipers set OK")); break;
        case DBG_MCP_TIMEOUT:      Serial.println(F("MCP init TIMEOUT — max retries")); break;
        case DBG_EZGO_DETECTED:    Serial.println(F("EZGo power detected")); break;
        case DBG_EZGO_LOST:        Serial.println(F("EZGo power LOST")); break;
        case DBG_STATE_ACTIVE:     Serial.println(F("State -> ACTIVE")); break;
        case DBG_STATE_FAULT:      Serial.println(F("State -> FAULT (timeout)")); break;
        case DBG_STATE_RECOVER:    Serial.println(F("State -> RECOVER")); break;
        case DBG_SETTLE_DONE:      Serial.println(F("KEY SSR on, direction set")); break;
        case DBG_START_SEQ:        Serial.println(F("RS485 data valid -> KEY SSR + start direction ON")); break;
        default:
            Serial.print(F("Unknown debug code: 0x"));
            Serial.println(code, HEX);
    }
}

// Core 1 main loop
void loop1() {
    static unsigned long oledTime    = 0;
    static bool          lastGP28    = true;  // HIGH = no power (pull-up default)
    static bool          lastEzgo    = false;
    unsigned long now = millis();

    // Read debug messages from Core 0
    while (rp2040.fifo.available()) {
        uint32_t msg = rp2040.fifo.pop();
        if ((msg & DBG_TYPE_MASK) == 0xDB000000UL) {
            printDebug(msg);
        }
    }

    // Detect GP28 hardware changes and report immediately
    bool gp28now = digitalRead(PIN_PWR_DETECT);
    if (gp28now != lastGP28) {
        lastGP28 = gp28now;
        Serial.print(F("GP28 changed -> "));
        Serial.print(gp28now == LOW ? "LOW" : "HIGH");
        Serial.println(gp28now == LOW ? " (EZGo power ON)" : " (EZGo power OFF)");
    }

    // Detect v_ezgoPresent changes (set by Core 0 state machine)
    bool ezgoNow = (bool)v_ezgoPresent;
    if (ezgoNow != lastEzgo) {
        lastEzgo = ezgoNow;
        Serial.print(F("v_ezgoPresent -> "));
        Serial.println(ezgoNow ? "true (MCP ready)" : "false");
        oled.message("ezgoBridge",
                     ezgoNow ? "EZGo: READY" : "EZGo: LOST",
                     ezgoNow ? "MCP4251 OK"  : "No power",
                     "");
    }

    processCLI();

    // Periodic status log
    static uint32_t lastLog = 0;
    if (logIntervalMs && now - lastLog >= logIntervalMs) {
        lastLog = now;
        printLogLine();
    }

    // OLED update at 5Hz — fast enough for status, slow enough not to block
    if (now - oledTime >= 200) {
        oledTime = now;
        oled.update(
            (bool)v_rs485Link,
            (bool)v_ezgoPresent,
            (int)v_driveMode,
            (int)v_throttleWiper,
            (int)v_brakeWiper,
            (int)v_steerValue,
            (bool)v_steerFault,
            (bool)v_timedOut,
            (int)v_pwmValue,
            digitalRead(PIN_SSR_FORWARD) == SSR_ON,
            digitalRead(PIN_SSR_BACK)    == SSR_ON,
            digitalRead(PIN_SSR_THROTTLE) == THR_DRIVE_LEVEL   // "drive" indicator (not the raw contact state)
        );
    }
}