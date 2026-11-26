#pragma once
#include <Arduino.h>
#include "config.h"

// MCP4251 register addresses
#define MCP4251_WIPER0_ADDR     0x00
#define MCP4251_WIPER1_ADDR     0x10

// MCP4251 commands
#define MCP4251_CMD_WRITE       0x00
#define MCP4251_CMD_READ        0x0C

// Bit-bang timing — 10us half period = ~50kHz
// Slow and safe, immune to ADUM241D propagation delay
#define BB_HALF_US              10

class MCP4251 {
public:
    MCP4251(uint8_t csPin) : _cs(csPin) {}

    // Call once at startup — pin setup only, no transfer
    void beginPins() {
        pinMode(_cs,          OUTPUT); digitalWrite(_cs,          HIGH);
        pinMode(PIN_SPI_SCK,  OUTPUT); digitalWrite(PIN_SPI_SCK,  LOW);
        pinMode(PIN_SPI_MOSI, OUTPUT); digitalWrite(PIN_SPI_MOSI, LOW);
        pinMode(PIN_SPI_MISO, INPUT);
    }

    // Probe: write value, read back, verify match
    // Fully bit-bang — cannot hang
    // Logical value (original-code meaning) <-> physical wiper register value.
    // With MCP_OUTPUT_INVERT the register holds N - logical (see config.h).
    static uint16_t _phys(uint16_t logical) {
        if (logical > MCP_WIPER_MAX) logical = MCP_WIPER_MAX;
        return MCP_OUTPUT_INVERT ? (uint16_t)(MCP_WIPER_MAX - logical) : logical;
    }

    // The probe writes the real idle values (v0 = throttle, v1 = brake, logical) so the
    // wipers go straight to idle instead of passing through a test value.
    bool probe(uint16_t v0, uint16_t v1) {
        v0 = _phys(v0);
        v1 = _phys(v1);
        _bbWrite(MCP4251_WIPER0_ADDR | MCP4251_CMD_WRITE | ((v0 >> 8) & 0x03), v0 & 0xFF);
        delayMicroseconds(50);
        uint16_t rb = _bbRead(MCP4251_WIPER0_ADDR | MCP4251_CMD_READ);
        if ((rb & 0x1FF) != v0) return false;
        _bbWrite(MCP4251_WIPER1_ADDR | MCP4251_CMD_WRITE | ((v1 >> 8) & 0x03), v1 & 0xFF);
        delayMicroseconds(50);
        rb = _bbRead(MCP4251_WIPER1_ADDR | MCP4251_CMD_READ);
        return ((rb & 0x1FF) == v1);
    }

    // Mark as ready after successful probe
    void setReady() { _ready = true; }

    bool ready() { return _ready; }

    // value: 0..MCP_WIPER_MAX (128 for 7-bit MCP4251, 256 for 8-bit MCP4261).
    // 16-bit frame: [addr:4][cmd:2][data bits 9..8] [data bits 7..0]
    bool setWiper(uint8_t channel, uint16_t value) {
        if (!_ready) return false;
        if (value > MCP_WIPER_MAX) value = MCP_WIPER_MAX;
        uint16_t reg = _phys(value);            // logical -> physical register value
        uint8_t addr = (channel == 0) ? MCP4251_WIPER0_ADDR
                                      : MCP4251_WIPER1_ADDR;
        _bbWrite(addr | MCP4251_CMD_WRITE | ((reg >> 8) & 0x03), reg & 0xFF);
        if (channel == 0) _wiper0 = value;
        else              _wiper1 = value;
        return true;
    }

    uint16_t readWiper(uint8_t channel) {
        if (!_ready) return 0xFFFF;
        uint8_t addr = (channel == 0) ? MCP4251_WIPER0_ADDR
                                      : MCP4251_WIPER1_ADDR;
        return _phys(_bbRead(addr | MCP4251_CMD_READ) & 0x1FF);   // physical -> logical
    }

    uint16_t getWiper(uint8_t channel) {
        return (channel == 0) ? _wiper0 : _wiper1;
    }

    void invalidate() {
        _ready = false;
        beginPins(); // re-assert manual pin control
    }

private:
    uint8_t  _cs;
    bool     _ready  = false;
    uint16_t _wiper0 = 0;
    uint16_t _wiper1 = 0;

    uint8_t _bbByte(uint8_t out) {
        uint8_t in = 0;
        for (int i = 7; i >= 0; i--) {
            digitalWrite(PIN_SPI_MOSI, (out >> i) & 1);
            delayMicroseconds(BB_HALF_US);
            digitalWrite(PIN_SPI_SCK, HIGH);
            delayMicroseconds(BB_HALF_US);
            in = (in << 1) | (uint8_t)digitalRead(PIN_SPI_MISO);
            digitalWrite(PIN_SPI_SCK, LOW);
        }
        return in;
    }

    void _bbWrite(uint8_t cmd, uint8_t data) {
        digitalWrite(_cs, LOW);
        delayMicroseconds(BB_HALF_US);
        _bbByte(cmd);
        _bbByte(data);
        delayMicroseconds(BB_HALF_US);
        digitalWrite(_cs, HIGH);
        delayMicroseconds(BB_HALF_US);
    }

    uint16_t _bbRead(uint8_t cmd) {
        digitalWrite(_cs, LOW);
        delayMicroseconds(BB_HALF_US);
        uint8_t hi = _bbByte(cmd);
        uint8_t lo = _bbByte(0x00);
        delayMicroseconds(BB_HALF_US);
        digitalWrite(_cs, HIGH);
        delayMicroseconds(BB_HALF_US);
        return ((hi & 0x01) << 8) | lo;
    }
};