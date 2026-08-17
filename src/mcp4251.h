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
    bool probe() {
        _bbWrite(MCP4251_WIPER0_ADDR | MCP4251_CMD_WRITE, 64);
        delayMicroseconds(50);
        uint16_t rb = _bbRead(MCP4251_WIPER0_ADDR | MCP4251_CMD_READ);
        if ((rb & 0x7F) != 64) return false;
        _bbWrite(MCP4251_WIPER1_ADDR | MCP4251_CMD_WRITE, 64);
        delayMicroseconds(50);
        rb = _bbRead(MCP4251_WIPER1_ADDR | MCP4251_CMD_READ);
        return ((rb & 0x7F) == 64);
    }

    // Mark as ready after successful probe
    void setReady() { _ready = true; }

    bool ready() { return _ready; }

    bool setWiper(uint8_t channel, uint8_t value) {
        if (!_ready) return false;
        value = constrain(value, 0, 127);
        uint8_t addr = (channel == 0) ? MCP4251_WIPER0_ADDR
                                      : MCP4251_WIPER1_ADDR;
        _bbWrite(addr | MCP4251_CMD_WRITE, value);
        if (channel == 0) _wiper0 = value;
        else              _wiper1 = value;
        return true;
    }

    uint16_t readWiper(uint8_t channel) {
        if (!_ready) return 0xFFFF;
        uint8_t addr = (channel == 0) ? MCP4251_WIPER0_ADDR
                                      : MCP4251_WIPER1_ADDR;
        return _bbRead(addr | MCP4251_CMD_READ);
    }

    uint8_t getWiper(uint8_t channel) {
        return (channel == 0) ? _wiper0 : _wiper1;
    }

    void invalidate() {
        _ready = false;
        beginPins(); // re-assert manual pin control
    }

private:
    uint8_t  _cs;
    bool     _ready  = false;
    uint8_t  _wiper0 = 0;
    uint8_t  _wiper1 = 0;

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