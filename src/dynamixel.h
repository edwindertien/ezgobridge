#pragma once
#include <Arduino.h>
#include "config.h"

#define DYNAMIXEL_BUFFER_SIZE 128

// Callback — implement in main sketch
void onDynamixelPacket(uint8_t id, uint8_t length, const uint8_t* data);

class DynamixelReader {
public:
    void begin() {
        // EarlePhilhower: UART0 on GP0/GP1 = Serial1
        Serial1.setTX(PIN_RS485_TX);  // GP0
        Serial1.setRX(PIN_RS485_RX);  // GP1
        Serial1.begin(RS485_BAUD);
        pinMode(PIN_RS485_SR, OUTPUT);
        digitalWrite(PIN_RS485_SR, LOW); // default = receive
        _state = WAIT_HEADER1;
        _timeoutCounter = 0;
    }

    void poll() {
        while (Serial1.available()) {
            uint8_t c = Serial1.read();
            _parse(c);
        }
    }

    void nudgeTimeout() { _timeoutCounter++; }
    void resetTimeout() { _timeoutCounter = 0; }
    int  getTimeout()   { return _timeoutCounter; }
    bool isTimedOut()   { return _timeoutCounter > TIMEOUT_MS; }

    // Send a raw byte (rarely needed — we're primarily a receiver)
    void transmitByte(uint8_t b) {
        digitalWrite(PIN_RS485_SR, HIGH);
        delayMicroseconds(RS485_INTERPACKET_US);
        Serial1.write(b);
        Serial1.flush();
        digitalWrite(PIN_RS485_SR, LOW);
    }

private:
    enum State {
        WAIT_HEADER1,
        WAIT_HEADER2,
        WAIT_ID,
        WAIT_LENGTH,
        WAIT_DATA
    } _state = WAIT_HEADER1;

    uint8_t  _id = 0;
    uint8_t  _length = 0;
    uint8_t  _count = 0;
    uint16_t _checksum = 0;
    uint8_t  _buf[DYNAMIXEL_BUFFER_SIZE];
    volatile int _timeoutCounter = 0;

    void _parse(uint8_t c) {
        switch (_state) {
            case WAIT_HEADER1:
                if (c == 0xFF) _state = WAIT_HEADER2;
                break;
            case WAIT_HEADER2:
                _state = (c == 0xFF) ? WAIT_ID : WAIT_HEADER1;
                break;
            case WAIT_ID:
                if (c != ID_DRIVE && c != ID_STEER) {
                    _state = WAIT_HEADER1;
                    break;
                }
                _id = c;
                _checksum = c;
                _state = WAIT_LENGTH;
                break;
            case WAIT_LENGTH:
                _length = c;
                _count = 0;
                _checksum += c;
                _state = WAIT_DATA;
                break;
            case WAIT_DATA:
                if (_count < DYNAMIXEL_BUFFER_SIZE)
                    _buf[_count] = c;
                _checksum += c;
                _count++;
                if (_count >= _length) {
                    if ((_checksum & 0xFF) == 0xFF && _count < DYNAMIXEL_BUFFER_SIZE) {
                        resetTimeout();
                        onDynamixelPacket(_id, _length, _buf);
                    }
                    _state = WAIT_HEADER1;
                }
                break;
        }
    }
};
