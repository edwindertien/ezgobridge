#pragma once
#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include "config.h"

class Display {
public:
    Display() : _oled(OLED_WIDTH, OLED_HEIGHT, &Wire, OLED_RESET) {}

    bool begin() {
        Wire.setSDA(PIN_SDA);
        Wire.setSCL(PIN_SCL);
        Wire.begin();
        if (!_oled.begin(SSD1306_SWITCHCAPVCC, OLED_ADDRESS)) {
            return false;
        }
        _oled.setTextColor(SSD1306_WHITE);
        _oled.clearDisplay();
        _oled.display();
        _available = true;
        return true;
    }

    bool available() { return _available; }

    // Full status refresh — call at low rate (~5Hz)
    void update(
        bool rs485Link,
        bool ezgoPresent,
        int  driveMode,
        int  throttleWiper,
        int  brakeWiper,
        int  steerValue,
        bool steerFault,
        bool timedOut,
        int  pwmValue      = 0,
        bool ssrFwd        = false,
        bool ssrBack       = false,
        bool ssrDrive      = false
    ) {
        if (!_available) return;
        _oled.clearDisplay();
        _oled.setTextSize(1);

        // Line 1: RS485 + EZGo status
        _oled.setCursor(0, 0);
        _oled.print(rs485Link   ? "485:OK " : "485:-- ");
        _oled.print(ezgoPresent ? "EZ:OK " : "EZ:-- ");
        _oled.println(timedOut  ? "TMO" : "   ");

        // Line 2: drive mode + direction SSRs
        _oled.setCursor(0, 8);
        if      (driveMode > 0)  _oled.print("DRIVE  ");
        else if (driveMode < 0)  _oled.print("BRAKE  ");
        else                     _oled.print("NEUTR  ");
        _oled.print(ssrFwd  ? "FW " : "   ");
        _oled.print(ssrBack ? "BK"  : "  ");

        // Line 3: PWM + steering
        _oled.setCursor(0, 16);
        _oled.print("PWM:");
        _oled.print(pwmValue);
        _oled.print(" ST:");
        _oled.print(steerValue);

        // Line 4: wiper values (only meaningful with EZGo power)
        _oled.setCursor(0, 24);
        if (ezgoPresent) {
            _oled.print("TH:");
            _oled.print(throttleWiper);
            _oled.print(" BR:");
            _oled.print(brakeWiper);
        } else {
            _oled.print(steerFault ? "!STEER  " : "        ");
            _oled.print("NO EZGO PWR");
        }

        _oled.display();
    }

    // Simple message (for startup / self-test)
    void message(const char* line1, const char* line2 = "", const char* line3 = "", const char* line4 = "") {
        if (!_available) return;
        _oled.clearDisplay();
        _oled.setTextSize(1);
        _oled.setCursor(0, 0);  _oled.println(line1);
        _oled.setCursor(0, 8);  _oled.println(line2);
        _oled.setCursor(0, 16); _oled.println(line3);
        _oled.setCursor(0, 24); _oled.println(line4);
        _oled.display();
    }

    Adafruit_SSD1306& raw() { return _oled; }

private:
    Adafruit_SSD1306 _oled;
    bool _available = false;
};