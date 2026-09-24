#include "tuning_display.h"
#include "config.h"
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

static Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);
static bool displayReady = false;

void TuningDisplay_Init() {
    Wire.setSDA(OLED_SDA);
    Wire.setSCL(OLED_SCL);
    Wire.begin();
    Wire.setClock(400000);
    // A missing OLED must not lock the control program.
    Wire.beginTransmission(OLED_ADDR);
    if (Wire.endTransmission() != 0) return;
    displayReady = display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR);
}

void TuningDisplay_Update(const char* title, const char* state, const char* reason,
                          float distance, float targetDistance, float leftSpeed,
                          float rightSpeed, uint16_t front, uint16_t left, uint16_t right) {
    if (!displayReady) return;
    display.clearDisplay();
    display.setTextSize(1);
    display.setTextColor(SSD1306_WHITE);
    display.setCursor(0, 0);
    display.println(title);
    display.println(state);
    display.println(reason);
    display.print("mm "); display.print(distance, 0);
    display.print('/'); display.println(targetDistance, 0);
    display.print("v "); display.print(leftSpeed, 0);
    display.print('/'); display.println(rightSpeed, 0);
    if (front != UINT16_MAX) {
        display.print("F"); display.print(front);
        display.print(" L"); display.print(left);
        display.print(" R"); display.println(right);
    } else {
        display.println("DIP1 off/on: start");
    }
    display.println("DIP2 ON: stop");
    display.display();
}
