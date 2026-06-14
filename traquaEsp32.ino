// =============================================================================
//  Traqua GROUP3 ESP32 firmware
//  Advertises a BLE peripheral named "TRAQUA" and pushes JSON sensor data.
//  Currently reads:
//    • Temperature + humidity from an SHT21 / HTU21 / GY-21 / Si7021 (I2C)
//    • Bottle weight from an analog pressure sensor on GPIO 34 (ADC1)
//  pH and TDS are still stubbed.
//
//  UUIDs and device name MUST match src/ble/BleConfig.ts in the app.
//
//  Board:    ESP32 Dev Module
//  Wiring:
//    SHT21/HTU21/GY-21/Si7021 → ESP32
//      VCC → 3V3   GND → GND   SDA → GPIO 21   SCL → GPIO 22
//    Pressure sensor analog out → GPIO 34  (ADC1, input-only)
//      VCC → 3V3 or 5V (depending on sensor)   GND → GND
//    Gravity TDS Meter V1.0 analog out → GPIO 35  (ADC1, input-only)
//      VCC → 3V3 (NOT 5V — keeps the ADC pin within range)   GND → GND
//    Magnetic reed switch → GPIO 27 and GND  (uses internal pull-up)
//      Magnet present → switch CLOSED → device runs, UVC interlock satisfied
//      Magnet absent  → switch OPEN   → UVC forced OFF, device halts
//    UVC light driver (MOSFET/relay gate) → GPIO 26
//      HIGH = UVC ON, LOW = UVC OFF (active-high driver assumed)
//      GPIO 26 boots LOW, so the UVC light is OFF during every reset.
//    ADXL345 3-axis accelerometer (I2C bus 1, address 0x53)
//      VCC → 3V3   GND → GND   SDA → GPIO 18   SCL → GPIO 19
//      (shares I2C bus 1 with the OLED display)
//      INT1 → GPIO 25  (reserved; not required for polled tilt detection)
//    Water-quality LEDs:
//      GREEN → GPIO 16 → resistor → GND
//      RED   → GPIO 17 → resistor → GND
//
//  SAFETY: the reed switch is a hardware interlock for the UVC light. The UVC
//  light can NEVER be energised unless the magnet is detected. A broken switch
//  wire reads as "open" → UVC off (fail-safe).
//  The app can send a UVC ON command over BLE but uvcOn() still checks the
//  interlock — no magnet, no light, regardless of what the app requests.
//
//  Libraries: "Adafruit Si7021", "Adafruit SSD1306", "Adafruit GFX"
//             (the ADXL345 is driven directly over I2C — no extra library)
// =============================================================================

#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include <Adafruit_Si7021.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>

// --- BLE identifiers — must match src/ble/BleConfig.ts -----------------------
#define DEVICE_NAME              "TRAQUA"
#define SERVICE_UUID             "4fafc201-1fb5-459e-8fcc-c5c9c331914b"
#define CHARACTERISTIC_UUID      "beb5483e-36e1-4688-b7f5-ea07361b26a8"
#define COMMAND_CHARACTERISTIC_UUID "cba1d466-344c-4be3-ab3f-189f80dd7518"

// --- I2C pins ----------------------------------------------------------------
const int SDA_PIN = 21;
const int SCL_PIN = 22;

// --- Pressure sensor (analog, ADC1) -----------------------------------------
const int PRESSURE_PIN = 34;

const int   PRESSURE_RAW_EMPTY = 620;
const int   PRESSURE_RAW_FULL  = 3000;
const float FULL_BOTTLE_ML     = 750.0f;
const int   PRESSURE_SAMPLES   = 16;

// --- TDS meter (Gravity TDS V1.0, analog, ADC1) -----------------------------
const int   TDS_PIN     = 35;
const int   TDS_SAMPLES = 16;
const float TDS_VREF    = 3.3f;
const float TDS_FACTOR  = 0.5f;

// --- Magnetic reed switch (UVC safety interlock) -----------------------------
const int      REED_PIN         = 27;
const uint32_t REED_DEBOUNCE_MS = 60;

// --- UVC light control -------------------------------------------------------
const int UVC_PIN = 26;

// --- Water-quality status LEDs -----------------------------------------------
const int LED_GREEN = 16;
const int LED_RED   = 17;

const int   TDS_SAFE_MAX = 500;
const float PH_SAFE_MIN  = 6.5f;
const float PH_SAFE_MAX  = 8.5f;

// --- Temperature alert threshold ---------------------------------------------
const float TEMP_ALERT_THRESHOLD = 30.0f;

// --- Daily goal tracking -----------------------------------------------------
const float    DAILY_GOAL_ML    = 2000.0f;
const uint32_t RESET_IF_IDLE_MS = 12UL * 60UL * 60UL * 1000UL;

// --- OLED display ------------------------------------------------------------
const int      DISP_SDA  = 18;
const int      DISP_SCL  = 19;
const int      DISP_W    = 128;
const int      DISP_H    = 64;
const uint8_t  DISP_ADDR = 0x3C;
Adafruit_SSD1306 display(DISP_W, DISP_H, &Wire1, -1);
bool             dispReady = false;

// --- ADXL345 accelerometer ---------------------------------------------------
const uint8_t ADXL_ADDR      = 0x53;
const int     ADXL_INT_PIN   = 25;
const float   DRINK_TILT_DEG = 50.0f;

// --- Sample rate -------------------------------------------------------------
const uint32_t SAMPLE_INTERVAL_MS = 2000;

// --- Hydration reminder ------------------------------------------------------
const uint32_t HYDRATION_REMINDER_MS = 30UL * 60UL * 1000UL;
uint32_t       lastDrinkMs = 0;

// --- Daily intake tracking ---------------------------------------------------
const float DRINK_DROP_ML   = 15.0f;
float       consumedTodayMl = 0.0f;
float       prevVolumeMl    = -1.0f;

// --- Sensor + BLE state ------------------------------------------------------
Adafruit_Si7021    sht      = Adafruit_Si7021();
bool               shtReady = false;
bool               accelReady = false;

BLEServer*         pServer                = nullptr;
BLECharacteristic* pCharacteristic        = nullptr;
BLECharacteristic* pCommandCharacteristic = nullptr;   // ← receives app commands
bool               deviceConnected = false;
bool               wasConnected    = false;

// =============================================================================
//  BLE server callbacks
// =============================================================================

class ServerCallbacks : public BLEServerCallbacks {
    void onConnect(BLEServer*) override {
        deviceConnected = true;
        Serial.println(F("[BLE] Client connected"));
    }
    void onDisconnect(BLEServer*) override {
        deviceConnected = false;
        Serial.println(F("[BLE] Client disconnected"));
    }
};

// =============================================================================
//  UVC interlock + reed switch helpers
// =============================================================================

bool magnetPresent() {
    return digitalRead(REED_PIN) == LOW;
}

bool magnetPresentStable() {
    for (int i = 0; i < 3; i++) {
        if (digitalRead(REED_PIN) != LOW) return false;
        delay(REED_DEBOUNCE_MS);
    }
    return digitalRead(REED_PIN) == LOW;
}

void uvcOff() {
    digitalWrite(UVC_PIN, LOW);
}

bool uvcOn() {
    if (!magnetPresent()) {
        uvcOff();
        return false;
    }
    digitalWrite(UVC_PIN, HIGH);
    return true;
}

void waitForMagnet() {
    if (magnetPresentStable()) return;
    Serial.println(F("[Safety] Interlock OPEN — waiting for magnet…"));
    while (!magnetPresentStable()) {
        uvcOff();
        delay(150);
    }
    Serial.println(F("[Safety] Interlock CLOSED — magnet detected"));
}

// =============================================================================
//  BLE command characteristic — receives UVC on/off from the app
//  Byte 0x01 = UVC ON, 0x00 = UVC OFF.
//  uvcOn() still enforces the reed-switch interlock — no magnet, no light.
// =============================================================================

class CommandCallbacks : public BLECharacteristicCallbacks {
    void onWrite(BLECharacteristic* pChar) override {
        uint8_t* data = pChar->getData();
        size_t   len  = pChar->getLength();
        if (len < 1) return;

        if (data[0] == 0x01) {
            bool fired = uvcOn();
            Serial.println(fired
                ? F("[BLE] Command: UVC ON — light fired")
                : F("[BLE] Command: UVC ON — blocked (no magnet)"));
        } else if (data[0] == 0x00) {
            uvcOff();
            Serial.println(F("[BLE] Command: UVC OFF"));
        }
    }
};

// =============================================================================
//  Water-quality evaluation + status LEDs
// =============================================================================

bool waterIsSafe(float ph, int tds) {
    return (tds <= TDS_SAFE_MAX) &&
           (ph >= PH_SAFE_MIN) && (ph <= PH_SAFE_MAX);
}

void setWaterStatusLeds(bool safe) {
    digitalWrite(LED_GREEN, safe ? HIGH : LOW);
    digitalWrite(LED_RED,   safe ? LOW  : HIGH);
}

// =============================================================================
//  OLED display
// =============================================================================

void drawCentered(const char* text, int y, uint8_t size) {
    int16_t x1, y1; uint16_t w, h;
    display.setTextSize(size);
    display.getTextBounds(text, 0, y, &x1, &y1, &w, &h);
    display.setCursor((DISP_W - w) / 2, y);
    display.print(text);
}

const int LOGO_W = 128;
const int LOGO_H = 48;
const unsigned char TRAQUA_LOGO[] PROGMEM = {
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x10, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x10, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x38, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x38, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x7C, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x7C, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x7C, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0xFE, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0xFE, 0x00, 0x07, 0xFF, 0x7F, 0x80, 0x3E, 0x00, 0x7E, 0x0E, 0x07, 0x03, 0xE0, 0x00,
    0x00, 0x01, 0xFF, 0x00, 0x07, 0xFF, 0x7F, 0xE0, 0x3E, 0x00, 0xFF, 0x0E, 0x07, 0x03, 0xE0, 0x00,
    0x00, 0x01, 0xFF, 0x00, 0x07, 0xFF, 0x7F, 0xF0, 0x7E, 0x01, 0xFF, 0x8E, 0x07, 0x07, 0xE0, 0x00,
    0x00, 0x01, 0xFF, 0x00, 0x00, 0x70, 0x70, 0xF0, 0x7F, 0x03, 0xC3, 0xCE, 0x07, 0x07, 0xF0, 0x00,
    0x00, 0x03, 0xFF, 0x80, 0x00, 0x70, 0x70, 0x70, 0x77, 0x07, 0x81, 0xEE, 0x07, 0x07, 0x70, 0x00,
    0x00, 0x03, 0xFF, 0x80, 0x00, 0x70, 0x70, 0xF0, 0xF7, 0x07, 0x00, 0xEE, 0x07, 0x0F, 0x70, 0x00,
    0x00, 0x07, 0xFF, 0xC0, 0x00, 0x70, 0x7F, 0xF0, 0xE7, 0x87, 0x00, 0xEE, 0x07, 0x0E, 0x78, 0x00,
    0x00, 0x07, 0xFF, 0xC0, 0x00, 0x70, 0x7F, 0xE0, 0xE3, 0x87, 0x00, 0xEE, 0x07, 0x0E, 0x38, 0x00,
    0x00, 0x0E, 0x3F, 0xE0, 0x00, 0x70, 0x7F, 0xC1, 0xE3, 0x87, 0x00, 0xEE, 0x07, 0x1E, 0x38, 0x00,
    0x00, 0x0C, 0x1F, 0xE0, 0x00, 0x70, 0x77, 0xC1, 0xFF, 0xC7, 0x81, 0xEE, 0x07, 0x1F, 0xFC, 0x00,
    0x00, 0x1C, 0x1F, 0xF0, 0x00, 0x70, 0x73, 0xC1, 0xFF, 0xC3, 0xC3, 0xCF, 0x0F, 0x1F, 0xFC, 0x00,
    0x00, 0x1C, 0x1F, 0xF0, 0x00, 0x70, 0x71, 0xE3, 0xFF, 0xE1, 0xFF, 0xC7, 0xFE, 0x3F, 0xFE, 0x00,
    0x00, 0x3E, 0x3F, 0xF8, 0x00, 0x70, 0x70, 0xE3, 0xC1, 0xE0, 0xFF, 0x83, 0xFC, 0x3C, 0x1E, 0x00,
    0x00, 0x3F, 0xFF, 0xF8, 0x00, 0x70, 0x70, 0xF7, 0x80, 0xE0, 0x7F, 0x81, 0xF8, 0x78, 0x0E, 0x00,
    0x00, 0x3F, 0xFF, 0xF8, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x03, 0xC0, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x3F, 0xFF, 0xF8, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0xE0, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x3F, 0xFF, 0xF8, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x1F, 0xFF, 0xF0, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x1F, 0xFF, 0xF0, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x0F, 0xFF, 0xE0, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x0F, 0xFF, 0xE0, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x07, 0xFF, 0xC0, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x01, 0xFF, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x7C, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
};

void showSplash() {
    if (!dispReady) return;
    display.clearDisplay();
    display.drawBitmap((DISP_W - LOGO_W) / 2, (DISP_H - LOGO_H) / 2,
                       TRAQUA_LOGO, LOGO_W, LOGO_H, SSD1306_WHITE);
    display.display();
}

void showDrinking() {
    if (!dispReady) return;
    display.clearDisplay();
    drawCentered("TRAQUA", 0, 1);
    display.drawLine(0, 11, DISP_W - 1, 11, SSD1306_WHITE);
    drawCentered("SIP!", 20, 3);
    drawCentered("stay hydrated", 54, 1);
    display.display();
}

void showUvcRunning() {
    if (!dispReady) return;
    display.clearDisplay();
    drawCentered("TRAQUA", 0, 1);
    display.drawLine(0, 11, DISP_W - 1, 11, SSD1306_WHITE);
    drawCentered("UVC RUNNING", 20, 2);
    drawCentered("Cleaning bottle...", 40, 1);
    display.display();
}

void showTemperatureWarning() {
    if (!dispReady) return;
    display.clearDisplay();
    drawCentered("TRAQUA", 0, 1);
    display.drawLine(0, 11, DISP_W - 1, 11, SSD1306_WHITE);
    drawCentered("WARNING!", 18, 2);
    drawCentered("Water is warm", 40, 1);
    display.display();
}

void showReminder() {
    if (!dispReady) return;
    display.clearDisplay();
    drawCentered("TRAQUA", 0, 1);
    display.drawLine(0, 11, DISP_W - 1, 11, SSD1306_WHITE);
    drawCentered("TIME TO", 20, 2);
    drawCentered("DRINK!", 40, 2);
    display.display();
}

void showGoalReached() {
    if (!dispReady) return;
    display.clearDisplay();
    drawCentered("TRAQUA", 0, 1);
    display.drawLine(0, 11, DISP_W - 1, 11, SSD1306_WHITE);
    drawCentered("GOAL REACHED!", 20, 2);
    drawCentered("Great job!", 40, 2);
    display.display();
}

void updateDisplay(float temp, int tds, float volumeMl,
                   float consumedMl, uint8_t page) {
    if (!dispReady) return;
    display.clearDisplay();
    drawCentered("TRAQUA", 0, 1);
    display.drawLine(0, 11, DISP_W - 1, 11, SSD1306_WHITE);

    char value[16];
    if (page == 0) {
        drawCentered("TEMPERATURE", 18, 1);
        snprintf(value, sizeof(value), "%.1f C", temp);
        drawCentered(value, 34, 3);
    } else if (page == 1) {
        drawCentered("TDS", 18, 1);
        snprintf(value, sizeof(value), "%d", tds);
        drawCentered(value, 30, 3);
        drawCentered("ppm", 56, 1);
    } else if (page == 2) {
        drawCentered("WATER LEFT", 18, 1);
        snprintf(value, sizeof(value), "%.2f", volumeMl / 1000.0f);
        drawCentered(value, 30, 3);
        drawCentered("liters", 56, 1);
    } else {
        drawCentered("TODAY", 18, 1);
        snprintf(value, sizeof(value), "%.2f", consumedMl / 1000.0f);
        drawCentered(value, 30, 3);

        int barX = 14, barY = 42, barW = 100, barH = 8;
        float percent = consumedMl / DAILY_GOAL_ML;
        if (percent > 1.0f) percent = 1.0f;
        int fillW = (int)(barW * percent);
        display.drawRect(barX, barY, barW, barH, SSD1306_WHITE);
        if (fillW > 0) display.fillRect(barX, barY, fillW, barH, SSD1306_WHITE);

        snprintf(value, sizeof(value), "of %.0fL", DAILY_GOAL_ML / 1000.0f);
        display.setTextSize(1);
        display.setCursor(barX, barY + barH + 2);
        display.print(value);
    }
    display.display();
}

// =============================================================================
//  Motion / tilt sensing (ADXL345, direct I2C on Wire1)
// =============================================================================

bool adxlBegin() {
    Wire1.beginTransmission(ADXL_ADDR);
    Wire1.write(0x00);
    if (Wire1.endTransmission(false) != 0) return false;
    Wire1.requestFrom((int)ADXL_ADDR, 1);
    if (!Wire1.available() || Wire1.read() != 0xE5) return false;

    Wire1.beginTransmission(ADXL_ADDR);
    Wire1.write(0x31); Wire1.write(0x09);
    Wire1.endTransmission();

    Wire1.beginTransmission(ADXL_ADDR);
    Wire1.write(0x2D); Wire1.write(0x08);
    Wire1.endTransmission();
    return true;
}

float readTiltAngle() {
    if (!accelReady) return 0.0f;

    Wire1.beginTransmission(ADXL_ADDR);
    Wire1.write(0x32);
    if (Wire1.endTransmission(false) != 0) return 0.0f;
    Wire1.requestFrom((int)ADXL_ADDR, 6);
    if (Wire1.available() < 6) return 0.0f;

    int16_t x = Wire1.read() | (Wire1.read() << 8);
    int16_t y = Wire1.read() | (Wire1.read() << 8);
    int16_t z = Wire1.read() | (Wire1.read() << 8);

    float mag = sqrtf((float)x * x + (float)y * y + (float)z * z);
    if (mag < 1.0f) return 0.0f;
    float c = (float)z / mag;
    if (c >  1.0f) c =  1.0f;
    if (c < -1.0f) c = -1.0f;
    return acosf(c) * 180.0f / PI;
}

// =============================================================================
//  Setup
// =============================================================================

void setup() {
    Serial.begin(115200);
    delay(200);
    Serial.println(F("\n[Traqua] Booting…"));

    pinMode(UVC_PIN, OUTPUT);
    digitalWrite(UVC_PIN, LOW);

    pinMode(LED_GREEN, OUTPUT);
    pinMode(LED_RED,   OUTPUT);
    digitalWrite(LED_GREEN, LOW);
    digitalWrite(LED_RED,   LOW);

    pinMode(REED_PIN, INPUT_PULLUP);
    waitForMagnet();

    Wire.begin(SDA_PIN, SCL_PIN);
    if (sht.begin()) {
        shtReady = true;
        Serial.println(F("[Sensor] Si7021/SHT21/HTU21 detected"));
    } else {
        Serial.println(F("[Sensor] WARNING: Si7021 NOT found — using placeholder temp"));
    }

    pinMode(ADXL_INT_PIN, INPUT);
    Wire1.begin(DISP_SDA, DISP_SCL);
    if (adxlBegin()) {
        accelReady = true;
        Serial.println(F("[Sensor] ADXL345 detected"));
    } else {
        Serial.println(F("[Sensor] WARNING: ADXL345 NOT found — tilt disabled"));
    }

    analogReadResolution(12);
    analogSetPinAttenuation(PRESSURE_PIN, ADC_11db);
    analogSetPinAttenuation(TDS_PIN,      ADC_11db);

    Wire1.begin(DISP_SDA, DISP_SCL);
    Wire1.beginTransmission(DISP_ADDR);
    bool oledAck = (Wire1.endTransmission() == 0);

    if (oledAck && display.begin(SSD1306_SWITCHCAPVCC, DISP_ADDR, true, false)) {
        dispReady = true;
        display.setTextColor(SSD1306_WHITE);
        showSplash();
        Serial.println(F("[Display] OLED ready"));
        delay(1500);
    } else if (!oledAck) {
        Serial.println(F("[Display] WARNING: no I2C device at 0x3C"));
    } else {
        Serial.println(F("[Display] WARNING: SSD1306 init failed"));
    }

    // ---- BLE init ----------------------------------------------------------
    BLEDevice::init(DEVICE_NAME);

    pServer = BLEDevice::createServer();
    pServer->setCallbacks(new ServerCallbacks());

    BLEService* pService = pServer->createService(SERVICE_UUID);

    // Notify characteristic — sends sensor data to the app
    pCharacteristic = pService->createCharacteristic(
        CHARACTERISTIC_UUID,
        BLECharacteristic::PROPERTY_READ |
        BLECharacteristic::PROPERTY_NOTIFY
    );
    pCharacteristic->addDescriptor(new BLE2902());

    // Command characteristic — receives UVC on/off from the app
    pCommandCharacteristic = pService->createCharacteristic(
        COMMAND_CHARACTERISTIC_UUID,
        BLECharacteristic::PROPERTY_WRITE
    );
    pCommandCharacteristic->setCallbacks(new CommandCallbacks());

    pService->start();

    BLEAdvertising* pAdvertising = BLEDevice::getAdvertising();
    pAdvertising->addServiceUUID(SERVICE_UUID);
    pAdvertising->setScanResponse(true);
    pAdvertising->setMinPreferred(0x06);
    pAdvertising->setMinPreferred(0x12);
    BLEDevice::startAdvertising();

    Serial.print(F("[BLE] Advertising as "));
    Serial.println(DEVICE_NAME);
}

// =============================================================================
//  Loop
// =============================================================================

void loop() {
    static uint32_t lastSample = 0;
    const uint32_t now = millis();

    // ---- UVC safety interlock — checked every loop -------------------------
    if (!magnetPresent()) {
        uvcOff();
        Serial.println(F("[Safety] Interlock TRIPPED — UVC off, halting"));
        BLEDevice::deinit(true);
        waitForMagnet();
        Serial.println(F("[Safety] Restarting…"));
        delay(200);
        ESP.restart();
    }

    if (now - lastSample >= SAMPLE_INTERVAL_MS) {
        lastSample = now;

        // Temperature + humidity
        float temp = 22.0f;
        float hum  = 50.0f;
        if (shtReady) {
            temp = sht.readTemperature();
            hum  = sht.readHumidity();
        }

        // Pressure → volume
        uint32_t accum = 0;
        for (int i = 0; i < PRESSURE_SAMPLES; i++) accum += analogRead(PRESSURE_PIN);
        int pressureRaw = accum / PRESSURE_SAMPLES;

        float volumeMl = (float)(pressureRaw - PRESSURE_RAW_EMPTY)
                         * FULL_BOTTLE_ML
                         / (float)(PRESSURE_RAW_FULL - PRESSURE_RAW_EMPTY);
        if (volumeMl < 0) volumeMl = 0;
        if (volumeMl > FULL_BOTTLE_ML) volumeMl = FULL_BOTTLE_ML;

        // Daily intake
        if (prevVolumeMl >= 0 && volumeMl < prevVolumeMl - DRINK_DROP_ML)
            consumedTodayMl += (prevVolumeMl - volumeMl);
        prevVolumeMl = volumeMl;

        if ((now - lastDrinkMs) > RESET_IF_IDLE_MS) {
            Serial.println(F("[Hydration] 12h idle — resetting daily intake"));
            consumedTodayMl = 0.0f;
            lastDrinkMs = now;
        }

        // TDS
        uint32_t tdsAccum = 0;
        for (int i = 0; i < TDS_SAMPLES; i++) tdsAccum += analogRead(TDS_PIN);
        float tdsVoltage  = (tdsAccum / (float)TDS_SAMPLES) / 4095.0f * TDS_VREF;
        float compCoeff   = 1.0f + 0.02f * (temp - 25.0f);
        float compVoltage = tdsVoltage / compCoeff;
        float tdsF = (133.42f * compVoltage * compVoltage * compVoltage
                      - 255.86f * compVoltage * compVoltage
                      + 857.39f * compVoltage) * TDS_FACTOR;
        if (tdsF < 0) tdsF = 0;
        int tds = (int)tdsF;

        // Placeholder pH
        float ph = 7.00f;

        // Water quality LEDs
        bool safe = waterIsSafe(ph, tds);
        setWaterStatusLeds(safe);

        // Tilt
        float tilt     = readTiltAngle();
        bool  drinking = accelReady && (tilt > DRINK_TILT_DEG);
        if (drinking) lastDrinkMs = now;

        bool tempTooHigh = (temp > TEMP_ALERT_THRESHOLD);
        bool goalReached = (consumedTodayMl >= DAILY_GOAL_ML);
        bool reminderDue = (now - lastDrinkMs) > HYDRATION_REMINDER_MS;
        bool uvcRunning  = (digitalRead(UVC_PIN) == HIGH);

        char payload[200];
        snprintf(payload, sizeof(payload),
                 "{\"ph\":%.2f,\"tds\":%d,\"temp\":%.1f,\"hum\":%.1f,\"vol\":%.0f,"
                 "\"consumed\":%.0f,\"praw\":%d,\"tilt\":%.0f,\"drinking\":%d,"
                 "\"uvc\":%d}",
                 ph, tds, temp, hum, volumeMl, consumedTodayMl, pressureRaw,
                 tilt, drinking ? 1 : 0, uvcRunning ? 1 : 0);

        Serial.print(F("[Sample] "));
        Serial.println(payload);

        // OLED priority
        static uint8_t dispPage = 0;
        if (drinking)          showDrinking();
        else if (uvcRunning)   showUvcRunning();
        else if (tempTooHigh)  showTemperatureWarning();
        else if (goalReached)  showGoalReached();
        else if (reminderDue)  showReminder();
        else {
            updateDisplay(temp, tds, volumeMl, consumedTodayMl, dispPage);
            dispPage = (dispPage + 1) % 4;
        }

        if (deviceConnected) {
            pCharacteristic->setValue((uint8_t*)payload, strlen(payload));
            pCharacteristic->notify();
        }
    }

    // Re-advertise on disconnect
    if (!deviceConnected && wasConnected) {
        delay(300);
        BLEDevice::startAdvertising();
        Serial.println(F("[BLE] Re-advertising"));
        wasConnected = false;
    }
    if (deviceConnected && !wasConnected) wasConnected = true;
}