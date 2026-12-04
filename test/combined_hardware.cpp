// ============================================================================
// Dual VL53L4CX + RGB LED + passive buzzer – combined hardware test - NO SERVO HERE
//
// Wiring:
//   Sensor 1 (Arrival):   SCL GPIO 6,  SDA GPIO 7   (I2C bus 0 = Wire)
//   Sensor 2 (Departure): SCL GPIO 42, SDA GPIO 41  (I2C bus 1 = Wire1)
//   Both sensors: VIN -> 3V3 rail, GND -> GND rail, XSHUT and GPIO disconnected
//   Passive buzzer: long leg -> GPIO 9, short leg -> GND
//   RGB LED: built in, GPIO 48
//
// Behaviour (each sensor is simply DETECTED or NOT DETECTED):
//   Neither detects     -> GREEN,          silent
//   Only Sensor 1       -> flashing RED,   fast low beeps  (1500 Hz, 100/100 ms)
//   Only Sensor 2       -> flashing PURPLE,fast high beeps (2500 Hz, 100/100 ms)
//   Both detect         -> WHITE,          continuous tone (2000 Hz)
//   Sensor error        -> flashing YELLOW, silent
//
// Anti-flicker (why the demo is no longer "finicky"):
//   1. Hysteresis: an object must come closer than DETECT_ON_MM to trigger,
//      but must move further than DETECT_OFF_MM to clear. Jitter of a few mm
//      around one threshold can no longer flip the output back and forth.
//   2. Confirmation: the new state must be seen in CONFIRM_READINGS
//      consecutive measurements before it is accepted.
// ============================================================================
#include <Arduino.h>
#include <Wire.h>
#include <vl53l4cx_class.h>
#include <Adafruit_NeoPixel.h>

// ---- Pins -------------------------------------------------------------------
#define SCL1 6
#define SDA1 7
#define SCL2 42
#define SDA2 41
#define RGB_PIN    48
#define BUZZER_PIN 9
#define BUZZER_CH  0      // LEDC channel used for the buzzer

// ---- Detection settings (tune these for your demo) --------------------------
#define DETECT_ON_MM      200   // closer than 20 cm -> becomes DETECTED
#define DETECT_OFF_MM     250   // further than 25 cm -> becomes NOT DETECTED
#define CONFIRM_READINGS  2     // consecutive readings needed to change state
#define NO_OBJECT         9999

VL53L4CX tof1(&Wire,  -1);   // -1 = XSHUT not connected
VL53L4CX tof2(&Wire1, -1);
Adafruit_NeoPixel rgb(1, RGB_PIN, NEO_GRB + NEO_KHZ800);

// ---- Per-sensor state -------------------------------------------------------
struct SensorState {
    const char *name;
    int  distance    = NO_OBJECT;   // nearest valid object, mm
    bool ok          = false;       // last I2C transaction succeeded
    unsigned long lastReading = 0;  // millis() of last completed measurement
    bool detected    = false;       // filtered (debounced) detection state
    int  agreeCount  = 0;           // consecutive readings disagreeing with 'detected'
    int  objects     = 0;           // diagnostics
    int  firstStatus = -1;

    SensorState(const char *n) : name(n) {}
};
SensorState s1("S1"), s2("S2");

// ---- RGB LED ----------------------------------------------------------------
void setColor(int r, int g, int b) {
    rgb.setPixelColor(0, rgb.Color(r, g, b));
    rgb.show();
}

void flashColor(int r, int g, int b, int periodMs) {
    if ((millis() / periodMs) % 2 == 0) setColor(r, g, b);
    else                                setColor(0, 0, 0);
}

// ---- Buzzer -----------------------------------------------------------------
// freq = 0 -> silent, offMs = 0 -> continuous
struct BuzzerPattern { uint16_t freq; uint16_t onMs; uint16_t offMs; };

const BuzzerPattern BUZ_SILENT = {0,    0,   0};
const BuzzerPattern BUZ_S1     = {1500, 100, 100};
const BuzzerPattern BUZ_S2     = {2500, 100, 100};
const BuzzerPattern BUZ_BOTH   = {2000, 0,   0};

// Non-blocking: called every loop, decides from millis() whether the tone
// should be on right now, and only touches the hardware when that changes.
void updateBuzzer(const BuzzerPattern &p) {
    static const BuzzerPattern *current = nullptr;
    static unsigned long patternStart = 0;
    static uint16_t outputFreq = 0xFFFF;   // force first write

    unsigned long now = millis();
    if (current != &p) { current = &p; patternStart = now; }   // restart new pattern

    uint16_t want;
    if (p.freq == 0)       want = 0;
    else if (p.offMs == 0) want = p.freq;
    else {
        unsigned long phase = (now - patternStart) % (p.onMs + p.offMs);
        want = (phase < p.onMs) ? p.freq : 0;
    }

    if (want != outputFreq) {
        ledcWriteTone(BUZZER_CH, want);   // 0 Hz = no sound
        outputFreq = want;
    }
}

// ---- Sensors ----------------------------------------------------------------
bool isValidStatus(int s) {            // statuses the library defines as valid
    return s == 0 || s == 3 || s == 6 || s == 11;
}

bool initSensor(VL53L4CX &tof, const char *name) {
    tof.begin();
    int err = tof.InitSensor(0x52);    // default address (8-bit form)
    if (err != 0) {
        Serial.printf("%s: InitSensor failed (%d)\n", name, err);
        return false;
    }
    tof.VL53L4CX_StopMeasurement();
    tof.VL53L4CX_SetDistanceMode(VL53L4CX_DISTANCEMODE_SHORT);
    tof.VL53L4CX_SetMeasurementTimingBudgetMicroSeconds(50000);   // 50 ms
    if (tof.VL53L4CX_StartMeasurement() != 0) {
        Serial.printf("%s: StartMeasurement failed\n", name);
        return false;
    }
    Serial.printf("%s: OK\n", name);
    return true;
}

// Hysteresis + consecutive-reading confirmation
void updateDetection(SensorState &s) {
    bool raw;
    if (s.detected) raw = (s.distance < DETECT_OFF_MM);   // stay on until clearly gone
    else            raw = (s.distance < DETECT_ON_MM);    // turn on only when clearly close

    if (raw == s.detected) {
        s.agreeCount = 0;                    // nothing changing
    } else if (++s.agreeCount >= CONFIRM_READINGS) {
        s.detected   = raw;                  // change confirmed
        s.agreeCount = 0;
    }
}

// Non-blocking read: returns immediately if no new measurement is ready
void readSensor(VL53L4CX &tof, SensorState &s) {
    uint8_t ready = 0;
    if (tof.VL53L4CX_GetMeasurementDataReady(&ready) != 0) { s.ok = false; return; }
    if (!ready) return;

    VL53L4CX_MultiRangingData_t data;
    if (tof.VL53L4CX_GetMultiRangingData(&data) == 0) {
        s.ok          = true;
        s.lastReading = millis();
        s.objects     = data.NumberOfObjectsFound;
        s.firstStatus = s.objects > 0 ? data.RangeData[0].RangeStatus : -1;

        s.distance = NO_OBJECT;
        for (int i = 0; i < data.NumberOfObjectsFound; i++) {
            int st = data.RangeData[i].RangeStatus;
            int d  = data.RangeData[i].RangeMilliMeter;
            if (isValidStatus(st) && d > 0 && d < s.distance) s.distance = d;
        }
        updateDetection(s);   // only on NEW readings, so CONFIRM counts measurements
    } else {
        s.ok = false;
    }

    if (tof.VL53L4CX_ClearInterruptAndStartMeasurement() != 0) s.ok = false;
}

void printSensor(const SensorState &s) {
    Serial.printf("%s: ", s.name);
    if (s.distance == NO_OBJECT) Serial.print("none");
    else                         Serial.printf("%d mm", s.distance);
    Serial.printf(" (status %d) %s", s.firstStatus, s.detected ? "DETECTED" : "-");
}

// ---- Setup / loop -----------------------------------------------------------
void setup() {
    Serial.begin(115200);
    delay(2000);   // time for the Serial Monitor to connect

    rgb.begin();
    rgb.setBrightness(40);
    setColor(255, 255, 0);   // yellow while starting

    ledcSetup(BUZZER_CH, 2000, 8);          // Arduino-ESP32 2.x LEDC API
    ledcAttachPin(BUZZER_PIN, BUZZER_CH);
    ledcWriteTone(BUZZER_CH, 0);            // start silent

    Wire.begin(SDA1, SCL1);
    Wire1.begin(SDA2, SCL2);

    bool ok1 = initSensor(tof1, "S1");
    bool ok2 = initSensor(tof2, "S2");

    if (!ok1 || !ok2) {
        while (true) {
            Serial.printf("Init failed: S1 %s, S2 %s\n", ok1 ? "OK" : "FAILED", ok2 ? "OK" : "FAILED");
            for (int i = 0; i < 5; i++) {
                setColor(255, 255, 0); delay(200);
                setColor(0, 0, 0);     delay(200);
            }
        }
    }
    Serial.println("Both sensors initialized!");
}

void loop() {
    readSensor(tof1, s1);
    readSensor(tof2, s2);

    static unsigned long lastPrint = 0;
    if (millis() - lastPrint >= 500) {
        printSensor(s1);
        Serial.print("  |  ");
        printSensor(s2);
        Serial.println();
        lastPrint = millis();
    }

    // Sensor error or no fresh data -> flashing yellow, silent
    unsigned long now = millis();
    if (!s1.ok || !s2.ok || now - s1.lastReading > 500 || now - s2.lastReading > 500) {
        flashColor(255, 255, 0, 200);
        updateBuzzer(BUZ_SILENT);
        delay(5);
        return;
    }

    if (s1.detected && s2.detected) {
        setColor(255, 255, 255);          // white
        updateBuzzer(BUZ_BOTH);
    } else if (s1.detected) {
        flashColor(255, 0, 0, 150);       // flashing red
        updateBuzzer(BUZ_S1);
    } else if (s2.detected) {
        flashColor(128, 0, 255, 150);     // flashing purple
        updateBuzzer(BUZ_S2);
    } else {
        setColor(0, 255, 0);              // green
        updateBuzzer(BUZ_SILENT);
    }

    delay(5);
}