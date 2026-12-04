// ============================================================================
// Dual VL53L4CX + RGB LED + passive buzzer – combined hardware test
//
// Wiring:
//   Sensor 1 (Arrival):   SCL GPIO 6,  SDA GPIO 7   (I2C bus 0 = Wire)
//   Sensor 2 (Departure): SCL GPIO 42, SDA GPIO 41  (I2C bus 1 = Wire1)
//   Both sensors: VIN -> 3V3 rail, GND -> GND rail, XSHUT and GPIO disconnected
//   Passive buzzer: long leg -> GPIO 9, short leg -> GND
//   RGB LED: built in, GPIO 48
//   Servo: orange/yellow (signal) -> GPIO 8, red -> ESP32 "5V" pin (NOT the
//          3.3 V rail), brown/black -> GND
//
// Crossing behaviour (train travels Sensor 1 -> Sensor 2):
//   Stage                     Gate     RGB              Buzzer
//   No train                  open     green            silent
//   Arriving (S1)             closed   flashing red     1500 Hz beeps
//   Between sensors (none)    closed   flashing red     1500 Hz beeps
//   Covers both sensors       closed   white            2000 Hz continuous
//   Departing (S2)            closed   flashing purple  2500 Hz beeps
//   Cleared S2                open     green            silent
//   Sensor error              closed   flashing yellow  silent
//
// Gate state machine (servo: 90 deg = open, 0 deg = closed):
//   GATE_OPEN           --S1 or S2 detects-->        GATE_CLOSED
//   GATE_CLOSED         --S2 detects-->              TRAIN_AT_DEPARTURE
//   TRAIN_AT_DEPARTURE  --S1 and S2 both clear-->    GATE_OPEN
//   Any sensor error    --> GATE_CLOSED (must see a departure again to reopen)
//   The servo is only driven after the sensors start: OPEN if both work,
//   CLOSED (fail-safe) if either fails to initialise.
//   The arm moves smoothly (2 deg / 15 ms, ~0.7 s for 90 deg).
//
//   An INVALID reading never counts as "clear": it is skipped, and the
//   sensor keeps its previous state.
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
#define BUZZER_CH  0      // LEDC channel used for the buzzer (LEDC timer 0)
#define SERVO_PIN  8
#define SERVO_CH   2      // LEDC channel for the servo (LEDC timer 1, so the
                          // buzzer changing frequency can't disturb the 50 Hz servo)

// ---- Servo / gate settings --------------------------------------------------
#define GATE_OPEN_DEG    90
#define GATE_CLOSED_DEG  0
#define SERVO_STEP_DEG   2      // degrees per step
#define SERVO_STEP_MS    15     // ms per step  -> 90 deg in ~0.7 s
#define SERVO_MIN_US     500    // pulse width at 0 deg   (typical SG90/MG90S)
#define SERVO_MAX_US     2400   // pulse width at 180 deg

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

// ---- Servo (driven directly with LEDC, no extra library) ---------------------
// A hobby servo wants a pulse every 20 ms (50 Hz); the pulse WIDTH sets the
// angle. With 14-bit resolution one period = 16384 counts = 20000 us.
int servoAngle  = GATE_CLOSED_DEG;   // where the arm is now (starts closed)
int servoTarget = GATE_CLOSED_DEG;   // where it is going
unsigned long moveStart = 0;

void servoWrite(int angle) {
    uint32_t us   = SERVO_MIN_US + (uint32_t)angle * (SERVO_MAX_US - SERVO_MIN_US) / 180;
    uint32_t duty = us * 16384UL / 20000UL;
    ledcWrite(SERVO_CH, duty);
}

// Start sending servo pulses. Called only AFTER the sensors are initialised,
// so the servo can't draw a current surge (and sag the 3.3 V supply) while
// the sensors are starting up. Until then the servo gets no signal and stays
// where it is.
void servoAttach(int angle) {
    ledcSetup(SERVO_CH, 50, 14);            // 50 Hz, 14-bit for the servo
    ledcAttachPin(SERVO_PIN, SERVO_CH);
    servoAngle = servoTarget = angle;
    servoWrite(angle);
}

void setGateTarget(int angle) {
    if (angle != servoTarget) {
        servoTarget = angle;
        moveStart   = millis();
    }
}

// Non-blocking: moves at most one step per SERVO_STEP_MS
void updateServo() {
    static unsigned long lastStep = 0;
    if (servoAngle == servoTarget || millis() - lastStep < SERVO_STEP_MS) return;
    lastStep = millis();

    if (servoAngle < servoTarget) servoAngle = min(servoAngle + SERVO_STEP_DEG, servoTarget);
    else                          servoAngle = max(servoAngle - SERVO_STEP_DEG, servoTarget);
    servoWrite(servoAngle);

    if (servoAngle == servoTarget) {
        Serial.printf(">> Gate %s: commanded movement took %lu ms\n",
                      servoTarget == GATE_CLOSED_DEG ? "CLOSED" : "OPEN", millis() - moveStart);
    }
}

// ---- Gate state machine -----------------------------------------------------
enum GateState { GATE_OPEN, GATE_CLOSED, TRAIN_AT_DEPARTURE };
GateState gateState = GATE_OPEN;

const char *gateName(GateState g) {
    switch (g) {
        case GATE_OPEN:          return "OPEN";
        case GATE_CLOSED:        return "CLOSED";
        case TRAIN_AT_DEPARTURE: return "TRAIN_AT_DEPARTURE";
    }
    return "?";
}

void changeGateState(GateState next) {
    if (next == gateState) return;
    Serial.printf(">> State %s -> %s\n", gateName(gateState), gateName(next));
    gateState = next;
    setGateTarget(next == GATE_OPEN ? GATE_OPEN_DEG : GATE_CLOSED_DEG);
}

void updateGate(bool sensorError) {
    if (sensorError) {
        // Fail-safe: can't trust the sensors -> close, and require a fresh
        // departure (Sensor 2 detect then clear) before reopening.
        changeGateState(GATE_CLOSED);
        return;
    }
    switch (gateState) {
        case GATE_OPEN:
            // Something at EITHER sensor means something is on the track
            if (s1.detected || s2.detected) changeGateState(GATE_CLOSED);
            break;
        case GATE_CLOSED:
            // Train arriving or between the sensors: stay closed until it
            // reaches the departure sensor. No timeout.
            if (s2.detected) changeGateState(TRAIN_AT_DEPARTURE);
            break;
        case TRAIN_AT_DEPARTURE:
            // Reopen only once the whole train has cleared Sensor 2
            if (!s1.detected && !s2.detected) changeGateState(GATE_OPEN);
            break;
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
        bool sawInvalid = false;
        for (int i = 0; i < data.NumberOfObjectsFound; i++) {
            int st = data.RangeData[i].RangeStatus;
            int d  = data.RangeData[i].RangeMilliMeter;
            if (isValidStatus(st) && d > 0) { if (d < s.distance) s.distance = d; }
            else sawInvalid = true;
        }
        // A frame with no valid object but an INVALID one is "unknown", not
        // "clear": skip it so an invalid reading can never clear a detection.
        // (A frame with zero objects genuinely means nothing is there.)
        bool uncertain = (s.distance == NO_OBJECT && sawInvalid);
        if (!uncertain) updateDetection(s);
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
        servoAttach(GATE_CLOSED_DEG);   // fail-safe: gate closed
        while (true) {
            Serial.printf("Init failed: S1 %s, S2 %s\n", ok1 ? "OK" : "FAILED", ok2 ? "OK" : "FAILED");
            for (int i = 0; i < 5; i++) {
                setColor(255, 255, 0); delay(200);
                setColor(0, 0, 0);     delay(200);
            }
        }
    }
    Serial.println("Both sensors initialized!");

    // Start the "fresh data" timers now, so the first loop pass isn't treated
    // as a sensor error (which would close the gate at every power-up).
    s1.ok = s2.ok = true;
    s1.lastReading = s2.lastReading = millis();

    servoAttach(GATE_OPEN_DEG);     // sensors OK -> gate open (normally already up)
    gateState = GATE_OPEN;
}

void loop() {
    readSensor(tof1, s1);
    readSensor(tof2, s2);

    static unsigned long lastPrint = 0;
    if (millis() - lastPrint >= 500) {
        printSensor(s1);
        Serial.print("  |  ");
        printSensor(s2);
        Serial.printf("  |  gate %s\n", gateName(gateState));
        lastPrint = millis();
    }

    unsigned long now = millis();
    bool sensorError = !s1.ok || !s2.ok || now - s1.lastReading > 500 || now - s2.lastReading > 500;

    updateGate(sensorError);
    updateServo();

    // Sensor error or no fresh data -> flashing yellow, silent
    if (sensorError) {
        flashColor(255, 255, 0, 200);
        updateBuzzer(BUZ_SILENT);
        delay(5);
        return;
    }

    if (s1.detected && s2.detected) {
        setColor(255, 255, 255);          // white: train covers both sensors
        updateBuzzer(BUZ_BOTH);
    } else if (s2.detected) {
        flashColor(128, 0, 255, 150);     // flashing purple: train departing
        updateBuzzer(BUZ_S2);
    } else if (gateState != GATE_OPEN) {
        flashColor(255, 0, 0, 150);       // flashing red: arriving OR between sensors
        updateBuzzer(BUZ_S1);
    } else {
        setColor(0, 255, 0);              // green: crossing clear
        updateBuzzer(BUZ_SILENT);
    }

    delay(5);
}