// ============================================================================
//  COE 597 – Real-Time Railway Crossing Safety System (ESP32-S3 + FreeRTOS)
//
//  Same crossing behaviour as the validated hardware version
//  (backup/Hardware_Validation_Final.cpp), restructured as real-time tasks:
//
//    * 4 application tasks, all pinned to CORE 1 (APP CPU) so that classical
//      UNIPROCESSOR Rate Monotonic analysis applies.
//    * Fixed priorities assigned by Rate Monotonic: shorter period = higher
//      priority.
//    * Periodic releases with vTaskDelayUntil() (no drift, no busy waiting).
//    * A POLLING SERVER (Gate Control Server) services the APERIODIC train
//      events with an enforced execution budget and periodic replenishment.
//    * Inter-task communication: FreeRTOS queues (events, log records) and a
//      priority-inheritance MUTEX around the shared crossing state.
//    * Built-in timing instrumentation (esp_timer, 1 us resolution): execution
//      time, response time, start delay (release jitter), deadline misses,
//      aperiodic response time, detection->gate and detection->warning
//      latency, commanded gate movement time. Output is CSV, printed by a
//      low-priority logger task on CORE 0 so printing does not disturb the
//      measured tasks.
//    * Every 10 s the logger prints a summary and a Response Time Analysis
//      computed from the measured worst cases.
//
//  ---------------------------------------------------------------------------
//  TASK SET (core 1)                     T (=D)   Priority   Role
//    Gate Control Server (polling server)  20 ms     5        aperiodic events,
//                                                             FSM, servo
//    Train Arrival Detection               50 ms     4        Sensor 1
//    Train Departure Detection            100 ms     3        Sensor 2
//    Warning System                       100 ms     2        RGB LED + buzzer
//  Not analysed (core 0):  Logger, priority 1 (non-real-time output only)
//
//  Equal periods (Departure / Warning): RM allows any tie-break; Departure is
//  given the higher priority because it is safety related.
//
//  WIRING
//    Sensor 1 (Arrival):   SCL GPIO 6,  SDA GPIO 7   (I2C bus 0 = Wire)
//    Sensor 2 (Departure): SCL GPIO 42, SDA GPIO 41  (I2C bus 1 = Wire1)
//    Both sensors: VIN -> 3V3 rail, GND -> GND rail, XSHUT/GPIO not connected
//    Passive buzzer: long leg -> GPIO 9, short leg -> GND
//    Servo: signal -> GPIO 8, red -> 5V pin, brown/black -> GND
//    RGB LED: built in, GPIO 48
//
//  CROSSING BEHAVIOUR (unchanged)
//    No train                  gate open    green            silent
//    Arriving (S1)             closed       flashing red     1500 Hz beeps
//    Between sensors           closed       flashing red     1500 Hz beeps
//    Both sensors detect       closed       white            2000 Hz continuous
//    Departing (S2)            closed       flashing purple  2500 Hz beeps
//    Cleared S2                open         green            silent
//    Sensor fault              closed       flashing yellow  silent
//    Start-up (waiting for first readings)  solid yellow     silent
// ============================================================================
#include <Arduino.h>
#include <Wire.h>
#include <esp_timer.h>
#include <vl53l4cx_class.h>
#include <Adafruit_NeoPixel.h>

// ============================================================================
//  1. CONFIGURATION
// ============================================================================

// ---- Pins ------------------------------------------------------------------
static const int PIN_SCL1   = 6;
static const int PIN_SDA1   = 7;
static const int PIN_SCL2   = 42;
static const int PIN_SDA2   = 41;
static const int PIN_RGB    = 48;
static const int PIN_BUZZER = 9;
static const int PIN_SERVO  = 8;

// LEDC channels. Channels 0/1 share LEDC timer 0 and channels 2/3 share
// timer 1, so the buzzer changing frequency cannot disturb the 50 Hz servo.
static const int BUZZER_CH  = 0;
static const int SERVO_CH   = 2;

// ---- Real-time task parameters (periods in ms, D = T) -------------------------
// Rate Monotonic: the shorter the period, the higher the priority.
static const uint32_t SERVER_PERIOD_MS    = 20;
static const uint32_t ARRIVAL_PERIOD_MS   = 50;
static const uint32_t DEPARTURE_PERIOD_MS = 100;
static const uint32_t WARNING_PERIOD_MS   = 100;

static const UBaseType_t PRIO_SERVER    = 5;
static const UBaseType_t PRIO_ARRIVAL   = 4;
static const UBaseType_t PRIO_DEPARTURE = 3;
static const UBaseType_t PRIO_WARNING   = 2;
static const UBaseType_t PRIO_LOGGER    = 1;

static const BaseType_t RT_CORE     = 1;   // all real-time tasks
static const BaseType_t LOGGER_CORE = 0;   // printing kept off the analysed core

// ---- Polling server ----------------------------------------------------------
// Budget Cs per period Ts = 20 ms. Replenished to the full value at the start
// of every server period. If no request is waiting when the server runs, the
// budget is simply not used (polling-server rule). Before serving each request
// the server checks it still has enough budget; if not, the request stays in
// the queue for the next period.
static const uint32_t SERVER_BUDGET_US   = 2000;   // Cs = 2 ms
static const uint32_t REQUEST_COST_EST_US = 300;   // budget reserved per request

// ---- Sensors -------------------------------------------------------------------
static const uint32_t TOF_TIMING_BUDGET_US = 33000; // 33 ms < 50 ms arrival period,
                                                    // so a fresh reading is ready
                                                    // at every arrival release
static const int DETECT_ON_MM      = 200;  // closer than 20 cm -> detected
static const int DETECT_OFF_MM     = 250;  // further than 25 cm -> clear (hysteresis)
static const int CONFIRM_READINGS  = 2;    // consecutive readings to change state
static const int NO_OBJECT         = 9999;

// Fault detection (conservative: a fault closes the gate)
static const int64_t STALE_FAULT_US      = 500000; // no new frame for 500 ms
static const int     INVALID_FAULT_FRAMES = 10;    // 10 invalid frames in a row

// ---- Servo / gate ----------------------------------------------------------------
static const int GATE_OPEN_DEG          = 90;
static const int GATE_CLOSED_DEG        = 0;
static const int SERVO_STEP_DEG         = 3;    // per server period (20 ms)
                                                // -> 90 deg in 30 x 20 = 600 ms
static const uint32_t SERVO_MIN_US      = 500;  // pulse at 0 deg
static const uint32_t SERVO_MAX_US      = 2400; // pulse at 180 deg

// ---- Warning outputs ---------------------------------------------------------------
static const uint16_t TONE_ARRIVAL_HZ   = 1500;
static const uint16_t TONE_DEPARTURE_HZ = 2500;
static const uint16_t TONE_BOTH_HZ      = 2000;
// Flashing and beeping toggle once per warning job: 100 ms on / 100 ms off.

// ---- Instrumentation -----------------------------------------------------------------
#define LOG_JOBS 1                           // 1 = one CSV line per job
static const uint32_t SUMMARY_PERIOD_MS = 10000;
static const uint32_t ANALYSIS_MARGIN_PERCENT = 20; // safety margin on measured C

// ============================================================================
//  2. SHARED TYPES AND OBJECTS
// ============================================================================

enum TaskIndex { T_SERVER = 0, T_ARRIVAL, T_DEPARTURE, T_WARNING, NUM_RT_TASKS };
static const char *const TASK_NAMES[NUM_RT_TASKS] = {
    "GateServer", "Arrival", "Departure", "Warning"};
static const uint32_t TASK_PERIOD_MS[NUM_RT_TASKS] = {
    SERVER_PERIOD_MS, ARRIVAL_PERIOD_MS, DEPARTURE_PERIOD_MS, WARNING_PERIOD_MS};

enum SensorId { SENSOR_ARRIVAL = 0, SENSOR_DEPARTURE = 1 };

enum GateState { GATE_STARTUP, GATE_OPEN, GATE_CLOSED, TRAIN_AT_DEPARTURE };
static const char *gateName(GateState g) {
    switch (g) {
        case GATE_STARTUP:       return "STARTUP";
        case GATE_OPEN:          return "OPEN";
        case GATE_CLOSED:        return "CLOSED";
        case TRAIN_AT_DEPARTURE: return "TRAIN_AT_DEPARTURE";
    }
    return "?";
}

// Aperiodic request: sent by a detection task to the Gate Control Server when
// its (filtered) sensor status changes.
struct GateRequest {
    uint8_t  sensor;      // SensorId
    bool     detected;
    bool     fault;
    int64_t  createdUs;   // when the detection task raised the event
};

// Crossing state shared between the server (writer) and the warning task
// (reader). Protected by crossingMutex.
struct CrossingSnapshot {
    GateState state;
    bool      s1, s2, fault;
    uint32_t  seq;        // incremented on every change
    int64_t   eventUs;    // createdUs of the request that caused the change
};

// Log record: produced by the real-time tasks, printed by the logger task.
enum LogKind { LOG_JOB, LOG_EVT, LOG_STATE, LOG_WARN, LOG_GATE };
struct LogRec {
    uint8_t  kind;
    uint8_t  a, b, c;     // meaning depends on kind
    uint32_t n;
    int64_t  t;
    uint32_t v1, v2, v3;
};

// Per-task timing statistics (written by the task, read by the logger).
struct TaskStats {
    uint32_t jobs, misses;
    uint32_t maxExecUs;       uint64_t sumExecUs;
    uint32_t maxRespUs;       uint64_t sumRespUs;
    uint32_t maxStartDelayUs; // release -> start
};

// Other statistics
struct OtherStats {
    uint32_t aperiodicServed, aperiodicDeferred, maxAperiodicRespUs;
    uint64_t sumAperiodicRespUs;
    uint32_t maxServerBudgetUsedUs;
    uint32_t gateCmdCount, maxGateCmdLatencyUs;
    uint32_t warnCount, maxWarnLatencyUs;
    uint32_t maxCsServerUs, maxCsWarningUs;     // mutex hold times
    uint32_t requestQueueFull, logDrops;
};

static TaskStats   g_stats[NUM_RT_TASKS];
static OtherStats  g_other;
static portMUX_TYPE statsMux = portMUX_INITIALIZER_UNLOCKED;

// FreeRTOS objects
static QueueHandle_t     requestQueue  = nullptr;   // detection -> server
static QueueHandle_t     logQueue      = nullptr;   // all -> logger
static SemaphoreHandle_t crossingMutex = nullptr;   // protects g_crossing
static TaskHandle_t      taskHandles[NUM_RT_TASKS];

static CrossingSnapshot g_crossing;   // shared state (mutex protected)

// Common release time so all tasks are released together at t = 0
// (the "critical instant" assumed by Rate Monotonic analysis).
static TickType_t       g_startTick = 0;
static volatile int64_t g_anchorUs  = 0; // esp_timer time of g_startTick
static const int64_t    TICK_US     = (int64_t)portTICK_PERIOD_MS * 1000;

// Hardware objects
VL53L4CX tof1(&Wire,  -1);   // -1 = XSHUT not connected
VL53L4CX tof2(&Wire1, -1);
Adafruit_NeoPixel rgb(1, PIN_RGB, NEO_GRB + NEO_KHZ800);

// ============================================================================
//  3. TIMING INSTRUMENTATION HELPERS
// ============================================================================

static inline int64_t nowUs() { return esp_timer_get_time(); }

// Ideal release time of the job released at 'tick'.
static inline int64_t releaseUs(TickType_t tick) {
    return g_anchorUs + (int64_t)(TickType_t)(tick - g_startTick) * TICK_US;
}

// Non-blocking: if the log queue is full, the record is dropped and counted
// (a real-time task must never wait for the logger).
static void logPush(const LogRec &r) {
    if (xQueueSend(logQueue, &r, 0) != pdTRUE) {
        portENTER_CRITICAL(&statsMux);
        g_other.logDrops++;
        portEXIT_CRITICAL(&statsMux);
    }
}

// Called at the end of every periodic job.
static void recordJob(int task, uint32_t jobNo, int64_t relUs, int64_t startUs, int64_t endUs) {
    uint32_t startDelay = (startUs > relUs) ? (uint32_t)(startUs - relUs) : 0;
    uint32_t exec       = (uint32_t)(endUs - startUs);
    uint32_t resp       = (endUs > relUs) ? (uint32_t)(endUs - relUs) : exec;
    uint32_t deadline   = TASK_PERIOD_MS[task] * 1000;   // D = T
    bool     miss       = resp > deadline;

    portENTER_CRITICAL(&statsMux);
    TaskStats &s = g_stats[task];
    s.jobs++;
    if (miss) s.misses++;
    if (exec > s.maxExecUs) s.maxExecUs = exec;
    s.sumExecUs += exec;
    if (resp > s.maxRespUs) s.maxRespUs = resp;
    s.sumRespUs += resp;
    if (startDelay > s.maxStartDelayUs) s.maxStartDelayUs = startDelay;
    portEXIT_CRITICAL(&statsMux);

#if LOG_JOBS
    LogRec r = {};
    r.kind = LOG_JOB; r.a = (uint8_t)task; r.b = miss;
    r.n = jobNo; r.t = relUs - g_anchorUs;
    r.v1 = startDelay; r.v2 = exec; r.v3 = resp;
    logPush(r);
#endif
}

// Wait for the common start tick (critical instant). Returns the release tick
// of the first job. vTaskDelayUntil gives an absolute wake-up time.
static TickType_t waitForStart() {
    TickType_t prev = xTaskGetTickCount();
    if ((int32_t)(g_startTick - prev) > 0) vTaskDelayUntil(&prev, g_startTick - prev);
    return g_startTick;
}

// ============================================================================
//  4. ACTUATORS
// ============================================================================

// ---- RGB LED (only used by the Warning task after start-up) -----------------
static void setColor(uint8_t r, uint8_t g, uint8_t b) {
    rgb.setPixelColor(0, rgb.Color(r, g, b));
    rgb.show();
}

// ---- Buzzer (only used by the Warning task after start-up) ------------------
static void buzzerTone(uint16_t hz) {
    static int32_t current = -1;
    if ((int32_t)hz != current) {          // touch hardware only on change
        ledcWriteTone(BUZZER_CH, hz);      // 0 Hz = silent
        current = hz;
    }
}

// ---- Servo (only used by the Gate Control Server after start-up) ------------
// 50 Hz PWM, 14-bit: one period = 16384 counts = 20000 us.
static bool    servoAttached = false;
static int     servoAngle    = GATE_OPEN_DEG;
static int     servoTarget   = GATE_OPEN_DEG;
static int64_t moveStartUs   = 0;

static void servoWrite(int angle) {
    uint32_t us   = SERVO_MIN_US + (uint32_t)angle * (SERVO_MAX_US - SERVO_MIN_US) / 180;
    uint32_t duty = us * 16384UL / 20000UL;
    ledcWrite(SERVO_CH, duty);
}

// Start sending servo pulses at 'angle'. Done only after the sensors are
// running, so the servo's current surge cannot disturb sensor start-up.
static void servoAttach(int angle) {
    ledcSetup(SERVO_CH, 50, 14);
    ledcAttachPin(PIN_SERVO, SERVO_CH);
    servoAngle = servoTarget = angle;
    servoWrite(angle);
    servoAttached = true;
}

static void setGateTarget(int angle) {
    if (angle != servoTarget) {
        servoTarget = angle;
        moveStartUs = nowUs();
    }
}

// One movement step per server period (smooth, non-blocking).
static void servoStep() {
    if (!servoAttached || servoAngle == servoTarget) return;
    if (servoAngle < servoTarget) {
        servoAngle += SERVO_STEP_DEG;
        if (servoAngle > servoTarget) servoAngle = servoTarget;
    } else {
        servoAngle -= SERVO_STEP_DEG;
        if (servoAngle < servoTarget) servoAngle = servoTarget;
    }
    servoWrite(servoAngle);
    if (servoAngle == servoTarget) {
        LogRec r = {};
        r.kind = LOG_GATE; r.a = (servoTarget == GATE_CLOSED_DEG);
        r.t = nowUs() - g_anchorUs;
        r.v1 = (uint32_t)((nowUs() - moveStartUs) / 1000);   // commanded ms
        logPush(r);
    }
}

// ============================================================================
//  5. SENSOR PROCESSING (used by the two detection tasks)
// ============================================================================

struct Detector {
    const char *name;
    uint8_t     sensorId;
    int         taskIndex;
    VL53L4CX   *tof;
    // filter state
    int     distance;
    bool    detected;
    int     agreeCount;
    int     invalidStreak;
    int64_t lastFrameUs;
    bool    fault;
    bool    known;          // at least one valid reading received
    // what was last reported to the server
    bool    reported;
    bool    reportedDetected;
    bool    reportedFault;
};
static Detector arrivalDet;
static Detector departureDet;

static void setupDetector(Detector &d, const char *name, uint8_t id, int task, VL53L4CX *tof) {
    memset(&d, 0, sizeof(d));
    d.name = name; d.sensorId = id; d.taskIndex = task; d.tof = tof;
    d.distance = NO_OBJECT;
}

static bool isValidStatus(int s) {   // statuses the library defines as valid
    return s == 0 || s == 3 || s == 6 || s == 11;
}

enum ReadOutcome { READ_NOT_READY, READ_VALID, READ_UNCERTAIN, READ_I2C_ERROR };

// Non-blocking: if no new measurement is ready, returns immediately.
static ReadOutcome readFrame(Detector &d) {
    uint8_t ready = 0;
    if (d.tof->VL53L4CX_GetMeasurementDataReady(&ready) != 0) return READ_I2C_ERROR;
    if (!ready) return READ_NOT_READY;

    VL53L4CX_MultiRangingData_t data;
    if (d.tof->VL53L4CX_GetMultiRangingData(&data) != 0) {
        d.tof->VL53L4CX_ClearInterruptAndStartMeasurement();
        return READ_I2C_ERROR;
    }

    int  nearest    = NO_OBJECT;
    bool sawInvalid = false;
    for (int i = 0; i < data.NumberOfObjectsFound; i++) {
        int st = data.RangeData[i].RangeStatus;
        int mm = data.RangeData[i].RangeMilliMeter;
        if (isValidStatus(st) && mm > 0) { if (mm < nearest) nearest = mm; }
        else sawInvalid = true;
    }
    if (d.tof->VL53L4CX_ClearInterruptAndStartMeasurement() != 0) return READ_I2C_ERROR;

    d.distance = nearest;
    // No valid object but an invalid one = "unknown", not "clear".
    // Zero objects genuinely means nothing is there.
    return (nearest == NO_OBJECT && sawInvalid) ? READ_UNCERTAIN : READ_VALID;
}

// Hysteresis + consecutive-reading confirmation
static void updateDetection(Detector &d) {
    bool raw = d.detected ? (d.distance < DETECT_OFF_MM)
                          : (d.distance < DETECT_ON_MM);
    if (raw == d.detected) {
        d.agreeCount = 0;
    } else if (++d.agreeCount >= CONFIRM_READINGS) {
        d.detected   = raw;
        d.agreeCount = 0;
    }
}

// One detection job: read, filter, fault check, raise an aperiodic event if
// the status changed.
static void detectionJob(Detector &d, int64_t jobStartUs) {
    switch (readFrame(d)) {
        case READ_I2C_ERROR:
            d.fault = true;
            break;
        case READ_NOT_READY:
            if (jobStartUs - d.lastFrameUs > STALE_FAULT_US) d.fault = true;
            break;
        case READ_UNCERTAIN:
            d.lastFrameUs = jobStartUs;
            d.agreeCount  = 0;   // an unknown reading breaks any confirmation run
            if (++d.invalidStreak >= INVALID_FAULT_FRAMES) d.fault = true;
            break;
        case READ_VALID:
            d.lastFrameUs   = jobStartUs;
            d.invalidStreak = 0;
            d.fault         = false;   // valid data again -> fault cleared
            d.known         = true;
            updateDetection(d);
            break;
    }

    bool changed = !d.reported || d.detected != d.reportedDetected || d.fault != d.reportedFault;
    if ((d.known || d.fault) && changed) {
        GateRequest req;
        req.sensor    = d.sensorId;
        req.detected  = d.detected;
        req.fault     = d.fault;
        req.createdUs = nowUs();
        if (xQueueSend(requestQueue, &req, 0) == pdTRUE) {
            d.reported         = true;
            d.reportedDetected = d.detected;
            d.reportedFault    = d.fault;
        } else {
            // Queue full: not marked as reported, so it is retried next period.
            portENTER_CRITICAL(&statsMux);
            g_other.requestQueueFull++;
            portEXIT_CRITICAL(&statsMux);
        }
    }
}

// ============================================================================
//  6. TASKS
// ============================================================================

// ---- Train Arrival Detection: periodic, T = 50 ms ------------------------------
// ---- Train Departure Detection: periodic, T = 100 ms ---------------------------
// Same code, different Detector and period. Each task owns its I2C bus
// (Wire / Wire1), so the buses need no mutex.
static void detectionTask(void *param) {
    Detector &d = *(Detector *)param;
    const TickType_t period = pdMS_TO_TICKS(TASK_PERIOD_MS[d.taskIndex]);
    TickType_t lastWake = waitForStart();
    d.lastFrameUs = nowUs();
    uint32_t job = 0;

    for (;;) {
        int64_t rel   = releaseUs(lastWake);
        int64_t start = nowUs();

        detectionJob(d, start);

        recordJob(d.taskIndex, job++, rel, start, nowUs());
        vTaskDelayUntil(&lastWake, period);   // next periodic release
    }
}

// ---- Gate Control Server: POLLING SERVER, Ts = 20 ms, Cs = 2 ms ------------------
struct SensorView { bool known, detected, fault; };
static SensorView view[2];
static GateState  gateState = GATE_STARTUP;

// Finite state machine (same transitions as the validated hardware version,
// plus a STARTUP state so the gate only opens once both sensors read clear).
static GateState nextState(GateState s) {
    bool s1 = view[SENSOR_ARRIVAL].detected;
    bool s2 = view[SENSOR_DEPARTURE].detected;
    bool anyFault = view[0].fault || view[1].fault;

    if (anyFault) return GATE_CLOSED;   // fail-safe; a departure is needed to reopen

    switch (s) {
        case GATE_STARTUP:
            if (!view[0].known || !view[1].known) return GATE_STARTUP;
            return (!s1 && !s2) ? GATE_OPEN : GATE_CLOSED;
        case GATE_OPEN:
            return (s1 || s2) ? GATE_CLOSED : GATE_OPEN;
        case GATE_CLOSED:
            return s2 ? TRAIN_AT_DEPARTURE : GATE_CLOSED;
        case TRAIN_AT_DEPARTURE:
            return (!s1 && !s2) ? GATE_OPEN : TRAIN_AT_DEPARTURE;
    }
    return GATE_CLOSED;
}

static void publishSnapshot(int64_t eventUs) {
    bool anyFault = view[0].fault || view[1].fault;
    xSemaphoreTake(crossingMutex, portMAX_DELAY);
    int64_t csStart = nowUs();
    g_crossing.state   = gateState;
    g_crossing.s1      = view[SENSOR_ARRIVAL].detected;
    g_crossing.s2      = view[SENSOR_DEPARTURE].detected;
    g_crossing.fault   = anyFault;
    g_crossing.eventUs = eventUs;
    g_crossing.seq++;
    uint32_t cs = (uint32_t)(nowUs() - csStart);
    xSemaphoreGive(crossingMutex);

    portENTER_CRITICAL(&statsMux);
    if (cs > g_other.maxCsServerUs) g_other.maxCsServerUs = cs;
    portEXIT_CRITICAL(&statsMux);
}

static void gateServerTask(void *) {
    const TickType_t period = pdMS_TO_TICKS(SERVER_PERIOD_MS);
    TickType_t lastWake = waitForStart();
    uint32_t job = 0;

    for (;;) {
        int64_t start = nowUs();
        if (g_anchorUs == 0) g_anchorUs = start;   // first job of the highest-
                                                   // priority task = time zero
        int64_t rel = releaseUs(lastWake);

        // (1) Periodic part of the gate control: one smooth servo step.
        servoStep();

        // (2) Aperiodic service. Budget replenished to Cs at every period.
        //     Requests are served only while enough budget remains.
        GateRequest req;
        int64_t lastEventUs = 0;
        int served = 0;
        bool viewChanged = false;
        while (uxQueueMessagesWaiting(requestQueue) > 0) {
            uint32_t used = (uint32_t)(nowUs() - start);
            if (used + REQUEST_COST_EST_US > SERVER_BUDGET_US) {  // budget exhausted
                portENTER_CRITICAL(&statsMux);
                g_other.aperiodicDeferred++;
                portEXIT_CRITICAL(&statsMux);
                break;   // remaining requests wait for the next replenishment
            }
            if (xQueueReceive(requestQueue, &req, 0) != pdTRUE) break;

            SensorView &v = view[req.sensor];
            v.known    = v.known || !req.fault;
            v.detected = req.detected;
            v.fault    = req.fault;
            lastEventUs = req.createdUs;
            viewChanged = true;

            // Aperiodic response time: event raised -> event served
            uint32_t resp = (uint32_t)(nowUs() - req.createdUs);
            portENTER_CRITICAL(&statsMux);
            g_other.aperiodicServed++;
            g_other.sumAperiodicRespUs += resp;
            if (resp > g_other.maxAperiodicRespUs) g_other.maxAperiodicRespUs = resp;
            portEXIT_CRITICAL(&statsMux);

            LogRec r = {};
            r.kind = LOG_EVT; r.a = req.sensor; r.b = req.detected; r.c = req.fault;
            r.t = req.createdUs - g_anchorUs; r.v1 = resp;
            logPush(r);
            served++;
        }

        // (3) Finite state machine and gate command
        GateState next = nextState(gateState);
        if (next != gateState) {
            GateState prev = gateState;
            gateState = next;
            if (!servoAttached) servoAttach(GATE_OPEN_DEG);   // arm normally rests up
            setGateTarget(next == GATE_OPEN ? GATE_OPEN_DEG : GATE_CLOSED_DEG);

            uint32_t lat = lastEventUs ? (uint32_t)(nowUs() - lastEventUs) : 0;
            portENTER_CRITICAL(&statsMux);
            g_other.gateCmdCount++;
            if (lat > g_other.maxGateCmdLatencyUs) g_other.maxGateCmdLatencyUs = lat;
            portEXIT_CRITICAL(&statsMux);

            LogRec r = {};
            r.kind = LOG_STATE; r.a = prev; r.b = next;
            r.t = nowUs() - g_anchorUs; r.v1 = lat;
            logPush(r);
            viewChanged = true;
        }
        if (viewChanged) publishSnapshot(lastEventUs);

        // Budget accounting (whole server job)
        uint32_t used = (uint32_t)(nowUs() - start);
        if (served > 0) {
            portENTER_CRITICAL(&statsMux);
            if (used > g_other.maxServerBudgetUsedUs) g_other.maxServerBudgetUsedUs = used;
            portEXIT_CRITICAL(&statsMux);
        }

        recordJob(T_SERVER, job++, rel, start, nowUs());
        vTaskDelayUntil(&lastWake, period);
    }
}

// ---- Warning System: periodic, T = 100 ms ---------------------------------------
enum WarnMode { W_STARTUP, W_FAULT, W_CLEAR, W_ARRIVING, W_DEPARTING, W_BOTH };

static void warningTask(void *) {
    const TickType_t period = pdMS_TO_TICKS(WARNING_PERIOD_MS);
    TickType_t lastWake = waitForStart();
    uint32_t job = 0, lastSeq = 0, phase = 0;
    WarnMode lastMode = W_STARTUP;

    for (;;) {
        int64_t rel   = releaseUs(lastWake);
        int64_t start = nowUs();

        // Copy the shared state (short critical section, mutex with priority
        // inheritance)
        CrossingSnapshot snap;
        xSemaphoreTake(crossingMutex, portMAX_DELAY);
        int64_t csStart = nowUs();
        snap = g_crossing;
        uint32_t cs = (uint32_t)(nowUs() - csStart);
        xSemaphoreGive(crossingMutex);

        WarnMode mode;
        if (snap.fault)                       mode = W_FAULT;
        else if (snap.state == GATE_STARTUP)  mode = W_STARTUP;
        else if (snap.s1 && snap.s2)          mode = W_BOTH;
        else if (snap.s2)                     mode = W_DEPARTING;
        else if (snap.state != GATE_OPEN)     mode = W_ARRIVING;   // incl. between sensors
        else                                  mode = W_CLEAR;

        if (mode != lastMode) { phase = 0; lastMode = mode; }  // new pattern starts "on"
        bool on = (phase++ % 2) == 0;                          // 100 ms on / 100 ms off

        switch (mode) {
            case W_STARTUP:   setColor(255, 255, 0);                         buzzerTone(0); break;
            case W_FAULT:     on ? setColor(255, 255, 0) : setColor(0, 0, 0); buzzerTone(0); break;
            case W_CLEAR:     setColor(0, 255, 0);                           buzzerTone(0); break;
            case W_BOTH:      setColor(255, 255, 255);                       buzzerTone(TONE_BOTH_HZ); break;
            case W_ARRIVING:  on ? setColor(255, 0, 0)   : setColor(0, 0, 0);
                              buzzerTone(on ? TONE_ARRIVAL_HZ : 0);   break;
            case W_DEPARTING: on ? setColor(128, 0, 255) : setColor(0, 0, 0);
                              buzzerTone(on ? TONE_DEPARTURE_HZ : 0); break;
        }

        // Detection -> warning latency (first time a new state is shown)
        if (snap.seq != lastSeq) {
            lastSeq = snap.seq;
            if (snap.eventUs != 0) {
                uint32_t lat = (uint32_t)(nowUs() - snap.eventUs);
                portENTER_CRITICAL(&statsMux);
                g_other.warnCount++;
                if (lat > g_other.maxWarnLatencyUs) g_other.maxWarnLatencyUs = lat;
                portEXIT_CRITICAL(&statsMux);
                LogRec r = {};
                r.kind = LOG_WARN; r.a = (uint8_t)mode;
                r.t = nowUs() - g_anchorUs; r.v1 = lat;
                logPush(r);
            }
        }

        portENTER_CRITICAL(&statsMux);
        if (cs > g_other.maxCsWarningUs) g_other.maxCsWarningUs = cs;
        portEXIT_CRITICAL(&statsMux);

        recordJob(T_WARNING, job++, rel, start, nowUs());
        vTaskDelayUntil(&lastWake, period);
    }
}

// ============================================================================
//  7. LOGGER + ANALYSIS (core 0, lowest priority, not part of the task set)
// ============================================================================

static void printRecord(const LogRec &r) {
    switch (r.kind) {
        case LOG_JOB:   // JOB,task,job,release_us,start_delay_us,exec_us,resp_us,miss
            Serial.printf("JOB,%s,%lu,%lld,%lu,%lu,%lu,%u\n", TASK_NAMES[r.a],
                          (unsigned long)r.n, (long long)r.t, (unsigned long)r.v1,
                          (unsigned long)r.v2, (unsigned long)r.v3, (unsigned)r.b);
            break;
        case LOG_EVT:   // EVT,sensor,detected,fault,raised_us,aperiodic_resp_us
            Serial.printf("EVT,%s,%u,%u,%lld,%lu\n", r.a == SENSOR_ARRIVAL ? "S1" : "S2",
                          (unsigned)r.b, (unsigned)r.c, (long long)r.t, (unsigned long)r.v1);
            break;
        case LOG_STATE: // STATE,from,to,t_us,detection_to_gate_cmd_us
            Serial.printf("STATE,%s,%s,%lld,%lu\n", gateName((GateState)r.a),
                          gateName((GateState)r.b), (long long)r.t, (unsigned long)r.v1);
            break;
        case LOG_WARN:  // WARN,mode,t_us,detection_to_warning_us
            Serial.printf("WARN,%u,%lld,%lu\n", (unsigned)r.a, (long long)r.t,
                          (unsigned long)r.v1);
            break;
        case LOG_GATE:  // GATE,CLOSED|OPEN,t_us,commanded_movement_ms
            Serial.printf("GATE,%s,%lld,%lu\n", r.a ? "CLOSED" : "OPEN", (long long)r.t,
                          (unsigned long)r.v1);
            break;
    }
}

// Sources of interference on core 1, and how they are handled:
//   * FreeRTOS tick interrupt (1 kHz), I2C and LEDC/RMT interrupts: they run
//     inside our tasks' measured times, so they are included in measured C.
//   * IDLE task (priority 0): never delays our tasks.
//   * Arduino loop task: deleted at the end of setup().
//   * Logger, USB/serial driver, esp_timer task: on core 0, not on core 1.
//   * I2C transfers: the task waits for the bus inside its own job; that wait
//     is counted as execution time (pessimistic, therefore safe).
//   * Measured execution of a LOWER-priority task can include preemption by
//     higher-priority tasks, so it over-estimates C (also safe).
//
// Response Time Analysis:
//   R_i = C_i + B_i + sum_{j in hp(i)} ceil((R_i + J_j) / T_j) * C_j
//   worst-case response from ideal release = R_i + J_i, must be <= D_i
// C_i: measured maximum + ANALYSIS_MARGIN_PERCENT (the Gate Server uses its
//      budget Cs if that is larger). Measured maximum is NOT a proven WCET.
// B_i: priority-inheritance blocking by the lower-priority Warning task's
//      critical section (applies to every task above Warning).
// J  : OS release jitter, estimated from the Gate Server's start delay (it
//      cannot be delayed by other application tasks).
static void printAnalysis(const TaskStats *st, const OtherStats &o) {
    uint64_t C[NUM_RT_TASKS], T[NUM_RT_TASKS], B[NUM_RT_TASKS];
    uint64_t J = st[T_SERVER].maxStartDelayUs;
    uint64_t csWarn = (uint64_t)o.maxCsWarningUs * (100 + ANALYSIS_MARGIN_PERCENT) / 100;

    double U = 0;
    for (int i = 0; i < NUM_RT_TASKS; i++) {
        C[i] = (uint64_t)st[i].maxExecUs * (100 + ANALYSIS_MARGIN_PERCENT) / 100;
        if (i == T_SERVER && C[i] < SERVER_BUDGET_US) C[i] = SERVER_BUDGET_US;
        T[i] = (uint64_t)TASK_PERIOD_MS[i] * 1000;
        B[i] = (i < T_WARNING) ? csWarn : 0;
        U += (double)C[i] / (double)T[i];
    }
    double n = NUM_RT_TASKS;
    double bound = n * (pow(2.0, 1.0 / n) - 1.0);

    Serial.printf("RTA,U=%.4f,LL_bound=%.4f,%s,J_os_us=%llu\n", U, bound,
                  U <= bound ? "U<=bound(schedulable by LL test)" : "U>bound(use RTA)",
                  (unsigned long long)J);
    Serial.println("RTA,task,T_us,C_us,B_us,R_theory_us,R_measured_max_us,schedulable");

    for (int i = 0; i < NUM_RT_TASKS; i++) {    // tasks are in priority order
        uint64_t R = C[i] + B[i], Rn = 0;
        bool ok = true;
        for (int iter = 0; iter < 100; iter++) {
            Rn = C[i] + B[i];
            for (int j = 0; j < i; j++) Rn += ((R + J + T[j] - 1) / T[j]) * C[j];
            if (Rn == R) break;
            R = Rn;
            if (R + J > T[i]) { ok = false; break; }
        }
        uint64_t Rtot = R + J;
        if (Rtot > T[i]) ok = false;
        Serial.printf("RTA,%s,%llu,%llu,%llu,%llu,%lu,%s\n", TASK_NAMES[i],
                      (unsigned long long)T[i], (unsigned long long)C[i],
                      (unsigned long long)B[i], (unsigned long long)Rtot,
                      (unsigned long)st[i].maxRespUs, ok ? "YES" : "NO");
    }
}

static void printSummary() {
    TaskStats  st[NUM_RT_TASKS];
    OtherStats o;
    portENTER_CRITICAL(&statsMux);
    memcpy(st, g_stats, sizeof(st));
    o = g_other;
    portEXIT_CRITICAL(&statsMux);

    Serial.println("SUM,task,T_ms,prio,jobs,misses,exec_max_us,exec_avg_us,resp_max_us,resp_avg_us,start_delay_max_us,stack_free_bytes");
    const UBaseType_t prio[NUM_RT_TASKS] = {PRIO_SERVER, PRIO_ARRIVAL, PRIO_DEPARTURE, PRIO_WARNING};
    for (int i = 0; i < NUM_RT_TASKS; i++) {
        uint32_t jobs = st[i].jobs ? st[i].jobs : 1;
        Serial.printf("SUM,%s,%lu,%u,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%u\n", TASK_NAMES[i],
                      (unsigned long)TASK_PERIOD_MS[i], (unsigned)prio[i],
                      (unsigned long)st[i].jobs, (unsigned long)st[i].misses,
                      (unsigned long)st[i].maxExecUs, (unsigned long)(st[i].sumExecUs / jobs),
                      (unsigned long)st[i].maxRespUs, (unsigned long)(st[i].sumRespUs / jobs),
                      (unsigned long)st[i].maxStartDelayUs,
                      (unsigned)uxTaskGetStackHighWaterMark(taskHandles[i]));
    }
    uint32_t served = o.aperiodicServed ? o.aperiodicServed : 1;
    Serial.printf("SUM,aperiodic,served=%lu,deferred=%lu,resp_max_us=%lu,resp_avg_us=%lu,server_used_max_us=%lu,budget_us=%lu\n",
                  (unsigned long)o.aperiodicServed, (unsigned long)o.aperiodicDeferred,
                  (unsigned long)o.maxAperiodicRespUs, (unsigned long)(o.sumAperiodicRespUs / served),
                  (unsigned long)o.maxServerBudgetUsedUs, (unsigned long)SERVER_BUDGET_US);
    Serial.printf("SUM,latency,detection_to_gate_cmd_max_us=%lu,detection_to_warning_max_us=%lu\n",
                  (unsigned long)o.maxGateCmdLatencyUs, (unsigned long)o.maxWarnLatencyUs);
    Serial.printf("SUM,mutex,cs_server_max_us=%lu,cs_warning_max_us=%lu,request_queue_full=%lu,log_drops=%lu\n",
                  (unsigned long)o.maxCsServerUs, (unsigned long)o.maxCsWarningUs,
                  (unsigned long)o.requestQueueFull, (unsigned long)o.logDrops);
    printAnalysis(st, o);
}

static void loggerTask(void *) {
    uint32_t lastSummary = millis();
    LogRec r;
    for (;;) {
        if (xQueueReceive(logQueue, &r, pdMS_TO_TICKS(100)) == pdTRUE) printRecord(r);
        if (millis() - lastSummary >= SUMMARY_PERIOD_MS) {
            lastSummary = millis();
            printSummary();
        }
    }
}

// ============================================================================
//  8. START-UP
// ============================================================================

static bool initSensor(VL53L4CX &tof, const char *name) {
    tof.begin();
    int err = tof.InitSensor(0x52);   // default address (8-bit form)
    if (err != 0) { Serial.printf("%s: InitSensor failed (%d)\n", name, err); return false; }
    tof.VL53L4CX_StopMeasurement();
    tof.VL53L4CX_SetDistanceMode(VL53L4CX_DISTANCEMODE_SHORT);
    tof.VL53L4CX_SetMeasurementTimingBudgetMicroSeconds(TOF_TIMING_BUDGET_US);
    if (tof.VL53L4CX_StartMeasurement() != 0) { Serial.printf("%s: StartMeasurement failed\n", name); return false; }
    Serial.printf("%s: OK\n", name);
    return true;
}

void setup() {
    Serial.begin(115200);
    delay(2000);   // time for the Serial Monitor to connect

    rgb.begin();
    rgb.setBrightness(40);
    setColor(255, 255, 0);   // yellow while starting

    ledcSetup(BUZZER_CH, 2000, 8);
    ledcAttachPin(PIN_BUZZER, BUZZER_CH);
    ledcWriteTone(BUZZER_CH, 0);

    Wire.begin(PIN_SDA1, PIN_SCL1, 400000);    // 400 kHz: shorter I2C transfers
    Wire1.begin(PIN_SDA2, PIN_SCL2, 400000);

    bool ok1 = initSensor(tof1, "S1");
    bool ok2 = initSensor(tof2, "S2");
    if (!ok1 || !ok2) {
        servoAttach(GATE_CLOSED_DEG);   // fail-safe
        for (;;) {
            Serial.printf("Init failed: S1 %s, S2 %s\n", ok1 ? "OK" : "FAILED", ok2 ? "OK" : "FAILED");
            for (int i = 0; i < 5; i++) {
                setColor(255, 255, 0); delay(200);
                setColor(0, 0, 0);     delay(200);
            }
        }
    }

    setupDetector(arrivalDet,   "Arrival",   SENSOR_ARRIVAL,   T_ARRIVAL,   &tof1);
    setupDetector(departureDet, "Departure", SENSOR_DEPARTURE, T_DEPARTURE, &tof2);
    memset(&g_crossing, 0, sizeof(g_crossing));
    g_crossing.state = GATE_STARTUP;

    requestQueue  = xQueueCreate(16,  sizeof(GateRequest));
    logQueue      = xQueueCreate(256, sizeof(LogRec));
    crossingMutex = xSemaphoreCreateMutex();   // FreeRTOS mutexes use priority inheritance

    Serial.println("CFG,task,T_ms,priority,core");
    Serial.printf("CFG,GateServer,%lu,%u,%d\n", (unsigned long)SERVER_PERIOD_MS, (unsigned)PRIO_SERVER, (int)RT_CORE);
    Serial.printf("CFG,Arrival,%lu,%u,%d\n", (unsigned long)ARRIVAL_PERIOD_MS, (unsigned)PRIO_ARRIVAL, (int)RT_CORE);
    Serial.printf("CFG,Departure,%lu,%u,%d\n", (unsigned long)DEPARTURE_PERIOD_MS, (unsigned)PRIO_DEPARTURE, (int)RT_CORE);
    Serial.printf("CFG,Warning,%lu,%u,%d\n", (unsigned long)WARNING_PERIOD_MS, (unsigned)PRIO_WARNING, (int)RT_CORE);
    Serial.printf("CFG,server_budget_us=%lu,tof_budget_us=%lu,tick_us=%lld\n",
                  (unsigned long)SERVER_BUDGET_US, (unsigned long)TOF_TIMING_BUDGET_US, (long long)TICK_US);

    // All periodic tasks are released together 200 ms from now.
    g_startTick = xTaskGetTickCount() + pdMS_TO_TICKS(200);

    // Logger gets a larger stack: printf with floating point needs it.
    xTaskCreatePinnedToCore(loggerTask, "Logger", 6144, nullptr, PRIO_LOGGER, nullptr, LOGGER_CORE);
    xTaskCreatePinnedToCore(gateServerTask, "GateServer", 4096, nullptr, PRIO_SERVER,
                            &taskHandles[T_SERVER], RT_CORE);
    xTaskCreatePinnedToCore(detectionTask, "Arrival", 8192, &arrivalDet, PRIO_ARRIVAL,
                            &taskHandles[T_ARRIVAL], RT_CORE);
    xTaskCreatePinnedToCore(detectionTask, "Departure", 8192, &departureDet, PRIO_DEPARTURE,
                            &taskHandles[T_DEPARTURE], RT_CORE);
    xTaskCreatePinnedToCore(warningTask, "Warning", 4096, nullptr, PRIO_WARNING,
                            &taskHandles[T_WARNING], RT_CORE);

    // The Arduino loop task also runs on core 1. Deleting it removes it from
    // the analysed core, so only our four tasks (plus IDLE) run there.
    vTaskDelete(nullptr);
}

void loop() {
    // Never reached: the loop task deletes itself at the end of setup().
}