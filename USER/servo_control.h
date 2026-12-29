#ifndef SERVO_CONTROL_H
#define SERVO_CONTROL_H

#include <stdint.h>
#include "interpolator.h"

/* 1 ms commissioning. Override with 8000U for the previous bench setup. */
#ifndef SERVO_PERIOD_US
#define SERVO_PERIOD_US 1000U
#endif
#if SERVO_PERIOD_US < 1000U || SERVO_PERIOD_US > 65536U || SERVO_PERIOD_US % 1000U
#error TIM3 needs a 16-bit period and LocalTime needs whole milliseconds
#endif
#define SERVO_CPR 10000.0

/* Free shaft only. Both distances are in encoder counts, not degrees.
 * The origin is latched on entry to HOLD, not an absolute machine limit. */
#define MOVE_ORIGIN_WINDOW     600000000L
#define MOVE_SINGLE_LIMIT      600000000L
#define MOVE_MAX_RPM           1800.0
/* Position planning envelope. The initial command stays at 0.75 RPM. */
#define MOVE_COMMISSION_RPM    600.0 /* Actual G4 CSP speed ceiling. */
#define MOVE_MAX_ACCEL_RPM_S   18000.0f
#define MOVE_MAX_JERK_RPM_S2   180000.0f
#define MOVE_MAX_SNAP_RPM_S3   1800000.0f
#define MOVE_MAX_LIMITS {MOVE_MAX_RPM, MOVE_MAX_ACCEL_RPM_S, MOVE_MAX_JERK_RPM_S2, MOVE_MAX_SNAP_RPM_S3}
#define MOVE_MAX_ERROR         1000L
#define MOVE_PREP_TIMEOUT_MS   10000U
#define MOVE_SETTLE_MARGIN_MS   6000U
#define MOVE_MAX_RUNTIME_MS    (2U * 60U * 60U * 1000U)

/* Shared by F407 and ServoScope. Reject overlong moves instead of clipping. */
static inline uint32_t Servo_MoveTimeoutMs(uint32_t ticks, uint32_t period_us)
{
    const uint64_t us = (uint64_t)ticks * period_us;
    if (!period_us || us > (uint64_t)(MOVE_MAX_RUNTIME_MS - MOVE_SETTLE_MARGIN_MS) * 1000U)
        return 0;
    return (uint32_t)((us + 999U) / 1000U) + MOVE_SETTLE_MARGIN_MS;
}

/* Preflight bit mask. No outputs change on a rejected request. */
#define LIMIT_RPM       0x01U
#define LIMIT_PROFILE   0x02U
#define LIMIT_TIME      0x04U
#define LIMIT_PDO_STEP  0x08U
#define LIMIT_TEST_RPM  0x10U

/* CSP operation mode */
#define SERVO_CSP  8U

/* Servo control state machine */
typedef enum
{
    SERVO_OFF = 0,
    SERVO_SHUTDOWN,
    SERVO_SWITCH_ON,
    SERVO_ALIGN,
    SERVO_SETTLE,
    SERVO_HOLD

} ServoStep;

/* Servo error codes */
typedef enum
{
    SERVO_OK = 0,
    SERVO_DRIVE_FAULT,
    SERVO_WRONG_MODE,
    SERVO_TIMEOUT,
    SERVO_BAD_STATE,
    SERVO_BAD_WKC

} ServoError;

/* Single axis control parameters */
typedef struct
{
    ServoStep step;
    ServoError error;

    uint16_t control;
    int32_t target;

    uint32_t started_ms;
    uint32_t stable_ms;

} ServoAxis;

/* Function declaration */
void Servo_Init(ServoAxis *axis);

int Servo_Update(ServoAxis *axis,
                 int request,
                 int valid,
                 uint16_t status,
                 uint8_t mode,
                 int32_t position,
                 uint32_t now_ms);

/* Foreground plans, TIM3 validates and applies commands. */
typedef enum {
    PLAN_IDLE, PLAN_REQUESTED, PLAN_CALCULATING, PLAN_READY,
    PLAN_RUNNING, PLAN_DONE, PLAN_ERROR
} ServoPlanState;

typedef struct {
    Profile4 profile;
    int32_t start, goal;
    float max_velocity, acceleration, jerk, snap;
    uint32_t timeout_ms, limit_flags;
    float peak_step_counts;
} ServoPlanBuffer;

/* CSP position command */
typedef struct
{
    /* RPM, RPM/s, RPM/s^2, RPM/s^3. Latched at request acceptance. */
    volatile float max_velocity, acceleration, jerk, snap;

    /* Motion command */
    volatile int32_t value;

    /* 0: Idle
       1: Relative position
       2: Absolute position */
    volatile uint8_t request;

    uint8_t armed;
    uint8_t busy;
    uint8_t done;
    uint8_t error;
    uint8_t inside;

    int32_t origin;
    int32_t goal;

    uint32_t start_ms;
    uint32_t inside_ms;

    ServoPlanBuffer plans[2];
    uint8_t active_plan; /* prepared slot is always active_plan ^ 1 */
    volatile ServoPlanState plan_state;
    int32_t start_pos;
    uint32_t tick;
    unsigned segment; /* 1..15, 0 idle or settling */
    float plan_rpm;
    int32_t plan_accel_mrpm_s; /* 0x2007:00, signed 0.001 RPM/s */
    uint32_t limit_flags;
    uint32_t timeout_ms;
    float peak_step_counts; /* peak planned speed times one PDO period */

} ServoMove;


/* Combined CSP RxPDO 0x1600: signed 0x60FF in 0.001 RPM. */
int32_t Servo_CspAccelerationMrpmS(const ServoAxis *a, const ServoMove *m);
int32_t Servo_CspFeedforwardMrpm(const ServoAxis *a, const ServoMove *m);

/* Single producer. Claim and publish atomically with respect to the cyclic ISR. */
void Servo_PlanCalculate(ServoMove *m);
void Servo_PlanBuildClaimed(ServoMove *m);
void Servo_PlanPublish(ServoMove *m);
/* Cooperative callers (including host simulations). */
void Servo_PlanPrepare(ServoMove *m);

#define PAIR_CAPACITY 64U
#define PAIR_PREFILL  32U
#define PAIR_REFILL   48U
#define PAIR_LOW      16U
#define MOVE_ERR_BUFFER 7U
#if PAIR_LOW >= PAIR_PREFILL || PAIR_PREFILL > PAIR_REFILL || PAIR_REFILL > PAIR_CAPACITY
#error Invalid trajectory watermarks
#endif

typedef struct {
    uint32_t tick, segment;
    int32_t target[2], accel[2];
    float rpm[2];
} PairPoint;

/* Single-core SPSC. Main publishes complete XY points, TIM3 owns tick.
 * Volatile payload and counters in internal SRAM, no DMA access. */
typedef struct {
    volatile PairPoint slot[PAIR_CAPACITY];
    volatile uint32_t produced;
    volatile uint32_t available, minimum, low_frames, faults, fault_tick;
} PairQueue;

/* Coupled CSP: foreground prepares one unsigned path. Only the PDO
 * owner updates progress, targets, feedforward and the shared settle time. */
typedef struct {
    ServoAxis *axis[2];
    ServoMove *move[2];
    ServoPlanBuffer path;
    int32_t delta[2];
    uint8_t direction; /* 0 line, 1 CCW, 2 CW */
    CircleGeometry circle;
    volatile ServoPlanState state;
    uint32_t started, since;
    volatile uint32_t tick;
    PairQueue *queue; /* Attach before OP. NULL for synchronous host simulations. */
    /* Immutable while filling, even if TIM3 aborts and accepts another request. */
    double ratio[2];
    int32_t base[2], end[2];
    uint8_t circular;
    uint8_t inside;
} ServoPair;
int Pair_Start(ServoPair *g, uint32_t now);
void Pair_Calculate(ServoPair *g);
void Pair_Publish(ServoPair *g);
int Pair_FillOne(ServoPair *g); /* Main only, outside foreground slots. */
void Pair_Step(ServoPair *g, int32_t x, int32_t y, uint32_t now);
void Pair_Abort(ServoPair *g, uint8_t error);

/* Position command update */
void Servo_MoveUpdate(ServoAxis *a,
                      ServoMove *m,
                      int32_t actual,
                      uint32_t now_ms);
#endif
