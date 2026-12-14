#ifndef SERVO_CONTROL_H
#define SERVO_CONTROL_H

#include <stdint.h>
#include "profile4.h"

#define SERVO_PERIOD_US 8000U
#define SERVO_CPR 10000.0

/* Free shaft only. Both distances are in encoder counts, not degrees.
 * The origin is latched on entry to HOLD, not an absolute machine limit. */
#define MOVE_ORIGIN_WINDOW     600000L
#define MOVE_SINGLE_LIMIT      600000L
#define MOVE_MAX_RPM           600.0
#define MOVE_COMMISSION_RPM    0.75
#define MOVE_MAX_ERROR         120L
#define MOVE_TIMEOUT_MS        10000U
#define MOVE_SETTLE_MARGIN_MS   2000U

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

    Profile4 profile;
    int32_t start_pos;
    uint32_t tick;
    unsigned segment; /* 1..15, 0 idle or settling */
    float plan_rpm;
    uint32_t limit_flags;
    uint32_t timeout_ms;
    float peak_step_counts; /* peak planned speed times one PDO period */

} ServoMove;


/* Combined CSP RxPDO 0x1600: signed 0x60FF in 0.001 RPM. */
int32_t Servo_CspFeedforwardMrpm(const ServoAxis *a, const ServoMove *m);

/* Position command update */
void Servo_MoveUpdate(ServoAxis *a,
                      ServoMove *m,
                      int32_t actual,
                      uint32_t now_ms);
#endif
