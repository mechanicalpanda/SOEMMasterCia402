#ifndef SERVO_CONTROL_H
#define SERVO_CONTROL_H

#include <stdint.h>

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

#endif
