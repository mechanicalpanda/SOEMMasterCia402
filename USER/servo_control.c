#include "servo_control.h"

#define ENABLE_TIMEOUT_MS    8000U
#define SETTLE_MS             200U
#define POSITION_TOLERANCE  4
/**
 * @brief Initialize servo axis.
 */
void Servo_Init(ServoAxis *a)
{
    a->step = SERVO_OFF;
    a->error = SERVO_OK;

    a->control = 0;
    a->target = 0;

    a->started_ms = 0;
    a->stable_ms = 0;
}

/**
 * @brief Disable servo and reset state machine.
 */
static int stop_axis(ServoAxis *a, ServoError reason)
{
    a->control = 0;
    a->step = SERVO_OFF;

    if (reason != SERVO_OK)
        a->error = reason;

    return 0;
}
/**
 * @brief Update CiA402 state machine and CSP command.
 *
 * @param a         Servo axis object.
 * @param request   Motor enable request.
 * @param valid     PDO communication valid.
 * @param status    Status word 0x6041.
 * @param mode      Mode display 0x6061.
 * @param position  Actual position 0x6064.
 * @param now_ms    Current time in milliseconds.
 *
 * @return 1: Enable request accepted.
 *         0: Disable motor.
 */
int Servo_Update(ServoAxis *a,
                 int request,
                 int valid,
                 uint16_t status,
                 uint8_t mode,
                 int32_t position,
                 uint32_t now_ms)
{
    uint16_t state;

    /* Extract CiA402 state */
    state = status & 0x006FU;

    /* Check PDO communication */
    if (!valid)
        return stop_axis(a, SERVO_BAD_WKC);

    /* Follow actual position before position hold */
    if (!request || a->step < SERVO_SETTLE)
        a->target = position;

    /* Check drive fault */
    if (status & 0x0008U)
        return stop_axis(a, SERVO_DRIVE_FAULT);

    /* Check motor enable request */
    if (!request)
        return stop_axis(a, SERVO_OK);

    /* Check CSP operation mode */
    if (mode != SERVO_CSP)
        return stop_axis(a, SERVO_WRONG_MODE);

    /* Check enable timeout */
    if (a->step != SERVO_OFF &&
        a->step != SERVO_HOLD &&
        (uint32_t)(now_ms - a->started_ms)
        >= ENABLE_TIMEOUT_MS)
    {
        return stop_axis(a, SERVO_TIMEOUT);
    }

    switch (a->step)
    {
        /*---------------------------------------
          Step 0: Start enable sequence
        ---------------------------------------*/

        case SERVO_OFF:

            if (state != 0x21U &&
                state != 0x20U &&
                (status & 0x004FU) != 0x40U)
            {
                return stop_axis(a, SERVO_BAD_STATE);
            }

            a->error = SERVO_OK;

            a->started_ms = now_ms;

            a->control = 0x0006U;

            a->step = SERVO_SHUTDOWN;

            break;

        /*---------------------------------------
          Step 1: Ready to switch on
        ---------------------------------------*/

        case SERVO_SHUTDOWN:

            if (state == 0x21U)
            {
                a->control = 0x0007U;

                a->step = SERVO_SWITCH_ON;
            }
            else if (state != 0x20U &&
                     (status & 0x004FU) != 0x40U)
            {
                return stop_axis(a, SERVO_BAD_STATE);
            }

            break;

        /*---------------------------------------
          Step 2: Switch on
        ---------------------------------------*/

        case SERVO_SWITCH_ON:

            if (state == 0x23U)
            {
                a->control = 0x000FU;

                a->step = SERVO_ALIGN;
            }
            else if (state != 0x21U)
            {
                return stop_axis(a, SERVO_BAD_STATE);
            }

            break;

        /*---------------------------------------
          Step 3: Wait for electrical alignment
        ---------------------------------------*/

        case SERVO_ALIGN:

            if (state == 0x27U)
            {
                a->stable_ms = now_ms;

                a->step = SERVO_SETTLE;
            }
            else if (state != 0x23U)
            {
                return stop_axis(a, SERVO_BAD_STATE);
            }

            break;

        /*---------------------------------------
          Step 4: Wait for stable position
        ---------------------------------------*/

        case SERVO_SETTLE:

            if (state != 0x27U)
                return stop_axis(a, SERVO_BAD_STATE);
/*
            if (position != a->target)
            {
                a->target = position;

                a->stable_ms = now_ms;
            }
            else if ((uint32_t)(now_ms - a->stable_ms)
                     >= SETTLE_MS)
            {
                a->step = SERVO_HOLD;
            }
*/
            if (((int64_t)position - a->target > POSITION_TOLERANCE) ||
                ((int64_t)a->target - position > POSITION_TOLERANCE))
            {
                a->target = position;

                a->stable_ms = now_ms;
            }
            else if ((uint32_t)(now_ms - a->stable_ms)
                     >= SETTLE_MS)
            {
                a->target = position;

                a->step = SERVO_HOLD;
            }
            break;

        /*---------------------------------------
          Step 5: CSP position hold
        ---------------------------------------*/

        case SERVO_HOLD:

            if (state != 0x27U)
                return stop_axis(a, SERVO_BAD_STATE);

            /*
             * Keep target position unchanged.
             * Motion planning will be added here.
             */

            break;

        default:

            return stop_axis(a, SERVO_BAD_STATE);
    }

    return 1;
}
