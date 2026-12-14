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

            /* Servo_MoveUpdate owns the CSP target in HOLD. */

            break;

        default:

            return stop_axis(a, SERVO_BAD_STATE);
    }

    return 1;
}

/* Convert motor units only at the boundary of the portable planner. */
static int start_profile(ServoMove *m, int32_t start, int32_t goal)
{
    const double scale = SERVO_CPR / 60.0;
    const double dt = SERVO_PERIOD_US / 1000000.0;
    Profile4Limits l;
    double rpm = m->max_velocity;
    double duration_ms, peak_step;
    double p, q, r, d;
    l.velocity = rpm * scale;
    l.acceleration = m->acceleration * scale;
    l.jerk = m->jerk * scale;
    l.snap = m->snap * scale;

    if (rpm > MOVE_MAX_RPM) m->limit_flags |= LIMIT_RPM;
    if (rpm > MOVE_COMMISSION_RPM) m->limit_flags |= LIMIT_TEST_RPM;
    if (!Profile4_Plan(&m->profile, (double)((int64_t)goal-start), dt, &l))
    {
        m->limit_flags |= LIMIT_PROFILE;
        return 0;
    }

    /* Peak velocity of the rounded profile, not the requested upper bound.
     * Reject a one-cycle lag larger than the entire error allowance.
     * This preflight does not replace the live following error check. */
    p = m->profile.ticks[0] * dt;
    q = m->profile.ticks[1] * dt;
    r = m->profile.ticks[2] * dt;
    d = m->profile.snap;
    if (d < 0.0) d = -d;
    peak_step = d*p*(p+q)*(2.0*p+q+r)*dt;
    m->peak_step_counts = (float)peak_step;
    if (!(peak_step <= MOVE_MAX_ERROR + 1e-9))
        m->limit_flags |= LIMIT_PDO_STEP;

    duration_ms = (double)m->profile.total_ticks * SERVO_PERIOD_US / 1000.0;
    if (duration_ms + 2.0*dt*1000.0 + SETTLE_MS >= MOVE_TIMEOUT_MS)
        m->limit_flags |= LIMIT_TIME;
    if (m->limit_flags) return 0;

    duration_ms += MOVE_SETTLE_MARGIN_MS;
    m->timeout_ms = duration_ms >= MOVE_TIMEOUT_MS ?
                    MOVE_TIMEOUT_MS : (uint32_t)duration_ms;

    m->start_pos = start;
    m->tick = 0;
    m->segment = 0;
    m->plan_rpm = 0.0f;
    return 1;
}

static void next_target(ServoAxis *a, ServoMove *m)
{
    Profile4State y;
    int32_t offset;
    if (m->tick < m->profile.total_ticks)
        ++m->tick;
    m->segment = Profile4_Sample(&m->profile, m->tick, &y);
    m->plan_rpm = (float)(y.velocity * (60.0 / SERVO_CPR));
    /* MOVE_SINGLE_LIMIT bounds the signed relative displacement. */
    offset = (int32_t)(y.position + (y.position < 0.0 ? -0.5 : 0.5));
    a->target = m->segment ? m->start_pos + offset : m->goal;
}

int32_t Servo_CspFeedforwardMrpm(const ServoAxis *a, const ServoMove *m)
{
    float mrpm;
    if (a->step != SERVO_HOLD || a->control != 0x000FU ||
        !m->busy || !m->segment || m->error)
        return 0;

    mrpm = m->plan_rpm * 1000.0f;
    return (int32_t)(mrpm + (mrpm < 0.0f ? -0.5f : 0.5f));
}

void Servo_MoveUpdate(ServoAxis *a,
                      ServoMove *m,
                      int32_t actual,
                      uint32_t now_ms)
{
    uint8_t cmd = m->request;

    int64_t goal;

    int64_t error = (int64_t)a->target - actual;

    /* Clear motion request */

    m->request = 0;

    /* Check servo state */

    if (a->step != SERVO_HOLD)
    {
        m->segment = 0;
        m->plan_rpm = 0.0f;
        m->armed = 0;
        m->busy = 0;
        m->done = 0;

        return;
    }

    /* Initialize position after enabling */

    if (!m->armed)
    {
        m->origin = a->target;
        m->goal = a->target;

        m->armed = 1;
        m->error = 0;

        return;
    }

    /* Reject new command while moving */

    if (cmd && m->busy)
    {
        m->error = 1;
        cmd = 0;
    }

    /* Process new position command */

    if (cmd)
    {
        m->done = 0;
        m->limit_flags = 0;
        m->peak_step_counts = 0.0f;
        m->timeout_ms = 0;

        /* Check command and initial position */

        if (cmd > 2 ||
            error > POSITION_TOLERANCE ||
            error < -POSITION_TOLERANCE)
        {
            m->error = 1;
            return;
        }

        goal = m->value;

        /* Relative position */

        if (cmd == 1)
        {
            goal += a->target;
        }

        /* Check position limits */

        if (goal > INT32_MAX ||
            goal < INT32_MIN ||
            goal - m->origin > MOVE_ORIGIN_WINDOW ||
            goal - m->origin < -MOVE_ORIGIN_WINDOW ||
            goal - a->target > MOVE_SINGLE_LIMIT ||
            goal - a->target < -MOVE_SINGLE_LIMIT)
        {
            m->error = 2;
            return;
        }

        if (!start_profile(m, a->target, (int32_t)goal))
        {
            m->error = 5; /* Inspect limit_flags for all preflight failures. */
            return;
        }

        /* Accept motion command */

        m->goal = (int32_t)goal;

        m->start_ms = now_ms;

        m->busy = 1;
        m->inside = 0;
        m->error = 0;
    }

    /* No active motion */

    if (!m->busy)
        return;

    /* Check following error and timeout */

    if (error > MOVE_MAX_ERROR ||
        error < -MOVE_MAX_ERROR ||
        (uint32_t)(now_ms - m->start_ms)
        >= m->timeout_ms)
    {
        m->error = (error > MOVE_MAX_ERROR ||
                    error < -MOVE_MAX_ERROR)
                    ? 3 : 4;

        m->segment = 0;
        m->plan_rpm = 0.0f;
        m->busy = 0;
        m->armed = 0;

        a->control = 0;
        a->step = SERVO_OFF;

        return;
    }

    /* Position interpolation */

    next_target(a, m);

    /* Calculate final position error */

    error = (int64_t)m->goal - actual;

    /* Check positioning complete */

    if (m->tick < m->profile.total_ticks || a->target != m->goal ||
        error > POSITION_TOLERANCE ||
        error < -POSITION_TOLERANCE)
    {
        m->inside = 0;
    }
    else if (!m->inside)
    {
        m->inside = 1;
        m->inside_ms = now_ms;
    }
    else if ((uint32_t)(now_ms - m->inside_ms)
             >= SETTLE_MS)
    {
        m->busy = 0;
        m->done = 1;
    }
}
