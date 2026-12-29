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
static void build_profile(ServoPlanBuffer *m, ServoPair *g)
{
    const int32_t start = m->start, goal = m->goal;
    const double scale = SERVO_CPR / 60.0;
    const double dt = SERVO_PERIOD_US / 1000000.0;
    Profile4Limits l;
    double rpm = m->max_velocity;
    double peak_step;
    double p, q, r, d;
    l.velocity = rpm * scale;
    l.acceleration = m->acceleration * scale;
    l.jerk = m->jerk * scale;
    l.snap = m->snap * scale;

    if (m->acceleration > MOVE_MAX_ACCEL_RPM_S || m->jerk > MOVE_MAX_JERK_RPM_S2 ||
        m->snap > MOVE_MAX_SNAP_RPM_S3) m->limit_flags |= LIMIT_PROFILE;
    if (rpm > MOVE_MAX_RPM) m->limit_flags |= LIMIT_RPM;

    if (g && g->direction) {
        unsigned i;
        if (!Circle_Plan(&m->profile,&g->circle,g->delta,g->direction,dt,&l)) {
            m->limit_flags |= LIMIT_PROFILE;
            return;
        }
        for(i=0;i<2;i++) {
            if(!Circle_Fits(&g->circle,i,g->move[i]->start_pos,g->move[i]->origin,
                            1,MOVE_SINGLE_LIMIT,MOVE_ORIGIN_WINDOW)) {
                m->limit_flags |= LIMIT_PROFILE;
                return;
            }
        }
    }
    else if (!Profile4_Plan(&m->profile, (double)((int64_t)goal-start), dt, &l))
    {
        m->limit_flags |= LIMIT_PROFILE;
        return;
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
    if (peak_step > MOVE_COMMISSION_RPM * scale * dt + 1e-9)
        m->limit_flags |= LIMIT_TEST_RPM;
    if (!(peak_step <= MOVE_MAX_ERROR + 1e-9))
        m->limit_flags |= LIMIT_PDO_STEP;

    m->timeout_ms = Servo_MoveTimeoutMs(m->profile.total_ticks, SERVO_PERIOD_US);
    if (!m->timeout_ms) m->limit_flags |= LIMIT_TIME;
    if (m->limit_flags) m->timeout_ms = 0;
}

/* Only the inactive slot is written. No EtherCAT I/O or axis commands here. */
void Servo_PlanCalculate(ServoMove *m)
{
    if (m->plan_state != PLAN_REQUESTED)
        return;

    m->plan_state = PLAN_CALCULATING;
    Servo_PlanBuildClaimed(m);
}

/* TIM3 can cancel a claimed plan. Never restore its state here. */
void Servo_PlanBuildClaimed(ServoMove *m)
{
    ServoPlanBuffer *slot;
    if(m->plan_state!=PLAN_CALCULATING) return;
    slot = &m->plans[m->active_plan ^ 1U];
    slot->timeout_ms = 0;
    slot->limit_flags = 0;
    slot->peak_step_counts = 0.0f;
    build_profile(slot,0);
}

void Servo_PlanPublish(ServoMove *m)
{
    /* A cyclic fault or disable during calculation cancels publication. */
    if (m->plan_state == PLAN_CALCULATING && m->busy && m->armed)
        m->plan_state = PLAN_READY;
}

void Servo_PlanPrepare(ServoMove *m)
{
    if (m->plan_state != PLAN_REQUESTED)
        return;
    Servo_PlanCalculate(m);
    Servo_PlanPublish(m);
}

/* Revalidate on fresh PDO feedback before swapping the two slots. */
static int Servo_PlanActivate(ServoAxis *a, ServoMove *m,
                              int64_t error, uint32_t now_ms)
{
    const uint8_t next = m->active_plan ^ 1U;
    const ServoPlanBuffer *slot = &m->plans[next];
    m->limit_flags = slot->limit_flags;
    m->peak_step_counts = slot->peak_step_counts;
    if (slot->limit_flags || !slot->timeout_ms ||
        a->target != slot->start || error > POSITION_TOLERANCE ||
        error < -POSITION_TOLERANCE)
    {
        m->busy = 0;
        m->error = slot->limit_flags || !slot->timeout_ms ? 5U : 1U;
        m->plan_state = PLAN_ERROR;
        return 0;
    }
    m->active_plan = next;
    m->start_pos = slot->start;
    m->goal = slot->goal;
    m->timeout_ms = slot->timeout_ms;
    m->start_ms = now_ms;
    m->plan_state = PLAN_RUNNING;
    return 1;
}

static void next_target(ServoAxis *a, ServoMove *m)
{
    Profile4State y;
    int32_t offset;
    float accel;
    if (m->tick < m->plans[m->active_plan].profile.total_ticks)
        ++m->tick;
    m->segment = Profile4_Sample(&m->plans[m->active_plan].profile, m->tick, &y);
    m->plan_rpm = (float)(y.velocity * (60.0 / SERVO_CPR));
    /* Same trajectory sample as position and velocity. Convert once per PDO. */
    accel = (float)y.acceleration * (float)(60000.0 / SERVO_CPR);
    m->plan_accel_mrpm_s = (int32_t)(accel + (accel < 0.0f ? -0.5f : 0.5f));
    /* MOVE_SINGLE_LIMIT bounds the signed relative displacement. */
    offset = (int32_t)(y.position + (y.position < 0.0 ? -0.5 : 0.5));
    a->target = m->segment ? m->start_pos + offset : m->goal;
}

int32_t Servo_CspAccelerationMrpmS(const ServoAxis *a, const ServoMove *m)
{
    if (a->step != SERVO_HOLD || a->control != 0x000FU ||
        !m->busy || !m->segment || m->error || m->plan_state != PLAN_RUNNING)
        return 0;
    return m->plan_accel_mrpm_s;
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

    if (a->step != SERVO_HOLD || a->control != 0x000FU)
    {
        m->plan_state = PLAN_IDLE;
        m->segment = 0;
        m->plan_rpm = 0.0f;
        m->plan_accel_mrpm_s = 0;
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

    if (m->busy)
        cmd = 0; /* Never disturb feedforward on a duplicate request. */

    /* Process new position command */

    if (cmd)
    {
        ServoPlanBuffer *slot = &m->plans[m->active_plan ^ 1U];
        m->plan_state = PLAN_ERROR; /* overwritten on acceptance */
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

        /* Snapshot all request fields. Keep holding the previous target. */
        slot->start = a->target;
        slot->goal = (int32_t)goal;
        slot->max_velocity = m->max_velocity;
        slot->acceleration = m->acceleration;
        slot->jerk = m->jerk;
        slot->snap = m->snap;
        m->tick = 0;
        m->segment = 0;
        m->plan_rpm = 0.0f;
        m->plan_accel_mrpm_s = 0;
        m->busy = 1;
        m->inside = 0;
        m->error = 0;
        m->start_ms = now_ms; /* deadline while awaiting preparation */
        m->plan_state = PLAN_REQUESTED;
        return;
    }

    if (!m->busy)
        return;
    /* Check following error and timeout */

    if (error > MOVE_MAX_ERROR ||
        error < -MOVE_MAX_ERROR ||
        (uint32_t)(now_ms - m->start_ms)
        >= (m->plan_state == PLAN_RUNNING ? m->timeout_ms : MOVE_PREP_TIMEOUT_MS))
    {
        m->plan_state = PLAN_ERROR;
        m->error = (error > MOVE_MAX_ERROR ||
                    error < -MOVE_MAX_ERROR)
                    ? 3 : 4;

        m->segment = 0;
        m->plan_rpm = 0.0f;
        m->plan_accel_mrpm_s = 0;
        m->busy = 0;
        m->armed = 0;

        a->control = 0;
        a->step = SERVO_OFF;

        return;
    }

    if (m->plan_state == PLAN_READY &&
        !Servo_PlanActivate(a, m, error, now_ms))
        return;
    if (m->plan_state != PLAN_RUNNING)
        return;

    /* Position interpolation */

    next_target(a, m);

    /* Calculate final position error */

    error = (int64_t)m->goal - actual;

    /* Check positioning complete */

    if (m->tick < m->plans[m->active_plan].profile.total_ticks || a->target != m->goal ||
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
        m->plan_state = PLAN_DONE;
    }
}

/* Both axes retain their hold targets until preflight and fresh feedback pass. */
static void pair_finish(ServoPair *g, uint8_t err, int disable)
{
    unsigned i;
    if(g->queue) g->queue->available=0;
    g->state=err?PLAN_ERROR:PLAN_DONE;
    for(i=0;i<2;i++) {
        ServoMove *m=g->move[i];
        m->plan_state=g->state;
        m->request=m->busy=m->segment=0;
        m->plan_rpm=0;
        m->plan_accel_mrpm_s=0;
        m->done=!err;
        m->error=err;
        if(disable) {
            m->armed=0;
            stop_axis(g->axis[i],SERVO_OK);
        }
    }
}

void Pair_Abort(ServoPair *g, uint8_t error)
{
    pair_finish(g,error,1);
}

int Pair_Start(ServoPair *g,uint32_t now)
{
    unsigned i;
    int32_t length=0;
    ServoMove *x=g->move[0];
    ServoPlanBuffer *p=&g->path;
    if(g->state>=PLAN_REQUESTED && g->state<=PLAN_RUNNING) return 0;
    for(i=0;i<2;i++) {
        ServoAxis *a=g->axis[i];
        ServoMove *m=g->move[i];
        int32_t d=m->value;
        int64_t goal=(int64_t)a->target+d;
        if(a->step!=SERVO_HOLD || a->control!=15 || !m->armed || m->busy || m->request)
            return 0;
        if(d>MOVE_SINGLE_LIMIT || d< -MOVE_SINGLE_LIMIT ||
           goal>INT32_MAX || goal<INT32_MIN ||
           goal-m->origin>MOVE_ORIGIN_WINDOW || goal-m->origin< -MOVE_ORIGIN_WINDOW) {
            pair_finish(g,2,0); return 0;
        }
        g->delta[i]=d;
        if(d<0) d=-d;
        if(d>length) length=d;
    }
    if(!length) {pair_finish(g,2,0);return 0;}
    p->start=0; p->goal=length;
    p->max_velocity=x->max_velocity; p->acceleration=x->acceleration;
    p->jerk=x->jerk; p->snap=x->snap;
    p->limit_flags=p->timeout_ms=0; p->peak_step_counts=0;
    for(i=0;i<2;i++) {
        ServoMove *m=g->move[i];
        m->start_pos=g->axis[i]->target;
        m->goal=m->start_pos+(g->direction?0:g->delta[i]);
        m->busy=1; m->done=m->inside=m->error=0;
        m->tick=m->limit_flags=m->segment=0;
        m->plan_rpm=0; m->plan_accel_mrpm_s=0;
        m->start_ms=now; m->plan_state=PLAN_REQUESTED;
    }
    g->tick=g->inside=0; g->started=now;
    g->state=PLAN_REQUESTED;
    return 1;
}
void Pair_Calculate(ServoPair *g)
{
    /* Foreground claims this phase before yielding cyclic ownership to TIM3.
     * No write to state here: the ISR can cancel at any instruction. */
    if(g->state!=PLAN_CALCULATING) return;
    build_profile(&g->path,g);
    if(g->state==PLAN_CALCULATING && g->path.timeout_ms) {
        unsigned i;
        g->circular=g->direction;
        for(i=0;i<2;i++) {
            g->ratio[i]=g->circular?1.0:(double)g->delta[i]/g->path.goal;
            g->base[i]=g->move[i]->start_pos;
            g->end[i]=g->move[i]->goal;
        }
    }
}
void Pair_Publish(ServoPair *g)
{
    PairQueue *q=g->queue;
    if(g->state!=PLAN_CALCULATING) return;
    /* Only main publishes new plans, after any old FillOne has returned.
     * Reset the write cursor before exposing READY. Old slots are unreachable. */
    if(q) {
        q->produced=q->available=q->low_frames=0;
        q->minimum=PAIR_REFILL;
    }
    g->state=PLAN_READY;
}

static void pair_sample(const ServoPair *g,uint32_t tick,volatile PairPoint *out)
{
    Profile4State sample,xy[2];
    unsigned i,seg=Profile4_Sample(&g->path.profile,tick,&sample);
    if(g->circular) Circle_Project(&g->circle,&sample,0,xy,0);
    for(i=0;i<2;i++) {
        const Profile4State *point=g->circular?&xy[i]:&sample;
        double ratio=g->ratio[i];
        double offset=point->position*ratio;
        double accel=point->acceleration*ratio*(60000.0/SERVO_CPR);
        out->rpm[i]=(float)(point->velocity*ratio*(60.0/SERVO_CPR));
        out->accel[i]=(int32_t)(accel+(accel<0?-0.5:0.5));
        out->target[i]=seg?g->base[i]+(int32_t)(offset+(offset<0?-0.5:0.5)):g->end[i];
    }
    out->segment=seg;
    out->tick=tick;
}

int Pair_FillOne(ServoPair *g)
{
    PairQueue *q=g->queue;
    uint32_t wr;
    if(!q || (g->state!=PLAN_READY && g->state!=PLAN_RUNNING)) return 0;
    wr=q->produced;
    if(!g->path.timeout_ms || g->path.limit_flags ||
       wr>=g->path.profile.total_ticks || wr-g->tick>=PAIR_REFILL) return 0;
    /* No slot reservation or interrupt masking across floating point work.
     * ISR cannot replace profile/circle or cached projection parameters. */
    pair_sample(g,wr+1U,&q->slot[wr%PAIR_CAPACITY]);
    if(g->state!=PLAN_READY && g->state!=PLAN_RUNNING) return 0;
    q->produced=wr+1U;
    return 1;
}

void Pair_Step(ServoPair *g,int32_t x,int32_t y,uint32_t now)
{
    unsigned i;
    int settled=1;
    PairQueue *q=g->queue;
    PairPoint direct;
    const volatile PairPoint *point;
    ServoPlanBuffer *p=&g->path;
    if(g->state<PLAN_REQUESTED || g->state>PLAN_RUNNING) return;
    for(i=0;i<2;i++) {
        ServoAxis *a=g->axis[i];
        ServoMove *m=g->move[i];
        int64_t e=(int64_t)a->target-(i?y:x);
        if(a->step!=SERVO_HOLD || a->control!=15 || !m->armed || m->request) {
            Pair_Abort(g,6);return;
        }
        if(e>MOVE_MAX_ERROR || e< -MOVE_MAX_ERROR) {Pair_Abort(g,3);return;}
        if(e>POSITION_TOLERANCE || e< -POSITION_TOLERANCE) settled=0;
        if(g->state!=PLAN_RUNNING && a->target!=m->start_pos) {Pair_Abort(g,6);return;}
    }
    if((uint32_t)(now-g->started)>=(g->state==PLAN_RUNNING?p->timeout_ms:MOVE_PREP_TIMEOUT_MS)) {
        Pair_Abort(g,4);return;
    }
    if(g->state==PLAN_READY) {
        if(p->limit_flags || !p->timeout_ms) {
            g->move[0]->limit_flags=g->move[1]->limit_flags=p->limit_flags;
            pair_finish(g,5,0);return;
        }
        if(q) {
            q->available=q->produced;
            if(q->available<PAIR_PREFILL && q->available<p->profile.total_ticks) return;
        }
        if(!settled) {pair_finish(g,1,0);return;}
        g->started=now;
        g->state=PLAN_RUNNING;
    }
    if(g->state!=PLAN_RUNNING) return;
    if(g->tick==p->profile.total_ticks) {
        if(!settled) g->inside=0;
        else if(!g->inside) {g->inside=1;g->since=now;}
        else if((uint32_t)(now-g->since)>=SETTLE_MS) pair_finish(g,0,0);
        return;
    }
    if(q) {
        uint32_t wr=q->produced;
        uint32_t depth=wr-g->tick;
        point=&q->slot[g->tick%PAIR_CAPACITY];
        if(!depth || depth>PAIR_CAPACITY || point->tick!=g->tick+1U) {
            q->fault_tick=g->tick+1U;
            ++q->faults;
            q->minimum=0;
            Pair_Abort(g,MOVE_ERR_BUFFER);
            return;
        }
        q->available=depth-1U;
        /* Ignore normal drain once the endpoint has been generated. */
        if(wr<p->profile.total_ticks) {
            if(depth<q->minimum) q->minimum=depth;
            if(depth<PAIR_LOW) ++q->low_frames;
        }
    } else {
        pair_sample(g,g->tick+1U,&direct);
        point=&direct;
    }
    for(i=0;i<2;i++) {
        ServoMove *m=g->move[i];
        m->plan_state=PLAN_RUNNING; m->tick=point->tick; m->segment=point->segment;
        m->timeout_ms=p->timeout_ms; m->start_ms=g->started;
        m->plan_rpm=point->rpm[i];
        m->plan_accel_mrpm_s=point->accel[i];
        g->axis[i]->target=point->target[i];
    }
    g->tick=point->tick;
}
