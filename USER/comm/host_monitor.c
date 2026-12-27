#include "host_monitor.h"
#include "master_sdo.h"
#include "Bsp/usart/host_uart.h"
#include "servo_control.h"
#include <string.h>

static SpParser parser;
static SpStatus latest;
static uint16_t divisor, remaining, event_seq;
static uint32_t last_rx_ms;
volatile uint32_t host_frames_rx, host_frames_tx, host_tx_dropped;
volatile uint32_t host_parse_errors;

static int send_message(const SpMessage *message)
{
    uint8_t frame[SP_MAX_FRAME];
    size_t length = sp_encode(message, frame, sizeof(frame));
    if (length && HostUart_Send(frame, (unsigned)length)) {
        ++host_frames_tx;
        return 1;
    }
    ++host_tx_dropped;
    return 0;
}

volatile HostDiagnostics host_diag;
static uint16_t owner;
static uint32_t beat_ms;
static uint8_t action, awaiting_beat;
static SpMessage previous;
static int blocked;
static SpPlan plan;
static uint16_t plan_seq;

uint16_t HostMonitor_GetPlan(SpPlan *out)
{
    *out = plan;
    return plan_seq;
}

static int expired(uint32_t now)
{
    return owner && (uint32_t)(now-beat_ms) >= 750U;
}

uint8_t HostMonitor_Take(uint32_t now, int enabled, int busy)
{
    uint8_t cmd = action;
    action = 0;
    blocked = busy;
    host_diag.reason = DISABLE_NONE;
    if (expired(now) || (owner && (busy || !(latest.flags & SP_VALID)))) {
        host_diag.reason = expired(now) ? DISABLE_HEARTBEAT_TIMEOUT :
                           busy ? DISABLE_REMOTE_CONFLICT : DISABLE_PDO_INVALID;
        owner = awaiting_beat = 0;
        return SP_DISABLE;
    }
    if (owner && awaiting_beat) {
        if (enabled || latest.control || latest.step || latest.mode != SP_CSP ||
            (latest.status & 8U) || !divisor) {
            host_diag.reason = DISABLE_REMOTE_CONFLICT;
            owner = awaiting_beat = 0;
            return SP_DISABLE;
        }
        return 0;
    }
    if (!enabled && cmd != SP_ENABLE) owner = 0;
    if (cmd == SP_PLAN) {
        if (enabled && owner && !busy && !awaiting_beat) return SP_PLAN;
        host_diag.reason = DISABLE_REMOTE_CONFLICT;
        return SP_DISABLE;
    }
    if (cmd == SP_DISABLE) host_diag.reason = DISABLE_HOST_COMMAND;
    if (cmd != SP_DISABLE && (enabled || busy)) return 0;
    return cmd;
}

static uint8_t check_action(uint8_t cmd, uint16_t seq)
{
    uint16_t state = latest.status & 0x6fU;
    if (cmd == SP_DISABLE) {
        owner = awaiting_beat = 0;
        action = cmd;
        return 0;
    }
    if (cmd == SP_HEARTBEAT) {
        if (owner != seq || expired(last_rx_ms)) return SP_BAD_STATE;
        if (owner) {
            uint32_t gap = last_rx_ms - beat_ms;
            if (host_diag.beats && gap > host_diag.max_gap_ms)
                host_diag.max_gap_ms = gap;
            host_diag.last_beat_ms = last_rx_ms;
            ++host_diag.beats;
        }
        beat_ms = last_rx_ms;
        if (awaiting_beat) {
            awaiting_beat = 0;
            action = SP_ENABLE;
        }
        return 0;
    }
    if (!divisor || !(latest.flags & SP_VALID) || !latest.expected_wkc ||
        latest.wkc != latest.expected_wkc || (uint32_t)(last_rx_ms-latest.time_ms)>5U * (SERVO_PERIOD_US / 1000U))
        return SP_LINK_LOST;
    if (Sdo_Busy() || blocked || action || owner || latest.control || latest.step ||
        (latest.flags & (SP_MOVING | SP_ENABLED))) return SP_BUSY;
    if (cmd == SP_ENABLE) {
        if (latest.status & 8U) return SP_FAULT;
        if (latest.mode != SP_CSP || (state != 0x21U &&
            (latest.status & 0x4fU) != 0x40U)) return SP_BAD_STATE;
        /* An enable frame alone cannot start alignment. Require the peer
           to acknowledge this lease with its first matching heartbeat. */
        plan_seq = 0;
        owner = seq;
        host_diag.lease_id = seq;
        host_diag.beats = host_diag.max_gap_ms = host_diag.last_beat_ms = 0;
        awaiting_beat = 1;
        beat_ms = last_rx_ms;
        return 0;
    } else if ((latest.status & 0x4fU) != 8U) return SP_BAD_STATE;
    action = cmd;
    return 0;
}

/* Bind a move to the active enable handshake and its held target.
 * The existing planner still checks travel, duration and following error. */
static uint8_t accept_plan(const SpMessage *request)
{
    const SpPlan *p = &request->data.plan;
    static const float max_limits[4] = MOVE_MAX_LIMITS;
    uint16_t delta = (uint16_t)(request->seq - (plan_seq ? plan_seq : owner));
    int64_t distance;
    unsigned i;
    if (!owner || p->owner != owner || awaiting_beat || expired(last_rx_ms))
        return SP_BAD_STATE;
    if (plan_seq && request->seq == plan_seq) {
        if (p->kind != plan.kind || p->start != plan.start || p->value != plan.value ||
            memcmp(p->limits,plan.limits,sizeof(plan.limits))) return SP_SEQ_CONFLICT;
        return 0;
    }
    if (!delta || delta >= 0x8000U) return SP_SEQ_CONFLICT;
    if (!divisor || !(latest.flags & SP_VALID) || !latest.expected_wkc ||
        latest.wkc != latest.expected_wkc || (uint32_t)(last_rx_ms-latest.time_ms)>5U * (SERVO_PERIOD_US / 1000U))
        return SP_LINK_LOST;
    if (Sdo_Busy() || blocked || action || (latest.flags & SP_MOVING)) return SP_BUSY;
    if (latest.mode != SP_CSP || latest.step != SERVO_HOLD || latest.axis_error ||
        !(latest.flags & SP_ARMED) || !(latest.flags & SP_ENABLED) ||
        (latest.status & 0x6fU) != 0x27U || latest.control != 15U ||
        latest.target != p->start || latest.error_counts < -4 || latest.error_counts > 4)
        return SP_BAD_STATE;
    if (p->kind != 1 && p->kind != 2) return SP_RANGE;
    distance = p->kind == 1 ? p->value : (int64_t)p->value - p->start;
    if (!distance || distance > MOVE_SINGLE_LIMIT || distance < -MOVE_SINGLE_LIMIT ||
        p->start+distance > INT32_MAX || p->start+distance < INT32_MIN) return SP_RANGE;
    for (i=0;i<4;i++)
        if (p->limits[i] <= 0 || p->limits[i] > (int32_t)(max_limits[i] * 1000.0f)) return SP_RANGE;
    plan = *p;
    plan_seq = request->seq;
    action = SP_PLAN;
    return 0;
}

/* Serial SDO: one outstanding operation. Never grant arbitrary register
 * writes from the PC. Enabled tuning requires the current control lease. */
static SpMessage current_sdo, saved_sdo, saved_reply;
static int same_sdo(const SpMessage *a, const SpMessage *b)
{
    return a->command==b->command && a->data.sdo.index==b->data.sdo.index &&
        a->data.sdo.sub==b->data.sdo.sub && a->data.sdo.size==b->data.sdo.size &&
        a->data.sdo.bits==b->data.sdo.bits && a->data.sdo.owner==b->data.sdo.owner;
}

int HostMonitor_SdoWriteAllowed(void)
{
    if (action || blocked || awaiting_beat || !(latest.flags&SP_VALID) ||
        (latest.flags & SP_MOVING) || latest.axis_error || latest.actual_mrpm ||
        latest.error_counts < -4 || latest.error_counts > 4) return 0;
    if (current_sdo.data.sdo.owner)
        return current_sdo.data.sdo.owner==owner && !expired(latest.time_ms) &&
            latest.step==SERVO_HOLD && latest.control==15 &&
            latest.mode==SP_CSP && (latest.status&0x6fU)==0x27U &&
            (latest.flags&SP_ARMED) && (latest.flags&SP_ENABLED) &&
            !latest.target_mrpm && current_sdo.data.sdo.index!=0x2005;
    return !owner && !latest.step && !latest.control &&
           !(latest.flags&SP_ENABLED) && !(latest.status&0x0cU);
}

static uint8_t queue_sdo(const SpMessage *m)
{
    SdoRequest r;
    if (saved_reply.seq==m->seq) {
        if (!same_sdo(m,&saved_sdo)) return SP_SEQ_CONFLICT;
        send_message(&saved_reply);
        return 0;
    }
    if (Sdo_Busy() && sdo_job.req.source==SDO_SERIAL && current_sdo.seq==m->seq)
        return same_sdo(m,&current_sdo)?0:SP_SEQ_CONFLICT;
    if (Sdo_Busy() || action || blocked || awaiting_beat || (latest.flags & SP_MOVING))
        return SP_BUSY;
    if (!(latest.flags&SP_VALID) || (uint32_t)(last_rx_ms-latest.time_ms)>5U*(SERVO_PERIOD_US/1000U))
        return SP_LINK_LOST;
    r.source=SDO_SERIAL;
    r.write=m->command==SP_SDO_WRITE;
    r.index=m->data.sdo.index; r.sub=m->data.sdo.sub;
    r.bits=m->data.sdo.bits; r.size=m->data.sdo.size;
    if (!r.index || !r.size || r.size>4) return SP_BAD_PARAM;
    if (r.write) {
        if (!r.sub || !((((r.index==0x2000 && r.sub==1) || (r.index==0x2002 && r.sub<=2)) && r.size==4) ||
            (r.index==0x2001 && r.sub<=3 && r.size==4) ||
            (r.index==0x2005 && r.sub<=4 && r.size==2))) return SP_BAD_PARAM;
    }
    current_sdo=*m;
    if (r.write && !HostMonitor_SdoWriteAllowed()) return SP_BAD_STATE;
    if (!Sdo_Start(&r,last_rx_ms)) return SP_BUSY;
    return 0;
}

void HostMonitor_SdoFinish(void)
{
    saved_sdo=current_sdo;
    saved_reply=current_sdo;
    saved_reply.type=SP_ACK;
    saved_reply.data.sdo.result=sdo_job.result;
    saved_reply.data.sdo.bits=sdo_job.bits;
    saved_reply.data.sdo.abort_code=sdo_job.abort_code;
    send_message(&saved_reply);
}

static void receive(void *context, const SpMessage *request)
{
    SpMessage answer = {0};
    (void)context;
    if (request->type != SP_REQUEST) return;
    ++host_frames_rx;
    answer.type = SP_ACK;
    answer.axis = request->axis;
    answer.seq = request->seq;
    answer.command = request->command;
    if (request->command != SP_INFO && request->axis != 1U) {
        answer.type = SP_NACK;
        answer.data.error = SP_BAD_AXIS;
    } else {
        switch (request->command) {
        case SP_SDO_READ: case SP_SDO_WRITE:
            answer.data.error=queue_sdo(request);
            if (!answer.data.error) return; /* completion replies asynchronously */
            answer.type=SP_NACK;
            break;
        case SP_INFO:
            answer.data.info.period_us = SERVO_PERIOD_US;
            answer.data.info.counts_per_rev = (uint32_t)SERVO_CPR;
            answer.data.info.axes = 1U;
            break;
        case SP_STATUS:
            answer.data.status = latest;
            break;
        case SP_SCOPE:
            answer.data.divisor = request->data.divisor;
            if (send_message(&answer)) remaining = divisor = request->data.divisor;
            return;
        case SP_PLAN_QUERY:
            break;
        case SP_PLAN:
            answer.data.error = accept_plan(request);
            if (answer.data.error) answer.type = SP_NACK;
            break;
        case SP_ENABLE: case SP_DISABLE: case SP_RESET_FAULT:
        case SP_READ_FAULT: case SP_HEARTBEAT:
            if (request->command != SP_HEARTBEAT && request->command != SP_DISABLE &&
                previous.seq == request->seq) {
                if (previous.command == request->command) answer = previous;
                else {
                    answer.type = SP_NACK;
                    answer.data.error = SP_SEQ_CONFLICT;
                }
            } else {
                answer.data.error = check_action(request->command, request->seq);
                if (answer.data.error) answer.type = SP_NACK;
                if (request->command != SP_HEARTBEAT) previous = answer;
            }
            break;
        default:
            answer.type = SP_NACK;
            answer.data.error = SP_UNSUPPORTED;
            break;
        }
    }
    send_message(&answer);
}

void HostMonitor_Init(void)
{
    owner = action = awaiting_beat = blocked = 0;
    memset(&previous, 0, sizeof(previous));
    saved_reply.seq = 0;
    sp_init(&parser);
    memset(&latest, 0, sizeof(latest));
    divisor = remaining = event_seq = 0;
    HostUart_Init();
}

/* Fixed work budget. The caller checks the PDO flag before each poll. */
void HostMonitor_Poll(uint32_t now_ms)
{
    uint8_t bytes[32];
    int n;
    HostUart_Poll();
    n = HostUart_Read(bytes, sizeof(bytes));
    if (n < 0 || (parser.used && (uint32_t)(now_ms-last_rx_ms) >= 100U)) {
        parser.used = 0;
        ++host_parse_errors;
    }
    if (n > 0) {
        uint32_t before = parser.bad_header + parser.bad_payload + parser.bad_crc;
        last_rx_ms = now_ms;
        sp_feed(&parser, bytes, (size_t)n, receive, NULL);
        host_parse_errors += parser.bad_header + parser.bad_payload + parser.bad_crc - before;
    }
}

void HostMonitor_Publish(const SpStatus *sample)
{
    SpMessage event;
    latest = *sample;
    latest.flags |= SP_CONTROL_AVAILABLE;
    if (owner) latest.flags |= SP_REMOTE;
    if (!divisor || --remaining) return;
    remaining = divisor;
    event.type = SP_EVENT;
    event.command = SP_SCOPE;
    event.axis = 1;
    event.seq = ++event_seq;
    event.data.status = latest;
    send_message(&event);
}
