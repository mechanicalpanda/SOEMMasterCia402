#include "host_monitor.h"
#include "master_sdo.h"
#include "rt_stats.h"
#include "Bsp/usart/host_uart.h"
#include "servo_control.h"
#include <string.h>
#if defined(__CC_ARM) || defined(__arm__) || defined(__thumb__)
#include "stm32f4xx.h"
#define SCOPE_FENCE() __DMB()
#else
#include <stdatomic.h>
#define SCOPE_FENCE() atomic_thread_fence(memory_order_seq_cst)
#endif

static SpParser parser;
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

volatile HostDiagnostics host_diag[SERVO_AXIS_COUNT];
typedef struct {
    SpStatus latest;
    uint16_t divisor, remaining, event_seq, owner, plan_seq;
    uint32_t beat_ms;
    uint8_t action, awaiting_beat, paired;
    SpMessage previous, saved_sdo, saved_reply;
    int blocked;
    SpPlan plan;
} HostAxis;
static HostAxis ports[SERVO_AXIS_COUNT];
static SpMessage current_sdo;

/* Single producer TIM3, single consumer main. Keep a slot immutable until
 * tail is released. No IRQ masking, retries or UART work in the producer. */
typedef struct {
    SpStatus data[SERVO_AXIS_COUNT];
    uint32_t generation[SERVO_AXIS_COUNT];
    uint16_t seq[SERVO_AXIS_COUNT];
    unsigned mask;
} ScopeSample;
static ScopeSample samples[HOST_SCOPE_DEPTH];
static unsigned due;
static uint32_t generation[SERVO_AXIS_COUNT];
volatile HostScopeDiagnostics host_scope_diag;

unsigned HostMonitor_Queued(void)
{
    return host_scope_diag.head - host_scope_diag.tail;
}

uint16_t HostMonitor_GetPlan(unsigned slot, SpPlan *out)
{
    *out = ports[slot].plan;
    return ports[slot].plan_seq;
}

static int expired(unsigned slot, uint32_t now)
{
    return ports[slot].owner && (uint32_t)(now-ports[slot].beat_ms) >= 750U;
}

uint8_t HostMonitor_Take(unsigned slot, uint32_t now, int enabled, int busy)
{
    uint8_t cmd = ports[slot].action;
    ports[slot].action = 0;
    ports[slot].blocked = busy;
    host_diag[slot].reason = DISABLE_NONE;
    if (expired(slot, now) || (ports[slot].owner && (busy || !(ports[slot].latest.flags & SP_VALID)))) {
        host_diag[slot].reason = expired(slot, now) ? DISABLE_HEARTBEAT_TIMEOUT :
                           busy ? DISABLE_REMOTE_CONFLICT : DISABLE_PDO_INVALID;
        ports[slot].owner = ports[slot].awaiting_beat = 0;
        return SP_DISABLE;
    }
    if (ports[slot].owner && ports[slot].awaiting_beat) {
        if (enabled || ports[slot].latest.control || ports[slot].latest.step || ports[slot].latest.mode != SP_CSP ||
            (ports[slot].latest.status & 8U) || !ports[slot].divisor) {
            host_diag[slot].reason = DISABLE_REMOTE_CONFLICT;
            ports[slot].owner = ports[slot].awaiting_beat = 0;
            return SP_DISABLE;
        }
        return 0;
    }
    if (!enabled && cmd != SP_ENABLE) ports[slot].owner = 0;
    if (cmd == SP_PLAN || cmd == SP_SYNC_PLAN) {
        if (enabled && ports[slot].owner && !busy && !ports[slot].awaiting_beat) return cmd;
        host_diag[slot].reason = DISABLE_REMOTE_CONFLICT;
        return SP_DISABLE;
    }
    if (cmd == SP_DISABLE) host_diag[slot].reason = DISABLE_HOST_COMMAND;
    if (cmd != SP_DISABLE && (enabled || busy)) return 0;
    return cmd;
}

static uint8_t check_action(unsigned slot, uint8_t cmd, uint16_t seq)
{
    uint16_t state = ports[slot].latest.status & 0x6fU;
    if (cmd == SP_DISABLE) {
        ports[slot].owner = ports[slot].awaiting_beat = 0;
        ports[slot].action = cmd;
        return 0;
    }
    if (cmd == SP_HEARTBEAT) {
        if (!ports[slot].owner) return SP_BAD_STATE;
        if (ports[slot].owner != seq || expired(slot, last_rx_ms)) return SP_BAD_STATE;
        if (ports[slot].owner) {
            uint32_t gap = last_rx_ms - ports[slot].beat_ms;
            if (host_diag[slot].beats && gap > host_diag[slot].max_gap_ms)
                host_diag[slot].max_gap_ms = gap;
            host_diag[slot].last_beat_ms = last_rx_ms;
            ++host_diag[slot].beats;
        }
        ports[slot].beat_ms = last_rx_ms;
        if (ports[slot].awaiting_beat) {
            ports[slot].awaiting_beat = 0;
            ports[slot].action = SP_ENABLE;
        }
        return 0;
    }
    if (!ports[slot].divisor || !(ports[slot].latest.flags & SP_VALID) || !ports[slot].latest.expected_wkc ||
        ports[slot].latest.wkc != ports[slot].latest.expected_wkc || (uint32_t)(last_rx_ms-ports[slot].latest.time_ms)>5U * (SERVO_PERIOD_US / 1000U))
        return SP_LINK_LOST;
    if (Sdo_Busy() || ports[slot].blocked || ports[slot].action || ports[slot].owner || ports[slot].latest.control || ports[slot].latest.step ||
        (ports[slot].latest.flags & (SP_MOVING | SP_ENABLED))) return SP_BUSY;
    if (cmd == SP_ENABLE) {
        if (ports[slot].latest.status & 8U) return SP_FAULT;
        if (ports[slot].latest.mode != SP_CSP || (state != 0x21U &&
            (ports[slot].latest.status & 0x4fU) != 0x40U)) return SP_BAD_STATE;
        /* An enable frame alone cannot start alignment. Require the peer
           to acknowledge this lease with its first matching heartbeat. */
        ports[slot].plan_seq = 0;
        ports[slot].owner = seq;
        host_diag[slot].lease_id = seq;
        host_diag[slot].beats = host_diag[slot].max_gap_ms = host_diag[slot].last_beat_ms = 0;
        ports[slot].awaiting_beat = 1;
        ports[slot].beat_ms = last_rx_ms;
        return 0;
    } else if ((ports[slot].latest.status & 0x4fU) != 8U) return SP_BAD_STATE;
    ports[slot].action = cmd;
    return 0;
}

/* Bind a move to the active enable handshake and its held target.
 * The existing planner still checks travel, duration and following error. */
static uint8_t validate_plan(unsigned slot, const SpMessage *request, int paired)
{
    const SpPlan *p = &request->data.plan;
    static const float max_limits[4] = MOVE_MAX_LIMITS;
    uint16_t delta = (uint16_t)(request->seq - (ports[slot].plan_seq ? ports[slot].plan_seq : ports[slot].owner));
    int64_t distance;
    unsigned i;
    if (!ports[slot].owner || p->owner != ports[slot].owner || ports[slot].awaiting_beat || expired(slot, last_rx_ms))
        return SP_BAD_STATE;
    if (ports[slot].plan_seq && request->seq == ports[slot].plan_seq) {
        if (paired != ports[slot].paired || p->kind != ports[slot].plan.kind || p->start != ports[slot].plan.start || p->value != ports[slot].plan.value ||
            memcmp(p->limits,ports[slot].plan.limits,sizeof(ports[slot].plan.limits))) return SP_SEQ_CONFLICT;
        return 0;
    }
    if (!delta || delta >= 0x8000U) return SP_SEQ_CONFLICT;
    if (!ports[slot].divisor || !(ports[slot].latest.flags & SP_VALID) || !ports[slot].latest.expected_wkc ||
        ports[slot].latest.wkc != ports[slot].latest.expected_wkc || (uint32_t)(last_rx_ms-ports[slot].latest.time_ms)>5U * (SERVO_PERIOD_US / 1000U))
        return SP_LINK_LOST;
    if (Sdo_Busy() || ports[slot].blocked || ports[slot].action || (ports[slot].latest.flags & SP_MOVING)) return SP_BUSY;
    if (ports[slot].latest.mode != SP_CSP || ports[slot].latest.step != SERVO_HOLD || ports[slot].latest.axis_error ||
        !(ports[slot].latest.flags & SP_ARMED) || !(ports[slot].latest.flags & SP_ENABLED) ||
        (ports[slot].latest.status & 0x6fU) != 0x27U || ports[slot].latest.control != 15U ||
        ports[slot].latest.target != p->start || ports[slot].latest.error_counts < -4 || ports[slot].latest.error_counts > 4)
        return SP_BAD_STATE;
    if (paired ? p->kind!=paired : (p->kind != 1 && p->kind != 2)) return SP_RANGE;
    distance = (paired || p->kind == 1) ? p->value : (int64_t)p->value - p->start;
    if ((!paired && !distance) || distance > MOVE_SINGLE_LIMIT || distance < -MOVE_SINGLE_LIMIT ||
        p->start+distance > INT32_MAX || p->start+distance < INT32_MIN) return SP_RANGE;
    for (i=0;i<4;i++)
        if (p->limits[i] <= 0 || p->limits[i] > (int32_t)(max_limits[i] * 1000.0f)) return SP_RANGE;
    return 0;
}

static uint8_t accept_plan(unsigned slot, const SpMessage *request)
{
    uint8_t err=validate_plan(slot,request,0);
    if(err || ports[slot].plan_seq==request->seq) return err;
    ports[slot].paired=0;
    ports[slot].plan = request->data.plan;
    ports[slot].plan_seq = request->seq;
    ports[slot].action = SP_PLAN;
    return 0;
}

/* Validate both legs before publishing either. Poll and Take are serialized. */
static uint8_t accept_pair(const SpMessage *r)
{
    const SpSync *d=&r->data.sync;
    SpMessage m;
    SpPlan plan[2];
    unsigned i,duplicates=0;
    uint8_t err;
    if(r->axis!=1) return SP_BAD_AXIS;
    if(r->command==SP_CIRCLE && d->direction!=1 && d->direction!=2) return SP_RANGE;
    if(!d->seq_y || (!d->delta[0] && !d->delta[1])) return SP_RANGE;
    memset(&m,0,sizeof(m));
    for(i=0;i<2;i++) {
        m.seq=i?d->seq_y:r->seq;
        m.data.plan.kind=1+d->direction;
        m.data.plan.owner=d->owner[i];
        m.data.plan.start=d->start[i];
        m.data.plan.value=d->delta[i];
        memcpy(m.data.plan.limits,d->limits,sizeof(d->limits));
        err=validate_plan(i,&m,m.data.plan.kind);
        if(err) return err;
        if(ports[i].plan_seq==m.seq) duplicates++;
        plan[i]=m.data.plan;
    }
    if(duplicates) return duplicates==2?0:SP_SEQ_CONFLICT;
    for(i=0;i<2;i++) {
        ports[i].paired=plan[i].kind;
        ports[i].plan=plan[i];
        ports[i].plan_seq=i?d->seq_y:r->seq;
        ports[i].action=SP_SYNC_PLAN;
    }
    return 0;
}

/* Serial SDO: one outstanding operation. Never grant arbitrary register
 * writes from the PC. Enabled tuning requires the current control lease. */
static int same_sdo(const SpMessage *a, const SpMessage *b)
{
    return a->axis==b->axis && a->command==b->command && a->data.sdo.index==b->data.sdo.index &&
        a->data.sdo.sub==b->data.sdo.sub && a->data.sdo.size==b->data.sdo.size &&
        a->data.sdo.bits==b->data.sdo.bits && a->data.sdo.owner==b->data.sdo.owner;
}

int HostMonitor_SdoWriteAllowed(void)
{
    const unsigned slot=current_sdo.axis-1U;
    if (slot>=SERVO_AXIS_COUNT) return 0;
    if (ports[slot].action || ports[slot].blocked || ports[slot].awaiting_beat || !(ports[slot].latest.flags&SP_VALID) ||
        (ports[slot].latest.flags & SP_MOVING) || ports[slot].latest.axis_error || ports[slot].latest.actual_mrpm ||
        ports[slot].latest.error_counts < -4 || ports[slot].latest.error_counts > 4) return 0;
    if (current_sdo.data.sdo.owner)
        return current_sdo.data.sdo.owner==ports[slot].owner && !expired(slot, ports[slot].latest.time_ms) &&
            ports[slot].latest.step==SERVO_HOLD && ports[slot].latest.control==15 &&
            ports[slot].latest.mode==SP_CSP && (ports[slot].latest.status&0x6fU)==0x27U &&
            (ports[slot].latest.flags&SP_ARMED) && (ports[slot].latest.flags&SP_ENABLED) &&
            !ports[slot].latest.target_mrpm && current_sdo.data.sdo.index!=0x2005;
    return !ports[slot].owner && !ports[slot].latest.step && !ports[slot].latest.control &&
           !(ports[slot].latest.flags&SP_ENABLED) && !(ports[slot].latest.status&0x0cU);
}

static uint8_t queue_sdo(unsigned slot, const SpMessage *m)
{
    SdoRequest r;
    if (ports[slot].saved_reply.seq==m->seq) {
        if (!same_sdo(m,&ports[slot].saved_sdo)) return SP_SEQ_CONFLICT;
        send_message(&ports[slot].saved_reply);
        return 0;
    }
    if (Sdo_Busy() && sdo_job.req.source==SDO_SERIAL && current_sdo.axis==m->axis && current_sdo.seq==m->seq)
        return same_sdo(m,&current_sdo)?0:SP_SEQ_CONFLICT;
    if (Sdo_Busy() || ports[slot].action || ports[slot].blocked || ports[slot].awaiting_beat || (ports[slot].latest.flags & SP_MOVING))
        return SP_BUSY;
    if (!(ports[slot].latest.flags&SP_VALID) || (uint32_t)(last_rx_ms-ports[slot].latest.time_ms)>5U*(SERVO_PERIOD_US/1000U))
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
    sdo_job.slave=m->axis;
    return 0;
}

void HostMonitor_SdoFinish(void)
{
    const unsigned slot=current_sdo.axis-1U;
    if (slot>=SERVO_AXIS_COUNT) return;
    ports[slot].saved_sdo=current_sdo;
    ports[slot].saved_reply=current_sdo;
    ports[slot].saved_reply.type=SP_ACK;
    ports[slot].saved_reply.data.sdo.result=sdo_job.result;
    ports[slot].saved_reply.data.sdo.bits=sdo_job.bits;
    ports[slot].saved_reply.data.sdo.abort_code=sdo_job.abort_code;
    send_message(&ports[slot].saved_reply);
}

static void receive(void *context, const SpMessage *request)
{
    SpMessage answer = {0};
    const unsigned slot=request->axis ? request->axis-1U : 0U;
    (void)context;
    if (request->type != SP_REQUEST) return;
    ++host_frames_rx;
    answer.type = SP_ACK;
    answer.axis = request->axis;
    answer.seq = request->seq;
    answer.command = request->command;
    if (request->command != SP_INFO && (!request->axis || request->axis > SERVO_AXIS_COUNT)) {
        answer.type = SP_NACK;
        answer.data.error = SP_BAD_AXIS;
    } else {
        switch (request->command) {
        case SP_SDO_READ: case SP_SDO_WRITE:
            answer.data.error=queue_sdo(slot, request);
            if (!answer.data.error) return; /* completion replies asynchronously */
            answer.type=SP_NACK;
            break;
        case SP_RT_BEGIN: case SP_RT_2: case SP_RT_3: case SP_RT_4: RT_SEG_CASES: case SP_RT_CLEAR:
            if (slot || !Rt_Read(request->command,request->seq,answer.data.rt)) {
                answer.type=SP_NACK;
                answer.data.error=slot?SP_BAD_AXIS:SP_BAD_STATE;
            }
            break;
        case SP_INFO:
            answer.data.info.period_us = SERVO_PERIOD_US;
            answer.data.info.counts_per_rev = (uint32_t)SERVO_CPR;
            answer.data.info.axes = SERVO_AXIS_COUNT;
            break;
        case SP_STATUS:
            answer.data.status = ports[slot].latest;
            break;
        case SP_SCOPE:
            answer.data.divisor = request->data.divisor;
            if (send_message(&answer)) {
                /* Never deliver a queued event from a previous subscription
                 * after this ACK, even on an immediate stop/restart. */
                ++generation[slot];
                ports[slot].remaining = ports[slot].divisor = request->data.divisor;
            }
            return;
        case SP_CIRCLE:
        case SP_SYNC_PLAN:
            answer.data.error=accept_pair(request);
            if(answer.data.error) answer.type=SP_NACK;
            break;
        case SP_CIRCLE_QUERY:
        case SP_SYNC_QUERY:
        case SP_PLAN_QUERY:
            break;
        case SP_PLAN:
            answer.data.error = accept_plan(slot, request);
            if (answer.data.error) answer.type = SP_NACK;
            break;
        case SP_ENABLE: case SP_DISABLE: case SP_RESET_FAULT:
        case SP_READ_FAULT: case SP_HEARTBEAT:
            if (request->command != SP_HEARTBEAT && request->command != SP_DISABLE &&
                ports[slot].previous.seq == request->seq) {
                if (ports[slot].previous.command == request->command) answer = ports[slot].previous;
                else {
                    answer.type = SP_NACK;
                    answer.data.error = SP_SEQ_CONFLICT;
                }
            } else {
                answer.data.error = check_action(slot, request->command, request->seq);
                if (answer.data.error) answer.type = SP_NACK;
                if (request->command != SP_HEARTBEAT) ports[slot].previous = answer;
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
    due=0;
    memset(generation,0,sizeof(generation));
    memset((void *)&host_scope_diag,0,sizeof(host_scope_diag));
    memset(ports,0,sizeof(ports));
    memset((void*)host_diag,0,sizeof(host_diag));
    sp_init(&parser);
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

void HostMonitor_Publish(unsigned slot, const SpStatus *sample)
{
    ports[slot].latest = *sample;
    ports[slot].latest.flags |= SP_CONTROL_AVAILABLE;
    if (ports[slot].owner) ports[slot].latest.flags |= SP_REMOTE;
    if (!ports[slot].divisor || --ports[slot].remaining) return;
    ports[slot].remaining = ports[slot].divisor;
    ++ports[slot].event_seq; /* Preserve sequence gaps on overflow. */
    due |= 1U<<slot;
}

void HostMonitor_Commit(void)
{
    unsigned i, used, mask=due;
    uint32_t head;
    ScopeSample *packet;
    if (!mask) return;
    due=0;
    head=host_scope_diag.head;
    used=head-host_scope_diag.tail;
    if (used>=HOST_SCOPE_DEPTH) {
        ++host_scope_diag.overflows;
        for (i=0;i<SERVO_AXIS_COUNT;i++)
            if (mask & (1U<<i)) ++host_scope_diag.overflow_frames;
        return;
    }
    SCOPE_FENCE();
    packet=&samples[head%HOST_SCOPE_DEPTH];
    packet->mask=mask;
    for (i=0;i<SERVO_AXIS_COUNT;i++) {
        if (!(mask & (1U<<i))) continue;
        packet->seq[i]=ports[i].event_seq;
        packet->generation[i]=generation[i];
        packet->data[i]=ports[i].latest;
    }
    if (++used>host_scope_diag.peak) host_scope_diag.peak=used;
    SCOPE_FENCE();
    host_scope_diag.head=head+1U;
}

void HostMonitor_Drain(void)
{
    const uint32_t tail=host_scope_diag.tail;
    const ScopeSample *packet;
    unsigned i, mask, frames=0;
    SpMessage event;
    if (tail==host_scope_diag.head) return;
    SCOPE_FENCE();
    packet=&samples[tail%HOST_SCOPE_DEPTH];
    mask=packet->mask;
    for (i=0;i<SERVO_AXIS_COUNT;i++) {
        if (!(mask & (1U<<i))) continue;
        if (packet->generation[i]!=generation[i]) mask &= ~(1U<<i);
        else ++frames;
    }
    /* Leave room for four replies. Reclaim completed DMA transfers even
     * during the guard interval. TIM3 can preempt encoding at any time. */
    if (frames) {
        HostUart_Poll();
        if (HostUart_TxFree() < (frames+4U)*SP_MAX_FRAME) return;
    }
    event.type=SP_EVENT;
    event.command=SP_SCOPE;
    for (i=0;i<SERVO_AXIS_COUNT;i++) {
        if (!(packet->mask & (1U<<i))) continue;
        if (!(mask & (1U<<i))) { ++host_scope_diag.cancelled; continue; }
        event.axis=(uint8_t)(i+1U);
        event.seq=packet->seq[i];
        event.data.status=packet->data[i];
        if (send_message(&event)) ++host_scope_diag.submitted;
        else ++host_scope_diag.tx_drops;
    }
    SCOPE_FENCE();
    host_scope_diag.tail=tail+1U;
}
