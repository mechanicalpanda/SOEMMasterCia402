/* Host-only test: link host_monitor.c, master_sdo.c and servo_protocol.c, not host_uart.c. */
#include "host_monitor.h"
#include "master_sdo.h"
#include "rt_stats.h"
#include "servo_control.h"
#include "Bsp/usart/host_uart.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static uint8_t input[128];
static int pending, reject_tx;
static SpParser peer;
static SpMessage last;
static unsigned count, free_bytes=1024;
static void (*during_tx)(void);
static SpMessage previous_event;
unsigned HostUart_TxFree(void) { return free_bytes; }
static void capture(void *ctx, const SpMessage *m)
{
    (void)ctx;
    previous_event=last;
    last = *m;
    ++count;
}
void HostUart_Init(void) { sp_init(&peer); }
void HostUart_Poll(void) {}
int HostUart_Read(uint8_t *dst, unsigned capacity)
{
    int n = pending;
    if (n > (int)capacity) n = (int)capacity;
    if (n > 0) {
        memcpy(dst, input, n);
        memmove(input, input+n, pending-n);
    }
    pending -= n;
    return n;
}
int HostUart_Send(const uint8_t *src, unsigned length)
{
    if (reject_tx) return 0;
    if (during_tx) {
        void (*hook)(void)=during_tx;
        during_tx=NULL;
        hook();
    }
    assert(sp_feed(&peer,src,length,capture,NULL)==1);
    return 1;
}
static uint32_t test_time=8;
static void send(SpMessage *m)
{
    pending=(int)sp_encode(m,input,sizeof(input));
    assert(pending>0);
    while (pending) HostMonitor_Poll(test_time);
}
static void publish_now(unsigned axis,const SpStatus *s)
{
    HostMonitor_Publish(axis,s);
    HostMonitor_Commit();
    HostMonitor_Drain();
}
static void test_two_axes(void)
{
    SpMessage m={0};
    SpStatus s={0};
    ServoMove move[2]={{0}};
    ServoAxis axis[2]={{0}};
    unsigned i,tick;
    HostMonitor_Init();
    m.type=SP_REQUEST;
    for(i=0;i<2;i++) {
        s.time_ms=8; s.mode=SP_CSP; s.flags=SP_VALID;
        s.wkc=s.expected_wkc=6; s.status=0x1221; s.step=s.control=0;
        s.actual=s.target=0;
        publish_now(i,&s);
        m.axis=i+1; m.seq=100+i;
        m.command=SP_SCOPE; m.data.divisor=1; send(&m);
        assert(last.type==SP_ACK);
        m.command=SP_ENABLE; send(&m); assert(last.type==SP_ACK);
        m.command=SP_HEARTBEAT; send(&m); assert(last.type==SP_ACK);
        assert(HostMonitor_Take(i,8,0,0)==SP_ENABLE);
        s.flags=SP_VALID|SP_ARMED|SP_ENABLED;
        s.step=SERVO_HOLD; s.control=15; s.status=0x1237;
        publish_now(i,&s);
        assert(last.axis==i+1 && last.type==SP_EVENT);
        m.command=SP_PLAN; m.seq=110+i;
        m.data.plan.owner=100+i; m.data.plan.kind=1;
        m.data.plan.start=0; m.data.plan.value=i?-800:800;
        m.data.plan.limits[0]=750; m.data.plan.limits[1]=3000;
        m.data.plan.limits[2]=30000; m.data.plan.limits[3]=300000;
        send(&m); assert(last.type==SP_ACK);
    }
    for(i=0;i<2;i++) {
        SpPlan p;
        assert(HostMonitor_Take(i,8,1,0)==SP_PLAN);
        assert(HostMonitor_GetPlan(i,&p)==110+i && p.value==(i?-800:800));
        move[i].armed=1; move[i].max_velocity=.75f; move[i].acceleration=3;
        move[i].jerk=30; move[i].snap=300; move[i].value=p.value; move[i].request=p.kind;
        axis[i].step=SERVO_HOLD; axis[i].control=15;
    }
    for(tick=0;tick<10000 && (!move[0].done || !move[1].done);tick++) {
        for(i=0;i<2;i++) {
            Servo_MoveUpdate(&axis[i],&move[i],axis[i].target,tick*(SERVO_PERIOD_US/1000U));
            Servo_PlanPrepare(&move[i]);
            assert(!move[i].error);
        }
        assert(axis[0].target==-axis[1].target);
    }
    assert(move[0].done && move[1].done && axis[0].target==800);
    {
        SpMessage g={0};
        SpPlan p;
        g.type=SP_REQUEST;g.axis=1;g.command=SP_SYNC_PLAN;g.seq=120;
        g.data.sync.seq_y=121;
        g.data.sync.owner[0]=100;g.data.sync.owner[1]=102;
        g.data.sync.delta[0]=800;g.data.sync.delta[1]=-400;
        memcpy(g.data.sync.limits,m.data.plan.limits,sizeof(g.data.sync.limits));
        send(&g);assert(last.type==SP_NACK);
        assert(!HostMonitor_Take(0,8,1,0) && !HostMonitor_Take(1,8,1,0));
        g.data.sync.owner[1]=101;
        g.data.sync.start[1]=99;
        send(&g);assert(last.type==SP_NACK);
        assert(!HostMonitor_Take(0,8,1,0) && !HostMonitor_Take(1,8,1,0));
        g.data.sync.start[1]=0;
        send(&g);assert(last.type==SP_ACK);
        for(i=0;i<2;i++){
            assert(HostMonitor_Take(i,8,1,0)==SP_SYNC_PLAN);
            assert(HostMonitor_GetPlan(i,&p)==120+i && p.value==(i?-400:800));
        }
        send(&g);assert(last.type==SP_ACK);
        assert(!HostMonitor_Take(0,8,1,0) && !HostMonitor_Take(1,8,1,0));
        g.data.sync.delta[1]++;
        send(&g);assert(last.type==SP_NACK && last.data.error==SP_SEQ_CONFLICT);
        g.command=SP_CIRCLE_QUERY; send(&g);assert(last.type==SP_ACK);
        g.seq=122;g.data.sync.seq_y=123;g.command=SP_CIRCLE;
        send(&g);assert(last.type==SP_NACK);
        g.data.sync.direction=2;
        send(&g);assert(last.type==SP_ACK);
        for(i=0;i<2;i++) {
            assert(HostMonitor_Take(i,8,1,0)==SP_SYNC_PLAN);
            assert(HostMonitor_GetPlan(i,&p)==122+i && p.kind==3);
        }
        send(&g);assert(last.type==SP_ACK);
        g.data.sync.direction=1;
        send(&g);assert(last.type==SP_NACK && last.data.error==SP_SEQ_CONFLICT);
        puts("PASS: circle direction, paired IDs and replay");
        puts("PASS: atomic sync, stale Y start, lease rejection, paired sequences, replay");
    }
    test_time=600; m.command=SP_HEARTBEAT; m.axis=2; m.seq=100;
    send(&m); assert(last.type==SP_NACK);
    m.seq=101; send(&m); assert(last.type==SP_ACK);
    assert(HostMonitor_Take(0,759,1,0)==SP_DISABLE);
    assert(HostMonitor_Take(1,759,1,0)==0);
    s.flags=0; publish_now(1,&s);
    assert(HostMonitor_Take(1,760,1,0)==SP_DISABLE);
    HostMonitor_Init();
    s.time_ms=test_time=800; s.flags=SP_VALID; s.step=s.control=0; s.status=0x1221;
    publish_now(0,&s); publish_now(1,&s);
    memset(&m,0,sizeof(m));
    m.type=SP_REQUEST; m.seq=900; m.command=SP_SDO_READ;
    m.data.sdo.index=0x2000; m.data.sdo.sub=1; m.data.sdo.size=4;
    m.axis=1; send(&m); assert(Sdo_Busy() && sdo_job.slave==1);
    m.axis=2; send(&m); assert(last.type==SP_NACK && last.data.error==SP_BUSY);
    sdo_job.state=SDO_DONE; HostMonitor_SdoFinish(); Sdo_Release();
    assert(last.axis==1 && last.type==SP_ACK);
    send(&m); assert(Sdo_Busy() && sdo_job.slave==2);
    sdo_job.state=SDO_DONE; HostMonitor_SdoFinish(); Sdo_Release();
    assert(last.axis==2 && last.type==SP_ACK);
    puts("PASS: two axes, opposite CSP plans, isolated leases, invalid PDO, SDO routing");
}

static void test_timing(void)
{
    uint32_t w[RT_TOTAL],t=0xfffff000U;
    uint32_t d[SEG_COUNT]={1000,0,12000,0,0,0,0,2000};
    SpMessage q={0};
    unsigned i;
    assert(RT_WORDS==48);
    q.command=SP_RT_BEGIN;q.type=SP_REQUEST;q.axis=1;q.seq=700;
    send(&q);assert(last.type==SP_NACK);
    Rt_Init(168000000,1000);
    Rt_Irq(t,0);Rt_Cycle(t,12000,6,6,1000000,20,0);Rt_Finish(15000);Rt_Segments(d,15000);
    t+=168000+168;
    Rt_Irq(t,0);Rt_Cycle(t,11000,6,6,2000001,950,1);Rt_Finish(14000);d[2]=11000;Rt_Segments(d,14000);
    t+=168000-1008;
    Rt_Irq(t,1);Rt_Cycle(t,12500,-1,6,0,12,0);Rt_Finish(169000);d[2]=12500;d[4]=153500;Rt_Segments(d,169000);
    t+=168000+3528;
    Rt_Irq(t,0);Rt_Cycle(t,9000,6,6,5000000,12,0);Rt_Finish(11000);d[2]=9000;d[4]=0;d[7]=1000;Rt_Segments(d,11000);
    for(i=0;i<RT_PAGES;i++) {
        q.command=SP_RT_BEGIN+i+(i>=4);
        send(&q);assert(last.type==SP_ACK && last.seq==q.seq);
        memcpy(w+12*i,last.data.rt,48);
        if(!i) {
            t+=168000;
            Rt_Irq(t,0);Rt_Cycle(t,9000,6,6,6200000,12,0);Rt_Finish(11000);Rt_Segments(d,11000);
        }
    }
    assert(w[SEG_N]==4 && w[SEG_HITS]==2 && w[SEG_SLOW_COUNT]==1);
    assert(w[SEG_WORST]==3 && w[SEG_TX]==4 && w[SEG_HIT]==4);
    assert(w[SEG_WORST+4+SEG_PAIR]==153500 && w[SEG_TX+2]==171528);
    assert(w[SEG_BASE+SEG_PAIR*5+2]==3 && w[SEG_BASE+SEG_WIRE*5+3]==44500);
    assert(w[RT_CYCLES]==4 && w[RT_TX]==3 && w[RT_IRQ]==3 && w[RT_DC]==1);
    assert(w[RT_DC+RT_LAST]==1000001 && w[RT_BAD]==1 && !w[RT_DC_BAD]);
    assert(w[RT_TX+RT_MIN]==166992 && w[RT_TX+RT_MAX]==171528);
    assert(w[RT_TX+RT_SUM_LO]==2688 && w[RT_TX+RT_SQ_LO]==168*168*(1+36+441));
    assert(w[RT_GT1]==2 && w[RT_GT5]==2 && w[RT_GT10]==1 && w[RT_GT20]==1 && !w[RT_GT50]);
    assert(w[RT_LATE]==2 && w[RT_OVER]==1 && w[RT_PLAN_CYCLES]==1 && w[RT_SKIPPED]==1);
    assert(w[RT_TX_PEAK_AT]==4 && w[RT_PDO_MAX]==169000 && w[RT_RX_MAX]==12500);
    ++q.seq;send(&q);assert(last.type==SP_NACK);
    q.command=SP_RT_BEGIN;send(&q);q.command=SP_RT_4;send(&q);
    assert(last.data.rt[RT_DC_BAD-36]==1);
    q.command=SP_RT_CLEAR;q.axis=2;send(&q);assert(last.type==SP_NACK);
    q.axis=1;send(&q);assert(last.type==SP_ACK);
    for(i=0;i<RT_PAGES;i++) {
        q.command=SP_RT_BEGIN+i+(i>=4);send(&q);assert(last.type==SP_ACK);
        memcpy(w+12*i,last.data.rt,48);
    }
    assert(!w[SEG_HITS] && !w[SEG_N] && !w[SEG_WORST] && !w[SEG_TX]);
    assert(w[RT_EPOCH]==2 && !w[RT_IRQ] && !w[RT_TX] && !w[RT_DC] && !w[RT_CYCLES]);
    for(i=0;i<4;i++) {
        Rt_Irq(i*167999U,0);Rt_Cycle(i*167999U,300,6,6,1000000ULL*i,1,0);Rt_Finish(400);
    }
    q.command=SP_RT_BEGIN;send(&q);
    assert(last.data.rt[RT_SUM_HI]==UINT32_MAX && last.data.rt[RT_SUM_LO]==UINT32_MAX-2);
    assert(last.data.rt[RT_SQ_LO]==3);
    puts("PASS: RT pages, wrap, signed moments, peak, bins, late, DC gaps, reset");
}
static void pair_sample(unsigned t)
{
    SpStatus s={0};
    s.time_ms=t;
    s.actual=(int32_t)t;
    HostMonitor_Publish(0,&s);
    s.actual=-(int32_t)t;
    HostMonitor_Publish(1,&s);
    HostMonitor_Commit();
}
static void interrupt_tx(void) {pair_sample(2);}
static void test_scope_queue(void)
{
    SpMessage m={0};
    unsigned i, before;
    HostMonitor_Init();
    m.type=SP_REQUEST;m.command=SP_SCOPE;m.seq=600;m.data.divisor=1;
    for(i=1;i<=2;i++) {m.axis=i;send(&m);assert(last.type==SP_ACK);}
    before=count;
    pair_sample(1);
    assert(count==before && HostMonitor_Queued()==1);
    during_tx=interrupt_tx;
    HostMonitor_Drain();
    assert(count==before+2 && last.axis==2 && previous_event.axis==1);
    assert(last.data.status.actual==-1 && previous_event.data.status.actual==1);
    assert(last.seq==1 && previous_event.seq==1 && HostMonitor_Queued()==1);
    HostMonitor_Drain();
    assert(last.data.status.actual==-2 && previous_event.data.status.actual==2);
    assert(!HostMonitor_Queued() && host_scope_diag.submitted==4);
    free_bytes=6*SP_MAX_FRAME-1;
    before=count;
    for(i=0;i<HOST_SCOPE_DEPTH+1;i++) {
        pair_sample(i+3);
        HostMonitor_Drain();
    }
    assert(count==before && HostMonitor_Queued()==HOST_SCOPE_DEPTH);
    assert(host_scope_diag.peak==HOST_SCOPE_DEPTH && host_scope_diag.overflows==1);
    assert(host_scope_diag.overflow_frames==2);
    m.command=SP_STATUS;m.axis=1;send(&m);
    assert(last.type==SP_ACK && last.data.status.actual==HOST_SCOPE_DEPTH+3);
    free_bytes=1024;
    for(i=0;i<HOST_SCOPE_DEPTH;i++) {
        HostMonitor_Drain();
        assert(last.seq==i+3 && previous_event.seq==i+3);
        assert(last.data.status.time_ms==i+3 && previous_event.data.status.time_ms==i+3);
    }
    pair_sample(30);HostMonitor_Drain();
    assert(last.seq==HOST_SCOPE_DEPTH+4 && previous_event.seq==last.seq);
    pair_sample(31);
    m.command=SP_SCOPE;m.data.divisor=0;send(&m);
    m.data.divisor=2;send(&m);
    before=count;HostMonitor_Drain();
    assert(count==before+1 && last.axis==2 && host_scope_diag.cancelled==1);
    pair_sample(32);HostMonitor_Drain();assert(count==before+2 && last.axis==2);
    pair_sample(33);HostMonitor_Drain();assert(count==before+4 && previous_event.axis==1);
    host_scope_diag.head=host_scope_diag.tail=UINT32_MAX;
    pair_sample(34);HostMonitor_Drain();
    assert(!HostMonitor_Queued() && last.data.status.time_ms==34);
    puts("PASS: deferred scope, interrupt overlap, backpressure, paired overflow, sequence gap, restart, divisor, index wrap");
}
int main(void)
{
    SpMessage m={0};
    SpStatus s={0};
    unsigned i;
    const uint8_t info[]={0xa5,0x5a,1,1,1,0,1,0,0,0,0x91,0x2a};
    HostMonitor_Init();
    memcpy(input,info,5);
    pending=5;
    HostMonitor_Poll(0);
    assert(!count);
    memcpy(input,info+5,7);
    pending=7;
    HostMonitor_Poll(8);
    assert(count==1 && last.type==SP_ACK && last.seq==1);
    assert(last.data.info.period_us==SERVO_PERIOD_US && last.data.info.counts_per_rev==10000 && last.data.info.axes==2);
    m.type=SP_REQUEST; m.command=SP_STATUS; m.axis=1; m.seq=2;
    send(&m);
    assert(last.data.status.flags==0);
    s.time_ms=800; s.actual=-785; s.target_mrpm=750; s.flags=SP_VALID;
    publish_now(0,&s);
    send(&m);
    assert(last.data.status.actual==-785 && last.data.status.target_mrpm==750);
    m.axis=2; send(&m);
    assert(last.type==SP_ACK && last.axis==2 && last.data.status.actual==0);
    m.axis=3; send(&m);
    assert(last.type==SP_NACK && last.data.error==SP_BAD_AXIS);
    m.axis=1;
    m.command=SP_ENABLE; send(&m);
    assert(last.type==SP_NACK && last.data.error==SP_LINK_LOST);
    m.command=SP_RELATIVE; m.data.value=800; send(&m);
    assert(last.type==SP_NACK && last.data.error==SP_UNSUPPORTED);
    m.command=SP_SCOPE; m.data.divisor=2; send(&m);
    assert(last.type==SP_ACK && last.data.divisor==2);
    i=count;
    publish_now(0,&s); assert(count==i);
    publish_now(0,&s); assert(count==i+1 && last.type==SP_EVENT && last.seq==1);
    reject_tx=1; publish_now(0,&s); publish_now(0,&s);
    assert(host_tx_dropped==1);
    reject_tx=0; publish_now(0,&s); publish_now(0,&s);
    assert(last.seq==3);
    m.data.divisor=0; send(&m); i=count;
    publish_now(0,&s); publish_now(0,&s); assert(count==i);
    memcpy(input,info,sizeof(info)); input[11]^=1; pending=12;
    HostMonitor_Poll(16);
    assert(host_parse_errors==1 && count==i);
    pending=-1; HostMonitor_Poll(24);
    assert(host_parse_errors==2);
    memcpy(input,info,5); pending=5; HostMonitor_Poll(32);
    HostMonitor_Poll(144);
    assert(host_parse_errors==3);
    memcpy(input,info,12); memcpy(input+12,info,12); pending=24;
    HostMonitor_Poll(152);
    assert(count==i+2);
    m.command=SP_SCOPE; m.data.divisor=1; m.seq=4; send(&m);
    s.time_ms=8; s.mode=8; s.wkc=s.expected_wkc=3; s.status=0x1208;
    publish_now(0,&s);
    m.command=SP_ENABLE; m.seq++; send(&m);
    assert(last.type==SP_NACK && last.data.error==SP_FAULT);
    m.command=SP_READ_FAULT; m.seq++; send(&m);
    assert(last.type==SP_ACK && HostMonitor_Take(0,8,0,0)==SP_READ_FAULT);
    send(&m); assert(last.type==SP_ACK && !HostMonitor_Take(0,8,0,0));
    m.command=SP_RESET_FAULT; send(&m);
    assert(last.type==SP_NACK && last.data.error==SP_SEQ_CONFLICT);
    m.seq++; send(&m);
    assert(last.type==SP_ACK && HostMonitor_Take(0,8,0,0)==SP_RESET_FAULT);
    s.status=0x1221; publish_now(0,&s);
    m.command=SP_ENABLE; m.seq++; send(&m);
    assert(last.type==SP_ACK && !HostMonitor_Take(0,16,0,0));
    m.command=SP_HEARTBEAT; send(&m); assert(last.type==SP_ACK);
    assert(HostMonitor_Take(0,16,0,0)==SP_ENABLE);
    m.seq++; send(&m); assert(last.type==SP_NACK);
    {
        SpPlan p;
        ServoAxis axis={0};
        ServoMove move={0};
        uint16_t owner=m.seq-1;
        unsigned tick;
        s.flags=SP_VALID|SP_ARMED|SP_ENABLED;
        s.control=15; s.status=0x1237; s.step=SERVO_HOLD;
        s.actual=s.target=s.target_mrpm=0; publish_now(0,&s);
        m.command=SP_PLAN; m.seq++;
        m.data.plan.owner=owner;
        m.data.plan.kind=1;
        m.data.plan.start=0; m.data.plan.value=800;
        m.data.plan.limits[0]=1800001; m.data.plan.limits[1]=3000;
        m.data.plan.limits[2]=30000; m.data.plan.limits[3]=300000;
        send(&m); assert(last.type==SP_NACK && last.data.error==SP_RANGE);
        m.data.plan.limits[0]=750;
        {
            SpMessage q={0};
            q.type=SP_REQUEST; q.axis=1; q.command=SP_SDO_WRITE; q.seq=499;
            q.data.sdo.index=0x2001; q.data.sdo.sub=1; q.data.sdo.size=4;
            q.data.sdo.bits=0x3dcccccd;
            send(&q); assert(last.type==SP_NACK && !Sdo_Busy());
            q.data.sdo.owner=owner; send(&q);
            assert(Sdo_Busy() && HostMonitor_SdoWriteAllowed());
            q.command=SP_HEARTBEAT; q.seq=owner;
            send(&q); assert(last.type==SP_ACK && Sdo_Busy());
            send(&m); assert(last.type==SP_NACK && last.data.error==SP_BUSY);
            s.flags|=SP_MOVING; publish_now(0,&s);
            assert(!HostMonitor_SdoWriteAllowed());
            s.flags&=~SP_MOVING; publish_now(0,&s);
            sdo_job.result=SDO_CANCELLED; sdo_job.state=SDO_DONE;
            HostMonitor_SdoFinish(); Sdo_Release();
        }
        send(&m); assert(last.type==SP_ACK);
        assert(HostMonitor_Take(0,16,1,0)==SP_PLAN);
        assert(HostMonitor_GetPlan(0,&p)==m.seq && p.value==800);
        send(&m); assert(last.type==SP_ACK && !HostMonitor_Take(0,24,1,0));
        m.data.plan.value=-800; send(&m);
        assert(last.type==SP_NACK && last.data.error==SP_SEQ_CONFLICT);
        move.armed=1; move.max_velocity=.75f; move.acceleration=3;
        move.jerk=30; move.snap=300; move.value=p.value; move.request=p.kind;
        axis.step=SERVO_HOLD; axis.control=15;
        for(tick=0;tick<10000 && !move.done;tick++) {
            Servo_MoveUpdate(&axis,&move,axis.target,tick*(SERVO_PERIOD_US/1000U));
            Servo_PlanPrepare(&move);
            assert(!move.error);
        }
        assert(move.done && axis.target==800);
        s.flags|=SP_MOVING;
        publish_now(0,&s); m.seq++;send(&m);
        assert(last.type==SP_NACK && last.data.error==SP_BUSY);
        assert(!HostMonitor_Take(0,32,1,0));
        s.flags=SP_VALID|SP_ARMED|SP_ENABLED; s.target=800;
        publish_now(0,&s);
        m.data.plan.kind=2; send(&m);assert(last.type==SP_NACK);
        m.data.plan.start=800; m.data.plan.value=-10;
        m.data.plan.limits[0]=1800000; m.data.plan.limits[1]=18000000;
        m.data.plan.limits[2]=180000000; m.data.plan.limits[3]=1800000000;
        m.data.plan.value=600000801; send(&m); assert(last.type==SP_NACK && last.data.error==SP_RANGE);
        m.data.plan.value=600000800; send(&m);
        assert(last.type==SP_ACK && HostMonitor_Take(0,40,1,0)==SP_PLAN);
        assert(HostMonitor_GetPlan(0,&p)==m.seq && p.value==600000800 && p.kind==2 && p.limits[3]==1800000000);
        s.flags=SP_VALID; s.control=0; s.step=0; s.status=0x1221;publish_now(0,&s);
    }
    assert(!HostMonitor_Take(0,752,1,0));
    assert(HostMonitor_Take(0,760,1,0)==SP_DISABLE);
    assert(host_diag[0].reason==DISABLE_HEARTBEAT_TIMEOUT && host_diag[0].beats==2);
    m.command=SP_ENABLE; m.seq++; send(&m);
    assert(last.type==SP_ACK);
    m.command=SP_DISABLE; m.seq++; send(&m);
    assert(last.type==SP_ACK && HostMonitor_Take(0,16,0,0)==SP_DISABLE);
    assert(host_diag[0].reason==DISABLE_HOST_COMMAND);
    assert(!HostMonitor_Take(0,24,0,0));
    assert(host_diag[0].reason==DISABLE_NONE);
    {
        unsigned before;
        SpMessage q={0};
        q.type=SP_REQUEST; q.axis=1; q.seq=501; q.command=SP_SDO_WRITE;
        q.data.sdo.index=0x6040; q.data.sdo.sub=0; q.data.sdo.size=2;
        send(&q);assert(last.type==SP_NACK && !Sdo_Busy());
        q.data.sdo.index=0x2000; q.data.sdo.sub=1; q.data.sdo.size=4;
        q.data.sdo.bits=0x41200000u;
        before=count;
        send(&q);send(&q);assert(count==before && Sdo_Busy() && HostMonitor_SdoWriteAllowed());
        assert(sdo_job.req.write && sdo_job.req.bits==0x41200000u);
        sdo_job.bits=sdo_job.req.bits; sdo_job.state=SDO_DONE;
        HostMonitor_SdoFinish();Sdo_Release();
        assert(last.type==SP_ACK && last.data.sdo.bits==0x41200000u && !last.data.sdo.result);
        send(&q);assert(last.type==SP_ACK && !Sdo_Busy());
        q.data.sdo.bits++;send(&q);assert(last.type==SP_NACK && last.data.error==SP_SEQ_CONFLICT);
        q.seq++;q.command=SP_SDO_READ;send(&q);assert(Sdo_Busy() && !sdo_job.req.write);
        sdo_job.abort_code=0x06090030; sdo_job.result=SDO_ABORT;sdo_job.state=SDO_DONE;
        HostMonitor_SdoFinish();Sdo_Release();
        assert(last.data.sdo.result==SDO_ABORT && last.data.sdo.abort_code==0x06090030);
        q.seq++;q.command=SP_SDO_WRITE;q.data.sdo.index=0x2002;q.data.sdo.sub=3;
        send(&q);assert(last.type==SP_NACK && !Sdo_Busy());
        q.seq++;q.data.sdo.sub=2;q.data.sdo.bits=0x3d4ccccd;
        send(&q);assert(Sdo_Busy() && sdo_job.req.sub==2 && sdo_job.req.write);
        sdo_job.state=SDO_DONE; HostMonitor_SdoFinish();Sdo_Release();
        puts("PASS: parameter framing, write guard, duplicate, result, abort code");
    }
    puts("PASS: CSP relative/absolute, limits, 800 counts, monitor, fault, reset, enable, duplicate, heartbeat timeout, disable priority");
    test_two_axes();
    test_timing();
    test_scope_queue();
}
