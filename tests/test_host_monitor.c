/* Host-only test: link host_monitor.c, master_sdo.c and servo_protocol.c, not host_uart.c. */
#include "host_monitor.h"
#include "master_sdo.h"
#include "servo_control.h"
#include "Bsp/usart/host_uart.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static uint8_t input[128];
static int pending, reject_tx;
static SpParser peer;
static SpMessage last;
static unsigned count;
static void capture(void *ctx, const SpMessage *m)
{
    (void)ctx;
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
        HostMonitor_Publish(i,&s);
        m.axis=i+1; m.seq=100+i;
        m.command=SP_SCOPE; m.data.divisor=1; send(&m);
        assert(last.type==SP_ACK);
        m.command=SP_ENABLE; send(&m); assert(last.type==SP_ACK);
        m.command=SP_HEARTBEAT; send(&m); assert(last.type==SP_ACK);
        assert(HostMonitor_Take(i,8,0,0)==SP_ENABLE);
        s.flags=SP_VALID|SP_ARMED|SP_ENABLED;
        s.step=SERVO_HOLD; s.control=15; s.status=0x1237;
        HostMonitor_Publish(i,&s);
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
    test_time=600; m.command=SP_HEARTBEAT; m.axis=2; m.seq=100;
    send(&m); assert(last.type==SP_NACK);
    m.seq=101; send(&m); assert(last.type==SP_ACK);
    assert(HostMonitor_Take(0,759,1,0)==SP_DISABLE);
    assert(HostMonitor_Take(1,759,1,0)==0);
    s.flags=0; HostMonitor_Publish(1,&s);
    assert(HostMonitor_Take(1,760,1,0)==SP_DISABLE);
    HostMonitor_Init();
    s.time_ms=test_time=800; s.flags=SP_VALID; s.step=s.control=0; s.status=0x1221;
    HostMonitor_Publish(0,&s); HostMonitor_Publish(1,&s);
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
    HostMonitor_Publish(0,&s);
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
    HostMonitor_Publish(0,&s); assert(count==i);
    HostMonitor_Publish(0,&s); assert(count==i+1 && last.type==SP_EVENT && last.seq==1);
    reject_tx=1; HostMonitor_Publish(0,&s); HostMonitor_Publish(0,&s);
    assert(host_tx_dropped==1);
    reject_tx=0; HostMonitor_Publish(0,&s); HostMonitor_Publish(0,&s);
    assert(last.seq==3);
    m.data.divisor=0; send(&m); i=count;
    HostMonitor_Publish(0,&s); HostMonitor_Publish(0,&s); assert(count==i);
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
    HostMonitor_Publish(0,&s);
    m.command=SP_ENABLE; m.seq++; send(&m);
    assert(last.type==SP_NACK && last.data.error==SP_FAULT);
    m.command=SP_READ_FAULT; m.seq++; send(&m);
    assert(last.type==SP_ACK && HostMonitor_Take(0,8,0,0)==SP_READ_FAULT);
    send(&m); assert(last.type==SP_ACK && !HostMonitor_Take(0,8,0,0));
    m.command=SP_RESET_FAULT; send(&m);
    assert(last.type==SP_NACK && last.data.error==SP_SEQ_CONFLICT);
    m.seq++; send(&m);
    assert(last.type==SP_ACK && HostMonitor_Take(0,8,0,0)==SP_RESET_FAULT);
    s.status=0x1221; HostMonitor_Publish(0,&s);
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
        s.actual=s.target=s.target_mrpm=0; HostMonitor_Publish(0,&s);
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
            s.flags|=SP_MOVING; HostMonitor_Publish(0,&s);
            assert(!HostMonitor_SdoWriteAllowed());
            s.flags&=~SP_MOVING; HostMonitor_Publish(0,&s);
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
        HostMonitor_Publish(0,&s); m.seq++;send(&m);
        assert(last.type==SP_NACK && last.data.error==SP_BUSY);
        assert(!HostMonitor_Take(0,32,1,0));
        s.flags=SP_VALID|SP_ARMED|SP_ENABLED; s.target=800;
        HostMonitor_Publish(0,&s);
        m.data.plan.kind=2; send(&m);assert(last.type==SP_NACK);
        m.data.plan.start=800; m.data.plan.value=-10;
        m.data.plan.limits[0]=1800000; m.data.plan.limits[1]=18000000;
        m.data.plan.limits[2]=180000000; m.data.plan.limits[3]=1800000000;
        m.data.plan.value=600000801; send(&m); assert(last.type==SP_NACK && last.data.error==SP_RANGE);
        m.data.plan.value=600000800; send(&m);
        assert(last.type==SP_ACK && HostMonitor_Take(0,40,1,0)==SP_PLAN);
        assert(HostMonitor_GetPlan(0,&p)==m.seq && p.value==600000800 && p.kind==2 && p.limits[3]==1800000000);
        s.flags=SP_VALID; s.control=0; s.step=0; s.status=0x1221;HostMonitor_Publish(0,&s);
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
}
