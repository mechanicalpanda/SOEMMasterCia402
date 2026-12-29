#include "servo_control.h"
#include <assert.h>
#include <stdio.h>

static ServoAxis a[2];
static ServoMove m[2];
static ServoPair g;
static PairQueue q;

static void prepare(int distance)
{
    unsigned i;
    g.queue=&q;
    for(i=0;i<2;++i) {
        g.axis[i]=a+i; g.move[i]=m+i;
        a[i].step=SERVO_HOLD; a[i].control=15;
        a[i].target=m[i].origin=100;
        m[i].armed=1; m[i].value=i?-distance:distance;
        m[i].max_velocity=600; m[i].acceleration=18000;
        m[i].jerk=180000; m[i].snap=1800000;
    }
    assert(Pair_Start(&g,0));
    g.state=PLAN_CALCULATING;
    Pair_Calculate(&g);
    Pair_Publish(&g);
    assert(!q.produced && g.state==PLAN_READY && !g.path.limit_flags);
}

static void step(unsigned k)
{
    Pair_Step(&g,a[0].target,a[1].target,k);
}

int main(void)
{
    unsigned i,n;
    prepare(600000);
    for(i=1;i<PAIR_PREFILL;i++) {
        assert(Pair_FillOne(&g));
        step(i);
        assert(g.state==PLAN_READY && !g.tick && a[0].target==100);
    }
    assert(Pair_FillOne(&g));
    for(i=0;i<PAIR_PREFILL;i++) step(32+i);
    assert(g.tick==PAIR_PREFILL && q.low_frames && !q.faults);
    step(64);
    assert(q.faults==1 && q.fault_tick==33 && !Pair_FillOne(&g));
    for(i=0;i<2;i++) {
        assert(!a[i].control && !m[i].armed && !m[i].busy && !m[i].done);
        assert(m[i].error==MOVE_ERR_BUFFER && !m[i].plan_rpm && !m[i].plan_accel_mrpm_s);
    }
    prepare(800);
    while(Pair_FillOne(&g)) {}
    assert(q.produced==PAIR_REFILL);
    q.slot[0].tick=999;
    step(1);
    assert(q.faults==2 && q.fault_tick==1 && !g.tick);
    prepare(800);
    assert(Pair_FillOne(&g));
    Pair_Abort(&g,6);
    assert(!Pair_FillOne(&g) && !q.available);
    prepare(900);
    step(MOVE_PREP_TIMEOUT_MS);
    assert(m[1].error==4 && !g.tick);
    prepare(800);
    while(Pair_FillOne(&g)) {}
    step(1);
    Pair_Step(&g,a[0].target,a[1].target+MOVE_MAX_ERROR+1,2);
    assert(m[1].error==3 && !a[0].control && !a[1].control);
    prepare(9000);
    n=g.path.profile.total_ticks;
    for(i=1;i<=n+201;i++) {
        if(i%20==1) while(Pair_FillOne(&g)) {}
        step(i);
        assert(g.tick==(i<n?i:n));
    }
    assert(g.state==PLAN_DONE && m[0].done && m[1].done && !q.low_frames);
    assert(a[0].target==9100 && a[1].target==-8900 && q.faults==2);
    prepare(1);
    /* Model a very short legal shape at a longer PDO period. */
    assert(Profile4_Plan(&g.path.profile,1,0.008,&(Profile4Limits){100000,3000000,30000000,300000000}));
    n=g.path.profile.total_ticks;
    assert(n<PAIR_PREFILL);
    while(Pair_FillOne(&g)) {}
    for(i=1;i<=n;i++) step(i);
    assert(g.tick==n && a[0].target==101 && a[1].target==99 && !q.low_frames);
    puts("PASS: prefill, underrun, sequence, restart, timeout, feedback, wrap, short tail");
}
