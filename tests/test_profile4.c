/* Host only. Build from project root:
 * gcc -std=c99 -IUSER tests/test_profile4.c USER/profile4.c USER/servo_control.c -lm
 */
#include "servo_control.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

static void check(double s, double dt, Profile4Limits l)
{
    Profile4 p;
    Profile4State y, last = {0};
    uint32_t i;
    assert(Profile4_Plan(&p,s,dt,&l));
    assert(fabs(p.snap) <= l.snap + 1e-8);
    for (i=0; i<=p.total_ticks; ++i)
    {
        unsigned seg = Profile4_Sample(&p,i,&y);
        assert((seg==0)==(i==p.total_ticks));
        assert((y.position-last.position)*(s<0?-1:1)>=-1e-9);
        assert(fabs(y.velocity)<=l.velocity+1e-8);
        assert(fabs(y.acceleration)<=l.acceleration+1e-8);
        assert(fabs(y.jerk)<=l.jerk+1e-8);
        if (i)
        {
            double dj=y.jerk-last.jerk;
            assert(fabs(dj)<=l.snap*dt+1e-8);
            assert(fabs(y.acceleration-last.acceleration-dt*(last.jerk+dj/2))<1e-8);
            assert(fabs(y.velocity-last.velocity-dt*(last.acceleration+
                dt*(last.jerk/2+dj/6)))<1e-8);
            assert(fabs(y.position-last.position-dt*(last.velocity+
                dt*(last.acceleration/2+dt*(last.jerk/6+dj/24))))<1e-8);
        }
        last=y;
    }
    assert(y.position==s && !y.velocity && !y.acceleration && !y.jerk);
}

static ServoAxis axis;
static ServoMove m;
static void setup(int32_t start,int delta)
{
    axis=(ServoAxis){.step=SERVO_HOLD,.target=start,.control=15};
    m=(ServoMove){.max_velocity=.75f,.acceleration=3,.jerk=30,.snap=300,
                  .value=delta,.request=1,.armed=1,.origin=start};
}
static void cycle(int32_t actual,uint32_t now)
{
    Servo_MoveUpdate(&axis,&m,actual,now);
    Servo_PlanPrepare(&m);
}

static void staging(void)
{
    int i;
    /* Simulate a cyclic exchange interrupting planning before publication. */
    setup(0,100);
    Servo_MoveUpdate(&axis,&m,0,0);
    Servo_PlanCalculate(&m);
    for(i=1;i<=3;i++){
        Servo_MoveUpdate(&axis,&m,0,i*8);
        assert(m.plan_state==PLAN_CALCULATING && !m.tick && !axis.target);
        assert(!Servo_CspFeedforwardMrpm(&axis,&m));
    }
    axis.step=SERVO_OFF;
    Servo_MoveUpdate(&axis,&m,0,32);
    Servo_PlanPublish(&m);
    assert(m.plan_state==PLAN_IDLE && !m.busy && !m.armed && !m.active_plan);
    setup(0,100);
    Servo_MoveUpdate(&axis,&m,0,0);
    Servo_PlanCalculate(&m);
    Servo_MoveUpdate(&axis,&m,INT32_MAX,8);
    Servo_PlanPublish(&m);
    assert(m.plan_state==PLAN_ERROR && m.error==3 && !m.busy && !axis.control);
    setup(0,100);
    Servo_MoveUpdate(&axis,&m,0,0);
    assert(m.plan_state==PLAN_REQUESTED && m.busy && !m.tick && !axis.target);
    m.value=500; m.max_velocity=0; /* snapshot must not change */
    Servo_MoveUpdate(&axis,&m,0,8);
    assert(m.plan_state==PLAN_REQUESTED && !Servo_CspFeedforwardMrpm(&axis,&m));
    Servo_PlanPrepare(&m);
    assert(m.plan_state==PLAN_READY && !m.active_plan && !axis.target);
    cycle(0,16);
    assert(m.plan_state==PLAN_RUNNING && m.active_plan==1 && m.goal==100 && m.tick==1);
    for(i=1;i<4000 && !m.done;i++)cycle(axis.target,16+i*(SERVO_PERIOD_US/1000U));
    assert(m.plan_state==PLAN_DONE && axis.target==100);
    m.max_velocity=.75f; m.value=-80; m.request=1;
    cycle(100,5000);
    assert(m.plan_state==PLAN_READY && m.active_plan==1 && m.plans[1].profile.distance==100);
    cycle(100,5008);
    assert(!m.active_plan && m.goal==20 && m.plan_state==PLAN_RUNNING);
    setup(0,100); cycle(0,0); axis.target=1; cycle(1,8);
    assert(!m.busy && m.error==1 && !m.tick);
    setup(0,100); cycle(0,0); cycle(5,8);
    assert(!m.busy && m.error==1 && !m.tick);
    setup(0,100); cycle(0,0); axis.control=0; cycle(0,8);
    assert(!m.busy && m.plan_state==PLAN_IDLE);
    axis.control=15; cycle(0,16); cycle(0,24);
    assert(!m.busy && !m.tick);
    setup(0,100); cycle(0,0); cycle(MOVE_MAX_ERROR+1,8);
    assert(!m.busy && m.error==3 && !axis.control);
    puts("PASS: staging, slot rotation, snapshots, stale start, disable and error guards");
}

int main(void)
{
    Profile4 p;
    Profile4Limits l = {1.5,5,50,1000};
    int k,i;
    staging();
    assert(Profile4_Plan(&p,1,.004,&l));
    assert(p.ticks[0]==13 && p.ticks[1]==13 && p.ticks[2]==37 && p.ticks[3]==52);
    assert(p.total_ticks==282 && fabs(p.snap-910.56985997)<1e-6);
    check(1,.004,l);
    l.velocity=.6; check(.4,.004,l);
    l.velocity=1.5; check(-.4,.004,l);
    l.velocity=.3; check(.4,.004,l);
    l.velocity=.04; check(.001,.004,l);
    l.velocity=.2; l.acceleration=.1; check(.003,.004,l);
    assert(!Profile4_Plan(&p,1,0,&l));
    assert(!Profile4_Plan(&p,NAN,.004,&l));
    assert(!Profile4_Plan(&p,1,1e-14,&l));
    l=(Profile4Limits){125,500,5000,50000};
    for(i=1;i<=160;i++) {
        Profile4Limits varied={1+i%31, 3+i%57, 7+i%71, 20+i%107};
        check(i*.029,.001*(1+i%9),varied);
    }
    for(k=-200;k<=200;k++){
        int32_t start=k>0?INT32_MAX-200:INT32_MIN+200;
        check(k,.008,l);
        setup(start,k);
        for(i=0;i<4000 && !m.done;i++){
            int32_t prev=axis.target;
            cycle(prev,i*(SERVO_PERIOD_US/1000U));
            assert(!m.error && fabs(m.plan_rpm)<=.750001);
            assert((axis.target-prev)*(k>0?1:-1)>=0 && abs(axis.target-prev)<=1);
        }
        assert(m.done && axis.target==start+k && !m.busy);
        if(k==100)printf("100 counts: %u %u %u %u total=%u snap=%f\n",
             m.plans[m.active_plan].profile.ticks[0],m.plans[m.active_plan].profile.ticks[1],m.plans[m.active_plan].profile.ticks[2],
             m.plans[m.active_plan].profile.ticks[3],m.plans[m.active_plan].profile.total_ticks,m.plans[m.active_plan].profile.snap);
    }
    /* Exercise both signs, settling, disable and completion at 1 ms. */
    for (k = -800; k <= 800; k += 1600) {
        int peak = 0, accelerating = 0, braking = 0;
        setup(0,k);
        for (i=0; i<9000 && !m.done; ++i) {
            int ff;
            cycle(axis.target,i*(SERVO_PERIOD_US/1000U));
            ff = Servo_CspFeedforwardMrpm(&axis,&m);
            {
                int32_t acc = Servo_CspAccelerationMrpmS(&axis,&m);
                if (m.segment) {
                    Profile4State ref;
                    Profile4_Sample(&m.plans[m.active_plan].profile,m.tick,&ref);
                    assert(fabs(acc-ref.acceleration*60000.0/SERVO_CPR)<=0.501);
                    if (acc*k>0) accelerating=1;
                    if (acc*k<0) braking=1;
                } else assert(!acc);
            }
            assert(!m.error && abs(ff)<=750 && ff*k>=0);
            assert(fabs(ff - 1000.0*m.plan_rpm) <= 0.501);
            if (abs(ff)>peak) peak=abs(ff);
            if (!m.segment) assert(ff==0);
            axis.control=0;
            assert(!Servo_CspAccelerationMrpmS(&axis,&m));
            assert(Servo_CspFeedforwardMrpm(&axis,&m)==0);
            axis.control=15;
        }
        assert(accelerating && braking && !Servo_CspAccelerationMrpmS(&axis,&m));
        assert(m.done && peak==750 && Servo_CspFeedforwardMrpm(&axis,&m)==0);
    }
    setup(-94,6); m.request=2;
    for(i=0;i<4000 && !m.done;i++)cycle(axis.target,i*(SERVO_PERIOD_US/1000U));
    assert(m.done && axis.target==6);
    setup(-93,MOVE_MAX_ERROR+10);
    for(i=0;i<12000&&!m.error;i++)cycle(-93,i*(SERVO_PERIOD_US/1000U));
    assert(m.error==3&&axis.control==0&&axis.step==SERVO_OFF);
    setup(0,600001);cycle(0,0);cycle(0,8);assert(!m.error && m.busy);
    setup(0,100);m.jerk=0;cycle(0,0);cycle(0,8);assert(m.error==5);
    setup(0,100);m.max_velocity=.001f;cycle(0,0);cycle(0,8);assert(!m.error && m.timeout_ms>600000);
    setup(0,100);cycle(0,0);cycle(0,10000);
    assert(m.error==4);
    setup(0,100);cycle(0,0);
    Servo_Update(&axis,1,0,0,0,0,8);cycle(0,8);
    assert(!m.busy&&!m.segment&&axis.control==0);
    /* Emulate perfect tracking, one and two target intervals late. */
    if(SERVO_PERIOD_US==8000U){
        setup(0,600000);
        m.max_velocity=600; m.acceleration=400; m.jerk=1000; m.snap=5000;
        cycle(0,0);cycle(0,8);
        assert(m.busy && !m.error && !(m.limit_flags & LIMIT_PDO_STEP));
    } else for(k=-1;k<=1;k+=2) {
        int lag;
        for(lag=1;lag<=2;lag++) {
            int32_t history[3]={0,0,0};
            int peak=0, maxff=0;
            setup(0,k*600000);
            m.max_velocity=600; m.acceleration=400; m.jerk=1000; m.snap=5000;
            for(i=0;i<10000 && !m.error && !m.done;i++) {
                int32_t feedback=history[i%(lag+1)];
                int32_t prev=axis.target;
                cycle(feedback,i);
                history[i%(lag+1)]=axis.target;
                if(abs(axis.target-prev)>peak) peak=abs(axis.target-prev);
                if(abs(Servo_CspFeedforwardMrpm(&axis,&m))>maxff)
                    maxff=abs(Servo_CspFeedforwardMrpm(&axis,&m));
            }
            printf("goal=%d lag=%d ticks=%u peak=%d ff=%d done=%d error=%d\n",
                   k*600000,lag,(unsigned)m.plans[m.active_plan].profile.total_ticks,peak,maxff,m.done,m.error);
            assert(m.done && !m.error && peak==100 && maxff==600000 && axis.target==k*600000);
        }
    }
    setup(0,600000);
    m.max_velocity=1801; m.acceleration=400; m.jerk=1000; m.snap=5000;
    cycle(0,0);cycle(0,8);
    assert(m.error==5 && !m.busy && (m.limit_flags & LIMIT_RPM));
    setup(0,800);m.acceleration=18001;cycle(0,0);cycle(0,8);
    assert(m.error==5 && (m.limit_flags & LIMIT_PROFILE));
    setup(0,600000);m.max_velocity=1800;m.acceleration=18000;m.jerk=180000;m.snap=1800000;
    cycle(0,0);cycle(0,8);
    assert(m.error==5 && (m.limit_flags & LIMIT_TEST_RPM) && !!(m.limit_flags & LIMIT_PDO_STEP)==(SERVO_PERIOD_US==8000U));
    assert(!(m.limit_flags & (LIMIT_RPM | LIMIT_PROFILE)));
    for(k=-1;k<=1;k+=2) {
        setup(337,k*600000000);
        m.max_velocity=600; m.acceleration=400; m.jerk=1000; m.snap=5000;
        cycle(337,0);cycle(337,8);
        assert(m.busy && !m.error && m.goal==337+k*600000000);
        setup(337+k*600000000,k);m.origin=337;
        cycle(axis.target,0);assert(m.error==2 && !m.busy);
        setup(337,k*600000001);cycle(337,0);assert(m.error==2);
        setup(337+k*600000000,337);m.origin=337;m.request=2;
        cycle(axis.target,0);assert(!m.error && m.busy);
    }
    assert(Servo_MoveTimeoutMs(0,1000)==MOVE_SETTLE_MARGIN_MS);
    assert(!Servo_MoveTimeoutMs(UINT32_MAX,UINT32_MAX));
    assert(Servo_MoveTimeoutMs(1,1001)==MOVE_SETTLE_MARGIN_MS+2);
    assert(Servo_MoveTimeoutMs(MOVE_MAX_RUNTIME_MS-MOVE_SETTLE_MARGIN_MS,1000)==MOVE_MAX_RUNTIME_MS);
    assert(!Servo_MoveTimeoutMs(MOVE_MAX_RUNTIME_MS-MOVE_SETTLE_MARGIN_MS+1,1000));
    setup(0,600000);m.max_velocity=.4f;cycle(0,0);cycle(0,8);
    assert(m.limit_flags==LIMIT_TIME && !m.busy && m.error==5);
    setup(0,3000);
    for(i=0;i<35000 && !m.done && !m.error;i++)
        cycle(axis.target,UINT32_MAX-5000U+i*(SERVO_PERIOD_US/1000U));
    assert(m.done && !m.error && axis.target==3000 && m.timeout_ms>=30000);
    printf("long move: %u us PDO, timeout %u ms, done across clock wrap\n",
           (unsigned)SERVO_PERIOD_US,(unsigned)m.timeout_ms);
    setup(0,100);cycle(0,0);
    cycle(0,8);
    assert(m.timeout_ms==m.plans[m.active_plan].profile.total_ticks*(SERVO_PERIOD_US/1000U)+MOVE_SETTLE_MARGIN_MS && !m.limit_flags);
    cycle(0,8+m.timeout_ms-1);assert(m.busy && !m.error);
    cycle(0,8+m.timeout_ms);assert(m.error==4);
    puts("PASS");
    return 0;
}
