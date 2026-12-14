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
int main(void)
{
    Profile4 p;
    Profile4Limits l = {1.5,5,50,1000};
    int k,i;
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
        for(i=0;i<500 && !m.done;i++){
            int32_t prev=axis.target;
            Servo_MoveUpdate(&axis,&m,prev,i*8U);
            assert(!m.error && fabs(m.plan_rpm)<=.750001);
            assert((axis.target-prev)*(k>0?1:-1)>=0 && abs(axis.target-prev)<=1);
        }
        assert(m.done && axis.target==start+k && !m.busy);
        if(k==100)printf("100 counts: %u %u %u %u total=%u snap=%f\n",
             m.profile.ticks[0],m.profile.ticks[1],m.profile.ticks[2],
             m.profile.ticks[3],m.profile.total_ticks,m.profile.snap);
    }
    /* Exercise both signs, settling, disable and completion at 8 ms. */
    for (k = -800; k <= 800; k += 1600) {
        int peak = 0;
        setup(0,k);
        for (i=0; i<1100 && !m.done; ++i) {
            int ff;
            Servo_MoveUpdate(&axis,&m,axis.target,i*8U);
            ff = Servo_CspFeedforwardMrpm(&axis,&m);
            assert(!m.error && abs(ff)<=750 && ff*k>=0);
            assert(fabs(ff - 1000.0*m.plan_rpm) <= 0.501);
            if (abs(ff)>peak) peak=abs(ff);
            if (!m.segment) assert(ff==0);
            axis.control=0;
            assert(Servo_CspFeedforwardMrpm(&axis,&m)==0);
            axis.control=15;
        }
        assert(m.done && peak==750 && Servo_CspFeedforwardMrpm(&axis,&m)==0);
    }
    setup(-94,6); m.request=2;
    for(i=0;i<500 && !m.done;i++)Servo_MoveUpdate(&axis,&m,axis.target,i*8U);
    assert(m.done && axis.target==6);
    setup(-93,200);
    for(i=0;i<500&&!m.error;i++)Servo_MoveUpdate(&axis,&m,-93,i*8U);
    assert(m.error==3&&axis.control==0&&axis.step==SERVO_OFF);
    setup(0,600001);Servo_MoveUpdate(&axis,&m,0,0);assert(m.error==2);
    setup(0,100);m.jerk=0;Servo_MoveUpdate(&axis,&m,0,0);assert(m.error==5);
    setup(0,100);m.max_velocity=.001f;Servo_MoveUpdate(&axis,&m,0,0);assert(m.error==5);
    setup(0,100);Servo_MoveUpdate(&axis,&m,0,0);Servo_MoveUpdate(&axis,&m,0,10000);
    assert(m.error==4);
    setup(0,100);Servo_MoveUpdate(&axis,&m,0,0);
    Servo_Update(&axis,1,0,0,0,0,8);Servo_MoveUpdate(&axis,&m,0,8);
    assert(!m.busy&&!m.segment&&axis.control==0);
    setup(0,600000);
    m.max_velocity=600; m.acceleration=400; m.jerk=1000; m.snap=5000;
    Servo_MoveUpdate(&axis,&m,0,0);
    assert(m.error==5 && !m.busy && axis.target==0 && m.profile.total_ticks==1014);
    assert(m.limit_flags==(LIMIT_TEST_RPM|LIMIT_PDO_STEP) && m.peak_step_counts==800);
    printf("600000 preflight: flags=0x%02X step=%.1f ticks=%u\n",
           (unsigned)m.limit_flags,m.peak_step_counts,m.profile.total_ticks);
    setup(0,-600001);Servo_MoveUpdate(&axis,&m,0,0);assert(m.error==2);
    setup(0,1);m.origin=-600000;Servo_MoveUpdate(&axis,&m,0,0);assert(m.error==2);
    setup(0,600000);Servo_MoveUpdate(&axis,&m,0,0);assert(m.limit_flags==LIMIT_TIME);
    setup(0,100);Servo_MoveUpdate(&axis,&m,0,0);
    assert(m.timeout_ms==3264 && !m.limit_flags);
    Servo_MoveUpdate(&axis,&m,0,m.timeout_ms);assert(m.error==4);
    puts("PASS");
    return 0;
}
