#include "servo_control.h"
#include <stdio.h>
#include <assert.h>
#include <math.h>

static void run(int dx,int dy,unsigned dir)
{
    ServoPair g={0};
    ServoAxis a[2]={{0}};
    ServoMove m[2]={{0}};
    double r=hypot(dx,dy),peak=0,angle=0,last=atan2(-dy,-dx);
    unsigned i,k,n;
    int sign=dir==1?1:-1;
    g.direction=dir;
    for(i=0;i<2;i++) {
        g.axis[i]=a+i;g.move[i]=m+i;
        a[i].step=SERVO_HOLD;a[i].control=15;
        a[i].target=m[i].origin=i?-325:555;
        m[i].armed=1;m[i].value=i?dy:dx;
        m[i].max_velocity=100;m[i].acceleration=200;
        m[i].jerk=2000;m[i].snap=20000;
    }
    if(!dx && !dy) {assert(!Pair_Start(&g,1));return;}
    assert(Pair_Start(&g,1));
    g.state=PLAN_CALCULATING;Pair_Calculate(&g);Pair_Publish(&g);
    if(dx==310000000) {
        Pair_Step(&g,555,-325,2);assert(g.state==PLAN_ERROR && m[0].error==5 && !g.tick);
        return;
    }
    n=g.path.profile.total_ticks;
    assert(n>32 && n<100000 && !g.path.limit_flags);
    for(k=1;k<=n;k++) {
        double x,y,d,e,ang;
        Profile4State s,xy[2];
        const int signs[]={0,1,0,-1,0,-1,0,1,0,-1,0,1,0,1,0,-1};
        unsigned seg=Profile4_Sample(&g.path.profile,k,&s);
        double snap[2];
        Circle_Project(&g.circle,&s,signs[seg]*g.path.profile.snap,xy,snap);
        Pair_Step(&g,a[0].target,a[1].target,k+1);
        assert(m[0].busy && m[1].busy && m[0].tick==k && m[1].tick==k);
        x=a[0].target-555-dx;y=a[1].target+325-dy;
        e=fabs(hypot(x,y)-r);if(e>peak) peak=e;
        assert(e<=0.707107);
        ang=atan2(y,x);d=ang-last;last=ang;
        angle+=atan2(sin(d),cos(d));
        for(i=0;i<2;i++) {
            double scale=SERVO_CPR/60;
            assert(fabs(xy[i].velocity)<=100*scale && fabs(xy[i].acceleration)<=200*scale);
            assert(fabs(xy[i].jerk)<=2000*scale && fabs(snap[i])<=20000*scale);
            assert(fabs(Servo_CspFeedforwardMrpm(a+i,m+i)-xy[i].velocity*1000/scale)<0.52);
            assert(fabs(Servo_CspAccelerationMrpmS(a+i,m+i)-xy[i].acceleration*1000/scale)<0.51);
        }
        if(k==n/2) {
            assert(fabs(x-dx)<8 && fabs(y-dy)<8);
            assert(x*xy[0].acceleration+y*xy[1].acceleration<0);
            assert((x*xy[1].velocity-y*xy[0].velocity)*sign>0);
        }
    }
    assert(fabs(angle-sign*6.283185307179586)<1e-7);
    assert(a[0].target==555 && a[1].target==-325);
    for(k=0;k<202;k++) Pair_Step(&g,555,-325,n+k+2);
    assert(m[0].done && m[1].done && a[0].control==15 && a[1].control==15);
    printf("PASS circle (%d,%d) direction %u ticks %u max rounding %.5f counts\n",dx,dy,dir,n,peak);
}
int main(void) {
    CircleGeometry g={{4,3},5,1};
    assert(!Circle_Fits(&g,0,INT32_MAX-5,0,0,50,50));
    assert(!Circle_Fits(&g,1,25,0,1,50,30));
    run(-1000,0,1);run(-1000,0,2);run(300,400,1);run(0,-800,2);
    run(310000000,0,1);run(0,0,1);
    return 0;
}
