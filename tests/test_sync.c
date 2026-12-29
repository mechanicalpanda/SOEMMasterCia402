#include "servo_control.h"
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
static ServoPair g;
static ServoAxis a[2];
static ServoMove m[2];
static const uint32_t t0=0xfffffff0;
static void init(int x,int y)
{
    int i;
    memset(&g,0,sizeof(g)); memset(m,0,sizeof(m)); memset(a,0,sizeof(a));
    for(i=0;i<2;i++) {
        g.axis[i]=&a[i];g.move[i]=&m[i];
        a[i].target=m[i].origin=i?-100:200;
        m[i].value=i?y:x;
        a[i].step=SERVO_HOLD;a[i].control=15;m[i].armed=1;
        m[i].max_velocity=.75f;m[i].acceleration=3;m[i].jerk=30;m[i].snap=300;
    }
}
static void calculate(void)
{
    assert(g.state==PLAN_REQUESTED);
    g.state=PLAN_CALCULATING;
    Pair_Calculate(&g);
}
static void run(int x,int y)
{
    unsigned n;
    init(x,y);
    assert(Pair_Start(&g,t0));
    Pair_Step(&g,200,-100,t0+1);
    assert(!g.tick);
    calculate();
    Pair_Step(&g,200,-100,t0+2);
    assert(!g.tick);
    Pair_Publish(&g);
    n=g.path.profile.total_ticks;
    assert(n && n<20000);
    for(unsigned k=1;k<=n;k++){
        Pair_Step(&g,a[0].target,a[1].target,t0+2+k);
        assert(m[0].tick==k && m[1].tick==k && m[0].busy && m[1].busy);
        assert(labs((a[0].target-200)*y-(a[1].target+100)*x)<=(abs(x)+abs(y)+1)/2);
        assert(labs(Servo_CspFeedforwardMrpm(a,m)*y-Servo_CspFeedforwardMrpm(a+1,m+1)*x)<=abs(x)+abs(y));
        assert(labs(Servo_CspAccelerationMrpmS(a,m)*y-Servo_CspAccelerationMrpmS(a+1,m+1)*x)<=abs(x)+abs(y));
    }
    assert(a[0].target==200+x && a[1].target==-100+y && !m[0].segment && !m[1].segment);
    for(unsigned k=3;k<=453;k++){
        Pair_Step(&g,a[0].target,a[1].target+(k==252?5:0),t0+n+k);
        if(k==150) Pair_Step(&g,a[0].target,a[1].target+5,t0+n+k);
        assert(m[0].done==m[1].done && m[0].done==(k==453));
    }
    assert(g.state==PLAN_DONE && a[0].control==15 && a[1].control==15);
    printf("PASS: %+d / %+d in %u ticks, simultaneous settlement\n",x,y,n);
}
int main(void)
{
    run(800,-400);run(-337,821);run(0,800);run(80,0);
    init(0,0);assert(!Pair_Start(&g,0));
    init(1,2);m[1].origin=-MOVE_ORIGIN_WINDOW-100;assert(!Pair_Start(&g,0) && m[0].error==2);
    init(800,-400);assert(Pair_Start(&g,0));calculate();Pair_Abort(&g,6);Pair_Publish(&g);
    assert(g.state==PLAN_ERROR && !a[0].control && !a[1].control);
    init(800,-400);assert(Pair_Start(&g,0));calculate();Pair_Publish(&g);
    Pair_Step(&g,200,-95,1);assert(m[0].error==1 && m[1].error==1 && !g.tick);
    init(800,-400);assert(Pair_Start(&g,0));calculate();Pair_Publish(&g);
    Pair_Step(&g,200,-100,1);Pair_Step(&g,200,-1101,2);
    assert(m[0].error==3 && m[1].error==3 && !a[0].control && !a[1].control);
    init(800,-400);assert(Pair_Start(&g,0));Pair_Step(&g,200,-100,MOVE_PREP_TIMEOUT_MS);
    assert(m[0].error==4 && !a[0].control && !a[1].control);
    init(800,-400);assert(Pair_Start(&g,0));a[1].step=SERVO_OFF;Pair_Step(&g,200,-100,1);
    assert(m[0].error==6 && !a[0].control && !a[1].control);
    puts("PASS: limits, cancellation, start drift, following error, timeout, drive loss");
}
