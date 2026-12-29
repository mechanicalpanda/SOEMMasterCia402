#include "interpolator.h"
#include <math.h>

int Circle_Fits(const CircleGeometry *g,unsigned axis,int32_t start,int32_t origin,
                int known,int32_t travel,int32_t window)
{
    double c=start+g->center[axis],r=g->radius;
    return fabs(g->center[axis])+r<=travel && c-r>=INT32_MIN && c+r<=INT32_MAX &&
           (!known || fabs(c-origin)+r<=window);
}

int Circle_Plan(Profile4 *p,CircleGeometry *g,const int32_t offset[2],
                unsigned direction,double dt,const Profile4Limits *limits)
{
    unsigned i;
    double r,arc;
    Profile4Limits l=*limits;
    g->center[0]=offset[0];g->center[1]=offset[1];
    g->sign=direction==1?1:-1;
    r=g->radius=sqrt((double)offset[0]*offset[0]+(double)offset[1]*offset[1]);
    if(!(r>=1 && dt>0) || (direction!=1 && direction!=2)) return 0;
    arc=6.2831853071795864769*r;
    if(l.velocity>arc/(32*dt)) l.velocity=arc/(32*dt);
    /* Bound Cartesian derivatives using peaks of the quantized arc profile.
       Slowing time by k scales derivative n by k^n. Recheck after rounding. */
    for(i=0;i<8;i++) {
        double u,b,c,s,j,a,v,w,A,J,S,k,h;
        if(!Profile4_Plan(p,arc,dt,&l)) return 0;
        u=p->ticks[0]*dt;b=p->ticks[1]*dt;c=p->ticks[2]*dt;
        s=fabs(p->snap);j=s*u;a=j*(u+b);v=a*(2*u+b+c);
        w=v/r;
        A=a+v*w;
        J=j+3*w*a+v*w*w;
        S=s+4*w*j+3*a*a/r+6*w*w*a+v*w*w*w;
        if(A<=limits->acceleration && J<=limits->jerk && S<=limits->snap) return 1;
        k=sqrt(limits->acceleration/A);
        h=pow(limits->jerk/J,1.0/3.0);if(h<k) k=h;
        h=sqrt(sqrt(limits->snap/S));if(h<k) k=h;
        k*=0.99;
        l.velocity*=k;l.acceleration*=k*k;l.jerk*=k*k*k;l.snap*=k*k*k*k;
    }
    return 0;
}

void Circle_Project(const CircleGeometry *g,const Profile4State *s,
                    double snap,Profile4State xy[2],double *snapXY)
{
    double r=g->radius,theta=g->sign*s->position/r;
    double c=cos(theta),b=sin(theta),x=g->center[0],y=g->center[1];
    double nx=(-x*c+y*b)/r,ny=(-x*b-y*c)/r;
    double v=s->velocity,w=v/r,a=s->acceleration;
    unsigned i;
    for(i=0;i<2;i++) {
        double n=i?ny:nx,t=g->sign*(i?nx:-ny);
        xy[i].position=g->center[i]+r*n;
        xy[i].velocity=t*v;
        xy[i].acceleration=t*a-n*v*w;
        xy[i].jerk=0;
        if(snapXY) {
            xy[i].jerk=t*(s->jerk-v*w*w)-n*3*w*a;
            snapXY[i]=t*(snap-6*w*w*a)+n*(v*w*w*w-4*w*s->jerk-3*a*a/r);
        }
    }
}
