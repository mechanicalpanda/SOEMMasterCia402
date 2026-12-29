#ifndef XY_INTERPOLATOR_H
#define XY_INTERPOLATOR_H
#include "profile4.h"
#ifdef __cplusplus
extern "C" {
#endif
typedef struct {
    double center[2], radius;
    int sign;
} CircleGeometry;
/* Center relative to the held start. Direction 1 CCW, 2 CW. */
int Circle_Plan(Profile4 *p,CircleGeometry *g,const int32_t offset[2],
                unsigned direction,double dt,const Profile4Limits *limits);
int Circle_Fits(const CircleGeometry *g,unsigned axis,int32_t start,int32_t origin,
                int known,int32_t travel,int32_t window);
/* Optional snap output also enables jerk calculation for desktop previews. */
void Circle_Project(const CircleGeometry *g,const Profile4State *s,
                    double snap,Profile4State xy[2],double *snapXY);
#ifdef __cplusplus
}
#endif
#endif
