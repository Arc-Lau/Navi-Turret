#pragma once
#include <math.h>
#include <stdint.h>
typedef struct {
    float bias[3], w,x,y,z, yaw,rate;
    unsigned count;
} AimuFilter;
#define AIMU_CAL 1500U
static inline void Aimu_Update(AimuFilter *p,float ax,float ay,float az,
                                float gx,float gy,float gz,float dt) {
    const float k=0.01745329252f;
    float norm=ax*ax+ay*ay+az*az;
    if(dt>0.010f || fabsf(gx)>1980 || fabsf(gy)>1980 || fabsf(gz)>1980){
        *p=(AimuFilter){0};return;
    }
    if(p->count<AIMU_CAL){
        if(norm<.90f || norm>1.10f || gx*gx+gy*gy+gz*gz>9){
            *p=(AimuFilter){0};return;
        }
        unsigned n=++p->count;
        p->bias[0]+=(gx-p->bias[0])/n;
        p->bias[1]+=(gy-p->bias[1])/n;
        p->bias[2]+=(gz-p->bias[2])/n;
        if(n==AIMU_CAL){
            float r=.5f*atan2f(ay,az), b=.5f*atan2f(-ax,sqrtf(ay*ay+az*az));
            p->w=cosf(r)*cosf(b);p->x=sinf(r)*cosf(b);
            p->y=cosf(r)*sinf(b);p->z=-sinf(r)*sinf(b);
        }
        return;
    }
    float w=p->w,x=p->x,y=p->y,z=p->z;
    gx=(gx-p->bias[0])*k;gy=(gy-p->bias[1])*k;gz=(gz-p->bias[2])*k;
    // Accelerometer supplies roll and pitch only. Reject high linear acceleration.
    if(norm>.90f && norm<1.10f){
        float u=2*(x*z-w*y),v=2*(y*z+w*x),h=1-2*(x*x+y*y);
        float gain=1.2f/sqrtf(norm);
        gx+=gain*(ay*h-az*v);gy+=gain*(az*u-ax*h);gz+=gain*(ax*v-ay*u);
    }
    float d=.5f*dt;
    p->w-=d*(x*gx+y*gy+z*gz);p->x+=d*(w*gx+y*gz-z*gy);
    p->y+=d*(w*gy+z*gx-x*gz);p->z+=d*(w*gz+x*gy-y*gx);
    float inv=1/sqrtf(p->w*p->w+p->x*p->x+p->y*p->y+p->z*p->z);
    w=p->w*=inv;x=p->x*=inv;y=p->y*=inv;z=p->z*=inv;
    float a=2*(w*z+x*y),b=1-2*(y*y+z*z);
    float cp2=a*a+b*b;
    if(cp2<.04f){*p=(AimuFilter){0};return;}
    p->yaw=atan2f(a,b)/k;
    p->rate=(2*(w*x+y*z)*gy+(1-2*(x*x+y*y))*gz)/(cp2*k);
}
