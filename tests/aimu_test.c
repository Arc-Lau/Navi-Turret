#include "../Core/Inc/aimu_filter.h"
#include <assert.h>
#include <stdio.h>
int main(void){
    AimuFilter a={0};
    for(unsigned i=0;i<2000;i++)Aimu_Update(&a,0,0,1,0,0,80,.001f);
    assert(!a.count);
    for(unsigned i=0;i<AIMU_CAL;i++)Aimu_Update(&a,0,0,1,.2f,-.3f,.75f,.001f);
    assert(a.count==AIMU_CAL);
    for(unsigned i=0;i<1000;i++)Aimu_Update(&a,0,0,1,.2f,-.3f,90.75f,.001f);
    assert(fabsf(a.yaw-90)<.05f && fabsf(a.rate-90)<.05f);
    for(unsigned i=0;i<3000;i++)Aimu_Update(&a,0,0,1,.2f,-.3f,-89.25f,.001f);
    assert(fabsf(fabsf(a.yaw)-180)<.1f);
    Aimu_Update(&a,0,0,1,0,0,0,.05f);assert(!a.count);
    puts("PASS: reject motion, static bias, yaw signs, wrap and sample loss");
}
