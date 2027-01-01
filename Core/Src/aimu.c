#include "bsp.h"
#include "aimu.h"
#include "aimu_filter.h"
#include <string.h>

static SPI_HandleTypeDef spi;
static AimuFilter filter;
static uint32_t last_cycle,last_tick;
static int16_t temperature;
static uint8_t online;
static volatile uint32_t tick,edge;
static volatile uint8_t pending;
volatile uint32_t aimu_drops,aimu_faults,aimu_samples;

static int transfer(uint8_t *tx,uint8_t *rx,unsigned n){
    HAL_GPIO_WritePin(GPIOF,GPIO_PIN_6,GPIO_PIN_RESET);
    HAL_StatusTypeDef ok=HAL_SPI_TransmitReceive(&spi,tx,rx,n,1);
    HAL_GPIO_WritePin(GPIOF,GPIO_PIN_6,GPIO_PIN_SET);
    return ok==HAL_OK;
}
static int reg(uint8_t addr,uint8_t value){
    uint8_t tx[2]={addr,value},rx[2];
    return transfer(tx,rx,2) && (!(addr&128)||rx[1]==value);
}
void Aimu_Init(void){
    __HAL_RCC_GPIOF_CLK_ENABLE();__HAL_RCC_SPI5_CLK_ENABLE();
    GPIO_InitTypeDef pin={.Pin=GPIO_PIN_6,.Mode=GPIO_MODE_OUTPUT_PP,.Speed=GPIO_SPEED_FREQ_VERY_HIGH};
    HAL_GPIO_WritePin(GPIOF,GPIO_PIN_6,GPIO_PIN_SET);HAL_GPIO_Init(GPIOF,&pin);
    pin.Pin=GPIO_PIN_7|GPIO_PIN_8|GPIO_PIN_9;pin.Mode=GPIO_MODE_AF_PP;pin.Alternate=GPIO_AF5_SPI5;
    HAL_GPIO_Init(GPIOF,&pin);
    spi.Instance=SPI5;
    spi.Init=(SPI_InitTypeDef){.Mode=SPI_MODE_MASTER,.Direction=SPI_DIRECTION_2LINES,
        .DataSize=SPI_DATASIZE_8BIT,.CLKPolarity=SPI_POLARITY_HIGH,.CLKPhase=SPI_PHASE_2EDGE,
        .NSS=SPI_NSS_SOFT,.BaudRatePrescaler=SPI_BAUDRATEPRESCALER_128,
        .FirstBit=SPI_FIRSTBIT_MSB,.CRCPolynomial=10};
    CoreDebug->DEMCR|=CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL|=DWT_CTRL_CYCCNTENA_Msk;
    if(HAL_SPI_Init(&spi)!=HAL_OK)return;
    HAL_Delay(100);
    if(!reg(0xf5,0x70)||!reg(0x6b,0x80))return;
    HAL_Delay(100);
    static const uint8_t cfg[][2]={{0x6b,1},{0x6a,0x10},{0x19,0},{0x1a,1},
        {0x1b,0x18},{0x1c,0x10},{0x1d,3},{0x38,1}};
    for(unsigned i=0;i<sizeof cfg/sizeof cfg[0];i++){
        if(!reg(cfg[i][0],cfg[i][1]))return;
        HAL_Delay(1);
        if(!reg(cfg[i][0]|128,cfg[i][1]))return;
    }
    spi.Init.BaudRatePrescaler=SPI_BAUDRATEPRESCALER_16;
    online=HAL_SPI_Init(&spi)==HAL_OK;
}
// Use the incoming chassis epoch, never compare the two boards' uptime values.
void Aimu_Epoch(uint32_t stamp){
    if(pending)++aimu_drops;
    tick=stamp;edge=DWT->CYCCNT;pending=1;
}
static int16_t be(const uint8_t *p){return (int16_t)((p[0]<<8)|p[1]);}
static void sample(uint32_t cycle){
    uint8_t tx[16]={0xba},rx[16];
    if(!transfer(tx,rx,16)||rx[1]==255){aimu_faults++;return;}
    if(!(rx[1]&1))return;
    uint32_t now=HAL_GetTick();
    float dt=now-last_tick>10?1.0f:(float)(cycle-last_cycle)/SystemCoreClock;
    last_cycle=cycle;last_tick=now;
    float temp=be(rx+8)/333.87f+21;
    if(temp < -40 || temp>85){filter=(AimuFilter){0};aimu_faults++;return;}
    temperature=(int16_t)(temp*100);
    Aimu_Update(&filter,be(rx+2)/4096.f,be(rx+4)/4096.f,be(rx+6)/4096.f,
        be(rx+10)/16.4f,be(rx+12)/16.4f,be(rx+14)/16.4f,dt);
    ++aimu_samples;
}
void Aimu_Poll(void){
    static uint32_t check;
    static uint8_t seq;
    uint32_t cycle=DWT->CYCCNT;
    if(online && cycle-check>=SystemCoreClock/4000U){check=cycle;sample(cycle);}
    if(!pending)return;
    // A periodic remote frame can occupy a mailbox at every epoch. Retry
    // in the main loop for up to 1 ms without delaying any control frame.
    if(HAL_CAN_GetTxMailboxesFreeLevel(user_can_2.hcan)!=3 &&
       DWT->CYCCNT-edge<SystemCoreClock/1000U)return;
    uint32_t mask=__get_PRIMASK();__disable_irq();
    uint32_t stamp=tick,ref=edge;pending=0;
    __set_PRIMASK(mask);
    if(DWT->CYCCNT-ref>SystemCoreClock/500U){aimu_drops++;return;}
    uint8_t flags=online && aimu_samples && HAL_GetTick()-last_tick<=3 ? 1:0;
    if(flags && filter.count==AIMU_CAL)flags|=2;
    float yaw=0;
    int16_t speed=0;
    if(flags&2){
        // Project to receipt of 0x202, with residual bus latency left for validation.
        yaw=filter.yaw+filter.rate*((int32_t)(ref-last_cycle)/(float)SystemCoreClock);
        if(yaw>180)yaw-=360;
        if(yaw< -180)yaw+=360;
        speed=(int16_t)(fmaxf(-3200,fminf(3200,filter.rate))*10);
    }
    uint8_t a[8],b[8];
    memcpy(a,&yaw,4);memcpy(a+4,&stamp,4);
    memcpy(b,&speed,2);memcpy(b+2,&temperature,2);memcpy(b+4,&stamp,2);
    b[6]=flags;b[7]=++seq;
    // Keep one mailbox available for the existing remote frame.
    __disable_irq();
    if(HAL_CAN_GetTxMailboxesFreeLevel(user_can_2.hcan)==3){
        CAN_Send(&user_can_2,0x207,a,8);
        CAN_Send(&user_can_2,0x208,b,8);
    }else ++aimu_drops;
    __set_PRIMASK(mask);
}
