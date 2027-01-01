// Host simulation only. No actual HAL, CAN or serial device is used.
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "../../NaviCan.h"
#include "../User_Drives/User_remote/ndj6.h"
#define USER_BSP_H
#define __MAIN_H
#define USER_UART_H
#define NAVI_KUST_RECEIVER 1
#define HAL_UART_MODULE_ENABLED
#define UART_CALLBACK_NUM 8
#define UART_BUFFER_SIZE 128
#define HAL_UART_STATE_READY 1
#define HAL_OK 0
#define UART_IDLE 0
#define CAN_ID_STD 0
#define CAN_RTR_DATA 0
#define __get_PRIMASK() 0
#define __disable_irq() ((void)0)
#define __set_PRIMASK(x) ((void)(x))
#define __HAL_DMA_DISABLE_IT(x,y) ((void)0)
#define HAL_UARTEx_ReceiveToIdle_DMA(p,b,n) ((void)b,0)
#define Queue_IsEmpty(q) 1
typedef struct { int RxState; void *hdmatx; } UART_HandleTypeDef;
typedef struct {
    UART_HandleTypeDef *huart;
    int status, callback_num, is_buffer_a, rx_ringBuffer;
    uint8_t rx_buffer_a[128], rx_buffer_b[128];
    void (*receive)(void *);
} UART_DRIVES;
static UART_HandleTypeDef port = {0,&port};
static UART_DRIVES PC_uart = {.huart=&port};
static uint8_t input[16], output[16];
static uint32_t clock_ms;
static uint32_t HAL_GetTick(void) {return clock_ms;}
static void UART_Send(UART_DRIVES *u,const char *p,uint16_t len) {
    assert(u == &PC_uart && len == 16);
    memcpy(output,p,16);
}
static int RingBuffer_GetLength(int *n) {return *n;}
static int UART_GetDataWithLen(UART_DRIVES *u,uint8_t *buf,int n) {
    memcpy(buf,input,n);
    u->rx_ringBuffer=0;
    return n;
}
static void UART_RegisterCallback(UART_DRIVES *u,void (*cb)(void*)) {u->receive=cb;}
typedef struct {unsigned StdId,IDE,RTR,DLC; uint8_t Data[8];} CanRxMsg_t;
typedef struct {CanRxMsg_t rx_msg;} CAN_DRIVES;
#define CAN_RegisterCallback(bus,fn) ((void)fn)
enum {OpenLoop_current, Rotor_angle, Rotor_speed};
typedef struct {int control_mode, fdb_id; float target, angle, speed;} DJI_MOTOR_DRIVES;
static DJI_MOTOR_DRIVES TP_M2006,LW_M3508,RW_M3508,PICH_GM6020;
#define DJI_Motor_Get_Angle(m) ((m)->angle)
#define DJI_Motor_Get_Speed(m) ((m)->speed)
#define DJI_Motor_Set_State(m,v) ((m)->target=(v))
struct {NDJ6_Input input; int is_update;} dji_user_dbus;
struct {int spin,chassis_x,chassis_y,yaw,pitch;} virtual_user_remote;
void shoot_heat_reset(float a,int b,float c) {(void)a;(void)b;(void)c;}
int shoot_heat_control(void) {return 1;}
#include "../../KUST-Target-Car/chassis/User_Drives/Src/user_esp32.c"
#include "../Core/Src/kust_receiver.c"

int main(void) {
    Kust_Init();
    for (unsigned i=1;i<=20;i++) {
        clock_ms=i*5;
        kt_pack(input,KT_ANGLE,i,clock_ms,(35000+i*100)%36000,0);
        PC_uart.rx_ringBuffer=16;
        PC_uart.receive(&PC_uart);
        Kust_Loop();
        Kust_Control(0);
        assert(!commands && !TP_M2006.target && !LW_M3508.target && !RW_M3508.target);
    }
    assert(kust_aim.valid && fabsf(kust_aim.speed_dps-200)<0.01f);
    assert(kt_valid(output,KT_REPORT) && kt_u16(output+4)==20);
    assert(kt_u16(output+12)==(KT_RX_OK|KT_PREDICTING));
    PC_uart.rx_ringBuffer=16;
    PC_uart.receive(&PC_uart);
    assert(link_rx.rejected==1);
    input[11]^=1;
    PC_uart.rx_ringBuffer=16;
    PC_uart.receive(&PC_uart);
    assert(link_rx.parser.bad==1);
    clock_ms+=36;
    Kust_Loop();
    assert(!kust_aim.valid && !kust_aim.fresh);
#if KUST_ENABLE_FEED
    clock_ms=evaluated=600;
    dji_user_dbus.is_update=1;
    dji_user_dbus.input=(NDJ6_Input){.sw1=NDJ6_MID,.sw2=NDJ6_UP,.ready=1,.frame_ms=600};
    for(int i=0;i<5;i++){seen[i]=1;updated[i]=600;}
    ESP32_AIM good={.fresh=1,.valid=1};
    round_tick(0,good,600);
    dji_user_dbus.input.roll=-100;
    round_tick(0,good,600);
    assert(phase==SEEK);
    dji_user_dbus.input.roll=0;
    round_tick(0,good,601);
    assert(flags==KT_ABORT && !TP_M2006.target);
    dji_user_dbus.input.roll=-100;
    round_tick(0,good,602);
    assert(phase==STOPPED);
    phase=READY;
    updated[4]=500;
    round_tick(0,good,603);
    assert(phase==STOPPED && flags==KT_ABORT);
    phase=READY;
    updated[4]=600;
    round_tick(0,good,604);
    assert(phase==STOPPED && !commands);
#endif
    puts("KUST receiver simulation passed");
}
