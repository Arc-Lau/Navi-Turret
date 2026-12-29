#ifndef USER_DJI_BUS_H
#define USER_DJI_BUS_H
#include "main.h"
#ifdef HAL_UART_MODULE_ENABLED

/* 包含头文件 ----------------------------------------------------------------*/
#include "../../Core/Inc/bsp_config.h"

/* 宏定义 --------------------------------------------------------------------*/
#define DBUS_MAX_LEN      (64)
#define DBUS_BUF_LEN      (18)

/* 类型定义 ------------------------------------------------------------------*/
/**
* @brief 大疆遥控器数据结构体
*/
typedef struct {
    UART_HandleTypeDef* huart;   /* UART 硬件句柄 */
    uint8_t is_update;           /* 数据更新标志 */
    int16_t ch0;                 /* 通道 0 数据 右手水平 (-660 ~ 660) */
    int16_t ch1;                 /* 通道 1 数据 右手垂直 (-660 ~ 660) */
    int16_t ch2;                 /* 通道 2 数据 左手水平 (-660 ~ 660) */
    int16_t ch3;                 /* 通道 3 数据 左手垂直 (-660 ~ 660) */
    volatile int16_t roll;       /* 拨轮数据 */
    volatile uint32_t frame_ms;  /* 最近一帧 DBUS 接收时刻 */
    volatile uint8_t dial_ready; /* 上电或断流后等拨轮回中 */
    uint8_t sw1;                 /* 左侧开关状态 */
    uint8_t sw2;                 /* 右侧开关状态 */
    //虚拟遥控器数据暂存结构体编号
    uint8_t remote_num;
} DBUS_DRIVES;

/* 函数声明 ------------------------------------------------------------------*/
void DBUS_Init(DBUS_DRIVES* user_dbus, UART_HandleTypeDef* huart);
void DBUS_Handler(const UART_HandleTypeDef* huart);
int16_t DBUS_SpinCommand(const DBUS_DRIVES *remote);

#endif /* HAL_UART_MODULE_ENABLED */
#endif //USER_DJI_BUS_H
