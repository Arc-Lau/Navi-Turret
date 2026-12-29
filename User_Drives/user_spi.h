#ifndef USER_SPI_H
#define USER_SPI_H
#include "main.h"
#ifdef HAL_SPI_MODULE_ENABLED

/* 包含头文件 ----------------------------------------------------------------*/
#include "../../Core/Inc/bsp_config.h"

/* 宏定义 --------------------------------------------------------------------*/
#ifndef SPI_NUM
#define SPI_NUM                 (2)         /* SPI 通道数量 */
#endif
#define SPI_CALLBACK_NUM        (8)         /* 最大回调函数数量 */
#define SPI_SLOT_NUM            (8)         /* 挂载在单条 SPI 上的外设槽数量 */
#define SPI_QUEUE_MEMBER_NUM    (20)        /* SPI 发送队列深度 */
#define SPI_RX_RING_SIZE        (256)       /* 接收环形缓冲容量 */
#define SPI_RX_CHUNK_SIZE       (32)        /* 单次 DMA 接收分片长度 */

/* 兼容旧名 */
#define SPI_WORKING_WAYS_NUM    SPI_SLOT_NUM

/* 类型定义 ------------------------------------------------------------------*/

typedef struct SPI_DRIVES SPI_DRIVES;

/**
* @brief SPI 接收回调函数类型
* @param user_spi SPI 驱动结构体指针
*/
typedef void (*SPI_Callback)(void* user_spi);

/**
* @brief SPI 外设槽
*/
typedef struct {
    uint8_t* send_data_ptr;         /* 发送缓冲区 */
    uint16_t send_data_size;        /* 发送字节数 */
    uint8_t* rx_data_ptr;           /* 接收缓冲区 */
    uint16_t rx_data_size;          /* 接收字节数 */
    uint8_t working_state;          /* 工作状态机状态 */
    GPIO_TypeDef* cs_port;          /* 片选 GPIO 端口 */
    uint16_t cs_pin;                /* 片选 GPIO 引脚 */
} SPI_Peripheral;

/**
* @brief SPI 外设工作状态机
* @param user_spi    SPI 驱动结构体指针
* @param peripheral  外设槽指针
*/
typedef void (*SPI_WorkFn)(SPI_DRIVES* user_spi, SPI_Peripheral* peripheral);

/**
* @brief SPI 外设工作模式
*/
typedef enum {
    SEND_ONCE,                      /* 先发后收，两阶段 */
    SEND_WHEN_WORKING,              /* 发完同轮立刻收 */
    CHANGE_DATA,                    /* 全双工一次完成 */
} SPI_Running_Mode;

/**
* @brief SPI API 返回码
*/
typedef enum {
    SPI_FAULT = 0,                  /* 参数非法或 HAL 失败 */
    SPI_OK,                         /* 成功 */
    SPI_BUSY,                       /* 通道忙 */
    SPI_QUEUE_VOID,                 /* 发送队列已满 */
} SPI_Result;

/**
* @brief SPI 通道运行状态
*/
typedef enum {
    SPI_IDLE = 10,                  /* 空闲 */
    SPI_WORKING,                    /* 传输中 */
} SPI_Status;

/**
* @brief 发送队列槽
*/
typedef struct {
    uint8_t* data_ptr;
    uint16_t data_size;
} SPI_QueueSlot;

/**
* @brief 接收环形缓冲
*/
typedef struct {
    uint8_t buffer[SPI_RX_RING_SIZE];
    uint16_t read_index;
    uint16_t write_index;
} SPI_RxRing;

/**
* @brief 发送队列
*/
typedef struct {
    SPI_QueueSlot members[SPI_QUEUE_MEMBER_NUM];
    uint8_t head;                   /* 下一个写入位置 */
    uint8_t tail;                   /* 最早未完成帧 */
} SPI_Queue;

/**
* @brief SPI 外设槽（绑定工作状态机）
*/
typedef struct {
    SPI_Peripheral device;
    SPI_WorkFn work;
} SPI_Slot;

/**
* @brief SPI 驱动结构体
*/
struct SPI_DRIVES {
    SPI_HandleTypeDef* hspi;        /* SPI 硬件句柄 */
    SPI_Status Rx_status;           /* 接收状态 */
    SPI_Status Tx_status;           /* 发送状态 */
    SPI_Queue queue_tx;             /* 发送队列 */
    SPI_RxRing rx_ring;             /* 流式接收环形缓冲 */
    uint8_t rx_chunk[SPI_RX_CHUNK_SIZE]; /* 当前 DMA 接收分片 */
    uint8_t rx_stream;              /* 流式接收进行中标志 */
    uint8_t rx_resume;              /* 事务结束后恢复流式接收标志 */
    uint8_t rx_pending;             /* 有新接收数据待通知标志 */
    SPI_Callback callbacks[SPI_CALLBACK_NUM]; /* 接收回调函数数组 */
    uint8_t callbacks_num;          /* 已注册的回调函数数量 */
    SPI_Slot slots[SPI_SLOT_NUM];   /* 外设槽 */
    uint8_t slot_num;               /* 已挂载的外设槽数量 */
    GPIO_TypeDef* active_cs_port;   /* 当前事务片选端口 */
    uint16_t active_cs_pin;         /* 当前事务片选引脚 */
    uint8_t is_trx;                 /* 全双工进行中标志 */
    uint8_t cs_hold;                /* 传输完成不放片选标志 */
};

/* 兼容旧类型名 */
#define SPI_WORKING_WAYS        SPI_WorkFn
#define SPI_QUEUE               SPI_Queue
#define SPI_QUEUE_MEMBERs       SPI_QueueSlot

/* 函数声明 ------------------------------------------------------------------*/
void SPI_Init(SPI_DRIVES* user_spi, SPI_HandleTypeDef* hspi);
void SPI_Deinit(SPI_DRIVES* user_spi);

SPI_Result SPI_Send(SPI_DRIVES* user_spi, const uint8_t* data, uint16_t size);
SPI_Result SPI_Send_Str(SPI_DRIVES* user_spi, const char* str);

SPI_Result SPI_Receive(SPI_DRIVES* user_spi);
void SPI_ReceiveStop(SPI_DRIVES* user_spi);
uint16_t SPI_GetRxData(SPI_DRIVES* user_spi, uint8_t* data, uint16_t max_len);
uint16_t SPI_GetDataWithHT(SPI_DRIVES* user_spi, uint8_t* data, const char* head, const char* tail);

SPI_Result SPI_ReceiveN(SPI_DRIVES* user_spi, uint8_t* data, uint16_t size);
SPI_Result SPI_TransmitReceive(SPI_DRIVES* user_spi, const uint8_t* tx_data, uint8_t* rx_data, uint16_t size);

void SPI_CS_Low(SPI_Peripheral* peripheral);
void SPI_CS_High(SPI_Peripheral* peripheral);

void SPI_RegisterCallback(SPI_DRIVES* user_spi, SPI_Callback callback);
void SPI_Peripheral_Init(SPI_DRIVES* user_spi, SPI_Running_Mode mode,
    GPIO_TypeDef* cs_port, uint16_t cs_pin,
    uint8_t* send_data, uint16_t send_data_size,
    uint8_t* rx_data, uint16_t rx_data_size);
void SPI_QueueHandle(void);

#endif /* HAL_SPI_MODULE_ENABLED */
#endif // USER_SPI_H
