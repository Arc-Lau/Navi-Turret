#include "../../Core/Inc/bsp.h"
#ifdef HAL_SPI_MODULE_ENABLED

/* 包含头文件 ----------------------------------------------------------------*/
#include "../user_spi.h"
#include <string.h>
#include <stdlib.h>

/* 私有变量 ------------------------------------------------------------------*/
static SPI_DRIVES *spi_drives[SPI_NUM];
static uint8_t spi_num = 0;
static uint8_t is_init_loop_event_sign = 0;

/* 私有函数 ------------------------------------------------------------------*/
static SPI_DRIVES* SPI_Find(SPI_HandleTypeDef* hspi);
static uint32_t SPI_Lock(void);
static void SPI_Unlock(uint32_t primask);
static void SPI_PauseStream(SPI_DRIVES* user_spi);
static void SPI_ResumeStream(SPI_DRIVES* user_spi);

static void SPI_Queue_Init(SPI_Queue* queue);
static void SPI_Queue_FreeSlot(SPI_QueueSlot* slot);
static int  SPI_Queue_Push(SPI_Queue* queue, uint8_t tail_busy, const uint8_t* data, uint16_t size);
static void SPI_Queue_Flush(SPI_Queue* queue);

static void SPI_CS_GPIO_Init(GPIO_TypeDef* port, uint16_t pin);
static void SPI_CS_Deassert_Active(SPI_DRIVES* user_spi);
static void SPI_Notify(SPI_DRIVES* user_spi);
static void SPI_KickTx(SPI_DRIVES* user_spi);
static void SPI_AbortXfer(SPI_DRIVES* user_spi);

static void     SPI_RxRing_Clear(SPI_RxRing* ring);
static uint16_t SPI_RxRing_Length(const SPI_RxRing* ring);
static void     SPI_RxRing_Put(SPI_RxRing* ring, const uint8_t* data, uint16_t length);
static uint8_t  SPI_RxRing_At(const SPI_RxRing* ring, uint16_t index);
static uint16_t SPI_RxRing_Get(SPI_RxRing* ring, uint8_t* data, uint16_t max_len);
static uint16_t SPI_RxRing_GetWithHT(SPI_RxRing* ring, uint8_t* data, const char* head, const char* tail);

static void SPI_Work_SendOnce(SPI_DRIVES* user_spi, SPI_Peripheral* peripheral);
static void SPI_Work_SendWhenWorking(SPI_DRIVES* user_spi, SPI_Peripheral* peripheral);
static void SPI_Work_ChangeData(SPI_DRIVES* user_spi, SPI_Peripheral* peripheral);

/**
* @brief 进入临界区（关中断）
* @return 保存的 PRIMASK
*/
static uint32_t SPI_Lock(void) {
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    return primask;
}

/**
* @brief 退出临界区
* @param primask  SPI_Lock 返回的现场
*/
static void SPI_Unlock(uint32_t primask) {
    __set_PRIMASK(primask);
}

/**
* @brief 让出总线：停止流式接收并释放 DMA 在飞分片
* @param user_spi  SPI 驱动结构体指针
* @note  仅作用于流式模式，置 rx_resume 以便事务结束后恢复
*/
static void SPI_PauseStream(SPI_DRIVES* user_spi) {
    if (user_spi == NULL || (!user_spi->rx_stream && !user_spi->rx_resume))
        return;

    uint32_t p = SPI_Lock();
    if (user_spi->rx_stream)
        user_spi->rx_resume = 1;
    user_spi->rx_stream = 0;
    SPI_Unlock(p);

    if (user_spi->Rx_status == SPI_WORKING && !user_spi->is_trx) {
        if (user_spi->hspi != NULL)
            HAL_SPI_Abort(user_spi->hspi);
        p = SPI_Lock();
        user_spi->Rx_status = SPI_IDLE;
        SPI_Unlock(p);
    }
}

/**
* @brief 总线空闲后恢复流式接收
* @param user_spi  SPI 驱动结构体指针
* @note  有外设槽时不自动恢复；启动失败保留标记下轮重试
*/
static void SPI_ResumeStream(SPI_DRIVES* user_spi) {
    if (user_spi == NULL || !user_spi->rx_resume)
        return;
    if (user_spi->slot_num > 0) {
        user_spi->rx_resume = 0;
        return;
    }
    if (user_spi->Tx_status != SPI_IDLE || user_spi->Rx_status != SPI_IDLE)
        return;
    if (SPI_Receive(user_spi) == SPI_OK)
        user_spi->rx_resume = 0;
}

/**
* @brief 按 HAL 句柄查找已注册的 SPI 驱动实例
* @param hspi  HAL SPI 句柄
* @return 匹配的实例指针，未找到返回 NULL
*/
static SPI_DRIVES* SPI_Find(SPI_HandleTypeDef* hspi) {
    for (uint8_t i = 0; i < spi_num; i++) {
        if (spi_drives[i]->hspi == hspi)
            return spi_drives[i];
    }
    return NULL;
}

/**
* @brief 配置片选 GPIO 为推挽输出，初始为高（未选中）
* @param port  GPIO 端口
* @param pin   GPIO 引脚
*/
static void SPI_CS_GPIO_Init(GPIO_TypeDef* port, uint16_t pin) {
    GPIO_InitTypeDef gpio = {0};
    if (port == NULL) return;

    if (port == GPIOA)      __HAL_RCC_GPIOA_CLK_ENABLE();
    else if (port == GPIOB) __HAL_RCC_GPIOB_CLK_ENABLE();
    else if (port == GPIOC) __HAL_RCC_GPIOC_CLK_ENABLE();
    else if (port == GPIOD) __HAL_RCC_GPIOD_CLK_ENABLE();

    HAL_GPIO_WritePin(port, pin, GPIO_PIN_SET);
    gpio.Pin = pin;
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(port, &gpio);
}

/**
* @brief 释放当前事务的片选
* @param user_spi  SPI 驱动结构体指针
*/
static void SPI_CS_Deassert_Active(SPI_DRIVES* user_spi) {
    if (user_spi->active_cs_port != NULL) {
        HAL_GPIO_WritePin(user_spi->active_cs_port, user_spi->active_cs_pin, GPIO_PIN_SET);
        user_spi->active_cs_port = NULL;
        user_spi->active_cs_pin = 0;
    }
}

/**
* @brief 依次调用已注册的接收就绪回调
* @param user_spi  SPI 驱动结构体指针
*/
static void SPI_Notify(SPI_DRIVES* user_spi) {
    for (uint8_t i = 0; i < user_spi->callbacks_num; i++)
        user_spi->callbacks[i](user_spi);
}

/**
* @brief 清空接收环形缓冲
* @param ring  接收环形缓冲
*/
static void SPI_RxRing_Clear(SPI_RxRing* ring) {
    ring->read_index = 0;
    ring->write_index = 0;
}

/**
* @brief 计算环形缓冲中未读数据长度
* @param ring  接收环形缓冲
* @return 未读字节数
*/
static uint16_t SPI_RxRing_Length(const SPI_RxRing* ring) {
    return (uint16_t)((ring->write_index + SPI_RX_RING_SIZE - ring->read_index) % SPI_RX_RING_SIZE);
}

/**
* @brief 向接收环形缓冲写入一段数据
* @param ring    接收环形缓冲
* @param data    源数据
* @param length  字节数
* @note  空间不足时整段丢弃，避免撕裂半帧
*/
static void SPI_RxRing_Put(SPI_RxRing* ring, const uint8_t* data, uint16_t length) {
    if (data == NULL || length == 0)
        return;
    if ((uint16_t)(SPI_RX_RING_SIZE - SPI_RxRing_Length(ring)) < length)
        return;

    uint16_t w = ring->write_index;
    if (w + length < SPI_RX_RING_SIZE) {
        memcpy(ring->buffer + w, data, length);
        ring->write_index = (uint16_t)(w + length);
    } else {
        uint16_t first = (uint16_t)(SPI_RX_RING_SIZE - w);
        memcpy(ring->buffer + w, data, first);
        memcpy(ring->buffer, data + first, (uint16_t)(length - first));
        ring->write_index = (uint16_t)(length - first);
    }
}

/**
* @brief 读取环形缓冲中相对 read_index 的第 index 个字节
* @param ring   接收环形缓冲
* @param index  相对偏移
* @return 该位置的字节
*/
static uint8_t SPI_RxRing_At(const SPI_RxRing* ring, uint16_t index) {
    return ring->buffer[index % SPI_RX_RING_SIZE];
}

/**
* @brief 按到达顺序从环形缓冲取出原始数据
* @param ring      接收环形缓冲
* @param data      数据缓冲区
* @param max_len   最多取多少字节
* @return 实际取出的字节数
*/
static uint16_t SPI_RxRing_Get(SPI_RxRing* ring, uint8_t* data, uint16_t max_len) {
    uint16_t len = SPI_RxRing_Length(ring);
    if (len > max_len)
        len = max_len;
    for (uint16_t i = 0; i < len; i++)
        data[i] = SPI_RxRing_At(ring, (uint16_t)(ring->read_index + i));
    ring->read_index = (uint16_t)((ring->read_index + len) % SPI_RX_RING_SIZE);
    return len;
}

/**
* @brief 根据帧头和帧尾从环形缓冲取出一帧
* @param ring  接收环形缓冲
* @param data  数据缓冲区
* @param head  帧头字符串
* @param tail  帧尾字符串
* @return 获取的数据长度（含头尾），0 表示无完整帧
* @note  帧头前的脏数据一并丢弃
*/
static uint16_t SPI_RxRing_GetWithHT(SPI_RxRing* ring, uint8_t* data, const char* head, const char* tail) {
    if (data == NULL || head == NULL || tail == NULL)
        return 0;

    const uint16_t buff_len = SPI_RxRing_Length(ring);
    const uint16_t head_len = (uint16_t)strlen(head);
    const uint16_t tail_len = (uint16_t)strlen(tail);

    if (head_len == 0 || tail_len == 0)
        return 0;
    if (buff_len < (uint16_t)(head_len + tail_len))
        return 0;

    for (uint16_t start = 0; start + head_len + tail_len <= buff_len; start++) {
        uint16_t abs = (uint16_t)((ring->read_index + start) % SPI_RX_RING_SIZE);

        uint8_t head_match = 1;
        for (uint16_t i = 0; i < head_len; i++)
            head_match &= (SPI_RxRing_At(ring, (uint16_t)(abs + i)) == (uint8_t)head[i]);
        if (!head_match)
            continue;

        for (uint16_t t = head_len; t + tail_len <= (uint16_t)(buff_len - start); t++) {
            uint8_t tail_match = 1;
            for (uint16_t i = 0; i < tail_len; i++)
                tail_match &= (SPI_RxRing_At(ring, (uint16_t)(abs + t + i)) == (uint8_t)tail[i]);
            if (!tail_match)
                continue;

            const uint16_t frame_len = (uint16_t)(t + tail_len);

            for (uint16_t i = 0; i < frame_len; i++)
                data[i] = SPI_RxRing_At(ring, (uint16_t)(abs + i));

            ring->read_index = (uint16_t)((ring->read_index + start + frame_len) % SPI_RX_RING_SIZE);
            return frame_len;
        }
    }
    return 0;
}

/**
* @brief 初始化发送队列，释放全部槽位并复位 head/tail
* @param queue  发送队列
*/
static void SPI_Queue_Init(SPI_Queue* queue) {
    for (int i = 0; i < SPI_QUEUE_MEMBER_NUM; i++)
        SPI_Queue_FreeSlot(&queue->members[i]);
    queue->head = 0;
    queue->tail = 0;
}

/**
* @brief 释放单个队列槽的缓冲
* @param slot  队列槽
*/
static void SPI_Queue_FreeSlot(SPI_QueueSlot* slot) {
    free(slot->data_ptr);
    slot->data_ptr = NULL;
    slot->data_size = 0;
}

/**
* @brief 冲刷整条发送队列
* @param queue  发送队列
*/
static void SPI_Queue_Flush(SPI_Queue* queue) {
    while (queue->head != queue->tail) {
        SPI_Queue_FreeSlot(&queue->members[queue->tail]);
        queue->tail = (queue->tail + 1) % SPI_QUEUE_MEMBER_NUM;
    }
}

/**
* @brief 向发送队列压入一帧（内部 malloc 拷贝）
* @param queue      发送队列
* @param tail_busy  tail 是否被 DMA 占用
* @param data       待拷贝的数据
* @param size       字节数
* @return 0 成功，-1 失败
*/
static int SPI_Queue_Push(SPI_Queue* queue, uint8_t tail_busy, const uint8_t* data, uint16_t size) {
    if (data == NULL || size == 0)
        return -1;

    uint8_t next = (queue->head + 1) % SPI_QUEUE_MEMBER_NUM;

    if (next == queue->tail) {
        // 队列满：tail 被 DMA 占用则拒绝，否则丢弃最老待发帧
        if (tail_busy)
            return -1;
        SPI_Queue_FreeSlot(&queue->members[queue->tail]);
        queue->tail = (queue->tail + 1) % SPI_QUEUE_MEMBER_NUM;
        if ((queue->head + 1) % SPI_QUEUE_MEMBER_NUM == queue->tail)
            return -1;
    }

    uint8_t* buf = (uint8_t*)malloc(size);
    if (buf == NULL)
        return -1;

    memcpy(buf, data, size);
    SPI_Queue_FreeSlot(&queue->members[queue->head]);
    queue->members[queue->head].data_ptr = buf;
    queue->members[queue->head].data_size = size;
    queue->head = next;
    return 0;
}

/**
* @brief 启动队列下一帧 DMA，队列空则回到 IDLE
* @param user_spi  SPI 驱动结构体指针
* @note  调用方需持有 SPI_Lock
*/
static void SPI_KickTx(SPI_DRIVES* user_spi) {
    SPI_Queue* queue = &user_spi->queue_tx;

    if (queue->tail == queue->head) {
        user_spi->Tx_status = SPI_IDLE;
        return;
    }

    SPI_QueueSlot* slot = &queue->members[queue->tail];
    user_spi->Tx_status = SPI_WORKING;
    if (HAL_SPI_Transmit_DMA(user_spi->hspi, slot->data_ptr, slot->data_size) != HAL_OK) {
        SPI_AbortXfer(user_spi);
    }
}

/**
* @brief 中止当前传输并复位状态
* @param user_spi  SPI 驱动结构体指针
* @note  若原先在流式接收则自动重启（仿照 UART_Rx_Restart）
*/
static void SPI_AbortXfer(SPI_DRIVES* user_spi) {
    if (user_spi->hspi != NULL)
        HAL_SPI_Abort(user_spi->hspi);

    uint8_t want_rx = (user_spi->rx_stream || user_spi->rx_resume)
                      && user_spi->slot_num == 0;

    uint32_t p = SPI_Lock();
    SPI_Queue_Flush(&user_spi->queue_tx);
    SPI_RxRing_Clear(&user_spi->rx_ring);
    user_spi->Tx_status = SPI_IDLE;
    user_spi->Rx_status = SPI_IDLE;
    user_spi->is_trx = 0;
    user_spi->cs_hold = 0;
    user_spi->rx_stream = 0;
    user_spi->rx_resume = 0;
    user_spi->rx_pending = 0;
    SPI_Unlock(p);
    SPI_CS_Deassert_Active(user_spi);

    if (want_rx)
        SPI_Receive(user_spi);
}

/* 函数体 --------------------------------------------------------------------*/

/**
* @brief 初始化 SPI 驱动
* @param user_spi  SPI 驱动结构体指针
* @param hspi      SPI 句柄
* @note  自动挂入 loop_event 并启动流式接收，与 UART_Init 对齐
*/
void SPI_Init(SPI_DRIVES* user_spi, SPI_HandleTypeDef* hspi) {
    if (user_spi == NULL || hspi == NULL)
        return;

    // 已注册则只复位状态，避免重复入表
    uint8_t found = 0;
    for (uint8_t i = 0; i < spi_num; i++) {
        if (spi_drives[i] == user_spi) {
            found = 1;
            break;
        }
    }
    if (!found) {
        if (spi_num >= SPI_NUM)
            return;
        spi_drives[spi_num++] = user_spi;
    } else {
        SPI_Queue_Flush(&user_spi->queue_tx);
    }

    memset(user_spi, 0, sizeof(*user_spi));
    user_spi->hspi = hspi;
    user_spi->Rx_status = SPI_IDLE;
    user_spi->Tx_status = SPI_IDLE;
    SPI_Queue_Init(&user_spi->queue_tx);
    SPI_RxRing_Clear(&user_spi->rx_ring);
    user_spi->rx_stream = 0;
    user_spi->rx_resume = 0;

    if (is_init_loop_event_sign == 0 && loop_event_num < MAX_LOOP_EVENT) {
        loop_event[loop_event_num++] = &SPI_QueueHandle;
        is_init_loop_event_sign = 1;
    }

    SPI_Receive(user_spi);
}

/**
* @brief 反初始化 SPI 驱动
* @param user_spi  SPI 驱动结构体指针
* @note  中止传输、清空队列、释放片选并从全局表移除
*/
void SPI_Deinit(SPI_DRIVES* user_spi) {
    if (user_spi == NULL)
        return;
    for (uint8_t i = 0; i < spi_num; i++) {
        if (spi_drives[i] == user_spi) {
            // 先清流式标志，避免 AbortXfer 按错误恢复路径重启接收
            user_spi->rx_stream = 0;
            user_spi->rx_resume = 0;
            SPI_AbortXfer(user_spi);
            for (uint8_t j = i; j + 1 < spi_num; j++)
                spi_drives[j] = spi_drives[j + 1];
            spi_num--;
            spi_drives[spi_num] = NULL;
            break;
        }
    }
}

/**
* @brief 通过队列异步发送数据
* @param user_spi  SPI 驱动结构体指针
* @param data      要发送的数据
* @param size      要发送的数据长度
* @return SPI_OK / SPI_FAULT / SPI_QUEUE_VOID
*/
SPI_Result SPI_Send(SPI_DRIVES* user_spi, const uint8_t* data, uint16_t size) {
    if (user_spi == NULL || data == NULL || size == 0)
        return SPI_FAULT;

    SPI_PauseStream(user_spi);

    uint32_t p = SPI_Lock();
    uint8_t tail_busy = (user_spi->Tx_status == SPI_WORKING);
    int rc = SPI_Queue_Push(&user_spi->queue_tx, tail_busy, data, size);
    if (rc != 0) {
        SPI_Unlock(p);
        return SPI_QUEUE_VOID;
    }

    if (user_spi->Tx_status == SPI_IDLE && user_spi->Rx_status == SPI_IDLE) {
        user_spi->is_trx = 0;
        SPI_KickTx(user_spi);
    }
    SPI_Unlock(p);
    return SPI_OK;
}

/**
* @brief 通过队列异步发送字符串
* @param user_spi  SPI 驱动结构体指针
* @param str       要发送的字符串
* @return 同 SPI_Send
*/
SPI_Result SPI_Send_Str(SPI_DRIVES* user_spi, const char* str) {
    if (str == NULL)
        return SPI_FAULT;
    return SPI_Send(user_spi, (const uint8_t*)str, (uint16_t)strlen(str));
}

/**
* @brief 启动异步流式接收
* @param user_spi  SPI 驱动结构体指针
* @return SPI_OK / SPI_FAULT / SPI_BUSY
* @note  数据按分片 DMA 收入环形缓冲，用 SPI_GetRxData / SPI_GetDataWithHT 取出
*/
SPI_Result SPI_Receive(SPI_DRIVES* user_spi) {
    if (user_spi == NULL)
        return SPI_FAULT;
    if (user_spi->rx_stream || user_spi->Rx_status != SPI_IDLE)
        return SPI_BUSY;

    user_spi->Rx_status = SPI_WORKING;
    user_spi->rx_stream = 1;
    user_spi->rx_resume = 0;
    if (HAL_SPI_Receive_DMA(user_spi->hspi, user_spi->rx_chunk, SPI_RX_CHUNK_SIZE) != HAL_OK) {
        user_spi->Rx_status = SPI_IDLE;
        user_spi->rx_stream = 0;
        return SPI_FAULT;
    }
    return SPI_OK;
}

/**
* @brief 停止流式接收
* @param user_spi  SPI 驱动结构体指针
* @note  当前 DMA 分片收完后自然收尾，已入环数据仍可取出
*/
void SPI_ReceiveStop(SPI_DRIVES* user_spi) {
    if (user_spi == NULL)
        return;

    uint32_t p = SPI_Lock();
    user_spi->rx_stream = 0;
    user_spi->rx_resume = 0;
    SPI_Unlock(p);
}

/**
* @brief 从接收环形缓冲取出原始数据
* @param user_spi  SPI 驱动结构体指针
* @param data      数据缓冲区
* @param max_len   最多取多少字节
* @return 获取的数据长度
*/
uint16_t SPI_GetRxData(SPI_DRIVES* user_spi, uint8_t* data, uint16_t max_len) {
    if (user_spi == NULL || data == NULL || max_len == 0)
        return 0;

    uint32_t p = SPI_Lock();
    uint16_t len = SPI_RxRing_Get(&user_spi->rx_ring, data, max_len);
    SPI_Unlock(p);
    return len;
}

/**
* @brief 根据帧头和帧尾获取数据
* @param user_spi  SPI 驱动结构体指针
* @param data      数据缓冲区
* @param head      帧头字符串
* @param tail      帧尾字符串
* @return 获取的数据长度
*/
uint16_t SPI_GetDataWithHT(SPI_DRIVES* user_spi, uint8_t* data, const char* head, const char* tail) {
    if (user_spi == NULL || data == NULL || head == NULL || tail == NULL)
        return 0;

    uint32_t p = SPI_Lock();
    uint16_t len = SPI_RxRing_GetWithHT(&user_spi->rx_ring, data, head, tail);
    SPI_Unlock(p);
    return len;
}

/**
* @brief 异步定长接收
* @param user_spi  SPI 驱动结构体指针
* @param data      接收缓冲区
* @param size      要接收的数据长度
* @return SPI_OK / SPI_FAULT / SPI_BUSY
*/
SPI_Result SPI_ReceiveN(SPI_DRIVES* user_spi, uint8_t* data, uint16_t size) {
    if (user_spi == NULL || data == NULL || size == 0)
        return SPI_FAULT;

    SPI_PauseStream(user_spi);

    if (user_spi->Tx_status != SPI_IDLE || user_spi->Rx_status != SPI_IDLE)
        return SPI_BUSY;

    user_spi->Rx_status = SPI_WORKING;
    if (HAL_SPI_Receive_DMA(user_spi->hspi, data, size) != HAL_OK) {
        user_spi->Rx_status = SPI_IDLE;
        return SPI_FAULT;
    }
    return SPI_OK;
}

/**
* @brief 异步全双工收发
* @param user_spi  SPI 驱动结构体指针
* @param tx_data   发送缓冲区
* @param rx_data   接收缓冲区
* @param size      收发字节数
* @return SPI_OK / SPI_FAULT / SPI_BUSY
*/
SPI_Result SPI_TransmitReceive(SPI_DRIVES* user_spi, const uint8_t* tx_data, uint8_t* rx_data, uint16_t size) {
    if (user_spi == NULL || tx_data == NULL || rx_data == NULL || size == 0)
        return SPI_FAULT;

    SPI_PauseStream(user_spi);

    if (user_spi->Tx_status != SPI_IDLE || user_spi->Rx_status != SPI_IDLE)
        return SPI_BUSY;

    user_spi->Tx_status = SPI_WORKING;
    user_spi->Rx_status = SPI_WORKING;
    user_spi->is_trx = 1;
    // HAL 参数非 const，DMA 期间仅读取
    if (HAL_SPI_TransmitReceive_DMA(user_spi->hspi, (uint8_t*)tx_data, rx_data, size) != HAL_OK) {
        user_spi->Tx_status = SPI_IDLE;
        user_spi->Rx_status = SPI_IDLE;
        user_spi->is_trx = 0;
        return SPI_FAULT;
    }
    return SPI_OK;
}

/**
* @brief 拉低片选（选中从设备）
* @param peripheral  外设槽指针
*/
void SPI_CS_Low(SPI_Peripheral* peripheral) {
    if (peripheral != NULL && peripheral->cs_port != NULL)
        HAL_GPIO_WritePin(peripheral->cs_port, peripheral->cs_pin, GPIO_PIN_RESET);
}

/**
* @brief 拉高片选（取消选中从设备）
* @param peripheral  外设槽指针
*/
void SPI_CS_High(SPI_Peripheral* peripheral) {
    if (peripheral != NULL && peripheral->cs_port != NULL)
        HAL_GPIO_WritePin(peripheral->cs_port, peripheral->cs_pin, GPIO_PIN_SET);
}

/**
* @brief 注册 SPI 接收回调函数
* @param user_spi  SPI 驱动结构体指针
* @param callback  接收回调函数
*/
void SPI_RegisterCallback(SPI_DRIVES* user_spi, SPI_Callback callback) {
    if (user_spi == NULL || callback == NULL)
        return;
    if (user_spi->callbacks_num >= SPI_CALLBACK_NUM)
        return;
    user_spi->callbacks[user_spi->callbacks_num++] = callback;
}

/**
* @brief 处理 SPI 队列
* @note  派发接收就绪回调，并跑外设槽状态机，自动注册在全局事件循环
*/
void SPI_QueueHandle(void) {
    for (uint8_t i = 0; i < spi_num; i++) {
        SPI_DRIVES *spi = spi_drives[i];
        SPI_ResumeStream(spi);
        if (spi->rx_pending) {
            spi->rx_pending = 0;
            SPI_Notify(spi);
        }
        for (uint8_t j = 0; j < spi->slot_num; j++)
            spi->slots[j].work(spi, &spi->slots[j].device);
    }
}

/**
* @brief SEND_ONCE 模式：两阶段先发后收，收完释放片选
* @param user_spi    SPI 驱动结构体指针
* @param peripheral  外设槽指针
*/
static void SPI_Work_SendOnce(SPI_DRIVES* user_spi, SPI_Peripheral* peripheral) {
    if (peripheral->working_state == 0) {
        if (user_spi->Tx_status != SPI_IDLE || user_spi->Rx_status != SPI_IDLE)
            return;

        user_spi->active_cs_port = peripheral->cs_port;
        user_spi->active_cs_pin = peripheral->cs_pin;
        user_spi->cs_hold = 1;
        SPI_CS_Low(peripheral);

        if (SPI_Send(user_spi, peripheral->send_data_ptr, peripheral->send_data_size) != SPI_OK) {
            user_spi->cs_hold = 0;
            SPI_CS_Deassert_Active(user_spi);
            return;
        }
        peripheral->working_state = 1;
    } else {
        if (SPI_ReceiveN(user_spi, peripheral->rx_data_ptr, peripheral->rx_data_size) == SPI_OK)
            peripheral->working_state = 0;
    }
}

/**
* @brief SEND_WHEN_WORKING 模式：发送完成后立刻挂接收
* @param user_spi    SPI 驱动结构体指针
* @param peripheral  外设槽指针
*/
static void SPI_Work_SendWhenWorking(SPI_DRIVES* user_spi, SPI_Peripheral* peripheral) {
    if (peripheral->working_state == 0) {
        if (user_spi->Tx_status != SPI_IDLE || user_spi->Rx_status != SPI_IDLE)
            return;

        user_spi->active_cs_port = peripheral->cs_port;
        user_spi->active_cs_pin = peripheral->cs_pin;
        user_spi->cs_hold = 1;
        SPI_CS_Low(peripheral);

        if (SPI_Send(user_spi, peripheral->send_data_ptr, peripheral->send_data_size) != SPI_OK) {
            user_spi->cs_hold = 0;
            SPI_CS_Deassert_Active(user_spi);
            return;
        }
        peripheral->working_state = 1;
    }
    if (peripheral->working_state == 1) {
        if (SPI_ReceiveN(user_spi, peripheral->rx_data_ptr, peripheral->rx_data_size) == SPI_OK)
            peripheral->working_state = 0;
    }
}

/**
* @brief CHANGE_DATA 模式：全双工一次完成收发
* @param user_spi    SPI 驱动结构体指针
* @param peripheral  外设槽指针
*/
static void SPI_Work_ChangeData(SPI_DRIVES* user_spi, SPI_Peripheral* peripheral) {
    if (user_spi->Tx_status != SPI_IDLE || user_spi->Rx_status != SPI_IDLE)
        return;

    user_spi->active_cs_port = peripheral->cs_port;
    user_spi->active_cs_pin = peripheral->cs_pin;
    SPI_CS_Low(peripheral);
    if (SPI_TransmitReceive(user_spi, peripheral->send_data_ptr,
                            peripheral->rx_data_ptr,
                            peripheral->send_data_size) != SPI_OK) {
        SPI_CS_Deassert_Active(user_spi);
    }
}

/**
* @brief 挂载一个 SPI 外设槽
* @param user_spi        SPI 驱动结构体指针
* @param mode            工作模式
* @param cs_port         片选 GPIO 端口
* @param cs_pin          片选 GPIO 引脚
* @param send_data       发送缓冲区
* @param send_data_size  发送字节数
* @param rx_data         接收缓冲区
* @param rx_data_size    接收字节数
*/
void SPI_Peripheral_Init(SPI_DRIVES* user_spi, SPI_Running_Mode mode,
    GPIO_TypeDef* cs_port, uint16_t cs_pin,
    uint8_t* send_data, uint16_t send_data_size,
    uint8_t* rx_data, uint16_t rx_data_size) {
    if (user_spi == NULL || user_spi->slot_num >= SPI_SLOT_NUM)
        return;

    // 槽事务独占总线：关掉流式接收且不自动恢复
    SPI_PauseStream(user_spi);
    user_spi->rx_resume = 0;

    SPI_Slot* slot = &user_spi->slots[user_spi->slot_num];
    slot->device.working_state = 0;
    slot->device.send_data_ptr = send_data;
    slot->device.send_data_size = send_data_size;
    slot->device.rx_data_ptr = rx_data;
    slot->device.rx_data_size = rx_data_size;
    slot->device.cs_port = cs_port;
    slot->device.cs_pin = cs_pin;

    SPI_CS_GPIO_Init(cs_port, cs_pin);

    switch (mode) {
        case SEND_ONCE:          slot->work = SPI_Work_SendOnce;        break;
        case SEND_WHEN_WORKING:  slot->work = SPI_Work_SendWhenWorking; break;
        case CHANGE_DATA:        slot->work = SPI_Work_ChangeData;      break;
        default:                 return;
    }
    user_spi->slot_num++;
}

/* 覆写中断回调函数 -----------------------------------------------------------*/

/**
* @brief SPI 发送完成回调函数
* @param hspi  SPI 硬件句柄
* @note  全双工帧由 TxRxCplt 收尾；不在中断里响铃回调
*/
void HAL_SPI_TxCpltCallback(SPI_HandleTypeDef* hspi) {
    SPI_DRIVES *spi = SPI_Find(hspi);
    if (spi == NULL)
        return;

    if (spi->is_trx) {
        spi->Tx_status = SPI_IDLE;
        return;
    }

    uint32_t p = SPI_Lock();
    SPI_Queue_FreeSlot(&spi->queue_tx.members[spi->queue_tx.tail]);
    spi->queue_tx.tail = (spi->queue_tx.tail + 1) % SPI_QUEUE_MEMBER_NUM;
    SPI_KickTx(spi);
    SPI_Unlock(p);

    if (spi->Tx_status == SPI_IDLE && !spi->cs_hold)
        SPI_CS_Deassert_Active(spi);

    SPI_ResumeStream(spi);
}

/**
* @brief SPI 接收完成回调函数
* @param hspi  SPI 硬件句柄
* @note  流式分片入环并续收；定长收尾后补踢发送队列
*/
void HAL_SPI_RxCpltCallback(SPI_HandleTypeDef* hspi) {
    SPI_DRIVES *spi = SPI_Find(hspi);
    if (spi == NULL)
        return;

    if (spi->rx_stream) {
        uint32_t p = SPI_Lock();
        // 锁内重检：ReceiveStop 可能已撤销续收
        if (!spi->rx_stream) {
            spi->Rx_status = SPI_IDLE;
            SPI_Unlock(p);
            return;
        }
        SPI_RxRing_Put(&spi->rx_ring, spi->rx_chunk, SPI_RX_CHUNK_SIZE);
        spi->rx_pending = 1;
        if (HAL_SPI_Receive_DMA(spi->hspi, spi->rx_chunk, SPI_RX_CHUNK_SIZE) != HAL_OK) {
            spi->rx_stream = 0;
            spi->Rx_status = SPI_IDLE;
        }
        SPI_Unlock(p);
        return;
    }

    uint32_t p = SPI_Lock();
    spi->Rx_status = SPI_IDLE;
    spi->is_trx = 0;
    spi->cs_hold = 0;
    spi->rx_pending = 1;
    // Rx 忙时 Send 只入队不起 DMA，此处补踢
    if (spi->Tx_status == SPI_IDLE)
        SPI_KickTx(spi);
    SPI_Unlock(p);

    if (spi->Tx_status == SPI_IDLE)
        SPI_CS_Deassert_Active(spi);

    SPI_ResumeStream(spi);
}

/**
* @brief SPI 全双工完成回调函数
* @param hspi  SPI 硬件句柄
*/
void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef* hspi) {
    SPI_DRIVES *spi = SPI_Find(hspi);
    if (spi == NULL)
        return;

    spi->Tx_status = SPI_IDLE;
    spi->Rx_status = SPI_IDLE;
    spi->is_trx = 0;
    spi->cs_hold = 0;
    spi->rx_pending = 1;
    SPI_CS_Deassert_Active(spi);
    SPI_ResumeStream(spi);
}

/**
* @brief SPI 传输出错回调函数
* @param hspi  SPI 硬件句柄
* @note  全双工 BSY 超时按成功收尾；单向出错整队中止并自动重启流式
*/
void HAL_SPI_ErrorCallback(SPI_HandleTypeDef* hspi) {
    SPI_DRIVES *spi = SPI_Find(hspi);
    if (spi == NULL)
        return;

    if (spi->is_trx) {
        spi->Tx_status = SPI_IDLE;
        spi->Rx_status = SPI_IDLE;
        spi->is_trx = 0;
        spi->cs_hold = 0;
        spi->rx_pending = 1;
        SPI_CS_Deassert_Active(spi);
        SPI_ResumeStream(spi);
        return;
    }

    SPI_AbortXfer(spi);
}

#endif /* HAL_SPI_MODULE_ENABLED */
