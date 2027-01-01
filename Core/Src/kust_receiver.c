#if NAVI_KUST_RECEIVER
#include "bsp.h"
#include "kust_receiver.h"
#include "kust_calibration.h"
#include "user_esp32.h"
#include "Controller_config/Configuration_Common_Function_Table.h"
#include <math.h>
#include <stdlib.h>

static ESP32_DRIVES link_rx;
volatile ESP32_AIM kust_aim;
static volatile uint32_t evaluated;
static volatile uint16_t flags, commands;

static void zero_current(DJI_MOTOR_DRIVES *motor) {
    motor->target = 0;
    motor->control_mode = OpenLoop_current;
}

static void stop_launcher(void) {
    zero_current(&TP_M2006);
    zero_current(&LW_M3508);
    zero_current(&RW_M3508);
}

#if KUST_ENABLE_FEED
// Private to the KUST receiver. Run once per SysTick, with fresh NDJ6 consent.
enum { IDLE, SEEK, ALIGN, READY, ADVANCE, STOPPED };
static uint8_t phase, armed;
static volatile uint8_t seen[5];
static volatile uint32_t updated[5];
static volatile float chassis_yaw;
static float reference_yaw, feed_goal;
static uint32_t phase_ms, wheel_ms;

static void motor_feedback(void *context) {
    const CanRxMsg_t *rx = &((CAN_DRIVES *)context)->rx_msg;
    if (rx->IDE != CAN_ID_STD || rx->RTR != CAN_RTR_DATA || rx->DLC != 8) return;
    const uint32_t ids[] = {TP_M2006.fdb_id, LW_M3508.fdb_id, RW_M3508.fdb_id, PICH_GM6020.fdb_id};
    for (unsigned i = 0; i < 4; ++i) {
        if (rx->StdId == ids[i]) {
            updated[i] = HAL_GetTick();
            seen[i] = 1;
        }
    }
}

static void chassis_feedback(void *context) {
    const CanRxMsg_t *rx = &((CAN_DRIVES *)context)->rx_msg;
    if (rx->IDE != CAN_ID_STD || rx->RTR != CAN_RTR_DATA || rx->DLC != 8 ||
        rx->StdId != CAN_GIMBAL_YAW_ID) return;
    NaviGimbalYaw yaw;
    memcpy(&yaw, rx->Data, sizeof yaw);
    if (!isfinite(yaw.yaw_deg)) return;
    chassis_yaw = yaw.yaw_deg;
    updated[4] = HAL_GetTick();
    seen[4] = 1;
}

static void finish_round(uint16_t result) {
    flags = result;
    phase = STOPPED;
    armed = 0;
    stop_launcher();
}

static float round_tick(float base, ESP32_AIM aim, uint32_t now) {
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    const NDJ6_Input in = dji_user_dbus.input;
    const uint8_t online = dji_user_dbus.is_update && in.ready && now - in.frame_ms < NDJ6_TIMEOUT_MS;
    __set_PRIMASK(mask);
    shoot_heat_reset(80, 100, 10);
    const uint8_t automatic = online && NDJ6_Read(&in, now).mode == NDJ6_AUTO;
    const uint8_t held = automatic && in.roll < -NDJ6_CENTER;
    const uint8_t neutral = online && in.sw1 == NDJ6_MID && in.sw2 == NDJ6_DOWN &&
                            abs(in.roll) <= NDJ6_CENTER;
    if (phase == STOPPED) {
        if (neutral) phase = IDLE;
        return base;
    }
    if (phase == IDLE) {
        if (!automatic) armed = 0;
        else if (abs(in.roll) <= NDJ6_CENTER) armed = 1;
        if (!armed || !held) return base;
        commands = 0;
        flags = KT_ENABLED;
        phase = SEEK;
        phase_ms = now;
        reference_yaw = chassis_yaw;
    }

    const float pitch = base + aim.pitch_comp_deg;
    uint8_t ok = held && aim.valid && aim.fresh && now - evaluated <= 3U &&
                 aim.age_ms + (now - evaluated) <= KT_MAX_AGE_MS &&
                 fabsf(pitch) <= 75 && fabsf(chassis_yaw - reference_yaw) <= 0.8f &&
                 !virtual_user_remote.spin && abs(virtual_user_remote.chassis_x) <= NDJ6_CENTER &&
                 abs(virtual_user_remote.chassis_y) <= NDJ6_CENTER &&
                 abs(virtual_user_remote.pitch) <= NDJ6_CENTER && abs(virtual_user_remote.yaw) <= NDJ6_CENTER;
    for (unsigned i = 0; i < 5; ++i)
        if (!seen[i] || now - updated[i] > 25U) ok = 0;
    if (!ok) {
        finish_round(KT_ABORT);
        return base;
    }
    virtual_user_remote.chassis_x = virtual_user_remote.chassis_y = virtual_user_remote.yaw = 0;
    const float position = DJI_Motor_Get_Angle(&TP_M2006);
    const float speed = fabsf(DJI_Motor_Get_Speed(&TP_M2006));
    static uint8_t moving;
    if (phase == SEEK) {
        // Same positive seek and negative indexing direction as this turret.
        if (now - phase_ms > 3000U) {
            finish_round(KT_ABORT);
            return base;
        }
        if (now == phase_ms) moving = 0;
        TP_M2006.control_mode = Rotor_angle;
        if ((now - phase_ms) % 10U == 0)
            DJI_Motor_Set_State(&TP_M2006, position + 81.91f);
        if (speed > 50) moving = 1;
        if (moving && speed < 5) {
            feed_goal = position - 1152.0f;
            DJI_Motor_Set_State(&TP_M2006, feed_goal);
            phase_ms = now;
            phase = ALIGN;
        }
        return pitch;
    }
    const uint8_t settled = fabsf(position - feed_goal) < 35 && speed < 120;
    if (phase == ALIGN || phase == ADVANCE) {
        if (now - phase_ms > 1200U) {
            finish_round(KT_ABORT);
            return base;
        }
        if (!settled) return pitch;
        if (commands >= 50) {
            finish_round(KT_COMPLETE);
            return base;
        }
        if (phase == ALIGN) {
            wheel_ms = now;
            RW_M3508.control_mode = LW_M3508.control_mode = Rotor_speed;
            DJI_Motor_Set_State(&RW_M3508, 16000);
            DJI_Motor_Set_State(&LW_M3508, -16000);
        }
        phase = READY;
        phase_ms = now;
        return pitch;
    }
    if (now - phase_ms > 3000U) {
        finish_round(KT_ABORT);
        return base;
    }
    if (now - wheel_ms < 600U || !settled ||
        fabsf(DJI_Motor_Get_Speed(&RW_M3508) - 16000) > 800 ||
        fabsf(DJI_Motor_Get_Speed(&LW_M3508) + 16000) > 800 ||
        fabsf(DJI_Motor_Get_Angle(&PICH_GM6020) - pitch) > 0.6f) return pitch;
    flags = KT_ENABLED | KT_RUNNING;
    if (aim.trigger && shoot_heat_control()) {
        feed_goal -= 1296.0f;
        DJI_Motor_Set_State(&TP_M2006, feed_goal);
        ++commands;
        phase = ADVANCE;
        phase_ms = now;
    }
    return pitch;
}
#endif

void Kust_Init(void) {
    stop_launcher();
    ESP32_Init(&link_rx, &PC_uart);
    __HAL_DMA_DISABLE_IT(PC_uart.huart->hdmarx, DMA_IT_HT);
#if KUST_ENABLE_FEED
    CAN_RegisterCallback(&user_can_1, motor_feedback);
    CAN_RegisterCallback(&user_can_2, chassis_feedback);
#endif
}

void Kust_Loop(void) {
    static uint32_t previous, report;
    const uint32_t now = HAL_GetTick();
    if (now == previous) return;
    previous = now;
    UART_HandleTypeDef *port = PC_uart.huart;
    if (port->RxState == HAL_UART_STATE_READY) {
        uint8_t *buf = PC_uart.is_buffer_a ? PC_uart.rx_buffer_a : PC_uart.rx_buffer_b;
        if (HAL_UARTEx_ReceiveToIdle_DMA(port, buf, UART_BUFFER_SIZE) == HAL_OK)
            __HAL_DMA_DISABLE_IT(port->hdmarx, DMA_IT_HT);
    }
    const ESP32_AIM aim = ESP32_PreAim(&link_rx, KUST_HIT_MS, KUST_PITCH_DEG);
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    kust_aim = aim;
    evaluated = now;
    const uint16_t count = commands, state = flags;
    __set_PRIMASK(mask);
    if (now - report >= 100U) {
        report = now;
        ESP32_Report(&link_rx, count, state | (aim.fresh ? KT_RX_OK : 0) |
                     (aim.valid ? KT_PREDICTING : 0));
    }
}

void Kust_Control(float pitch) {
#if KUST_ENABLE_FEED
    const ESP32_AIM aim = kust_aim;
    kust_aim.trigger = 0;
    pitch = round_tick(pitch, aim, HAL_GetTick());
#else
    stop_launcher();
#endif
    DJI_Motor_Set_State(&PICH_GM6020, pitch);
}
#endif
