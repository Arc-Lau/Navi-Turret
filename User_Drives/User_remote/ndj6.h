#ifndef NAVI_NDJ6_H
#define NAVI_NDJ6_H

#include <stdint.h>

enum { NDJ6_UP = 1, NDJ6_DOWN = 2, NDJ6_MID = 3 };
enum { NDJ6_OFF = 0, NDJ6_MANUAL = 1, NDJ6_AUTO = 2 };
enum { NDJ6_HIGH = 660, NDJ6_LOW = 330, NDJ6_CENTER = 20 };
enum { NDJ6_CW_SIGN = -1 };  // 本车顺时针方向的 CAN2 spin 符号
enum { NDJ6_RAMP_FULL_MS = 1000 };  // 定速挡从静止到高速的时间，减速同速率
enum { NDJ6_TIMEOUT_MS = 50, NDJ6_FIRE_HOLD_MS = 250 };
enum { NDJ6_FEED_MIN_HZ = 1, NDJ6_FEED_MAX_HZ = 10, NDJ6_REVERSE_MS = 1000 };

typedef struct {
    uint32_t frame_ms, switch_ms;
    int16_t roll;
    uint8_t sw1, sw2, ready, manual_centered;
} NDJ6_Input;

typedef struct {
    int16_t spin;
    int16_t feed;  // 仅手动发射挡有效。正值送弹，负值退弹。
    uint8_t mode;
} NDJ6_Command;

typedef struct {
    int32_t level;  // spin × NDJ6_RAMP_FULL_MS，保留每毫秒不足一个指令单位的增量
    uint8_t fixed;
} NDJ6_Ramp;

static inline void NDJ6_Update(NDJ6_Input *in, uint32_t now, uint8_t switches, int16_t roll) {
    const uint8_t left = switches >> 6;
    const uint8_t right = (switches >> 4) & 3U;
    if (now - in->frame_ms >= NDJ6_TIMEOUT_MS || !left || !right || roll < -700 || roll > 700)
        in->ready = 0;
    // 上电或断流后先确认零转速、发射关闭，防止带挡恢复。
    if (left && right == NDJ6_DOWN && roll >= -NDJ6_CENTER && roll <= NDJ6_CENTER)
        in->ready = 1;
    if (left != in->sw1 || right != in->sw2 || !in->ready)
        in->switch_ms = now;
    // 切入双中挡时不能沿用小陀螺的拨轮偏转，须在本挡见到回中。
    if (!in->ready || left != NDJ6_MID || right != NDJ6_MID)
        in->manual_centered = 0;
    else if (roll >= -NDJ6_CENTER && roll <= NDJ6_CENTER)
        in->manual_centered = 1;
    in->frame_ms = now;
    in->sw1 = left;
    in->sw2 = right;
    in->roll = roll;
}

static inline NDJ6_Command NDJ6_Read(const NDJ6_Input *in, uint32_t now) {
    NDJ6_Command cmd = {0};
    if (!in->ready || now - in->frame_ms >= NDJ6_TIMEOUT_MS) return cmd;
    int16_t dial = in->roll > 660 ? 660 : (in->roll < -660 ? -660 : in->roll);
    if (dial >= -NDJ6_CENTER && dial <= NDJ6_CENTER) dial = 0;
    if (in->sw1 == NDJ6_MID) {
        // 换向会经过中挡。仅连续收到稳定的发射组合后才允许进入发射模式。
        if (in->frame_ms - in->switch_ms >= NDJ6_FIRE_HOLD_MS) {
            if (in->sw2 == NDJ6_UP) cmd.mode = NDJ6_AUTO;
            if (in->sw2 == NDJ6_MID) {
                cmd.mode = NDJ6_MANUAL;
                if (in->manual_centered) cmd.feed = NDJ6_CW_SIGN * dial;
            }
        }
    } else if (in->sw2 == NDJ6_DOWN) {
        // 手动挡始终沿用拨轮原始方向，不受左拨杆方向限制。
        cmd.spin = dial;
    } else {
        const int16_t speed = in->sw2 == NDJ6_UP ? NDJ6_HIGH : NDJ6_LOW;
        // 底盘将 CAN2 spin 取反，实车顺时针对应正的底盘角速度。
        cmd.spin = (in->sw1 == NDJ6_UP ? NDJ6_CW_SIGN : -NDJ6_CW_SIGN) * speed;
    }
    return cmd;
}

// 顺时针行程线性映射为请求频率，向上取整间隔，满行程沿用原来的 100 ms。
static inline uint32_t NDJ6_FeedIntervalMs(int16_t feed) {
    if (feed < -NDJ6_CENTER) return NDJ6_REVERSE_MS;
    if (feed <= NDJ6_CENTER) return 0;
    const uint32_t span = 660 - NDJ6_CENTER;
    const uint32_t rate = NDJ6_FEED_MIN_HZ * span +
                          (NDJ6_FEED_MAX_HZ - NDJ6_FEED_MIN_HZ) * (feed - NDJ6_CENTER);
    return (1000U * span + rate - 1U) / rate;
}

// 仅在 1 ms 控制周期调用，不随 DBUS 帧率变化。
static inline NDJ6_Command NDJ6_Control(NDJ6_Ramp *ramp, const NDJ6_Input *in, uint32_t now) {
    NDJ6_Command cmd = NDJ6_Read(in, now);
    if (!in->ready || now - in->frame_ms >= NDJ6_TIMEOUT_MS || cmd.mode != NDJ6_OFF) {
        *ramp = (NDJ6_Ramp){0};
        return cmd;
    }

    // 手动拨轮直通。切回定速时从当前拨轮输出开始变速。
    if (in->sw2 == NDJ6_DOWN || (in->sw1 == NDJ6_MID && !ramp->fixed)) {
        ramp->level = cmd.spin * NDJ6_RAMP_FULL_MS;
        ramp->fixed = 0;
        return cmd;
    }

    // 换向短暂经过左中挡时，先向零减速。目标跨过零时也先到零再反转。
    ramp->fixed = 1;
    int32_t target = cmd.spin * NDJ6_RAMP_FULL_MS;
    if ((ramp->level > 0 && target < 0) || (ramp->level < 0 && target > 0))
        target = 0;
    int32_t step = target - ramp->level;
    if (step > NDJ6_HIGH) step = NDJ6_HIGH;
    if (step < -NDJ6_HIGH) step = -NDJ6_HIGH;
    ramp->level += step;
    cmd.spin = (int16_t)(ramp->level / NDJ6_RAMP_FULL_MS);
    return cmd;
}

#endif
