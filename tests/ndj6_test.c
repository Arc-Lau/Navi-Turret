#include "../User_Drives/User_remote/ndj6.h"
#include <assert.h>
#include <stdio.h>

static NDJ6_Input input;
static uint32_t now;

static void check(uint8_t switches, int16_t roll, int16_t spin, uint8_t mode) {
    now += 10;
    NDJ6_Update(&input, now, switches | 0x08, roll);
    NDJ6_Command cmd = NDJ6_Read(&input, now);
    assert(cmd.spin == spin && cmd.mode == mode);
}

static NDJ6_Ramp ramp;

// 1 ms 控制周期，10 ms 遥控帧。定速期间每 2 ms 的 CAN 指令变化不超过 2。
static void run_fixed(uint8_t switches, int ms, int expected) {
    int prev = ramp.level / NDJ6_RAMP_FULL_MS;
    for (int i = 0; i < ms; ++i) {
        ++now;
        if (i % 10 == 0) NDJ6_Update(&input, now, switches, 0);
        NDJ6_Command cmd = NDJ6_Control(&ramp, &input, now);
        assert(cmd.mode == NDJ6_OFF);
        if (i % 2 == 1) {
            assert(cmd.spin >= prev - 2 && cmd.spin <= prev + 2);
            assert(cmd.spin * prev >= 0);
            prev = cmd.spin;
        }
    }
    assert(prev == expected);
}

static void ramp_test(void) {
    now = UINT32_MAX - 200;
    input = (NDJ6_Input){0};
    NDJ6_Update(&input, now, 0xe0, 0);
    run_fixed(0x50, 500, -330);
    run_fixed(0x50, 500, -660);
    run_fixed(0x70, 500, -330);
    run_fixed(0x70, 100, -330);
    run_fixed(0x50, 500, -660);
    run_fixed(0xd0, 100, -594); // 左拨杆短暂经过中挡
    run_fixed(0x90, 900, 0);
    run_fixed(0x90, 1000, 660);
    run_fixed(0x50, 1000, 0);   // 直接换向
    run_fixed(0x50, 1000, -660);
    run_fixed(0xd0, 250, -495);
    NDJ6_Update(&input, ++now, 0xd0, 0);
    NDJ6_Command fire = NDJ6_Control(&ramp, &input, now);
    assert(fire.mode == NDJ6_AUTO && fire.spin == 0 && ramp.level == 0);
    NDJ6_Update(&input, ++now, 0x60, 330);
    assert(NDJ6_Control(&ramp, &input, now).spin == 330);
    run_fixed(0x50, 500, 0);
    run_fixed(0x50, 500, -330);
    NDJ6_Update(&input, ++now, 0x60, 0);
    assert(NDJ6_Control(&ramp, &input, now).spin == 0);
    run_fixed(0x90, 500, 330);
    now += 50;
    assert(NDJ6_Control(&ramp, &input, now).spin == 0 && ramp.level == 0);
    NDJ6_Update(&input, ++now, 0x90, 0);
    assert(NDJ6_Control(&ramp, &input, now).spin == 0);
    NDJ6_Update(&input, ++now, 0xe0, 0);
    run_fixed(0x90, 100, 66);
    NDJ6_Update(&input, ++now, 0x90, -1024);
    assert(NDJ6_Control(&ramp, &input, now).spin == 0 && ramp.level == 0);
}

static void feed_test(void) {
    input = (NDJ6_Input){0};
    check(0xe0, 0, 0, 0);
    check(0x50, 0, -660, 0);
    const int16_t cw = NDJ6_Read(&input, now).spin;
    check(0x60, cw, cw, 0);
    for (int i = 0; i < 26; ++i) {
        check(0xf0, cw, 0, i < 25 ? 0 : NDJ6_MANUAL);
        assert(NDJ6_Read(&input, now).feed == 0);
    }
    for (int roll = -20; roll <= 20; ++roll) {
        check(0xf0, roll, 0, NDJ6_MANUAL);
        assert(NDJ6_Read(&input, now).feed == 0);
    }
    uint32_t prev = 1000;
    for (int roll = -21; roll >= -660; --roll) {
        check(0xf0, roll, 0, NDJ6_MANUAL);
        const NDJ6_Command cmd = NDJ6_Read(&input, now);
        assert(cmd.feed == -roll);
        const uint32_t interval = NDJ6_FeedIntervalMs(cmd.feed);
        assert(interval <= prev && interval >= 100);
        prev = interval;
    }
    assert(prev == 100 && NDJ6_Read(&input, now + 50).feed == 0);
    check(0xf0, -cw, 0, NDJ6_MANUAL);
    assert(NDJ6_Read(&input, now).feed == -660);
    assert(NDJ6_FeedIntervalMs(-660) == 1000);
    check(0xf0, 0, 0, NDJ6_MANUAL);
    assert(NDJ6_Read(&input, now).feed == 0);
    check(0x60, cw, cw, 0);
    assert(NDJ6_Read(&input, now).feed == 0);
    for (int i = 0; i < 26; ++i) check(0xd0, cw, 0, i < 25 ? 0 : NDJ6_AUTO);
    assert(NDJ6_Read(&input, now).feed == 0);
}

int main(void) {
    // DBUS byte 5 with centered ch3. Start with a non-neutral switch.
    check(0x50, 0, 0, 0);
    check(0xe0, 0, 0, 0);
    check(0x50, 120, -660, 0);
    check(0x70, -120, -330, 0);
    check(0x60, -540, -540, 0);
    check(0x60, 540, 540, 0);
    check(0x90, 0, 660, 0);
    check(0xb0, 0, 330, 0);
    check(0xa0, -680, -660, 0);
    check(0xa0, 680, 660, 0);
    check(0xa0, 20, 0, 0);
    check(0xa0, -20, 0, 0);

    // Passing through the middle, then holding each firing mode.
    check(0x50, 0, -660, 0);
    for (int i = 0; i < 20; ++i) check(0xd0, 0, 0, 0);
    check(0x90, 0, 660, 0);
    for (int i = 0; i < 25; ++i) check(0xd0, -400, 0, 0);
    check(0xd0, -400, 0, 2);
    for (int i = 0; i < 25; ++i) check(0xf0, 400, 0, 0);
    check(0xf0, 400, 0, 1);
    assert(NDJ6_Read(&input, now + 50).mode == 0);
    check(0xe0, 400, 0, 0);
    check(0x50, 0, -660, 0);
    assert(NDJ6_Read(&input, now + 49).spin == -660);
    assert(NDJ6_Read(&input, now + 50).spin == 0);
    now += 50;
    check(0x50, 0, 0, 0);
    check(0x60, 30, 0, 0);
    check(0x60, 0, 0, 0);
    check(0x50, 0, -660, 0);
    check(0x40, 0, 0, 0);
    check(0x50, 0, 0, 0);
    check(0x60, 0, 0, 0);
    check(0x50, -1024, 0, 0);
    check(0x50, 0, 0, 0);
    now = UINT32_MAX - 100;
    check(0xe0, 0, 0, 0);
    for (int i = 0; i < 25; ++i) check(0xf0, 0, 0, 0);
    check(0xf0, 0, 0, 1);
    check(0x70, 0, -330, 0);
    ramp_test();
    feed_test();
    puts("NDJ6 modes, spin ramps, manual dial, timeout, invalid data and tick wrap passed");
}
