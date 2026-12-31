/* 主机手写样本测试。仅链接 tilt.c，不链接启动文件、总线和任何电机代码。 */
#include "tilt.h"
#include <assert.h>
#include <stddef.h>

static const int16_t upright[6] = {0, 0, 16384, 0, 0, 0};

/* 在直立样本下重新校零 t，检查未满 200 帧时始终不出建议值，无返回值。 */
static void prepare(Tilt *t)
{
    int i;
    tilt_reset(t);
    for (i = 0; i < 200; ++i) {
        assert(!t->ready && !t->fault && t->demand == 0);
        tilt_update(t, upright, 10);
    }
    assert(t->ready && !t->fault && t->demand == 0);
}

/* 无入参。校准中断后重新累计，静止时消除安装偏角和陀螺零偏，无返回值。 */
static void test_calibration(void)
{
    const int16_t bias[6] = {-285, 0, 16384, 0, 131, 0};
    const int16_t turn[6] = {0, 0, 16384, 0, 0, 500};
    int i;
    Tilt t;
    tilt_reset(&t);
    for (i = 0; i < 199; ++i) {
        tilt_update(&t, bias, 10);
    }
    tilt_update(&t, turn, 10);
    assert(t.zero_count == 0 && !t.ready && !t.fault);
    for (i = 0; i < 199; ++i) {
        tilt_update(&t, bias, 10);
    }
    assert(!t.ready && t.demand == 0);
    tilt_update(&t, bias, 10);
    assert(t.ready);
    for (i = 0; i < 500; ++i) {
        tilt_update(&t, bias, 10);
        assert(t.angle_mdeg == 0 && t.demand == 0 && !t.fault);
    }
}

/* 输入方向 sign 为 +1 或 -1，检查积分、重力校正、符号和饱和，无返回值。 */
static void test_direction(int sign)
{
    Tilt t;
    int i;
    int16_t sample[6] = {0, 0, 19000, 0, 0, 0};
    prepare(&t);

    /* 偏离 1 g 时只积分，角速度为 10 °/s。 */
    sample[4] = (int16_t)(1310 * sign);
    tilt_update(&t, sample, 8);
    tilt_update(&t, sample, 12);
    assert(t.angle_mdeg == sign * 200 && t.demand == sign * 38);

    /* 静止倾斜约 10°，估计应向加速度计读数收敛。 */
    sample[0] = (int16_t)(-2845 * sign);
    sample[2] = 16135;
    sample[4] = 0;
    for (i = 0; i < 400; ++i) {
        tilt_update(&t, sample, 10);
    }
    assert(sign * t.angle_mdeg > 9800 && sign * t.angle_mdeg < 10200);
    assert(sign * t.demand > 390 && sign * t.demand < 410);
    sample[4] = (int16_t)(30000 * sign);
    tilt_update(&t, sample, 10);
    assert(t.ready && t.demand == sign * 1000);

    /* 加速度暂不能校正时，角速度积分越过 30° 也必须锁止。 */
    sample[0] = 0;
    sample[2] = 19000;
    for (i = 0; i < 12; ++i) {
        tilt_update(&t, sample, 10);
    }
    assert(t.fault && !t.ready && t.demand == 0);
}

/* 用坏样本 s 或异常间隔 ms 中断非零建议值，检查锁止不能自恢复，无返回值。 */
static void expect_fault(const int16_t s[6], uint32_t ms)
{
    const int16_t moving[6] = {0, 0, 16384, 0, 1310, 0};
    int i;
    Tilt t;
    prepare(&t);
    tilt_update(&t, moving, 10);
    assert(t.demand != 0);
    tilt_update(&t, s, ms);
    assert(t.fault && !t.ready && t.demand == 0);
    for (i = 0; i < 250; ++i) {
        tilt_update(&t, upright, 10);
    }
    assert(t.fault && !t.ready && !t.demand);
    prepare(&t);
}

/* 无入参。覆盖时序、断线、自由落体、侧翻和原始读数边界，通过返回 0。 */
int main(void)
{
    const int16_t missing[6] = {0};
    const int16_t inverted[6] = {0, 0, -16384, 0, 0, 0};
    const int16_t roll[6] = {0, 10000, 13000, 0, 0, 0};
    const int16_t pitch[6] = {-10000, 0, 13000, 0, 0, 0};
    const int16_t clipped[6] = {INT16_MIN, INT16_MIN, INT16_MIN, 0, 0, 0};
    const int16_t spin[6] = {0, 0, 16384, INT16_MIN, 0, 0};
    test_calibration();
    test_direction(1);
    test_direction(-1);
    expect_fault(NULL, 0);
    expect_fault(NULL, 10);
    expect_fault(upright, 7);
    expect_fault(upright, 13);
    expect_fault(missing, 10);
    expect_fault(inverted, 10);
    expect_fault(roll, 10);
    expect_fault(pitch, 10);
    expect_fault(clipped, 10);
    expect_fault(spin, 10);
    return 0;
}
