/* 100 Hz 定点互补滤波与 PD 诊断。全程不访问外设，也不发出步进脉冲。 */
#include "tilt.h"
#include <stddef.h>

/* 新建或复位状态 t，清除校零累计和故障，无返回值。 */
void tilt_reset(Tilt *t)
{
    t->angle_mdeg = 0;
    t->demand = 0;
    t->ready = 0;
    t->fault = 0;
    t->zero_count = 0;
    t->pitch_zero_mdeg = 0;
    t->gyro_zero_milli = 0;
    t->remainder = 0;
}

/* 输入为已扩展到 32 位的传感器读数或角差，返回同单位绝对值。 */
static int32_t magnitude(int32_t value)
{
    return value < 0 ? -value : value;
}

/* 锁止状态 t，撤销测量有效标志与建议值，无返回值。 */
static void stop(Tilt *t)
{
    t->fault = 1;
    t->ready = 0;
    t->demand = 0;
}

/* 输入原始加速度 ax、az，返回俯仰毫度。+X 向前、+Z 向上，绕 +Y 前倾。
 * 仅在直立 30° 范围内调用。用 r/(1+0.28*r²) 近似 atan(r)，r 为 Q12。
 */
static int32_t pitch(int32_t ax, int32_t az)
{
    int32_t r = -ax * 4096 / az;
    int32_t square = r * r / 4096;
    return r * 57296 / (4096 + square * 28 / 100);
}

/* 用原始样本 s 和俯仰毫度 a 更新 t。连续静止 200 帧才保存零偏，无返回值。 */
static void calibrate(Tilt *t, const int16_t s[6], int32_t a)
{
    int moving = magnitude(s[0]) > 820 || magnitude(s[1]) > 820 ||
                 magnitude(s[2] - 16384) > 820 || magnitude(s[3]) > 262 ||
                 magnitude(s[4]) > 262 || magnitude(s[5]) > 262;

    /* 即便在允许的安装偏角内，缓慢晃动超过 0.6° 也不能当成零偏。 */
    if (moving || (t->zero_count > 0 &&
                   magnitude(a - t->pitch_zero_mdeg / t->zero_count) > 600)) {
        t->zero_count = 0;
        t->pitch_zero_mdeg = 0;
        t->gyro_zero_milli = 0;
        return;
    }
    t->pitch_zero_mdeg += a;
    t->gyro_zero_milli += s[4] * 1000;
    if (++t->zero_count == 200) {
        t->pitch_zero_mdeg /= 200;
        t->gyro_zero_milli /= 200;
        t->ready = 1;
    }
}

/* 输入新样本 s 与间隔 dt_ms，更新 t 的状态、建议值和锁止标志，无返回值。 */
void tilt_update(Tilt *t, const int16_t s[6], uint32_t dt_ms)
{
    int32_t x, y, z, side, norm, a, gyro, integral, pd;

    if (t->fault) {
        return;
    }
    if (s == NULL || dt_ms < 8 || dt_ms > 12) {
        stop(t);
        return;
    }

    /* 三轴先除 2 再平方，最坏和为 3 × 16384²，32 位有符号数足够。
     * 拒绝自由落体、冲击、倒置、倾倒和陀螺接近量程极限的样本。
     */
    x = s[0] / 2;
    y = s[1] / 2;
    z = s[2] / 2;
    side = x * x + y * y;
    norm = side + z * z;
    if (norm < 5734 * 5734 || norm > 10650 * 10650 ||
        z <= 0 || side >= z * z / 3 ||
        magnitude(s[3]) >= 32000 || magnitude(s[4]) >= 32000 ||
        magnitude(s[5]) >= 32000) {
        stop(t);
        return;
    }
    a = pitch(s[0], s[2]);
    if (!t->ready) {
        calibrate(t, s, a);
        return;
    }

    /* 每 131 个原始计数代表 1 °/s。积分保留余数，避免小角速度被截掉。
     * 偏离 1 g 超过约 10% 时，暂不把加减速误当成重力方向变化。
     */
    gyro = s[4] * 1000 - t->gyro_zero_milli;
    integral = gyro * (int32_t)dt_ms + t->remainder;
    t->angle_mdeg += integral / 131000;
    t->remainder = integral % 131000;
    if (norm >= 7373 * 7373 && norm <= 9011 * 9011) {
        t->angle_mdeg += (a - t->pitch_zero_mdeg - t->angle_mdeg) / 50;
    }
    if (magnitude(t->angle_mdeg) >= 30000) {
        stop(t);
        return;
    }

    /* 示意比例为每度 40，阻尼为每度每秒 3。前倾时取正，待实板核对方向。
     * 这是观测用的相对值，不能当作步频、扭矩或驱动器命令。
     */
    pd = (40 * t->angle_mdeg + 3 * (gyro / 131)) / 1000;
    t->demand = pd > 1000 ? 1000 : (pd < -1000 ? -1000 : pd);
}
