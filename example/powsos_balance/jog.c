/* 只允许先选轮再指定方向，每次最多十二个脉冲。 */
#include "jog.h"

/* 逐帧核对三轴加速度和转速，避免侧倾或滤波滞后时仍然发出脉冲。 */
int jog_still(const int16_t sample[6])
{
    if (!sample || sample[2] < 15564 || sample[2] > 17204) {
        return 0;
    }
    for (int i = 0; i < 6; ++i) {
        if (i == 2) {
            continue;
        }
        /* ±2 g 和 ±250 °/s。水平各轴约 0.05 g，转速各轴 3 °/s。 */
        int limit = i < 2 ? 820 : 393;
        if (sample[i] < -limit || sample[i] > limit) {
            return 0;
        }
    }
    return 1;
}

/* 输入串口单字节与系统毫秒数，记录选择，不直接改变引脚。 */
void jog_command(Jog *j, int command, uint32_t now)
{
    if (j->remaining != 0) {
        *j = (Jog){0, 0, 0, 0};
    } else if (command == 'L' || command == 'R') {
        j->wheel = command == 'L' ? 1 : 2;
        j->since_ms = now;
    } else if (j->wheel && now - j->since_ms < 1500u &&
               (command == '+' || command == '-')) {
        j->direction = command == '+';
        j->remaining = 12;
        j->since_ms = now;
    } else {
        *j = (Jog){0, 0, 0, 0};
    }
}

/* 输入姿态许可和当前时刻。超时或姿态无效时丢弃指令，恢复后不自动续转。 */
int jog_step(Jog *j, int upright, uint32_t now)
{
    uint32_t timeout = j->remaining ? 160u : 1500u;
    if (!upright || now - j->since_ms >= timeout) {
        *j = (Jog){0, 0, 0, 0};
    }
    if (!j->remaining) {
        return 0;
    }
    int wheel = j->wheel;
    if (--j->remaining == 0) {
        j->wheel = 0;
    }
    return wheel;
}
