/* POWSOS 姿态诊断。只输出观测和无量纲建议值，没有电机控制接口。 */
#ifndef POWSOS_TILT_H
#define POWSOS_TILT_H

#include <stdint.h>

/* 俯仰角单位为毫度，前倾为正。仅在 ready 且无 fault 时读建议值。
 * zero_count 为连续静止帧数。两个 zero 字段校零时累加，完成后保存均值。
 * remainder 保存陀螺积分不足一毫度的余数。
 */
typedef struct {
    int32_t angle_mdeg;
    int32_t demand;             /* -1000 到 +1000，仅供观察。 */
    int ready;
    int fault;
    int32_t zero_count;
    int32_t pitch_zero_mdeg;
    int32_t gyro_zero_milli;    /* 陀螺原始读数的千分之一为单位。 */
    int32_t remainder;
} Tilt;

/* 初始化状态 t 或解除锁止。调用后必须重新直立校零，无返回值。 */
void tilt_reset(Tilt *t);

/* 一次只传一帧新样本。sample 为 ±2 g、±250 °/s 量程下的原始读数，
 * 顺序 ax, ay, az, gx, gy, gz。dt_ms 为经过的毫秒数。
 * 结果写回 t，无返回值。读数缺失或过期时传 NULL 和 0，锁止至显式复位。
 */
void tilt_update(Tilt *t, const int16_t sample[6], uint32_t dt_ms);

#endif
