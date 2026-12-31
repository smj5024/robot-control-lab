/* 台架点动的串口状态机。没有持续运行或双轮同时运动的命令。 */
#ifndef POWSOS_JOG_H
#define POWSOS_JOG_H
#include <stdint.h>

typedef struct {
    int wheel;           /* 1 左轮，2 右轮 */
    int direction;       /* FR 引脚电平，不预判实车正反向 */
    unsigned remaining;
    uint32_t since_ms;
} Jog;

/* 输入六轴原始读数，要求近似直立静止，返回点动许可。 */
int jog_still(const int16_t sample[6]);

/* 输入清零的结构体、单字节命令和毫秒时钟。非法序列清空本次选择。 */
void jog_command(Jog *j, int command, uint32_t now);

/* 每次新 IMU 样本调用。返回 0 或待发一个脉冲的轮号，失效即取消。 */
int jog_step(Jog *j, int upright, uint32_t now);
#endif
