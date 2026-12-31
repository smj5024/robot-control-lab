/* MPU6050 的限时开漏总线。PB10 为 SCL，PB11 为 SDA，必须有外部上拉。 */
#include "board.h"

#define SCL (1u << 10)
#define SDA (1u << 11)
static uint8_t address;

/* 指定开漏线和释放状态。高电平只能由上拉电阻提供。 */
static void drive(uint32_t pin, int release)
{
    GPIOB->BSRR = release ? pin : (pin << 16);
    delay_us(5);
}

/* 无入参。允许从机拉伸时钟，超过 100 微秒即报告失败。 */
static int rise(void)
{
    drive(SCL, 1);
    for (int i = 0; i < 20; ++i) {
        if (GPIOB->IDR & SCL) {
            return 1;
        }
        delay_us(5);
    }
    return 0;
}

/* 无入参。发送起始条件，SDA 被占用时不继续事务。 */
static int start(void)
{
    drive(SDA, 1);
    if (!rise() || !(GPIOB->IDR & SDA)) {
        return 0;
    }
    drive(SDA, 0);
    drive(SCL, 0);
    return 1;
}

/* 输入前序通信状态。失败也释放两根线，停止失败返回 0。 */
static int finish(int ok)
{
    drive(SCL, 0);
    drive(SDA, 0);
    int high = rise();
    drive(SDA, 1);
    return ok && high && (GPIOB->IDR & SDA);
}

/* 发送一个字节，低电平应答时返回 1。 */
static int send_byte(uint8_t data)
{
    for (int bit = 7; bit >= 0; --bit) {
        drive(SDA, data & (1u << bit));
        if (!rise()) {
            return 0;
        }
        drive(SCL, 0);
    }
    drive(SDA, 1);
    int ack = rise() && !(GPIOB->IDR & SDA);
    drive(SCL, 0);
    return ack;
}

/* 从 reg 起连续读取 count 字节到 data，最后一字节不应答。 */
static int read_regs(uint8_t reg, uint8_t *data, int count)
{
    if (!start() || !send_byte(address) || !send_byte(reg) ||
        !start() || !send_byte(address | 1u)) {
        return finish(0);
    }
    for (int n = 0; n < count; ++n) {
        drive(SDA, 1);
        uint8_t byte = 0;
        for (int bit = 0; bit < 8; ++bit) {
            if (!rise()) {
                return finish(0);
            }
            byte = (uint8_t)((byte << 1) | ((GPIOB->IDR & SDA) != 0));
            drive(SCL, 0);
        }
        data[n] = byte;
        drive(SDA, n == count - 1);
        if (!rise()) {
            return finish(0);
        }
        drive(SCL, 0);
    }
    return finish(1);
}

/* 写入 reg 的完整字节 value 并回读，防止量程和换算不符。 */
static int set_reg(uint8_t reg, uint8_t value)
{
    uint8_t check;
    return finish(start() && send_byte(address) && send_byte(reg) &&
                  send_byte(value)) &&
           read_regs(reg, &check, 1) && check == value;
}

/* 无入参。仅在用户确认 IMU 供电后调用，返回识别和初始化是否成功。 */
int imu_begin(void)
{
    GPIOB->BSRR = SCL | SDA;
    /* PB10/11 低速开漏，保留同端口的步进和方向配置。 */
    GPIOB->CRH = (GPIOB->CRH & ~(0xffu << 8)) | (0x66u << 8);
    uint8_t id = 0;
    for (int raw = 0x68; raw <= 0x69; ++raw) {
        address = (uint8_t)(raw << 1);
        if (read_regs(0x75, &id, 1) && id == 0x68) {
            /* 关闭休眠，滤波后 1 kHz 分频为 200 Hz。主控每 10 ms 取最新帧。 */
            if (!set_reg(0x6b, 1)) {
                return 0;
            }
            for (int ms = 0; ms < 100; ++ms) {
                delay_us(1000);
            }
            return set_reg(0x6c, 0) && set_reg(0x1a, 3) && set_reg(0x19, 4) &&
                   set_reg(0x1b, 0) && set_reg(0x1c, 0) && set_reg(0x38, 1);
        }
    }
    return 0;
}

/* 读新鲜的六轴原始值，sample 顺序为三轴加速度和三轴角速度，失败返回 0。 */
int imu_sample(int16_t sample[6])
{
    uint8_t bytes[15];
    /* 从 INT_STATUS 连读，跳过温度。未就绪样本不得重复用于积分。 */
    if (!read_regs(0x3a, bytes, 15) || !(bytes[0] & 1u)) {
        return 0;
    }
    for (int i = 0; i < 6; ++i) {
        int k = 1 + 2 * i + (i >= 3 ? 2 : 0);
        sample[i] = (int16_t)((bytes[k] << 8) | bytes[k + 1]);
    }
    return 1;
}
