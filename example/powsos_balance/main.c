/* POWSOS STM32F103RB 首次上板。上电只闪灯和开串口，绝不自动平衡或转轮。 */
#include "board.h"
#include "tilt.h"
#include <stddef.h>
#ifdef BENCH_JOG
#include "jog.h"
static Jog jog;
static int still;
#endif

static volatile uint32_t ms;
static Tilt tilt;
static int sampling;
static uint32_t last;
static int16_t axes[6];
static int has_sample;
static char output[256];
static unsigned head, tail;

/* 无入参。Keil 启动文件在 C 运行库初始化前调用，使用上电默认 8 MHz HSI。 */
void SystemInit(void)
{
    SCB->VTOR = FLASH_BASE;
}

/* 无入参。只维护毫秒时基，所有通信和控制计算在主循环完成。 */
void SysTick_Handler(void)
{
    ++ms;
}

/* 输入持续微秒数，TIM2 自由运行，允许计数器跨过 65535。 */
void delay_us(uint16_t duration)
{
    uint16_t begin = (uint16_t)TIM2->CNT;
    while ((uint16_t)(TIM2->CNT - begin) < duration) {
    }
}

/* 输入端口、引脚序号和 STM32F1 的四位模式。只修改目标脚。 */
static void mode(GPIO_TypeDef *port, unsigned pin, uint32_t bits)
{
    volatile uint32_t *reg = pin < 8 ? &port->CRL : &port->CRH;
    unsigned shift = (pin & 7u) * 4;
    *reg = (*reg & ~(15u << shift)) | (bits << shift);
}

/* 无入参。预置 STEP 低电平、ATT1/2 高电平，再接通输出，保留 SWD。 */
static void board_init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_IOPBEN |
                    RCC_APB2ENR_IOPCEN | RCC_APB2ENR_USART1EN;
    RCC->APB1ENR |= RCC_APB1ENR_TIM2EN;
    TIM2->PSC = 7;
    TIM2->ARR = 65535;
    TIM2->EGR = TIM_EGR_UG;
    TIM2->CR1 = TIM_CR1_CEN;
    GPIOA->BSRR = (1u << 4) | (1u << 5);
    GPIOB->BSRR = 1u;
    GPIOC->BSRR = 1u << 6;
    GPIOA->BRR = 1u << 1;
    GPIOB->BRR = (1u << 9) | (1u << 1) | (1u << 15);
    mode(GPIOA, 4, 2);
    mode(GPIOA, 5, 2);
    mode(GPIOB, 0, 2);
    mode(GPIOC, 6, 2);
    mode(GPIOA, 1, 2);
    mode(GPIOB, 9, 2);
    mode(GPIOB, 1, 2);
    mode(GPIOB, 15, 2);
    mode(GPIOA, 7, 2);
    mode(GPIOA, 9, 10);
    mode(GPIOA, 10, 4);
    USART1->BRR = 69; /* 8 MHz / 115200，取整到最近的寄存器值。 */
    USART1->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE;
    SysTick_Config(8000);
}

/* 输入单个 ASCII 字节。主循环非阻塞发送，诊断信息拥塞时丢弃，不耽误采样。 */
static void put(char c)
{
    unsigned next = (head + 1u) % sizeof(output);
    if (next != tail) {
        output[head] = c;
        head = next;
    }
}

/* 发送以零结束的短串 s，不依赖 printf 或调试器。 */
static void serial(const char *s)
{
    while (*s) {
        put(*s++);
    }
}

/* 发送一个有符号十进制数 x 和空格。 */
static void number(int32_t x)
{
    char digits[10];
    unsigned n = 0;
    uint32_t v = (uint32_t)x;
    if (x < 0) {
        put('-');
        v = 0u - v;
    }
    do {
        digits[n++] = (char)('0' + v % 10);
        v /= 10;
    } while (v);
    while (n) {
        put(digits[--n]);
    }
    put(' ');
}

/* 无入参。报告校准进度、故障、角度与仅供观察的 PD 输出。 */
static void report(void)
{
    serial("sample ready fault zero mdeg pd ");
    number(sampling);
    number(tilt.ready);
    number(tilt.fault);
    number(tilt.zero_count);
    number(tilt.angle_mdeg);
    number(tilt.demand);
    serial("\r\n");
}

#ifdef BENCH_JOG
/* 无入参。只允许校准后接近直立、IMU 有效且采样未过期的台架。 */
static int permitted(void)
{
    return sampling && still && tilt.ready && !tilt.fault && ms - last <= 12 &&
           tilt.angle_mdeg > -5000 && tilt.angle_mdeg < 5000;
}

/* 输入单轮编号 wheel。先设置方向，再产生一个脉冲，无定时器后台续发。 */
static void pulse(int wheel)
{
    GPIO_TypeDef *port = wheel == 1 ? GPIOB : GPIOA;
    uint32_t step = wheel == 1 ? 1u << 9 : 1u << 1;
    uint32_t direction = wheel == 1 ? 1u << 15 : 1u << 1;
    GPIOB->BSRR = jog.direction ? direction : (direction << 16);
    delay_us(20);
    port->BSRR = step;
    delay_us(40);
    port->BRR = step;
}
#endif

/* 输入串口字符。小写 i 才启用 IMU，s 停止并清空点动，不解除故障。 */
static void command(int c)
{
#ifdef BENCH_JOG
    if (permitted() && (c == 'L' || c == 'R' || c == '+' || c == '-')) {
        jog_command(&jog, c, ms);
        return;
    }
    jog = (Jog){0, 0, 0, 0};
#endif
    if (c == 's' || c < 0) {
        sampling = 0;
        tilt_update(&tilt, NULL, 0);
        serial("STOP\r\n");
    } else if (c == 'i' && !sampling) {
        tilt_reset(&tilt);
        has_sample = 0;
        sampling = imu_begin();
        if (!sampling) {
            tilt_update(&tilt, NULL, 0);
            serial("IMU ERROR\r\n");
        }
        last = ms;
    } else if (c == 'r') {
        if (has_sample) {
            serial("LAST ax ay az gx gy gz ");
            for (int i = 0; i < 6; ++i) {
                number(axes[i]);
            }
            serial("\r\n");
        } else {
            serial("NO SAMPLE\r\n");
        }
    } else if (c == '?') {
        report();
    }
}

/* 无入参。每个周期最多发一个手动脉冲。IMU 失联、超时、倾倒均须重新校零。 */
static void sample_once(void)
{
    int16_t sample[6];
    uint32_t now = ms;
    uint32_t elapsed = now - last;
    last = now;
    int ok = imu_sample(sample);
    if (!ok || ms - now > 6) {
        tilt_update(&tilt, NULL, 0);
    } else {
        for (int i = 0; i < 6; ++i) {
            axes[i] = sample[i];
        }
        has_sample = 1;
        tilt_update(&tilt, sample, elapsed);
    }
    if (tilt.fault) {
        sampling = 0;
    }
#ifdef BENCH_JOG
    /* 若接收缓冲区有新字符，先取消动作，避免漏掉停机指令。 */
    still = ok && !tilt.fault && jog_still(sample);
    int idle = !(USART1->SR & (USART_SR_RXNE | USART_SR_ORE |
                               USART_SR_FE | USART_SR_NE | USART_SR_PE));
    int wheel = jog_step(&jog, permitted() && idle, ms);
    if (wheel) {
        pulse(wheel);
    }
#endif
    static unsigned count;
    if (tilt.fault || ++count >= 20) {
        count = 0;
        report();
    }
}

/* 无入参。上电不访问底板传感器，USB 单板即可核对心跳和串口，持续运行。 */
int main(void)
{
    board_init();
#ifdef BENCH_JOG
    serial("POWSOS BENCH\r\n");
#else
    serial("POWSOS DIAG\r\n");
#endif
    uint32_t blink = ms;
    for (;;) {
        if (ms - blink >= 500) {
            blink = ms;
            GPIOA->ODR ^= 1u << 7;
        }
        if (tail != head && (USART1->SR & USART_SR_TXE)) {
            USART1->DR = (uint8_t)output[tail];
            tail = (tail + 1u) % sizeof(output);
        }
        uint32_t sr = USART1->SR;
        uint32_t errors = USART_SR_FE | USART_SR_NE | USART_SR_ORE | USART_SR_PE;
        if (sr & (USART_SR_RXNE | errors)) {
            int c = (int)(USART1->DR & 255u);
            command((sr & errors) ? -1 : c);
        }
        if (sampling && ms - last >= 10) {
            sample_once();
        }
    }
}
