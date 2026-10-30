#include "delay.h"

/* 改用 TIM7 计数器实现微秒延时。
 * 背景：DWT->CYCCNT 在第一次 TIM2 中断到来时会停止计数（实测复现，
 * 使能位仍为 1、无 fault），delay_us 会变成死循环把系统冻死在中断里。
 * TIM7 是 HAL 时基，1MHz 计数、ARR=999（1ms 溢出），已验证持续运行。 */

void delay_us(uint32_t us)
{
    if (us == 0) return;
    /* TIM7->CNT 以 1MHz 递增，1 个计数 = 1us，16 位回绕差值天然正确 */
    uint16_t start = TIM7->CNT;
    while ((uint16_t)(TIM7->CNT - start) < (uint16_t)us) { }
}

void delay_ms(uint32_t ms)
{
    while (ms--) {
        delay_us(1000);
    }
}

uint32_t micros(void)
{
    /* uwTick 由 TIM7 中断每 1ms +1；TIM7->CNT 恰好是 0~999 的亚毫秒计数。
     * 回绕瞬间 uwTick 与 CNT 可能有一拍不一致，getVelocity 的 Ts 保护
     * (Ts<1e-6 || Ts>0.5 时钳到 1ms) 会把毛刺吞掉。 */
    return uwTick * 1000u + TIM7->CNT;
}
