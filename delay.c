#include "delay.h"

// 记录 1us 需要跳跃的时钟周期数
static uint32_t fac_us = 0;

/**
 * @brief  延时函数初始化
 * @note   必须在系统时钟初始化完成（即 SYSCFG_DL_init() 执行）后调用
 */
void delay_init(void) {
    // SysTick 的时钟源固定为 CPU 核心时钟
    // 计算走过 1 微秒需要多少个 tick
    fac_us = CPU_CLK_FREQ / 1000000;
}

/**
 * @brief  微秒级延时
 * @param  us: 要延时的微秒数
 */
void delay_us(uint32_t us) {
    uint32_t ticks = us * fac_us;
    
    SysTick->LOAD = ticks - 1;  // 设置重装载寄存器的值
    SysTick->VAL  = 0;          // 清空当前计数值，这同时会清除 CTRL 中的 COUNTFLAG 标志位
    
    // 启动 SysTick：使用内核时钟源 (Bit 2 = 1)，使能定时器 (Bit 0 = 1)
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_ENABLE_Msk; 
    
    // 轮询等待，直到计数器递减到 0，硬件自动置位 COUNTFLAG (Bit 16)
    while (!(SysTick->CTRL & SysTick_CTRL_COUNTFLAG_Msk)); 
    
    SysTick->CTRL = 0;          // 延时到达，关闭定时器
}

/**
 * @brief  毫秒级延时
 * @param  ms: 要延时的毫秒数
 */
void delay_ms(uint32_t ms) {
    // 采用循环调用微秒延时的方法
    // 原因：SysTick 的 LOAD 寄存器是 24 位的，最大只能装载 0xFFFFFF (16,777,215)。
    // 在 32MHz 主频下，一次最多只能延时约 524ms。
    // 分解成多次 1ms 的调用，可以避免计算溢出，支持任意长度的毫秒延时。
    while (ms--) {
        delay_us(1000);
    }
}