#ifndef __DELAY_H
#define __DELAY_H

#include "ti_msp_dl_config.h" // 引入 TI SDK 的底层配置文件和 CMSIS 核心定义

/* 请根据你的实际系统主频修改此处 */
/* 目前默认你的 BUSCLK 为 32MHz */
#define CPU_CLK_FREQ    (32000000)

void delay_init(void);
void delay_us(uint32_t us);
void delay_ms(uint32_t ms);

#endif /* __DELAY_H */