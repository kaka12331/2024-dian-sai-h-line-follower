#ifndef KEY_H
#define KEY_H

#include "ti_msp_dl_config.h"
#include <stdbool.h>

// ==========================================
// 函数声明
// ==========================================

// 初始化按键状态
void Key_Init(void);

// 放在 10ms 定时器中断中周期调用的扫描函数
void Key_Update(void);

// 主循环获取按键是否按下 (带有自动清零机制)
bool Key_GetPress(void);

#endif // KEY_H