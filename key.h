#ifndef KEY_H
#define KEY_H

#include "ti_msp_dl_config.h"
#include <stdbool.h>
#include <stdint.h>

/* 4 个按键编号（与 SysConfig 中 KEY1~KEY4 对应） */
typedef enum {
    KEY_1 = 0,  /* PB14 */
    KEY_2,      /* PB17 */
    KEY_3,      /* PA17 */
    KEY_4,      /* PB19 */
    KEY_COUNT
} KeyId_t;

void Key_Init(void);

/** 放在 10ms 定时器中断中调用，扫描并消抖全部 4 键 */
void Key_Update(void);

/**
 * @brief  取一次“按下边沿”事件（读后自动清零，避免重复触发）
 * @param  id  KEY_1 ~ KEY_4
 * @retval true  有效短按（消抖后首次确认按下）
 */
bool Key_GetPress(KeyId_t id);

#endif /* KEY_H */
