#include "key.h"

/* 消抖：10ms 进一次，2 次 = 20ms */
#define KEY_DEBOUNCE_TICKS  2

typedef struct {
    GPIO_Regs *port;
    uint32_t   pin;
} KeyHw_t;

/* 与 ti_msp_dl_config.h 中 KEY_KEY1~4 宏对应 */
static const KeyHw_t s_key_hw[KEY_COUNT] = {
    { KEY_KEY1_PORT, KEY_KEY1_PIN },
    { KEY_KEY2_PORT, KEY_KEY2_PIN },
    { KEY_KEY3_PORT, KEY_KEY3_PIN },
    { KEY_KEY4_PORT, KEY_KEY4_PIN },
};

static uint8_t s_count[KEY_COUNT];
static bool    s_flag[KEY_COUNT];

void Key_Init(void)
{
    for (int i = 0; i < KEY_COUNT; i++) {
        s_count[i] = 0;
        s_flag[i]  = false;
    }
}

/**
 * 低电平有效（上拉，按下接地）。
 * 仅在“按下沿”置位一次，长按不重复触发；松手后清计数，可再按。
 */
static void Key_ScanOne(KeyId_t id)
{
    bool pressed = ((DL_GPIO_readPins(s_key_hw[id].port, s_key_hw[id].pin)
                     & s_key_hw[id].pin) == 0);

    if (pressed) {
        if (s_count[id] < KEY_DEBOUNCE_TICKS) {
            s_count[id]++;
            if (s_count[id] == KEY_DEBOUNCE_TICKS) {
                s_flag[id] = true;
            }
        }
    } else {
        s_count[id] = 0;
    }
}

void Key_Update(void)
{
    for (int i = 0; i < KEY_COUNT; i++) {
        Key_ScanOne((KeyId_t)i);
    }
}

bool Key_GetPress(KeyId_t id)
{
    if (id >= KEY_COUNT) {
        return false;
    }
    if (s_flag[id]) {
        s_flag[id] = false;
        return true;
    }
    return false;
}
