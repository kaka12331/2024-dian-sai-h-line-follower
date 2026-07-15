#include "key.h"

// 按键消抖阈值（以定时器进入次数为单位，10ms进一次的话，2次就是20ms）
#define KEY_DEBOUNCE_TICKS 2 

static uint8_t  key_count = 0;        // 消抖计数器
static bool     flag_key_pressed = false; // 按键触发标志位

void Key_Init(void)
{
    // GPIO初始化已在 SysConfig 自动生成的 SYSCFG_DL_init() 中完成
    // 此处仅初始化软件变量
    key_count = 0;
    flag_key_pressed = false;
}

// =========================================================
// 核心扫描函数 (请放在 10ms 定时器中断中)
// =========================================================
void Key_Update(void)
{
    // 读取引脚状态。假设按键带有上拉，按下时短路接地，为低电平(0)
    bool is_pressed = ((DL_GPIO_readPins(KEY_PORT, KEY_PB21_PIN) & KEY_PB21_PIN) == 0);

    if (is_pressed) 
    {
        // 如果检测到按下，开始计数
        if (key_count < KEY_DEBOUNCE_TICKS) 
        {
            key_count++;
            
            // 当刚好达到消抖阈值时，认为按键有效按下，置位标志位！
            if (key_count == KEY_DEBOUNCE_TICKS) 
            {
                flag_key_pressed = true; 
            }
        }
        // 如果 key_count 超过了，说明是长按，不做处理，避免重复触发
    } 
    else 
    {
        // 如果引脚变成高电平（松手或遇到抖动），直接清零计数器
        key_count = 0;
    }
}

// =========================================================
// 获取按键按下事件 (主循环调用)
// =========================================================
bool Key_GetPress(void)
{
    if (flag_key_pressed) 
    {
        flag_key_pressed = false; // 读取后立刻清零，防止在主循环中被重复读取
        return true;
    }
    return false;
}