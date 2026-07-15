#include "encoder.h"

// ================== 内部变量 ==================
uint32_t gpio_interrup1, gpio_interrup2;
volatile int Get_Encoder_countA = 0, Get_Encoder_countB = 0;

// ================== 全局变量定义 ==================
volatile int32_t encoderA_cnt = 0, encoderB_cnt = 0;       
volatile int32_t total_pulse_A = 0, total_pulse_B = 0;     

volatile float velocity_A = 0.0f, velocity_B = 0.0f;       
volatile float distance_A = 0.0f, distance_B = 0.0f;       

// ================== 周期性更新函数 (10ms调用一次) ==================
void Encoder_Update(void)
{
    // ---------------- 1. 采集脉冲 ----------------
    encoderA_cnt = Get_Encoder_countA;
    encoderB_cnt = -Get_Encoder_countB; // B轮如果反装，加负号抵消
    
    // 清空底层计数值，准备下个 10ms
    Get_Encoder_countA = 0;
    Get_Encoder_countB = 0;

    // ---------------- 2. 计算距离 ----------------
    // 累加总脉冲
    total_pulse_A += encoderA_cnt;
    total_pulse_B += encoderB_cnt;
    
    // 距离 = 总脉冲 * (轮子周长 / 转一圈的总脉冲)
    distance_A = total_pulse_A * (PI * WHEEL_DIAMETER_M / PULSE_PER_TURN);
    distance_B = total_pulse_B * (PI * WHEEL_DIAMETER_M / PULSE_PER_TURN);

    // ---------------- 3. 计算速度 ----------------
    // 10ms内位移 = 10ms内脉冲数 * (轮子周长 / 转一圈的总脉冲)
    // 速度(m/s) = 10ms内位移 / 0.01秒 = 10ms内位移 * 100.0
    velocity_A = (encoderA_cnt * (PI * WHEEL_DIAMETER_M / PULSE_PER_TURN)) * 100.0f;
    velocity_B = (encoderB_cnt * (PI * WHEEL_DIAMETER_M / PULSE_PER_TURN)) * 100.0f;
}

// ================== 外部中断服务函数 (脉冲计数) ==================
void GROUP1_IRQHandler(void)
{
    gpio_interrup1 = DL_GPIO_getEnabledInterruptStatus(ENCODERA_PORT,ENCODERA_E1A_PIN|ENCODERA_E1B_PIN);
    gpio_interrup2 = DL_GPIO_getEnabledInterruptStatus(ENCODERB_PORT,ENCODERB_E2A_PIN|ENCODERB_E2B_PIN);
    
    //encoderA
    if((gpio_interrup1 & ENCODERA_E1A_PIN)==ENCODERA_E1A_PIN)
    {
        if(!DL_GPIO_readPins(ENCODERA_PORT,ENCODERA_E1B_PIN))
            Get_Encoder_countA--;
        else
            Get_Encoder_countA++;
    }
    else if((gpio_interrup1 & ENCODERA_E1B_PIN)==ENCODERA_E1B_PIN)
    {
        if(!DL_GPIO_readPins(ENCODERA_PORT,ENCODERA_E1A_PIN))
            Get_Encoder_countA++;
        else
            Get_Encoder_countA--;
    }
    
    //encoderB
    if((gpio_interrup2 & ENCODERB_E2A_PIN)==ENCODERB_E2A_PIN)
    {
        if(!DL_GPIO_readPins(ENCODERB_PORT,ENCODERB_E2B_PIN))
            Get_Encoder_countB--;
        else
            Get_Encoder_countB++;
    }
    else if((gpio_interrup2 & ENCODERB_E2B_PIN)==ENCODERB_E2B_PIN)
    {
        if(!DL_GPIO_readPins(ENCODERB_PORT,ENCODERB_E2A_PIN))
            Get_Encoder_countB++;                
        else              
            Get_Encoder_countB--;
    }
    
    DL_GPIO_clearInterruptStatus(ENCODERA_PORT,ENCODERA_E1A_PIN|ENCODERA_E1B_PIN);
    DL_GPIO_clearInterruptStatus(ENCODERB_PORT,ENCODERB_E2A_PIN|ENCODERB_E2B_PIN);
}