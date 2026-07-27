#include "motor.h"

/**
 * @brief  电机底层初始化
 */
void Motor_Init(void) 
{
    // 强制启动 PWM 定时器（如果在 SysConfig 中勾选了 Start Timer，此句可省略，但加上更保险）
    DL_Timer_startCounter(PWM_MOTOR_INST);
    
    /* 待机：方向脚全 0 + PWM 0。不要用 Motor_Stop()（IN 全 1 + 满 PWM 短接刹车，上电会乱动） */
    Motor_SetSpeed(0, 0);
}

/**
 * @brief  设置小车左右轮速度
 * @param  leftSpeed:  左轮速度，范围 -1000 到 1000 (正数前进，负数后退)
 * @param  rightSpeed: 右轮速度，范围 -1000 到 1000 (正数前进，负数后退)
 */
void Motor_SetSpeed(int leftSpeed, int rightSpeed)
{
    /* ================= 控制左电机 (Motor A -> PWMA, AIN1, AIN2) ================= */
    if (leftSpeed > 0) 
    {
        // 限幅保护，防止传入数值超过定时器周期导致溢出
        if (leftSpeed > MOTOR_MAX_SPEED) leftSpeed = MOTOR_MAX_SPEED;
        
        // 正转：AIN1 高，AIN2 低
        DL_GPIO_setPins(MOTOR_PORT, MOTOR_AIN1_PIN);
        DL_GPIO_clearPins(MOTOR_PORT, MOTOR_AIN2_PIN);
        // 更新占空比 (Channel 0)
        DL_Timer_setCaptureCompareValue(PWM_MOTOR_INST, leftSpeed, GPIO_PWM_MOTOR_C0_IDX);
    }
    else if (leftSpeed < 0) 
    {
        if (leftSpeed < -MOTOR_MAX_SPEED) leftSpeed = -MOTOR_MAX_SPEED;
        
        // 反转：AIN1 低，AIN2 高
        DL_GPIO_clearPins(MOTOR_PORT, MOTOR_AIN1_PIN);
        DL_GPIO_setPins(MOTOR_PORT, MOTOR_AIN2_PIN);
        // 传入绝对值作为占空比
        DL_Timer_setCaptureCompareValue(PWM_MOTOR_INST, -leftSpeed, GPIO_PWM_MOTOR_C0_IDX);
    }
    else 
    {
        // 停止：待命模式
        DL_GPIO_clearPins(MOTOR_PORT, MOTOR_AIN1_PIN | MOTOR_AIN2_PIN);
        DL_Timer_setCaptureCompareValue(PWM_MOTOR_INST, 0, GPIO_PWM_MOTOR_C0_IDX);
    }

    /* ================= 控制右电机 (Motor B -> PWMB, BIN1, BIN2) ================= */
    if (rightSpeed > 0) 
    {
        if (rightSpeed > MOTOR_MAX_SPEED) rightSpeed = MOTOR_MAX_SPEED;
        
        // 正转：BIN1 高，BIN2 低
        DL_GPIO_setPins(MOTOR_PORT, MOTOR_BIN1_PIN);
        DL_GPIO_clearPins(MOTOR_PORT, MOTOR_BIN2_PIN);
        // 更新占空比 (Channel 1)
        DL_Timer_setCaptureCompareValue(PWM_MOTOR_INST, rightSpeed, GPIO_PWM_MOTOR_C1_IDX);
    }
    else if (rightSpeed < 0) 
    {
        if (rightSpeed < -MOTOR_MAX_SPEED) rightSpeed = -MOTOR_MAX_SPEED;
        
        // 反转：BIN1 低，BIN2 高
        DL_GPIO_clearPins(MOTOR_PORT, MOTOR_BIN1_PIN);
        DL_GPIO_setPins(MOTOR_PORT, MOTOR_BIN2_PIN);
        DL_Timer_setCaptureCompareValue(PWM_MOTOR_INST, -rightSpeed, GPIO_PWM_MOTOR_C1_IDX);
    }
    else 
    {
        // 停止：待命模式
        DL_GPIO_clearPins(MOTOR_PORT, MOTOR_BIN1_PIN | MOTOR_BIN2_PIN);
        DL_Timer_setCaptureCompareValue(PWM_MOTOR_INST, 0, GPIO_PWM_MOTOR_C1_IDX);
    }
}

/**
 * @brief  紧急刹车（双轮停止）
 */
void Motor_Stop(void)
{
    // TB6612 短接电机两端实现电磁刹车 (IN1=1, IN2=1)
    DL_GPIO_setPins(MOTOR_PORT, MOTOR_AIN1_PIN | MOTOR_AIN2_PIN | MOTOR_BIN1_PIN | MOTOR_BIN2_PIN);
    DL_Timer_setCaptureCompareValue(PWM_MOTOR_INST, MOTOR_MAX_SPEED, GPIO_PWM_MOTOR_C0_IDX);
    DL_Timer_setCaptureCompareValue(PWM_MOTOR_INST, MOTOR_MAX_SPEED, GPIO_PWM_MOTOR_C1_IDX);
}