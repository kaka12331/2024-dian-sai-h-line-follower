#ifndef TRACK_H
#define TRACK_H

#include "ti_msp_dl_config.h"

// ==========================================
// 宏定义配置
// ==========================================
// 请根据 SysConfig 中 TIMG0 (PWM_MOTOR_INST) 的 Timer Period (Load Value) 修改
// 假设你配置的周期是 1000，则填 1000
#define MAX_PWM_VALUE   1000  

// ==========================================
// 循迹小车结构体定义
// ==========================================
typedef struct {
    float Kp;            // 比例系数
    float Ki;            // 积分系数
    float Kd;            // 微分系数
    
    float previous_error;// 记录上一次的误差，用于微分计算和脱线记忆
    float integral;      // 误差积分
    
    int base_speed;      // 基础前进速度 (0 ~ MAX_PWM_VALUE)
} TrackCar_t;

// ==========================================
// 函数声明
// ==========================================

/**
 * @brief 初始化循迹小车控制参数
 */
void TrackCar_Init(TrackCar_t *car, int baseSpeed, float kp, float ki, float kd);

/**
 * @brief 底层电机控制
 */
void TrackCar_SetMotorLeft(int speed);
void TrackCar_SetMotorRight(int speed);
void TrackCar_Stop(void);

/**
 * @brief 读取传感器原始状态 (返回 6bit 状态位，中间 A4~A9)
 */
uint8_t TrackCar_ReadRaw(void);

/**
 * @brief 查表法获取当前赛道误差值 (6 路中间探头)
 */
float TrackCar_GetError(TrackCar_t *car);

/**
 * @brief 读 12 路原始状态：返回低 12 位，bit11=A1(最左) … bit0=A12(最右)
 */
uint16_t TrackCar_ReadRaw12(void);

/**
 * @brief 12 路混合误差：中间 A4~A9 走原查表；外侧 6 路压线则给大误差补强
 */
float TrackCar_GetError12(TrackCar_t *car);

/**
 * @brief 循迹主运算 (需在主循环或定时器中断中周期性调用)
 */
void TrackCar_Run(TrackCar_t *car);

#endif // TRACK_CAR_H