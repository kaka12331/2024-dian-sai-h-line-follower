#ifndef __PID_H
#define __PID_H

#include <stdint.h>

/**
 * @brief 位置式 PID 控制器核心结构体
 * * 想象你在开车：
 * P (比例) 就是你看到车速慢了，一脚踩下油门的力度。差得越多，踩得越深。
 * I (积分) 就是上坡时，你发现踩着油门车速还是上不去（存在静态误差），于是你随着时间推移，慢慢把油门越踩越深。
 * D (微分) 就是你发现车速飙得太快即将超速时，提前松油门甚至带点刹车的预判动作。
 */
typedef struct {
    /* ================= 控制参数 (调参调的就是这三个) ================= */
    float kp;           // 比例系数: 决定响应速度。Kp越大，车速拉升越快，但太大容易让车速一快一慢疯狂抖动。
    float ki;           // 积分系数: 消除静态误差。应对爬坡或没电时的动力不足，但太大容易导致速度冲过头(超调)。
    float kd;           // 微分系数: 抑制震荡。相当于阻尼器，预测误差变化趋势，防止P和I用力过猛。

    /* ================= 运行状态 (算法自动更新，外界只读) ================= */
    float target;       // 目标期望值: 你希望小车达到的速度 (比如: 50 脉冲/10ms)
    float actual;       // 实际测量值: 编码器真实测回来的当前速度
    
    float error;        // 当前偏差: (目标值 - 实际值)。正数代表太慢要加速，负数代表太快要减速。
    float last_error;   // 上次偏差: 上一个运算周期的 error。用来和当前 error 相减，计算出变化趋势供 D 项使用。
    float integral;     // 积分累加池: 把历史所有的误差全都加进这个池子里。
    
    /* ================= 安全限幅 (极其重要的保护机制) ================= */
    float out_limit;    // 输出绝对限幅: 最终算出的油门(PWM)最大能给多少。比如你的 PWM 周期是 1000，这里就填 1000。
    float int_limit;    // 积分池限幅: 防积分饱和(Anti-windup)。假如车轮被卡死，误差会一直很大，积分池会爆炸。设个上限防止轮子松开后失控疯跑。
    
    /* ================= 最终结果 ================= */
    float output;       // 计算结果: 最终丢给底层定时器的 PWM 占空比数值。
} PID_TypeDef;

// 外部可以调用的函数 API
void PID_Init(PID_TypeDef *pid, float p, float i, float d, float out_limit, float int_limit);
void PID_SetTarget(PID_TypeDef *pid, float target_val);
float PID_Calc(PID_TypeDef *pid, float actual_val);
void PID_Reset(PID_TypeDef *pid);

#endif /* __PID_H */