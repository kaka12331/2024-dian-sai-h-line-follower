#include "pid.h"

/**
 * @brief  初始化 PID 控制器
 * @note   把内存里的垃圾数据清零，并装载你设定的 P、I、D 参数和安全限幅。
 */
void PID_Init(PID_TypeDef *pid, float p, float i, float d, float out_limit, float int_limit) 
{
    // 装载控制参数
    pid->kp = p;
    pid->ki = i;
    pid->kd = d;
    
    // 状态量全部清零
    pid->target = 0.0f;
    pid->actual = 0.0f;
    pid->error = 0.0f;
    pid->last_error = 0.0f;
    pid->integral = 0.0f;
    
    // 装载安全保护限幅
    pid->out_limit = out_limit;
    pid->int_limit = int_limit;
    
    pid->output = 0.0f;
}

/**
 * @brief  设置控制器的目标值
 * @param  target_val: 你想让车跑多快（通常是单位时间内的编码器脉冲数）
 */
void PID_SetTarget(PID_TypeDef *pid, float target_val) 
{
    pid->target = target_val;
}

/**
 * @brief  重置 PID 的内部记忆状态
 * @note   什么情况下用？
 * 比如小车原本在高速跑，你突然让它急刹车停止。过了一会儿再次启动时，
 * 积分池里可能还残留着之前巨大的误差数据。为了防止它起步瞬间“窜车”，
 * 在重新启动前，调用这个函数把它的记忆清空。
 */
void PID_Reset(PID_TypeDef *pid) 
{
    pid->error = 0.0f;
    pid->last_error = 0.0f;
    pid->integral = 0.0f;
    pid->output = 0.0f;
}

/**
 * @brief  计算 PID 核心算法 (必须放在固定的定时器中断里周期性调用！)
 * @param  actual_val: 此时此刻传感器测回来的真实数值 (编码器速度)
 * @retval 算出的 PWM 占空比输出值
 */
float PID_Calc(PID_TypeDef *pid, float actual_val) 
{
    // 1. 更新当前实际速度，并计算出当前的偏差
    pid->actual = actual_val;
    pid->error = pid->target - pid->actual;
    
    // 2. I项核心：累加历史误差到积分池
    // 只要系统存在一点点偏差，积分池就会慢慢变大，最终顶出一个力矩消除静差。
    pid->integral += pid->error;
    
    // 3. I项保护：积分抗饱和限幅 (Anti-windup)
    // 防止因为外界物理原因(如电机堵转)导致实际速度一直达不到目标，使得积分池被无限撑大。
    if (pid->integral > pid->int_limit) {
        pid->integral = pid->int_limit;    // 超过正向极限，强行锁死在极限位置
    } else if (pid->integral < -pid->int_limit) {
        pid->integral = -pid->int_limit;   // 超过负向极限，强行锁死在极限位置
    }
    
    // 4. 数学公式落地：组合 P、I、D 三股力量
    pid->output = (pid->kp * pid->error)                                // P项：现在差多少，就按比例出多大力
                  + (pid->ki * pid->integral)                           // I项：历史上差多少，累加起来出持久力
                  + (pid->kd * (pid->error - pid->last_error));         // D项：这次的偏差减去上次的偏差，代表变化率。如果误差在急速缩小，D项就会变成负数，产生一个刹车力矩防止冲过头。
                  
    // 5. 记忆传递：把这次的偏差保存下来，下次算 D 项的时候当做“历史参考”
    pid->last_error = pid->error;
    
    // 6. 总输出保护：输出限幅
    // 无论 PID 算出来的数值有多离谱（比如算出来要给 20000 的油门），
    // 我们的单片机 PWM 寄存器最大只能接受 1000。所以必须强行拦截超出范围的值。
    if (pid->output > pid->out_limit) {
        pid->output = pid->out_limit;
    } else if (pid->output < -pid->out_limit) {
        pid->output = -pid->out_limit;
    }
    
    // 7. 返回最终能直接写进底层寄存器的值
    return pid->output;
}