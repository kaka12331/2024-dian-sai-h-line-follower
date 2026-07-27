#include "track.h"

// =========================================================
// 12 路外侧探头表（左 A1~A3 / 右 A12~A10，均从最外向内）
// 压线时给超过查表 4.5 的大误差抢急弯：A1/A12=6.0, A2/A11=5.5, A3/A10=5.0
// =========================================================
static const uint32_t s_outL_pin[3] = { XUNJI_A1_PIN,  XUNJI_A2_PIN,  XUNJI_A3_PIN  };
static const uint32_t s_outR_pin[3] = { XUNJI_A12_PIN, XUNJI_A11_PIN, XUNJI_A10_PIN };
static const float    s_out_err[3]  = { 6.0f, 5.5f, 5.0f };

// =========================================================
// 初始化参数
// =========================================================
void TrackCar_Init(TrackCar_t *car, int baseSpeed, float kp, float ki, float kd) 
{
    car->base_speed = baseSpeed;
    car->Kp = kp;
    car->Ki = ki;
    car->Kd = kd;
    car->previous_error = 0.0f;
    car->integral = 0.0f;
}

// =========================================================
// 底层电机控制 
// (正数正转，负数反转)
// =========================================================
void TrackCar_SetMotorLeft(int speed) 
{
    // 限制占空比不超载
    if (speed > MAX_PWM_VALUE) speed = MAX_PWM_VALUE;
    if (speed < -MAX_PWM_VALUE) speed = -MAX_PWM_VALUE;

    if (speed > 0) {
        // 正转 (AIN1=H, AIN2=L) -> 视电机实际接线而定
        DL_GPIO_setPins(MOTOR_PORT, MOTOR_AIN1_PIN);
        DL_GPIO_clearPins(MOTOR_PORT, MOTOR_AIN2_PIN);
        DL_Timer_setCaptureCompareValue(PWM_MOTOR_INST, speed, GPIO_PWM_MOTOR_C0_IDX);
    } else if (speed < 0) {
        // 反转 (AIN1=L, AIN2=H)
        DL_GPIO_clearPins(MOTOR_PORT, MOTOR_AIN1_PIN);
        DL_GPIO_setPins(MOTOR_PORT, MOTOR_AIN2_PIN);
        DL_Timer_setCaptureCompareValue(PWM_MOTOR_INST, -speed, GPIO_PWM_MOTOR_C0_IDX);
    } else {
        // 停止
        DL_GPIO_clearPins(MOTOR_PORT, MOTOR_AIN1_PIN | MOTOR_AIN2_PIN);
        DL_Timer_setCaptureCompareValue(PWM_MOTOR_INST, 0, GPIO_PWM_MOTOR_C0_IDX);
    }
}

void TrackCar_SetMotorRight(int speed) 
{
    // 限制占空比不超载
    if (speed > MAX_PWM_VALUE) speed = MAX_PWM_VALUE;
    if (speed < -MAX_PWM_VALUE) speed = -MAX_PWM_VALUE;

    if (speed > 0) {
        // 正转 (BIN1=H, BIN2=L) 
        DL_GPIO_setPins(MOTOR_PORT, MOTOR_BIN1_PIN);
        DL_GPIO_clearPins(MOTOR_PORT, MOTOR_BIN2_PIN);
        DL_Timer_setCaptureCompareValue(PWM_MOTOR_INST, speed, GPIO_PWM_MOTOR_C1_IDX);
    } else if (speed < 0) {
        // 反转 (BIN1=L, BIN2=H)
        DL_GPIO_clearPins(MOTOR_PORT, MOTOR_BIN1_PIN);
        DL_GPIO_setPins(MOTOR_PORT, MOTOR_BIN2_PIN);
        DL_Timer_setCaptureCompareValue(PWM_MOTOR_INST, -speed, GPIO_PWM_MOTOR_C1_IDX);
    } else {
        // 停止
        DL_GPIO_clearPins(MOTOR_PORT, MOTOR_BIN1_PIN | MOTOR_BIN2_PIN);
        DL_Timer_setCaptureCompareValue(PWM_MOTOR_INST, 0, GPIO_PWM_MOTOR_C1_IDX);
    }
}

void TrackCar_Stop(void) 
{
    TrackCar_SetMotorLeft(0);
    TrackCar_SetMotorRight(0);
}

// =========================================================
// 传感器读取 (A4~A9 从左往右排布)
// =========================================================
uint8_t TrackCar_ReadRaw(void)
{
    uint8_t status = 0;
    
    // 假设传感器压线(检测到线)输出高电平，未压线输出低电平
    // 如果模块逻辑相反，可以在 return 前将 status 取反: status = (~status) & 0x3F;
    if (DL_GPIO_readPins(XUNJI_PORT, XUNJI_A4_PIN)) status |= 0x20; // 100000 (最左侧 S1)
    if (DL_GPIO_readPins(XUNJI_PORT, XUNJI_A5_PIN)) status |= 0x10; // 010000 (左二   S2)
    if (DL_GPIO_readPins(XUNJI_PORT, XUNJI_A6_PIN)) status |= 0x08; // 001000 (左三   S3)
    if (DL_GPIO_readPins(XUNJI_PORT, XUNJI_A7_PIN)) status |= 0x04; // 000100 (右三   S4)
    if (DL_GPIO_readPins(XUNJI_PORT, XUNJI_A8_PIN)) status |= 0x02; // 000010 (右二   S5)
    if (DL_GPIO_readPins(XUNJI_PORT, XUNJI_A9_PIN)) status |= 0x01; // 000001 (最右侧 S6)
    
    return status;
}

// =========================================================
// 误差获取 (查表法：负数线偏左，正数线偏右)
// =========================================================
// =========================================================
// 增强版：误差获取 (查表法：负数线偏左，正数线偏右)
// 包含 3路压线 的细腻过渡，极大提升弯道平滑度
// =========================================================
float TrackCar_GetError(TrackCar_t *car)
{
    uint8_t status = TrackCar_ReadRaw();
    
    switch (status)
    {
        // ================= 直行状态 (误差 0) =================
        case 0x0C: car->previous_error =  0.0f; break; // 001100 (完美居中)
        case 0x1E: car->previous_error =  0.0f; break; // 011110 (中间4路压线，可能线较宽)
        
        // ================= 线偏左 (负数，需要左转) =================
        // 偏差级别 1 (微调)
        case 0x08: car->previous_error = -0.5f; break; // 001000 (仅左中压线)
        // 偏差级别 2 (线较宽时的微偏左)
        case 0x1C: car->previous_error = -1.0f; break; // 011100 (左中3路压线)
        // 偏差级别 3 (小弯道)
        case 0x18: car->previous_error = -1.5f; break; // 011000 
        // 偏差级别 4 
        case 0x10: car->previous_error = -2.2f; break; // 010000 
        // 偏差级别 5 (大弯道前兆)
        case 0x38: car->previous_error = -2.8f; break; // 111000 (左侧3路同时压线)
        // 偏差级别 6 (急弯道)
        case 0x30: car->previous_error = -3.5f; break; // 110000 
        // 偏差级别 7 (极限边缘)
        case 0x20: car->previous_error = -4.5f; break; // 100000 (仅最左侧压线)
        
        // ================= 线偏右 (正数，需要右转) =================
        // 偏差级别 1 (微调)
        case 0x04: car->previous_error =  0.5f; break; // 000100 (仅右中压线)
        // 偏差级别 2 (线较宽时的微偏右)
        case 0x0E: car->previous_error =  1.0f; break; // 001110 (右中3路压线)
        // 偏差级别 3 (小弯道)
        case 0x06: car->previous_error =  1.5f; break; // 000110 
        // 偏差级别 4
        case 0x02: car->previous_error =  2.2f; break; // 000010 
        // 偏差级别 5 (大弯道前兆)
        case 0x07: car->previous_error =  2.8f; break; // 000111 (右侧3路同时压线)
        // 偏差级别 6 (急弯道)
        case 0x03: car->previous_error =  3.5f; break; // 000011 
        // 偏差级别 7 (极限边缘)
        case 0x01: car->previous_error =  4.5f; break; // 000001 (仅最右侧压线)
        
        // ================= 特殊状态 =================
        case 0x3F: 
            // 111111 全黑 (十字路口、停止线或起跑线)
            // 遇到全黑时，维持 0 误差直行冲过去最稳妥
            car->previous_error = 0.0f;  
            break; 
            
        case 0x00: 
            // 000000 全白脱线
            // 触发脱线记忆机制，利用上一次的方向给予一个超大极值，强制原地自旋找线
            if (car->previous_error > 0) {
                car->previous_error =  6.0f;  // 原地猛烈右转
            } else {
                car->previous_error = -6.0f;  // 原地猛烈左转
            }
            break;
            
        default: 
            // 遇到不在字典里的状态（例如 101010，可能是赛道反光、灰尘造成的噪点）
            // 【不进行任何赋值操作】，直接 break
            // 这样 car->previous_error 会保持上一次正常时的偏差值（自带软件滤波特性）
            break; 
    }
    
    return car->previous_error;
}

// =========================================================
// 12 路原始状态读取：bit11=A1(最左) … bit0=A12(最右)
// 仅供 empty.c 显示/判空用，与控制误差解耦
// =========================================================
uint16_t TrackCar_ReadRaw12(void)
{
    static const uint32_t pin[12] = {
        XUNJI_A1_PIN, XUNJI_A2_PIN, XUNJI_A3_PIN,  XUNJI_A4_PIN,
        XUNJI_A5_PIN, XUNJI_A6_PIN, XUNJI_A7_PIN,  XUNJI_A8_PIN,
        XUNJI_A9_PIN, XUNJI_A10_PIN, XUNJI_A11_PIN, XUNJI_A12_PIN,
    };
    uint16_t status = 0;

    // 压线(检测到线)输出高电平；模块逻辑相反则在 return 前取反 (~status)&0x0FFF
    for (int i = 0; i < 12; i++) {
        if (DL_GPIO_readPins(XUNJI_PORT, pin[i])) {
            status |= (uint16_t)(1u << (11 - i));  // i=0(A1)→bit11, i=11(A12)→bit0
        }
    }
    return status;
}

// =========================================================
// 12 路混合误差
//   中间 6 路(A4~A9) → 原查表 TrackCar_GetError()，一字不改
//   外侧 6 路压线    → 给大误差补强(6.0/5.5/5.0)，抢急弯/扩大找线范围
// =========================================================
float TrackCar_GetError12(TrackCar_t *car)
{
    int onL = 0, onR = 0, li = 0, ri = 0;

    // 从最外向内扫，先命中者优先（线越靠边误差越大）
    for (int i = 0; i < 3; i++) {
        if (!onL && DL_GPIO_readPins(XUNJI_PORT, s_outL_pin[i])) { onL = 1; li = i; }
        if (!onR && DL_GPIO_readPins(XUNJI_PORT, s_outR_pin[i])) { onR = 1; ri = i; }
    }

    // 左右外侧同时压线 = 横向交叉/起跑线 → 回退查表(全黑→0 直行冲过)
    if (onL && !onR) { car->previous_error = -s_out_err[li]; return car->previous_error; }
    if (onR && !onL) { car->previous_error =  s_out_err[ri]; return car->previous_error; }

    // 外侧无有效偏移 → 回退到原 6 路查表（内部读 A4~A9，一字未改）
    return TrackCar_GetError(car);
}

// =========================================================
// PID 运算主程序
// =========================================================
void TrackCar_Run(TrackCar_t *car)
{
    // 1. 获取查表后的误差
    // error: 负数说明线在左侧，车要左转；正数说明线在右侧，车要右转
    float error = TrackCar_GetError(car);
    
    // 2. PID 计算
    car->integral += error;
    
    // 积分防过冲限幅
    if (car->integral > 100) car->integral = 100;
    if (car->integral < -100) car->integral = -100;

    float p_term = car->Kp * error;
    float i_term = car->Ki * car->integral;
    // 微分项，因为用的是状态机直接赋前一次的值给 previous_error，此处的 D 取决于你在 switch case 中设计的阶梯跨度
    float d_term = car->Kd * (error - car->previous_error);

    // 计算总调整量
    float adjust = p_term + i_term + d_term;
    
    // 3. 计算左右轮最终速度
    // 逻辑验证：如果 error 为负数(线在左)，adjust 为负。
    // 左轮 = 基础速度 + 负数 -> 左轮减速
    // 右轮 = 基础速度 - 负数 -> 右轮加速 -> 小车顺利左转！(极性正确)
    int leftSpeed  = car->base_speed + (int)adjust;
    int rightSpeed = car->base_speed - (int)adjust;
    
    // 4. 将计算后的速度传给底层驱动输出
    TrackCar_SetMotorLeft(leftSpeed);
    TrackCar_SetMotorRight(rightSpeed);
}