#include <stdio.h>       // 必须包含此头文件以使用 sprintf
#include "uart_debug.h"  // 包含串口发送函数
#include "ti_msp_dl_config.h"
#include "encoder.h" 
#include "motor.h"   
#include "pid.h"     
#include "track.h"   
#include "key.h"     
#include "mems_sensor.h"

// ================== PID 与 基础变量 ==================
PID_TypeDef pid_A;   
PID_TypeDef pid_B;   
MEMS_Sensor_t mySensor;
TrackCar_t myCar;    

volatile bool isNewDataAvailable = false;
volatile int32_t PWMA = 0, PWMB = 0;
int Flag_Stop = 1;
char rx_buffer[32];      
uint8_t rx_index = 0;    
uint8_t rx_flag = 0;     

volatile int is_running = 0; 
float base_velocity = 0.4f;  // 基础速度，根据实际情况调节
float track_Kp = 0.07f;      // 循迹 P参数
float track_Kd = 0.02f;      // 循迹 D参数

// ================== 陀螺仪角度 PID 参数 ==================
float yaw_Kp = 0.015f;       // 角度 P参数 (跑直线画龙改小，不回正改大)
float yaw_Kd = 0.005f;       // 角度 D参数

// ================== 用于交替盲走逻辑的全局变量 ==================
float current_target_yaw = 0.0f; // 当前盲走锁定的目标角度 (初始为 0°)
bool  was_on_track = false;      // 记录上一次是否在黑线上

// 【系统延时】使用底层系统时钟，绝对不卡死
void Delay_ms(uint32_t ms) {
    delay_cycles((CPUCLK_FREQ / 1000) * ms);
}

// ========= 陀螺仪控制函数 =========
void SendMemsCmd(const uint8_t *cmd, uint16_t len) {
    for (uint16_t i = 0; i < len; i++) {
        DL_UART_Main_transmitDataBlocking(UART_1_INST, cmd[i]);
    }
}

void Mems_ZeroYaw(void) {
    SendMemsCmd(MEMS_CMD_UNLOCK, 5);
    Delay_ms(100); 
    SendMemsCmd(MEMS_CMD_ZERO_Z, 5);
    Delay_ms(100);
    SendMemsCmd(MEMS_CMD_SAVE, 5);
    Delay_ms(100);
}

int main(void)
{
    SYSCFG_DL_init();
    
    Delay_ms(1000); 
    
    NVIC_SetPriority(UART_1_INST_INT_IRQN, 0); 
    NVIC_SetPriority(TIMER_0_INST_INT_IRQN, 3);
    
    UART_SendString("Hello! System Init...\r\n"); 
    
    MEMS_Sensor_Init(&mySensor);
    Motor_Init();             
    Key_Init(); 
    
    PID_Init(&pid_A, 1900.0f, 15.0f, 1.0f, 1000.0f, 100.0f);
    PID_Init(&pid_B, 1900.0f, 15.0f, 1.0f, 1000.0f, 100.0f); 
    TrackCar_Init(&myCar, 0, 0.0f, 0.0f, 0.0f); 

    // 开启中断前，疯狂读取接收寄存器，把复位时的垃圾乱码全扔掉，清空报错！
    while (DL_UART_Main_isRXFIFOEmpty(UART_1_INST) == false) {
        DL_UART_Main_receiveData(UART_1_INST); 
    }

    // 中断使能
    DL_UART_Main_enableInterrupt(UART_DEBUG_INST, DL_UART_MAIN_INTERRUPT_RX);
    NVIC_ClearPendingIRQ(UART_1_INST_INT_IRQN);
    NVIC_EnableIRQ(UART_1_INST_INT_IRQN);
    NVIC_ClearPendingIRQ(ENCODERA_INT_IRQN);
    NVIC_ClearPendingIRQ(ENCODERB_INT_IRQN);
    NVIC_EnableIRQ(ENCODERA_INT_IRQN);
    NVIC_EnableIRQ(ENCODERB_INT_IRQN);
    NVIC_ClearPendingIRQ(UART_DEBUG_INST_INT_IRQN);
    NVIC_EnableIRQ(UART_DEBUG_INST_INT_IRQN);
    
    NVIC_ClearPendingIRQ(TIMER_0_INST_INT_IRQN);
    NVIC_EnableIRQ(TIMER_0_INST_INT_IRQN);
    
    UART_SendString("Start Mems Zero...\r\n"); 
    Mems_ZeroYaw(); 
    UART_SendString("Mems Zero Done!\r\n"); 
    
    char tx_buf[128];
    
    while (1) 
    {    
        // ================= 1. 按键启停控制 =================
        if (Key_GetPress() == true) 
        {
            is_running = !is_running; 
            if (is_running) {
                Flag_Stop = 0;
                // 每次按下启动时，重置状态，准备从 0° 开始挑战
                was_on_track = false;
                current_target_yaw = 0.0f; 
                UART_SendString("\r\n>>> TRACKING START <<<\r\n\r\n");
            } else {
                Flag_Stop = 1;
                UART_SendString("\r\n>>> TRACKING STOP <<<\r\n\r\n");
            }
        }

        // ================= 2. 状态打印监控 (由新数据触发，不卡顿) =================
        if (isNewDataAvailable) 
        {
            isNewDataAvailable = false; 
            
            uint8_t sensor_status = TrackCar_ReadRaw();
            float current_error = myCar.previous_error; 
            int print_va  = (int)(velocity_A * 1000.0f);
            int print_vb  = (int)(velocity_B * 1000.0f);
            int print_err = (int)(current_error * 10.0f);

            // 加入了 TarYaw(目标角度) 的打印，你可以清楚看到它是怎么 0->90->0 切换的
            sprintf(tx_buf, "VA:%d VB:%d | Sens:%02X | Err:%d | TarYaw: %d | Yaw: %.2f\r\n",    
                    print_va, print_vb, 
                    sensor_status, 
                    print_err,
                    (int)current_target_yaw, // 当前锁定的目标角度
                    mySensor.yaw);           
            
            UART_SendString(tx_buf);
        }
    }
}

// ================= 100Hz 定时器：交替盲走与循迹逻辑 =================
void TIMER_0_INST_IRQHandler(void)
{
    static float last_track_err = 0.0f; 
    static float last_yaw_err = 0.0f;   

    switch (DL_TimerA_getPendingInterrupt(TIMER_0_INST))
    {
        case DL_TIMER_IIDX_ZERO:
            Key_Update();     
            Encoder_Update(); 
            
            if (is_running) 
            {
                // ================= 运行状态：计算并输出 PID =================
                uint8_t sensor_status = TrackCar_ReadRaw();
                float turn_adj = 0.0f; 
                
                // 【判断：探头有线 还是 全白？】
                if (sensor_status != 0x00) 
                {
                    // ---------- 状态 A：有黑线，正常循迹 ----------
                    was_on_track = true; // 记录：我们当前稳稳地踩在黑线上
                    
                    float trk_err = TrackCar_GetError(&myCar); 
                    turn_adj = (track_Kp * trk_err) + track_Kd * (trk_err - last_track_err);
                    last_track_err = trk_err;
                    last_yaw_err = 0.0f; // 循迹时同步清空陀螺仪 D 项历史误差
                } 
                else 
                {
                    // ---------- 状态 B：全白，准备盲走 ----------
                    // 1. 如果刚才还在黑线上，说明这是“刚刚冲出黑线”的一瞬间！触发 90° 翻转！
                    if (was_on_track == true) {
                        was_on_track = false; // 标记已经脱线
                        
                        // 目标角度交替翻转逻辑 (0 -> 90 -> 0 -> 90 ...)
                        if (current_target_yaw == 0.0f) {
                            current_target_yaw =105.0f;
                        } else {
                            current_target_yaw = 0.0f;
                        }
                    }
                    
                    // 2. 角度 PD 计算
                    // 【⚠️上场试车注意】：如果全白盲走时原地疯狂画圈，把这里改成 mySensor.yaw - current_target_yaw 即可！
                    float yaw_err = current_target_yaw - mySensor.yaw; 
                    turn_adj = (yaw_Kp * yaw_err) + yaw_Kd * (yaw_err - last_yaw_err);
                    last_yaw_err = yaw_err;
                }

                // 叠加输出给左右轮
                PID_SetTarget(&pid_A, base_velocity + turn_adj);
                PID_SetTarget(&pid_B, base_velocity - turn_adj);

                // 只有在 running 时，才驱动电机！
                float out_A = PID_Calc(&pid_A, velocity_A);
                float out_B = PID_Calc(&pid_B, velocity_B); 
                Motor_SetSpeed((int)out_A, (int)out_B);
            } 
            else 
            {
                // ================= 停车状态：彻底切断动力 =================
                // 1. 硬件层面直接让电机停止输出
                Motor_SetSpeed(0, 0);
                
                // 2. 清空历史状态，防止下次启动时突然疯跑
                last_track_err = 0.0f;
                last_yaw_err = 0.0f;
                was_on_track = false;
                
                // 3. 强行清空 PID 的积分项 (I项)，防止停车溜车
                pid_A.integral = 0.0f; 
                pid_B.integral = 0.0f; 
            }
            break;
            
        default:
            break;
    }
}                               

// ================= UART_DEBUG 中断：接收电脑指令 =================
void UART_DEBUG_INST_IRQHandler(void)
{
    switch (DL_UART_Main_getPendingInterrupt(UART_DEBUG_INST))
    {
        case DL_UART_MAIN_IIDX_RX:
        { 
            char ch = DL_UART_Main_receiveData(UART_DEBUG_INST);
            if (ch == '\n' || ch == '\r') {
                if (rx_index > 0) {
                    rx_buffer[rx_index] = '\0';
                    rx_flag = 1;               
                    rx_index = 0;              
                }
            } else {
                if (rx_index < 31) rx_buffer[rx_index++] = ch;
            }
            break;
        }
        default: break;
    }
}

// ================= UART_1 中断：接收并解析陀螺仪数据 =================
void UART_1_INST_IRQHandler(void)
{
    switch (DL_UART_Main_getPendingInterrupt(UART_1_INST)) {
        
        case DL_UART_MAIN_IIDX_RX:
        { 
            // 只要有数据就秒读，绝不在里面打印，防止卡死
            uint8_t rx_byte = DL_UART_Main_receiveData(UART_1_INST);
            if (MEMS_Sensor_ParseByte(&mySensor, rx_byte)) {
                isNewDataAvailable = true;
            }
            break;
        }
        default:
            // 遇到溢出或帧错误时，把垃圾数据读出来，清除硬件错误！
            DL_UART_Main_receiveData(UART_1_INST);
            break;
    }
}