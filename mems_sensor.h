#ifndef _MEMS_SENSOR_H_
#define _MEMS_SENSOR_H_

#include <stdint.h>
#include <stdbool.h>

/* 传感器数据结构体 */
typedef struct {
    float gyro_z;   // Z轴角速度 (°/s)
    float yaw;      // 偏航角Yaw (°)
    
    // 解析状态机内部变量(用户无需关心)
    uint8_t rx_state;
    uint8_t type;
    uint8_t dataL;
    uint8_t dataH;
    uint8_t sum;
} MEMS_Sensor_t;

/* 初始化传感器结构体 */
void MEMS_Sensor_Init(MEMS_Sensor_t *sensor);

/* 
 * 串口单字节解析函数 (建议在串口接收中断中调用)
 * 返回值: true 表示成功解析出一帧新数据，false 表示未完成
 */
bool MEMS_Sensor_ParseByte(MEMS_Sensor_t *sensor, uint8_t byte);

/* 常用控制指令预编译 (需通过您单片机的UART TX函数发送) */
extern const uint8_t MEMS_CMD_UNLOCK[5];
extern const uint8_t MEMS_CMD_SAVE[5];
extern const uint8_t MEMS_CMD_ZERO_Z[5];     // Z轴归零
extern const uint8_t MEMS_CMD_RESTART[5];    // 重启
extern const uint8_t MEMS_CMD_RESTORE[5];    // 恢复出厂

#endif