#include "mems_sensor.h"

// 协议常量
#define HEADER_READ       0x5A
#define TYPE_GYRO         0xAA
#define TYPE_ANGLE        0xBB

// 状态机定义
#define STATE_WAIT_HEADER 0
#define STATE_WAIT_TYPE   1
#define STATE_WAIT_DATAL  2
#define STATE_WAIT_DATAH  3
#define STATE_WAIT_SUM    4

/* 预定义指令数组 */
const uint8_t MEMS_CMD_UNLOCK[5]  = {0x55, 0xAA, 0x13, 0x8E, 0x5F}; // 解锁
const uint8_t MEMS_CMD_SAVE[5]    = {0x55, 0xAA, 0x00, 0x00, 0x00}; // 保存
const uint8_t MEMS_CMD_ZERO_Z[5]  = {0x55, 0xAA, 0x15, 0x00, 0x00}; // Z轴归零
const uint8_t MEMS_CMD_RESTART[5] = {0x55, 0xAA, 0x00, 0xFF, 0x00}; // 重启
const uint8_t MEMS_CMD_RESTORE[5] = {0x55, 0xAA, 0x00, 0x01, 0x00}; // 恢复出厂设置

void MEMS_Sensor_Init(MEMS_Sensor_t *sensor) {
    sensor->gyro_z = 0.0f;
    sensor->yaw = 0.0f;
    sensor->rx_state = STATE_WAIT_HEADER;
}

bool MEMS_Sensor_ParseByte(MEMS_Sensor_t *sensor, uint8_t byte) {
    bool data_updated = false;

    switch (sensor->rx_state) {
        case STATE_WAIT_HEADER:
            if (byte == HEADER_READ) {
                sensor->sum = HEADER_READ;
                sensor->rx_state = STATE_WAIT_TYPE;
            }
            break;

        case STATE_WAIT_TYPE:
            if (byte == TYPE_GYRO || byte == TYPE_ANGLE) {
                sensor->type = byte;
                sensor->sum += byte;
                sensor->rx_state = STATE_WAIT_DATAL;
            } else {
                sensor->rx_state = STATE_WAIT_HEADER; // 类型错误，复位状态机
            }
            break;

        case STATE_WAIT_DATAL:
            sensor->dataL = byte;
            sensor->sum += byte;
            sensor->rx_state = STATE_WAIT_DATAH;
            break;

        case STATE_WAIT_DATAH:
            sensor->dataH = byte;
            sensor->sum += byte;
            sensor->rx_state = STATE_WAIT_SUM;
            break;

        case STATE_WAIT_SUM:
            // 校验和匹配 (只取低8位)
            if (sensor->sum == byte) {
                // 根据手册要求，组合成有符号16位整数 (short)
                int16_t raw_data = (int16_t)((sensor->dataH << 8) | sensor->dataL);

                if (sensor->type == TYPE_GYRO) {
                    // 角速度 Z=((AzH<<8)|AzL)/32768*2000 °/s
                    sensor->gyro_z = ((float)raw_data / 32768.0f) * 2000.0f;
                    data_updated = true;
                } 
                else if (sensor->type == TYPE_ANGLE) {
                    // 偏航角 Z=((YawH<<8)|YawL)/32768*180 °
                    sensor->yaw = ((float)raw_data / 32768.0f) * 180.0f;
                    data_updated = true;
                }
            }
            // 无论成功与否，一帧结束，回到等待包头状态
            sensor->rx_state = STATE_WAIT_HEADER; 
            break;

        default:
            sensor->rx_state = STATE_WAIT_HEADER;
            break;
    }

    return data_updated;
}