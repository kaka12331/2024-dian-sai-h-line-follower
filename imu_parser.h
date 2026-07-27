#ifndef __IMU_PARSER_H__
#define __IMU_PARSER_H__

#include <stdint.h>
#include <stdbool.h>

/* 新陀螺仪串口协议：帧头 0x5A，共 11 字节，校验 SUMCRC */
#define IMU_HEADER          0x5A
#define IMU_TYPE_GYRO       0xAA
#define IMU_TYPE_ANGLE      0xBB
#define IMU_TYPE_ACCEL      0xCC
#define IMU_TYPE_QUAT       0xDD

typedef struct {
    float Accel_X;   /* g */
    float Accel_Y;
    float Accel_Z;

    float Gyro_X;    /* deg/s */
    float Gyro_Y;
    float Gyro_Z;

    float Roll;      /* deg */
    float Pitch;
    float Yaw;

    float Quat_0;
    float Quat_1;
    float Quat_2;
    float Quat_3;
} IMU_Data_t;

extern IMU_Data_t g_IMU_Data;

/**
 * @brief  串口单字节解析（在 UART RX 中断里调用）
 * @return true  = 成功解析完整一帧
 *         false = 收包中或校验失败
 */
bool IMU_ParseChar(uint8_t rx_byte);

#endif /* __IMU_PARSER_H__ */
