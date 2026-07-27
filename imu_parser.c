#include "imu_parser.h"

IMU_Data_t g_IMU_Data;

static uint8_t rx_buf[11];
static uint8_t rx_cnt = 0;

static int16_t Combine_Bytes(uint8_t low, uint8_t high)
{
    return (int16_t)(((uint16_t)high << 8) | low);
}

/* SUMCRC = 前 10 字节累加低 8 位 == data[10] */
static bool Check_Sum(uint8_t *data)
{
    uint8_t sum = 0;
    for (int i = 0; i < 10; i++) {
        sum += data[i];
    }
    return (sum == data[10]);
}

static void IMU_Decode_Frame(uint8_t *data)
{
    int16_t temp[4];

    temp[0] = Combine_Bytes(data[2], data[3]);
    temp[1] = Combine_Bytes(data[4], data[5]);
    temp[2] = Combine_Bytes(data[6], data[7]);
    temp[3] = Combine_Bytes(data[8], data[9]);

    switch (data[1]) {
        case IMU_TYPE_ACCEL: /* 0xCC */
            g_IMU_Data.Accel_X = (float)temp[0] / 32768.0f * 16.0f;
            g_IMU_Data.Accel_Y = (float)temp[1] / 32768.0f * 16.0f;
            g_IMU_Data.Accel_Z = (float)temp[2] / 32768.0f * 16.0f;
            break;

        case IMU_TYPE_GYRO: /* 0xAA */
            g_IMU_Data.Gyro_X = (float)temp[0] / 32768.0f * 2000.0f;
            g_IMU_Data.Gyro_Y = (float)temp[1] / 32768.0f * 2000.0f;
            g_IMU_Data.Gyro_Z = (float)temp[2] / 32768.0f * 2000.0f;
            break;

        case IMU_TYPE_ANGLE: /* 0xBB 欧拉角 */
            g_IMU_Data.Roll  = (float)temp[0] / 32768.0f * 180.0f;
            g_IMU_Data.Pitch = (float)temp[1] / 32768.0f * 180.0f;
            g_IMU_Data.Yaw   = (float)temp[2] / 32768.0f * 180.0f;
            break;

        case IMU_TYPE_QUAT: /* 0xDD */
            g_IMU_Data.Quat_0 = (float)temp[0] / 32768.0f;
            g_IMU_Data.Quat_1 = (float)temp[1] / 32768.0f;
            g_IMU_Data.Quat_2 = (float)temp[2] / 32768.0f;
            g_IMU_Data.Quat_3 = (float)temp[3] / 32768.0f;
            break;

        default:
            break;
    }
}

bool IMU_ParseChar(uint8_t rx_byte)
{
    bool frame_ok = false;

    if (rx_cnt == 0) {
        if (rx_byte == IMU_HEADER) {
            rx_buf[rx_cnt++] = rx_byte;
        }
    } else {
        rx_buf[rx_cnt++] = rx_byte;

        if (rx_cnt == 11) {
            if (Check_Sum(rx_buf)) {
                IMU_Decode_Frame(rx_buf);
                frame_ok = true;
            }
            rx_cnt = 0;
        }
    }

    return frame_ok;
}
