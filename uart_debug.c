#include "uart_debug.h"

/**
 * @brief  发送单个字符
 * @param  c: 要发送的字符
 */
void UART_SendChar(char c)
{
    // 等待 TX FIFO (发送缓存区) 有空余空间
    while (DL_UART_Main_isTXFIFOFull(UART_DEBUG_INST));
    
    // 将字符填入发送寄存器
    DL_UART_Main_transmitData(UART_DEBUG_INST, c);
}

/**
 * @brief  发送字符串
 * @param  str: 字符串首地址 (必须以 '\0' 结尾)
 */
void UART_SendString(char *str)
{
    while (*str != '\0') 
    {
        UART_SendChar(*str);
        str++;
    }
}

/**
 * @brief  发送十六进制数组（用来传纯数据、协议包）
 * @param  array: 数组首地址
 * @param  length: 发送长度
 */
void UART_SendArray(uint8_t *array, uint16_t length)
{
    for (uint16_t i = 0; i < length; i++) 
    {
        UART_SendChar(array[i]);
    }
}
int fputc(int ch, FILE *stream)
{
    // 这里一定要改成 UART_DEBUG_INST，原来可能是 UART_0_INST
    while( DL_UART_isBusy(UART_DEBUG_INST) == true );
    DL_UART_Main_transmitData(UART_DEBUG_INST, ch);
    return ch;
}

