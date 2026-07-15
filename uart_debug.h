#ifndef __UART_DEBUG_H
#define __UART_DEBUG_H

#include "ti_msp_dl_config.h"
#include <stdio.h>  // 引入标准输入输出库，为了使用 printf

// 基础发送函数声明
void UART_SendChar(char c);
void UART_SendString(char *str);
void UART_SendArray(uint8_t *array, uint16_t length);
int fputc(int ch, FILE *stream);
int fputs(const char* restrict s, FILE* restrict stream);
#endif /* __UART_DEBUG_H */