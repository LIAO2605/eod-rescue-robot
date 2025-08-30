#ifndef _UART_H
#define _UART_H

#include "sys.h"
#include <stdio.h>

extern uint8_t Serial_TXPacket[3];
extern uint8_t Serial_RXPacket[8];
extern uint8_t USART2_TX_BUF[100];
extern uint8_t Serial3_TXPacket[3];
extern uint8_t Serial3_RXPacket[9];
extern uint8_t Read_state;
extern float Z_Angle;

/********************串口1************************/
void UART1_Init(void);
void USART1_SendBits(uint8_t data);
void UART1_SendArray(uint8_t *array,uint8_t length);
void UART1_SendString(uint8_t *String1);
void UART3_SendNum(uint32_t Number,uint8_t Length);
uint32_t Serial_Pow(uint32_t x,uint32_t y);
int fputc(int ch, FILE *f);

void UART_SendPacket(uint8_t *Serial_TXPacket);
uint8_t Serial1_GetRxFlag(void);
void USART1_IRQHandler(void);
void UART_SendPacket2UP(uint8_t data);

/********************串口2************************/
void UART2_Init(void);
void USART2_SendBits(uint8_t data);
int fputc2(int ch, FILE *f);
void USART2_IRQHandler(void);
void u2_printf(char* fmt,...);
/********************串口三***********************/
void uart3_init(void);
void USART3_IRQHandler(void);
uint8_t Serial3_GetRxFlag(void);
void USART3_SendBits(uint8_t data);
void gyro_update(void);

void UART2_SendString(uint8_t *String1);


#endif
