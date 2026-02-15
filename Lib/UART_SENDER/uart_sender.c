#include "uart_sender.h"
#include <stdio.h>
#include <string.h>

static char uart_buf[100];

/* ================= SEND STRING ================= */
void UART_Send_String(UART_HandleTypeDef *huart,
                      const char *str)
{
    HAL_UART_Transmit(huart,
                      (uint8_t *)str,
                      strlen(str),
                      100);
}

/* ================= SEND ACCEL ================= */
void UART_Send_Accel(UART_HandleTypeDef *huart,
                     float ax, float ay, float az)
{
    int len = snprintf(uart_buf,
                       sizeof(uart_buf),
                       "Ax: %.3f  Ay: %.3f  Az: %.3f\r\n",
                       ax, ay, az);

    HAL_UART_Transmit(huart,
                      (uint8_t *)uart_buf,
                      len,
                      100);
}
