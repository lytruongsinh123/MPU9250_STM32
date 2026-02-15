#ifndef UART_SENDER_H
#define UART_SENDER_H

#include "stm32f4xx_hal.h"

/* ================= API ================= */

/**
 * @brief  Gửi 3 giá trị float qua UART
 * @param  huart: UART handle
 * @param  ax, ay, az: dữ liệu cần gửi
 */
void UART_Send_Accel(UART_HandleTypeDef *huart, float ax, float ay, float az);

/**
 * @brief  Gửi chuỗi bất kỳ qua UART
 * @param  huart: UART handle
 * @param  str: chuỗi cần gửi
 */
void UART_Send_String(UART_HandleTypeDef *huart, const char *str);

#endif
