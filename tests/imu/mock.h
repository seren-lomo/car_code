#ifndef IMU_HOST_MOCK_H
#define IMU_HOST_MOCK_H
#define __MAIN_H
#define __USART_H__
#include <stdint.h>
typedef enum {HAL_OK, HAL_ERROR, HAL_BUSY, HAL_TIMEOUT} HAL_StatusTypeDef;
typedef struct { volatile uint32_t SR, DR, CR1, CR3; } USART_TypeDef;
typedef struct { USART_TypeDef *Instance; } UART_HandleTypeDef;
#define USART_SR_PE     (1U << 0)
#define USART_SR_FE     (1U << 1)
#define USART_SR_NE     (1U << 2)
#define USART_SR_ORE    (1U << 3)
#define USART_SR_RXNE   (1U << 5)
#define USART_CR1_RE    (1U << 2)
#define USART_CR1_RXNEIE (1U << 5)
#define USART_CR1_UE    (1U << 13)
#define USART_CR3_EIE   (1U << 0)
extern UART_HandleTypeDef huart5;
uint32_t HAL_GetTick(void);
uint32_t __get_PRIMASK(void);
void __disable_irq(void);
void __set_PRIMASK(uint32_t);
void __DMB(void);
#endif
