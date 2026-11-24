#ifndef TEST_MAIN_H
#define TEST_MAIN_H
#include <stdint.h>
#include <stddef.h>
typedef int HAL_StatusTypeDef;
typedef struct { int id; } UART_HandleTypeDef;
typedef struct { struct { int Mode; } Init; } DMA_HandleTypeDef;
#define DMA_NORMAL 0
#define DMA_IT_HT 1
#define __HAL_DMA_DISABLE(handle) ((void)(handle))
#define __HAL_DMA_DISABLE_IT(handle, interrupt) ((void)(handle), (void)(interrupt))
HAL_StatusTypeDef HAL_DMA_Init(DMA_HandleTypeDef *);
HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *, uint8_t *, uint16_t);
#define HAL_OK 0
#define HAL_ERROR 1
uint32_t HAL_GetTick(void);
HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_IT(UART_HandleTypeDef *, uint8_t *, uint16_t);
HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *, uint8_t *, uint16_t, uint32_t);
#define __disable_irq() ((void)0)
#define __get_PRIMASK() (0U)
#define __set_PRIMASK(x) ((void)(x))
#endif
