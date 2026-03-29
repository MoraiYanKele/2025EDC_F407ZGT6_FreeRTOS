#ifndef __COMMOM_INC_H__
#define __COMMOM_INC_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include "cmsis_os.h"
#include "usart.h"
#include "gpio.h"
#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"
#include "queue.h"
#include "event_groups.h"
#include "stm32f4xx_hal.h"  // 或者直接包含 HAL 主头文件
#include "stm32f4xx_hal_gpio.h" // 包含 GPIO HAL 库头文件

#include "arm_math.h" // ARM CMSIS-DSP数学库

#define USE_UART_DMA 1


#define _PI 3.14159265358979323846f // 定义 PI 常量

#define Delay(ms)         vTaskDelay(pdMS_TO_TICKS(ms)) // FreeRTOS延时函数


#ifdef __cplusplus
}
#endif
/*---------------------------- C++ Scope ---------------------------*/

#ifdef __cplusplus


#endif
#endif // __COMMOM_INC_H__