/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"


/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "usart.h"
#include <stdio.h>
#include "bsp_can.h"
#include "motor.h"
#include "pid.h"
#include "motor_control.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */
volatile uint32_t task_count = 0;
volatile uint32_t led_count = 0;

static uint8_t uart5_tx_buf[128];

static Motor_t motor1 = {
  .id =1
};

static PID_t speed_pid;
static float speed_output;


/* USER CODE END Variables */
/* Definitions for LEDTask */
osThreadId_t LEDTaskHandle;
const osThreadAttr_t LEDTask_attributes = {
  .name = "LEDTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for CountTask */
osThreadId_t CountTaskHandle;
const osThreadAttr_t CountTask_attributes = {
  .name = "CountTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for DebugTask */
osThreadId_t DebugTaskHandle;
const osThreadAttr_t DebugTask_attributes = {
  .name = "DebugTask",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

void StartLEDTask(void *argument);
void StartCountTask(void *argument);
void StartDebugTask(void *argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/* Hook prototypes */
void vApplicationStackOverflowHook(xTaskHandle xTask, signed char *pcTaskName);
void vApplicationMallocFailedHook(void);

/* USER CODE BEGIN 4 */
void vApplicationStackOverflowHook(xTaskHandle xTask, signed char *pcTaskName)
{
   /* Run time stack overflow checking is performed if
   configCHECK_FOR_STACK_OVERFLOW is defined to 1 or 2. This hook function is
   called if a stack overflow is detected. */
}
/* USER CODE END 4 */

/* USER CODE BEGIN 5 */
void vApplicationMallocFailedHook(void)
{
   /* vApplicationMallocFailedHook() will only be called if
   configUSE_MALLOC_FAILED_HOOK is set to 1 in FreeRTOSConfig.h. It is a hook
   function that will get called if a call to pvPortMalloc() fails.
   pvPortMalloc() is called internally by the kernel whenever a task, queue,
   timer or semaphore is created. It is also called by various parts of the
   demo application. If heap_1.c or heap_2.c are used, then the size of the
   heap available to pvPortMalloc() is defined by configTOTAL_HEAP_SIZE in
   FreeRTOSConfig.h, and the xPortGetFreeHeapSize() API function can be used
   to query the size of free heap space that remains (although it does not
   provide information on how the remaining heap might be fragmented). */
}
/* USER CODE END 5 */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of LEDTask */
  LEDTaskHandle = osThreadNew(StartLEDTask, NULL, &LEDTask_attributes);

  /* creation of CountTask */
  CountTaskHandle = osThreadNew(StartCountTask, NULL, &CountTask_attributes);

  /* creation of DebugTask */
  DebugTaskHandle = osThreadNew(StartDebugTask, NULL, &DebugTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_StartLEDTask */
/**
  * @brief  Function implementing the LEDTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartLEDTask */
void StartLEDTask(void *argument)
{
  /* USER CODE BEGIN StartLEDTask */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
    HAL_GPIO_TogglePin(GPIOC,GPIO_PIN_5);
    led_count++;
    osDelay(500);
  }
  /* USER CODE END StartLEDTask */
}

/* USER CODE BEGIN Header_StartCountTask */
/**
* @brief Function implementing the CountTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartCountTask */
void StartCountTask(void *argument)
{
  /* USER CODE BEGIN StartCountTask */
  /* Infinite loop */
  uint32_t wake_time =
        osKernelGetTickCount();

  uint32_t cycle = 0;

  for (;;)
  {
    Motor_RequestSpeed(&motor1);

    if ((cycle % 20U) == 0U)
    {
      Motor_GetStatus(&motor1);
    }

    if ((cycle % 10U) == 0U)
    {
      Motor_RequestCurrent(&motor1);
    }

    cycle++;

    wake_time += 5U;

    if (osDelayUntil(wake_time) != osOK)
    {
      wake_time =
          osKernelGetTickCount();

      osDelay(5U);

      wake_time =
          osKernelGetTickCount();
    }
  }
  /* USER CODE END StartCountTask */
}

/* USER CODE BEGIN Header_StartDebugTask */
/**
* @brief Function implementing the DebugTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartDebugTask */
void StartDebugTask(void *argument)
{
  /* USER CODE BEGIN StartDebugTask */
  /* Infinite loop */
  CAN_RxMonitor_t snapshot;
  CAN_MotorFeedback_t fb;

  BSP_CAN_GetMotorFeedback(&fb);

  float speed = fb.speed_raw * 0.01f;

  float current = fb.current_raw * 0.001f;

  uint32_t speed_age =
      HAL_GetTick() - fb.speed_tick;
  for(;;)
  {
    if (huart5.gState == HAL_UART_STATE_READY)
    {
      BSP_CAN_GetRxMonitor(&snapshot);
      Motor_ParseFeedback(&motor1, &snapshot);

      uint8_t online = Motor_IsOnline(&motor1, 300);
      int len = snprintf(
    (char *)uart5_tx_buf,
    sizeof(uart5_tx_buf),

    "V:%.2f I:%.3f "
    "RX:%lu Age:%lu "
    "Mode:%u Fault:%02X\r\n",

    speed,
    current,
    (unsigned long)fb.speed_count,
    (unsigned long)speed_age,
    (unsigned int)fb.mode,
    (unsigned int)fb.fault);


      if (len > 0 && len < sizeof(uart5_tx_buf))
      {
        HAL_UART_Transmit_DMA(
            &huart5,
            uart5_tx_buf,
            (uint16_t)len
        );
      }
    }
    osDelay(100);

  }
  /* USER CODE END StartDebugTask */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */

