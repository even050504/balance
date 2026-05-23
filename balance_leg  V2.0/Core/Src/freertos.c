/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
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
//#include "dm_imu.h"

#include "bsp_transmit.h"
#include "detect_task.h"
#include "ins_task.h"
#include "chassis_task.h"
#include "detect_task.h"
#include "bsp_transmit.h"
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
int qwe= 0;
/* USER CODE END Variables */
osThreadId ins_taskHandle;
osThreadId referee_usart_tHandle;
osThreadId mode_taskHandle;
osThreadId chassis_taskHandle;
osThreadId sent_taskHandle;
osThreadId vofaHandle;
osThreadId detectHandle;
osThreadId Transmit_Data_THandle;
osThreadId tirggerHandle;
osThreadId UIHandle;

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

void StartINSTask(void const * argument);
void StartREFEREEUSARTTask(void const * argument);
void StartMODETask(void const * argument);
void StartCHASSISTask(void const * argument);
void StartSENTTask(void const * argument);
void StartVOFATask(void const * argument);
void StartDETECTTask(void const * argument);
void StartTransmit_Data_TTask(void const * argument);
void StartTIRGGERTask(void const * argument);
void UI_Task(void const * argument);

extern void MX_USB_DEVICE_Init(void);
void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/* GetIdleTaskMemory prototype (linked to static allocation support) */
void vApplicationGetIdleTaskMemory( StaticTask_t **ppxIdleTaskTCBBuffer, StackType_t **ppxIdleTaskStackBuffer, uint32_t *pulIdleTaskStackSize );

/* USER CODE BEGIN GET_IDLE_TASK_MEMORY */
static StaticTask_t xIdleTaskTCBBuffer;
static StackType_t xIdleStack[configMINIMAL_STACK_SIZE];

void vApplicationGetIdleTaskMemory( StaticTask_t **ppxIdleTaskTCBBuffer, StackType_t **ppxIdleTaskStackBuffer, uint32_t *pulIdleTaskStackSize )
{
  *ppxIdleTaskTCBBuffer = &xIdleTaskTCBBuffer;
  *ppxIdleTaskStackBuffer = &xIdleStack[0];
  *pulIdleTaskStackSize = configMINIMAL_STACK_SIZE;
  /* place for user code */
}
/* USER CODE END GET_IDLE_TASK_MEMORY */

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
  /* definition and creation of ins_task */
  osThreadDef(ins_task, StartINSTask, osPriorityNormal, 0, 1024);
  ins_taskHandle = osThreadCreate(osThread(ins_task), NULL);

  /* definition and creation of referee_usart_t */
  osThreadDef(referee_usart_t, StartREFEREEUSARTTask, osPriorityHigh, 0, 512);
  referee_usart_tHandle = osThreadCreate(osThread(referee_usart_t), NULL);

  /* definition and creation of mode_task */
  osThreadDef(mode_task, StartMODETask, osPriorityNormal, 0, 256);
  mode_taskHandle = osThreadCreate(osThread(mode_task), NULL);

  /* definition and creation of chassis_task */
  osThreadDef(chassis_task, StartCHASSISTask, osPriorityNormal, 0, 1024);
  chassis_taskHandle = osThreadCreate(osThread(chassis_task), NULL);

  /* definition and creation of sent_task */
  osThreadDef(sent_task, StartSENTTask, osPriorityNormal, 0, 128);
  sent_taskHandle = osThreadCreate(osThread(sent_task), NULL);

  /* definition and creation of vofa */
  osThreadDef(vofa, StartVOFATask, osPriorityNormal, 0, 128);
  vofaHandle = osThreadCreate(osThread(vofa), NULL);

  /* definition and creation of detect */
  osThreadDef(detect, StartDETECTTask, osPriorityNormal, 0, 128);
  detectHandle = osThreadCreate(osThread(detect), NULL);

  /* definition and creation of Transmit_Data_T */
  osThreadDef(Transmit_Data_T, StartTransmit_Data_TTask, osPriorityNormal, 0, 128);
  Transmit_Data_THandle = osThreadCreate(osThread(Transmit_Data_T), NULL);

  /* definition and creation of tirgger */
  osThreadDef(tirgger, StartTIRGGERTask, osPriorityNormal, 0, 256);
  tirggerHandle = osThreadCreate(osThread(tirgger), NULL);

  /* definition and creation of UI */
  osThreadDef(UI, UI_Task, osPriorityNormal, 0, 256);
  UIHandle = osThreadCreate(osThread(UI), NULL);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

}

/* USER CODE BEGIN Header_StartINSTask */
/**
  * @brief  Function implementing the INSTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartINSTask */
__weak void StartINSTask(void const * argument)
{
  /* init code for USB_DEVICE */
//  MX_USB_DEVICE_Init();
  /* USER CODE BEGIN StartINSTask */

		INS_Init();
	
  /* Infinite loop */
  for(;;)
  {
		INS_Task();
  
    vTaskDelay(1);
  }
  /* USER CODE END StartINSTask */
}

/* USER CODE BEGIN Header_StartREFEREEUSARTTask */
/**
* @brief Function implementing the referee_usart_t thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartREFEREEUSARTTask */
__weak void StartREFEREEUSARTTask(void const * argument)
{
  /* USER CODE BEGIN StartREFEREEUSARTTask */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END StartREFEREEUSARTTask */
}

/* USER CODE BEGIN Header_StartMODETask */
/**
* @brief Function implementing the mode_task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartMODETask */
__weak void StartMODETask(void const * argument)
{
  /* USER CODE BEGIN StartMODETask */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END StartMODETask */
}

/* USER CODE BEGIN Header_StartCHASSISTask */
/**
* @brief Function implementing the chassis_task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartCHASSISTask */
__weak void StartCHASSISTask(void const * argument)
{
  /* USER CODE BEGIN StartCHASSISTask */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END StartCHASSISTask */
}

/* USER CODE BEGIN Header_StartSENTTask */
/**
* @brief Function implementing the sent_task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartSENTTask */
__weak void StartSENTTask(void const * argument)
{
  /* USER CODE BEGIN StartSENTTask */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END StartSENTTask */
}

/* USER CODE BEGIN Header_StartVOFATask */
/**
* @brief Function implementing the vofa thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartVOFATask */
__weak void StartVOFATask(void const * argument)
{
  /* USER CODE BEGIN StartVOFATask */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END StartVOFATask */
}

/* USER CODE BEGIN Header_StartDETECTTask */
/**
* @brief Function implementing the detect thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartDETECTTask */
__weak void StartDETECTTask(void const * argument)
{
  /* USER CODE BEGIN StartDETECTTask */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END StartDETECTTask */
}

/* USER CODE BEGIN Header_StartTransmit_Data_TTask */
/**
* @brief Function implementing the Transmit_Data_T thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartTransmit_Data_TTask */
__weak void StartTransmit_Data_TTask(void const * argument)
{
  /* USER CODE BEGIN StartTransmit_Data_TTask */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END StartTransmit_Data_TTask */
}

/* USER CODE BEGIN Header_StartTIRGGERTask */
/**
* @brief Function implementing the tirgger thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartTIRGGERTask */
__weak void StartTIRGGERTask(void const * argument)
{
  /* USER CODE BEGIN StartTIRGGERTask */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END StartTIRGGERTask */
}

/* USER CODE BEGIN Header_UI_Task */
/**
* @brief Function implementing the UI thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_UI_Task */
__weak void UI_Task(void const * argument)
{
  /* USER CODE BEGIN UI_Task */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END UI_Task */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */
