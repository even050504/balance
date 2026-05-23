/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2024 STMicroelectronics.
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
#include "ins_task.h"
#include "gimbal_task.h"
#include "mode_task.h"
#include "shoot.h"
#include "tirgger.h"
#include "vision_task.h"
#include "vofa.h"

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

/* USER CODE END Variables */
osThreadId defaultTaskHandle;
osThreadId mode_taskHandle;
osThreadId chassis_taskHandle;
osThreadId gimbal_taskHandle;
osThreadId tirggerHandle;
osThreadId sent_taskHandle;
osThreadId vision_taskHandle;
osThreadId shootHandle;
osThreadId vofaHandle;
osThreadId referee_usart_tHandle;
osThreadId Transmit_data_THandle;
osThreadId ins_taskHandle;
osThreadId detectHandle;

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void const * argument);
void StartMODETask(void const * argument);
void StartCHASSISTask(void const * argument);
void StartGIMBALTask(void const * argument);
void StartTIRGGERTask(void const * argument);
void StartSENTTask(void const * argument);
void StartVISIONTask(void const * argument);
void StartSHOOTTask(void const * argument);
void StartVOFATask(void const * argument);
void StartREFEREEUSARTTask(void const * argument);
void StartTransmit_data_Task(void const * argument);
void StartINSTask(void const * argument);
void StartDETECTTask(void const * argument);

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
  /* definition and creation of defaultTask */
  osThreadDef(defaultTask, StartDefaultTask, osPriorityNormal, 0, 128);
  defaultTaskHandle = osThreadCreate(osThread(defaultTask), NULL);

  /* definition and creation of mode_task */
  osThreadDef(mode_task, StartMODETask, osPriorityAboveNormal, 0, 256);
  mode_taskHandle = osThreadCreate(osThread(mode_task), NULL);

  /* definition and creation of chassis_task */
  osThreadDef(chassis_task, StartCHASSISTask, osPriorityAboveNormal, 0, 256);
  chassis_taskHandle = osThreadCreate(osThread(chassis_task), NULL);

  /* definition and creation of gimbal_task */
  osThreadDef(gimbal_task, StartGIMBALTask, osPriorityAboveNormal, 0, 256);
  gimbal_taskHandle = osThreadCreate(osThread(gimbal_task), NULL);

  /* definition and creation of tirgger */
  osThreadDef(tirgger, StartTIRGGERTask, osPriorityAboveNormal, 0, 128);
  tirggerHandle = osThreadCreate(osThread(tirgger), NULL);

  /* definition and creation of sent_task */
  osThreadDef(sent_task, StartSENTTask, osPriorityAboveNormal, 0, 128);
  sent_taskHandle = osThreadCreate(osThread(sent_task), NULL);

  /* definition and creation of vision_task */
  osThreadDef(vision_task, StartVISIONTask, osPriorityAboveNormal, 0, 256);
  vision_taskHandle = osThreadCreate(osThread(vision_task), NULL);

  /* definition and creation of shoot */
  osThreadDef(shoot, StartSHOOTTask, osPriorityAboveNormal, 0, 256);
  shootHandle = osThreadCreate(osThread(shoot), NULL);

  /* definition and creation of vofa */
  osThreadDef(vofa, StartVOFATask, osPriorityNormal, 0, 128);
  vofaHandle = osThreadCreate(osThread(vofa), NULL);

  /* definition and creation of referee_usart_t */
  osThreadDef(referee_usart_t, StartREFEREEUSARTTask, osPriorityAboveNormal, 0, 512);
  referee_usart_tHandle = osThreadCreate(osThread(referee_usart_t), NULL);

  /* definition and creation of Transmit_data_T */
  osThreadDef(Transmit_data_T, StartTransmit_data_Task, osPriorityNormal, 0, 128);
  Transmit_data_THandle = osThreadCreate(osThread(Transmit_data_T), NULL);

  /* definition and creation of ins_task */
  osThreadDef(ins_task, StartINSTask, osPriorityAboveNormal, 0, 512);
  ins_taskHandle = osThreadCreate(osThread(ins_task), NULL);

  /* definition and creation of detect */
  osThreadDef(detect, StartDETECTTask, osPriorityAboveNormal, 0, 128);
  detectHandle = osThreadCreate(osThread(detect), NULL);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

}

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void const * argument)
{
  /* init code for USB_DEVICE */
//  MX_USB_DEVICE_Init();
  /* USER CODE BEGIN StartDefaultTask */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END StartDefaultTask */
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

/* USER CODE BEGIN Header_StartGIMBALTask */
/**
* @brief Function implementing the gimbal_task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartGIMBALTask */
__weak void StartGIMBALTask(void const * argument)
{
  /* USER CODE BEGIN StartGIMBALTask */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END StartGIMBALTask */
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

/* USER CODE BEGIN Header_StartVISIONTask */
/**
* @brief Function implementing the vision_task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartVISIONTask */
__weak void StartVISIONTask(void const * argument)
{
  /* USER CODE BEGIN StartVISIONTask */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END StartVISIONTask */
}

/* USER CODE BEGIN Header_StartSHOOTTask */
/**
* @brief Function implementing the shoot thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartSHOOTTask */
__weak void StartSHOOTTask(void const * argument)
{
  /* USER CODE BEGIN StartSHOOTTask */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END StartSHOOTTask */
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

/* USER CODE BEGIN Header_StartTransmit_data_Task */
/**
* @brief Function implementing the Transmit_data_T thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartTransmit_data_Task */
__weak void StartTransmit_data_Task(void const * argument)
{
  /* USER CODE BEGIN StartTransmit_data_Task */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END StartTransmit_data_Task */
}

/* USER CODE BEGIN Header_StartINSTask */
/**
  * @brief  Function implementing the ins_task thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartINSTask */
__weak void StartINSTask(void const * argument)
{
  /* USER CODE BEGIN StartINSTask */
	INS_Init();
  /* Infinite loop */
  for(;;)
  {
		INS_Task();
    osDelay(1);
  }
  /* USER CODE END StartINSTask */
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

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */
