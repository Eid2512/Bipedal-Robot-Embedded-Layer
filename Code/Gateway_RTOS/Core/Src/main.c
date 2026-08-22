/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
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
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "app_tasks.h"
#include "imu.h"
#include "arm_actuators.h"
#include "gateway_board_comm.h"
#include "gateway_jetson_comm.h"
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
SPI_HandleTypeDef hspi2;

TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim4;
TIM_HandleTypeDef htim5;

UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;
UART_HandleTypeDef huart3;
DMA_HandleTypeDef hdma_usart1_rx;
DMA_HandleTypeDef hdma_usart1_tx;
DMA_HandleTypeDef hdma_usart2_rx;
DMA_HandleTypeDef hdma_usart2_tx;
DMA_HandleTypeDef hdma_usart3_rx;
DMA_HandleTypeDef hdma_usart3_tx;

/* Definitions for IMUTask */
osThreadId_t IMUTaskHandle;
const osThreadAttr_t IMUTask_attributes = {
  .name = "IMUTask",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityRealtime,
};
/* Definitions for JetsonTask */
osThreadId_t JetsonTaskHandle;
const osThreadAttr_t JetsonTask_attributes = {
  .name = "JetsonTask",
  .stack_size = 768 * 4,
  .priority = (osPriority_t) osPriorityHigh,
};
/* Definitions for LegCommTask */
osThreadId_t LegCommTaskHandle;
const osThreadAttr_t LegCommTask_attributes = {
  .name = "LegCommTask",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityHigh,
};
/* Definitions for UpperBodyTask */
osThreadId_t UpperBodyTaskHandle;
const osThreadAttr_t UpperBodyTask_attributes = {
  .name = "UpperBodyTask",
  .stack_size = 348 * 4,
  .priority = (osPriority_t) osPriorityAboveNormal,
};
/* Definitions for SafetyTask */
osThreadId_t SafetyTaskHandle;
const osThreadAttr_t SafetyTask_attributes = {
  .name = "SafetyTask",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for DiagnosticsTask */
osThreadId_t DiagnosticsTaskHandle;
const osThreadAttr_t DiagnosticsTask_attributes = {
  .name = "DiagnosticsTask",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityLow,
};
/* Definitions for RobotControlMutex */
osMutexId_t RobotControlMutexHandle;
const osMutexAttr_t RobotControlMutex_attributes = {
  .name = "RobotControlMutex"
};
/* Definitions for RobotFeedbackMutex */
osMutexId_t RobotFeedbackMutexHandle;
const osMutexAttr_t RobotFeedbackMutex_attributes = {
  .name = "RobotFeedbackMutex"
};
/* Definitions for DiagnosticsMutex */
osMutexId_t DiagnosticsMutexHandle;
const osMutexAttr_t DiagnosticsMutex_attributes = {
  .name = "DiagnosticsMutex"
};
/* Definitions for RobotEvents */
osEventFlagsId_t RobotEventsHandle;
const osEventFlagsAttr_t RobotEvents_attributes = {
  .name = "RobotEvents"
};
/* USER CODE BEGIN PV */

RobotCommand_t g_RobotCmd = {0};
RobotState_t g_RobotState = {0};

/* Hardware Handles */
Servo_HandleTypeDef servo_neck;
Servo_HandleTypeDef servo_elbow_l;
Servo_HandleTypeDef servo_elbow_r;

Gripper_HandleTypeDef gripper_l;
Gripper_HandleTypeDef gripper_r;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_SPI2_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM4_Init(void);
static void MX_TIM5_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_USART3_UART_Init(void);
void StartIMUTask(void *argument);
void StartJetsonTask(void *argument);
void StartLegCommTask(void *argument);
void StartUpperBodyTask(void *argument);
void StartSafetyTask(void *argument);
void StartDiagnosticsTask(void *argument);

/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_USART2_UART_Init();
  MX_SPI2_Init();
  MX_TIM2_Init();
  MX_TIM4_Init();
  MX_TIM5_Init();
  MX_USART1_UART_Init();
  MX_USART3_UART_Init();
  /* USER CODE BEGIN 2 */
  /* 1. Initialize Jetson and Leg Communication (DMA Listening) */
    GatewayComm_Init();
    BoardComm_Init(); // Note: Changed from LegComm_Init to match your gateway_board_comm.c

    /* 2. Initialize Servos */
    Servo_Init(&servo_neck, SERVO_NECK);
    Servo_Init(&servo_elbow_l, SERVO_ELBOW_L);
    Servo_Init(&servo_elbow_r, SERVO_ELBOW_R);

    /* 3. Initialize Grippers */
    Gripper_Init(&gripper_l, GRIPPER_LEFT);
    Gripper_Init(&gripper_r, GRIPPER_RIGHT);

    /* 4. Initialize and Calibrate IMU */
    /* WARNING: Robot MUST remain completely still during calibration */
    ICM20689_Init();
    ICM20689_Calibrate();
  /* USER CODE END 2 */

  /* Init scheduler */
  osKernelInitialize();
  /* Create the mutex(es) */
  /* creation of RobotControlMutex */
  RobotControlMutexHandle = osMutexNew(&RobotControlMutex_attributes);

  /* creation of RobotFeedbackMutex */
  RobotFeedbackMutexHandle = osMutexNew(&RobotFeedbackMutex_attributes);

  /* creation of DiagnosticsMutex */
  DiagnosticsMutexHandle = osMutexNew(&DiagnosticsMutex_attributes);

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
  /* creation of IMUTask */
  IMUTaskHandle = osThreadNew(StartIMUTask, NULL, &IMUTask_attributes);

  /* creation of JetsonTask */
  JetsonTaskHandle = osThreadNew(StartJetsonTask, NULL, &JetsonTask_attributes);

  /* creation of LegCommTask */
  LegCommTaskHandle = osThreadNew(StartLegCommTask, NULL, &LegCommTask_attributes);

  /* creation of UpperBodyTask */
  UpperBodyTaskHandle = osThreadNew(StartUpperBodyTask, NULL, &UpperBodyTask_attributes);

  /* creation of SafetyTask */
  SafetyTaskHandle = osThreadNew(StartSafetyTask, NULL, &SafetyTask_attributes);

  /* creation of DiagnosticsTask */
  DiagnosticsTaskHandle = osThreadNew(StartDiagnosticsTask, NULL, &DiagnosticsTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* creation of RobotEvents */
  RobotEventsHandle = osEventFlagsNew(&RobotEvents_attributes);

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

  /* Start scheduler */
  osKernelStart();

  /* We should never get here as control is now taken by the scheduler */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_BYPASS;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 180;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 2;
  RCC_OscInitStruct.PLL.PLLR = 2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Activate the Over-Drive mode
  */
  if (HAL_PWREx_EnableOverDrive() != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief SPI2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI2_Init(void)
{

  /* USER CODE BEGIN SPI2_Init 0 */

  /* USER CODE END SPI2_Init 0 */

  /* USER CODE BEGIN SPI2_Init 1 */

  /* USER CODE END SPI2_Init 1 */
  /* SPI2 parameter configuration*/
  hspi2.Instance = SPI2;
  hspi2.Init.Mode = SPI_MODE_MASTER;
  hspi2.Init.Direction = SPI_DIRECTION_2LINES;
  hspi2.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi2.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi2.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi2.Init.NSS = SPI_NSS_SOFT;
  hspi2.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_2;
  hspi2.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi2.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi2.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi2.Init.CRCPolynomial = 10;
  if (HAL_SPI_Init(&hspi2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI2_Init 2 */

  /* USER CODE END SPI2_Init 2 */

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 83;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 999;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */
  HAL_TIM_MspPostInit(&htim2);

}

/**
  * @brief TIM4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM4_Init(void)
{

  /* USER CODE BEGIN TIM4_Init 0 */

  /* USER CODE END TIM4_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM4_Init 1 */

  /* USER CODE END TIM4_Init 1 */
  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 83;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 19999;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&htim4) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim4, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim4) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim4, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim4, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM4_Init 2 */

  /* USER CODE END TIM4_Init 2 */
  HAL_TIM_MspPostInit(&htim4);

}

/**
  * @brief TIM5 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM5_Init(void)
{

  /* USER CODE BEGIN TIM5_Init 0 */

  /* USER CODE END TIM5_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM5_Init 1 */

  /* USER CODE END TIM5_Init 1 */
  htim5.Instance = TIM5;
  htim5.Init.Prescaler = 83;
  htim5.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim5.Init.Period = 19999;
  htim5.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim5.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&htim5) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim5, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim5) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim5, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim5, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM5_Init 2 */

  /* USER CODE END TIM5_Init 2 */
  HAL_TIM_MspPostInit(&htim5);

}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * @brief USART3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART3_UART_Init(void)
{

  /* USER CODE BEGIN USART3_Init 0 */

  /* USER CODE END USART3_Init 0 */

  /* USER CODE BEGIN USART3_Init 1 */

  /* USER CODE END USART3_Init 1 */
  huart3.Instance = USART3;
  huart3.Init.BaudRate = 115200;
  huart3.Init.WordLength = UART_WORDLENGTH_8B;
  huart3.Init.StopBits = UART_STOPBITS_1;
  huart3.Init.Parity = UART_PARITY_NONE;
  huart3.Init.Mode = UART_MODE_TX_RX;
  huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart3.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART3_Init 2 */

  /* USER CODE END USART3_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA1_CLK_ENABLE();
  __HAL_RCC_DMA2_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Stream1_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream1_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream1_IRQn);
  /* DMA1_Stream3_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream3_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream3_IRQn);
  /* DMA1_Stream5_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream5_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream5_IRQn);
  /* DMA1_Stream6_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream6_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream6_IRQn);
  /* DMA2_Stream2_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA2_Stream2_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(DMA2_Stream2_IRQn);
  /* DMA2_Stream7_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA2_Stream7_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(DMA2_Stream7_IRQn);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
/* USER CODE BEGIN MX_GPIO_Init_1 */
/* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, IMU_CS_Pin|IN1_Pin|IN2_Pin|IN3_Pin
                          |IN4_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : B1_Pin */
  GPIO_InitStruct.Pin = B1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(B1_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : IMU_INT_Pin */
  GPIO_InitStruct.Pin = IMU_INT_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(IMU_INT_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : PA5 */
  GPIO_InitStruct.Pin = GPIO_PIN_5;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : IMU_CS_Pin IN1_Pin IN2_Pin IN3_Pin
                           IN4_Pin */
  GPIO_InitStruct.Pin = IMU_CS_Pin|IN1_Pin|IN2_Pin|IN3_Pin
                          |IN4_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

/* USER CODE BEGIN MX_GPIO_Init_2 */
/* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    /* Jetson Comm (huart2) */
    if (huart->Instance == USART2) {
        GatewayComm_RxCallback(huart, Size);
        osEventFlagsSet(RobotEventsHandle, EVENT_JETSON_RX_READY);
    }
    /* Left Leg Comm (huart1) */
    else if (huart->Instance == USART1) {
        BoardComm_RxCallback(huart, Size);
        osEventFlagsSet(RobotEventsHandle, EVENT_LEG_L_RX_READY);
    }
    /* Right Leg Comm (huart3) */
    else if (huart->Instance == USART3) {
        BoardComm_RxCallback(huart, Size);
        osEventFlagsSet(RobotEventsHandle, EVENT_LEG_R_RX_READY);
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2) {
        GatewayComm_ErrorCallback(huart);
    } else if (huart->Instance == USART1 || huart->Instance == USART3) {
        BoardComm_ErrorCallback(huart);
    }
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2) {
        GatewayComm_TxCallback(huart);
    } else if (huart->Instance == USART1 || huart->Instance == USART3) {
        BoardComm_TxCallback(huart);
    }
}

/* USER CODE END 4 */

/* USER CODE BEGIN Header_StartIMUTask */
/**
  * @brief  Function implementing the IMUTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartIMUTask */
void StartIMUTask(void *argument)
{
  /* USER CODE BEGIN 5 */
  /* Infinite loop */
	  ICM20689_Data_t imu_data;
	  uint32_t tick_delay = pdMS_TO_TICKS(5); // 200 Hz
	  uint32_t previous_wake_time = osKernelGetTickCount();

	  for(;;)
	  {
	    /* Read and filter sensor data (0.005s delta time) */
	    ICM20689_ReadAndFilter(&imu_data, 0.005f);

	    /* Safely update global state */
	    if (osMutexAcquire(RobotFeedbackMutexHandle, osWaitForever) == osOK) {
	        g_RobotState.imu_roll       = imu_data.roll_angle;
	        g_RobotState.imu_pitch      = imu_data.pitch_angle;
	        g_RobotState.imu_roll_rate  = imu_data.roll_rate;
	        g_RobotState.imu_pitch_rate = imu_data.pitch_rate;
	        g_RobotState.imu_yaw = imu_data.yaw;
	        osMutexRelease(RobotFeedbackMutexHandle);
	    }

	    /* Wait for the exact next 5ms boundary */
	    osDelayUntil(previous_wake_time + tick_delay);
	    previous_wake_time += tick_delay;
	  }
  /* USER CODE END 5 */
}

/* USER CODE BEGIN Header_StartJetsonTask */
/**
* @brief Function implementing the JetsonTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartJetsonTask */
void StartJetsonTask(void *argument)
{
  /* USER CODE BEGIN StartJetsonTask */
  /* Infinite loop */
	  /* USER CODE BEGIN StartJetsonTask */
	  GatewayCommandPacket_t local_cmd;
	  RobotState_t local_state;

	  for(;;)
	  {
	    /* Wait for a packet from Jetson or wake up every 20ms to send telemetry */
	    uint32_t flags = osEventFlagsWait(RobotEventsHandle, EVENT_JETSON_RX_READY, osFlagsWaitAny, pdMS_TO_TICKS(20));

	    /* 1. If we received a new command */
	    if (flags > 0 && (flags & EVENT_JETSON_RX_READY)) {
	        if (GatewayComm_CommandAvailable()) {
	            GatewayComm_GetCommand(&local_cmd);

	            /* Safely update the global command structure */
	            if (osMutexAcquire(RobotControlMutexHandle, osWaitForever) == osOK) {
	                for(int i=0; i<6; i++) g_RobotCmd.leg_lin_ref[i] = local_cmd.lin_ref[i];
	                for(int i=0; i<2; i++) g_RobotCmd.leg_rmd_ref[i] = local_cmd.rmd_ref[i];
	                for(int i=0; i<3; i++) g_RobotCmd.arm_servo_ref[i] = local_cmd.servo_ref[i];

	                g_RobotCmd.gripper_speed[0] = local_cmd.dc_motor_1;
	                g_RobotCmd.gripper_speed[1] = local_cmd.dc_motor_2;

	                g_RobotCmd.last_update_tick = osKernelGetTickCount(); // For safety watchdog
	                osMutexRelease(RobotControlMutexHandle);
	            }
	        }
	    }

	    /* 2. Send Feedback Telemetry to Jetson */
	    if (osMutexAcquire(RobotFeedbackMutexHandle, pdMS_TO_TICKS(2)) == osOK) {
	        local_state = g_RobotState;
	        osMutexRelease(RobotFeedbackMutexHandle);

	        GatewayComm_SendFeedback(
	            local_state.leg_lin_actual,
	            local_state.leg_rmd_actual,
	            local_state.imu_roll,
	            local_state.imu_pitch,
	            local_state.imu_roll_rate,
	            local_state.imu_pitch_rate,
	            local_state.imu_yaw
	        );
	    }
	  }
  /* USER CODE END StartJetsonTask */
}

/* USER CODE BEGIN Header_StartLegCommTask */
/**
* @brief Function implementing the LegCommTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartLegCommTask */
void StartLegCommTask(void *argument)
{
  /* USER CODE BEGIN StartLegCommTask */
  /* Infinite loop */
	  RobotCommand_t local_cmd;
	  LegFeedbackPacket_t leg_feedback;
	  uint32_t tick_delay = pdMS_TO_TICKS(10); // 100 Hz
	  uint32_t previous_wake_time = osKernelGetTickCount();

	  for(;;)
	  {
	    /* 1. Read References */
	    if (osMutexAcquire(RobotControlMutexHandle, osWaitForever) == osOK) {
	        local_cmd = g_RobotCmd;
	        osMutexRelease(RobotControlMutexHandle);
	    }

	    /* 2. Dispatch Commands to Legs */
	    BoardComm_SendCommand(LEG_LEFT, (int16_t)local_cmd.leg_lin_ref[0], (int16_t)local_cmd.leg_lin_ref[1], (int16_t)local_cmd.leg_lin_ref[2], (int16_t)local_cmd.leg_rmd_ref[0]);
	    BoardComm_SendCommand(LEG_RIGHT, (int16_t)local_cmd.leg_lin_ref[3], (int16_t)local_cmd.leg_lin_ref[4], (int16_t)local_cmd.leg_lin_ref[5], (int16_t)local_cmd.leg_rmd_ref[1]);

	    /* 3. Process Feedback (Non-blocking check) */
	    if (BoardComm_FeedbackAvailable(LEG_LEFT)) {
	        BoardComm_GetFeedback(LEG_LEFT, &leg_feedback);
	        if (osMutexAcquire(RobotFeedbackMutexHandle, osWaitForever) == osOK) {
	            g_RobotState.leg_lin_actual[0] = (float)leg_feedback.lin1_actual;
	            g_RobotState.leg_lin_actual[1] = (float)leg_feedback.lin2_actual;
	            g_RobotState.leg_lin_actual[2] = (float)leg_feedback.lin3_actual;
	            g_RobotState.leg_rmd_actual[0] = (float)leg_feedback.rmd_actual;
	            osMutexRelease(RobotFeedbackMutexHandle);
	        }
	    }

	    if (BoardComm_FeedbackAvailable(LEG_RIGHT)) {
	        BoardComm_GetFeedback(LEG_RIGHT, &leg_feedback);
	        if (osMutexAcquire(RobotFeedbackMutexHandle, osWaitForever) == osOK) {
	            g_RobotState.leg_lin_actual[3] = (float)leg_feedback.lin1_actual;
	            g_RobotState.leg_lin_actual[4] = (float)leg_feedback.lin2_actual;
	            g_RobotState.leg_lin_actual[5] = (float)leg_feedback.lin3_actual;
	            g_RobotState.leg_rmd_actual[1] = (float)leg_feedback.rmd_actual;
	            osMutexRelease(RobotFeedbackMutexHandle);
	        }
	    }

	    osDelayUntil(previous_wake_time + tick_delay);
	    previous_wake_time += tick_delay;
	  }
  /* USER CODE END StartLegCommTask */
}

/* USER CODE BEGIN Header_StartUpperBodyTask */
/**
* @brief Function implementing the UpperBodyTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartUpperBodyTask */
void StartUpperBodyTask(void *argument)
{
  /* USER CODE BEGIN StartUpperBodyTask */
  /* Infinite loop */
	  RobotCommand_t local_cmd;
	  uint32_t tick_delay = pdMS_TO_TICKS(20); // 50 Hz
	  uint32_t previous_wake_time = osKernelGetTickCount();

	  for(;;)
	  {
	    if (osMutexAcquire(RobotControlMutexHandle, osWaitForever) == osOK) {
	        local_cmd = g_RobotCmd;
	        osMutexRelease(RobotControlMutexHandle);
	    }

	    /* Servos */
	    Servo_Set_Angle(&servo_neck, local_cmd.arm_servo_ref[0]);
	    Servo_Set_Angle(&servo_elbow_l, local_cmd.arm_servo_ref[1]);
	    Servo_Set_Angle(&servo_elbow_r, local_cmd.arm_servo_ref[2]);

	    /* Left Gripper Logic */
	    if (local_cmd.gripper_speed[0] > 0) Gripper_Open(&gripper_l, local_cmd.gripper_speed[0]);
	    else if (local_cmd.gripper_speed[0] < 0) Gripper_Close(&gripper_l, -local_cmd.gripper_speed[0]);
	    else Gripper_Stop(&gripper_l);

	    /* Right Gripper Logic */
	    if (local_cmd.gripper_speed[1] > 0) Gripper_Open(&gripper_r, local_cmd.gripper_speed[1]);
	    else if (local_cmd.gripper_speed[1] < 0) Gripper_Close(&gripper_r, -local_cmd.gripper_speed[1]);
	    else Gripper_Stop(&gripper_r);

	    osDelayUntil(previous_wake_time + tick_delay);
	    previous_wake_time += tick_delay;
	  }
  /* USER CODE END StartUpperBodyTask */
}

/* USER CODE BEGIN Header_StartSafetyTask */
/**
* @brief Function implementing the SafetyTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartSafetyTask */
void StartSafetyTask(void *argument)
{
  /* USER CODE BEGIN StartSafetyTask */
  /* Infinite loop */
	  for(;;)
	  {
	    uint32_t current_tick = osKernelGetTickCount();
	    uint32_t last_tick;

	    if (osMutexAcquire(RobotControlMutexHandle, osWaitForever) == osOK) {
	        last_tick = g_RobotCmd.last_update_tick;
	        osMutexRelease(RobotControlMutexHandle);
	    }

	    /* If no valid Jetson command received in 500ms -> ESTOP state */
	    if ((current_tick - last_tick) > pdMS_TO_TICKS(500)) {

	        if (osMutexAcquire(RobotControlMutexHandle, osWaitForever) == osOK) {
	            /* Zero out dynamic leg commands */
	            for(int i=0; i<6; i++) g_RobotCmd.leg_lin_ref[i] = 0.0f;
	            for(int i=0; i<2; i++) g_RobotCmd.leg_rmd_ref[i] = 0.0f;

	            /* Stop grippers immediately */
	            g_RobotCmd.gripper_speed[0] = 0;
	            g_RobotCmd.gripper_speed[1] = 0;

	            osMutexRelease(RobotControlMutexHandle);
	        }
	    }

	    osDelay(pdMS_TO_TICKS(100)); // Check safety every 100ms
	  }
  /* USER CODE END StartSafetyTask */
}

/* USER CODE BEGIN Header_StartDiagnosticsTask */
/**
* @brief Function implementing the DiagnosticsTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartDiagnosticsTask */
void StartDiagnosticsTask(void *argument)
{
  /* USER CODE BEGIN StartDiagnosticsTask */
  /* Infinite loop */
	  for(;;)
	  {
	    /*
	     * In a production build, you will kick the Independent Watchdog (IWDG) here.
	     * HAL_IWDG_Refresh(&hiwdg);
	     */

	    osDelay(pdMS_TO_TICKS(1000));
	  }
  /* USER CODE END StartDiagnosticsTask */
}

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM1 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM1) {
    HAL_IncTick();
  }
  /* USER CODE BEGIN Callback 1 */

  /* USER CODE END Callback 1 */
}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
