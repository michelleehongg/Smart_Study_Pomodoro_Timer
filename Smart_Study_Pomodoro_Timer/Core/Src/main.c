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
//#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "FreeRTOS.h"
#include "task.h"
#include "timers.h"
#include "queue.h"
#include "semphr.h"
#include "event_groups.h"
#include <stdio.h>
#include <string.h>
#include "wifi.h"//leaadd
#include "es_wifi_io.h"
#include "vl53l0x_def.h"
#include "vl53l0x_tof.h"
#include "vl53l0x_api.h"
#include "../../../Drivers/BSP/B-L475E-IOT01/stm32l475e_iot01_magneto.h"
#include <math.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef enum{
	IDLE, STUDYING, PAUSE, BREAK, FOCUS_REMINDER
} StateMachineState;


typedef enum { //leaadd
    EVT_PHONE_PLACED,     // sensor: phone is on the board
    EVT_PHONE_REMOVED,    // sensor: phone was picked up
    EVT_CHEAT_DETECTED,   // sensor: non-phone object on the board
 //   EVT_CMD_START,        // phone command
 //   EVT_CMD_PAUSE,
 //   EVT_CMD_RESUME,
  //  EVT_CMD_RESET,
    EVT_CMD_SET_TIME      // phone command: set study/break time (for later)
} EventType;

typedef struct {//leaadd
    EventType type;
    uint16_t  value1;     // e.g. study minutes
    uint16_t  value2;     // e.g. break minutes
} Event;






typedef enum{
    BOARD_NOT_COVERED,
    BOARD_COVERED
} CoverState;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
//#define configUSE_TICKLESS_IDLE 1
//#define configUSE_IDLE_HOOK 0
//#define configEXPECTED_IDLE_TIME_BEFORE_SLEEP 2

#define SHORT_PRESS_FLAG  (1UL << 1)
#define LONG_PRESS_FLAG   (1UL << 2)
#define LONG_PRESS_MS  1000

//#define STUDY_TIME (0.5 * 60 * 1000)
#define DEFAULT_STUDY_TIME_MS  (30 * 1000)   // default 30 s for testing
#define STUDY_TIMER_FLAG (1UL << 3)

//#define BREAK_TIME (0.5 * 60 * 1000)
#define DEFAULT_BREAK_TIME_MS  (30 * 1000)   // default 30 s for testing
#define BREAK_TIMER_FLAG (1UL << 4)

#define PWM_MAX_DUTY       65535
#define PWM_UPDATE_MS      100
#define BLINK_INTERVAL_MS  100

#define PHONE_PLACED_FLAG   (1UL << 5)//leaadd
#define PHONE_REMOVED_FLAG  (1UL << 6)
#define CHEAT_FLAG          (1UL << 7)
#define EVENT_QUEUE_LENGTH  10
/* Update SSID and PASSWORD with own Access point settings */
#define WIFI_SSID     "iPhone"
#define WIFI_PASSWORD "handsome"

#define REMOTE_PORT          8002
#define WIFI_WRITE_TIMEOUT   10000   // ms
#define WIFI_READ_TIMEOUT    1000    // ms, shorter than lab 5 (10 s)

#define GRACE_TIMER_FLAG (1UL << 8)

#define GRACE_PERIOD_MS (10 * 1000)

#define TOF_PHONE_PRESENT_MM 50
#define TOF_HYSTERESIS_MM 10

#define MAG_EMPTY_THRESHOLD  500.0f

#define PHONE_MAG_MIN        7000.0f
#define PHONE_MAG_MAX        7600.0f

#define MAGNET_CHEAT_LIMIT   6500.0f
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
DFSDM_Channel_HandleTypeDef hdfsdm1_channel1;

I2C_HandleTypeDef hi2c2;

QSPI_HandleTypeDef hqspi;

SPI_HandleTypeDef hspi3;

TIM_HandleTypeDef htim15;

UART_HandleTypeDef huart1;

PCD_HandleTypeDef hpcd_USB_OTG_FS;

/* Definitions for defaultTask */
//osThreadId_t defaultTaskHandle;
//const osThreadAttr_t defaultTask_attributes = {
//  .name = "defaultTask",
//  .stack_size = 128 * 4,
//  .priority = (osPriority_t) osPriorityNormal,
//};
/* USER CODE BEGIN PV */

TaskHandle_t xButtonTaskHandle = NULL;
TaskHandle_t xStateTaskHandle = NULL;
TimerHandle_t xStudyTimer = NULL;
TimerHandle_t xBreakTimer = NULL;
TimerHandle_t xGraceTimer = NULL;
SemaphoreHandle_t xStatusMutex = NULL;
TaskHandle_t xWiFiTaskHandle = NULL;//leaadd
TaskHandle_t xSensorTaskHandle = NULL;//testmemory
// shared status variables
StateMachineState currentState = IDLE;
TickType_t remainingStudyTime = 0;

QueueHandle_t xEventQueue = NULL; //leaadd
uint32_t studyTimeMs = DEFAULT_STUDY_TIME_MS;   // can be changed by SET_TIME
uint32_t breakTimeMs = DEFAULT_BREAK_TIME_MS;   // can be changed by SET_TIME
uint8_t RemoteIP[] = {172, 20, 10, 1};   // phone hotspot IP 192, 168, 68, 54
int32_t wifiSocket = -1;                 // -1 = not connected yet
VL53L0X_Dev_t vl53_dev;
CoverState coverState = BOARD_NOT_COVERED;

float magneticBaseline = 350.0f;

uint8_t magneticChanged = 0;
uint8_t previousSensorStatus = 255;

volatile uint32_t g_tofMm = 0;     // ToF distance for testing
volatile uint32_t g_magDiff = 0;   // for stesting
volatile uint32_t g_led = 0;       // LED for testing
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DFSDM1_Init(void);
static void MX_I2C2_Init(void);
static void MX_QUADSPI_Init(void);
static void MX_SPI3_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_USB_OTG_FS_PCD_Init(void);
static void MX_TIM15_Init(void);
//void StartDefaultTask(void *argument);

/* USER CODE BEGIN PFP */
void ButtonTask(void *pvParameters);
void StateMachineTask(void *pvParameters);
void SensorTask(void *pvParameters);
void UpdateLED(StateMachineState state);
void StudyTimerCallback(TimerHandle_t xTimer);
void BreakTimerCallback(TimerHandle_t xTimer);
void GraceTimerCallback(TimerHandle_t xTimer);
//void ProcessEvent(uint32_t event);//leaadd
uint32_t EventToFlag(Event *evt);//leaadd
void HandleSetTime(Event *evt);//leaadd
void WiFiTask(void *pvParameters);//leaadd
void HandlePhoneCommand(char *cmd, char *reply, size_t replyLen);//leaadd
const char *StateName(StateMachineState s);//leaadd
void PrintMemoryUsage(void);//memorylea
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
int _write(int file, char *ptr, int len) {
	for (int i = 0; i < len; i++) {
		ITM_SendChar((*ptr++));
	}
	return len;
}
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
  MX_DFSDM1_Init();
  MX_I2C2_Init();
  MX_QUADSPI_Init();
  MX_SPI3_Init();
  MX_USART1_UART_Init();
  MX_USB_OTG_FS_PCD_Init();
  MX_TIM15_Init();
  BSP_MAGNETO_Init();
  /* USER CODE BEGIN 2 */
  HAL_GPIO_WritePin(GPIOC, VL53L0X_XSHUT_Pin, GPIO_PIN_SET);
  HAL_Delay(10);

  vl53_dev.I2cHandle  = &hi2c2;
  vl53_dev.I2cDevAddr = 0x52;
  vl53_dev.Enabled    = 1;
  vl53_dev.Id         = 0;
  vl53_dev.DevLetter  = 'A';

  if (VL53L0X_DataInit(&vl53_dev) == VL53L0X_ERROR_NONE){
	  VL53L0X_DeviceInfo_t info;
	  vl53_dev.Present = 1;
      SetupSingleShot(vl53_dev);
      if (VL53L0X_GetDeviceInfo(&vl53_dev, &info) == VL53L0X_ERROR_NONE){
      }
      else{
    	  //add code to handle error
      }
  }
  else{
      // add code to handle error
  }

  HAL_TIM_PWM_Start(&htim15, TIM_CHANNEL_1);
  __HAL_TIM_SET_COMPARE(&htim15, TIM_CHANNEL_1, 0);
  /* TEST: connect to Wi-Fi before starting the scheduler */
  //leaadd
  /*
  printf("Wi-Fi init...\r\n");
  if (WIFI_Init() == WIFI_STATUS_OK) {
      printf("Wi-Fi module initialized\r\n");
      if (WIFI_Connect(WIFI_SSID, WIFI_PASSWORD, WIFI_ECN_WPA2_PSK) == WIFI_STATUS_OK) {
          uint8_t ip[4];
          WIFI_GetIP_Address(ip, sizeof(ip));
          printf("Wi-Fi connected, IP: %d.%d.%d.%d\r\n", ip[0], ip[1], ip[2], ip[3]);
      } else {
          printf("Wi-Fi connect FAILED\r\n");
      }
  } else {
      printf("Wi-Fi init FAILED\r\n");
  }
  */
  /* USER CODE END 2 */

  /* Init scheduler */
//  osKernelInitialize();

  /* USER CODE BEGIN RTOS_MUTEX */
  xStatusMutex = xSemaphoreCreateMutex();
  if (xStatusMutex == NULL)
	  ; //add code to handle error
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  xStudyTimer = xTimerCreate("Study Timer", pdMS_TO_TICKS(studyTimeMs), pdFALSE, NULL, StudyTimerCallback);
  xBreakTimer = xTimerCreate("Break Timer", pdMS_TO_TICKS(breakTimeMs), pdFALSE, NULL, BreakTimerCallback);
  xGraceTimer = xTimerCreate("Grace Timer", pdMS_TO_TICKS(GRACE_PERIOD_MS), pdFALSE, NULL, GraceTimerCallback);
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  xEventQueue = xQueueCreate(EVENT_QUEUE_LENGTH, sizeof(Event));//leaadd
  if (xEventQueue == NULL)
      ; // add code to handle error
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of defaultTask */
//  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  BaseType_t xReturned = xTaskCreate(ButtonTask, "Button Task New", 256,
  NULL, 1, &xButtonTaskHandle);
  if (xReturned != pdPASS)
	  ; //add code to handle error

  xReturned = xTaskCreate(StateMachineTask, "State Machine Task", 256,
  NULL, 1, &xStateTaskHandle);
  if (xReturned != pdPASS)
	  ; //add code to handle error

  xReturned = xTaskCreate(WiFiTask, "WiFi Task", 512, NULL, 1, &xWiFiTaskHandle);
  if (xReturned != pdPASS)
	  printf("WiFi task create FAILED, free heap = %u bytes\r\n", (unsigned)xPortGetFreeHeapSize());
      ; // add code to handle error

  xReturned = xTaskCreate(SensorTask, "Sensor Task", 256, NULL,1, &xSensorTaskHandle); //memorytest change last null to this
  if (xReturned != pdPASS)
	  ; //add code to handle error

  vTaskStartScheduler(); // start scheduler
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

  /* Start scheduler */
//  osKernelStart();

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
  if (HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure LSE Drive Capability
  */
  HAL_PWR_EnableBkUpAccess();
  __HAL_RCC_LSEDRIVE_CONFIG(RCC_LSEDRIVE_LOW);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_LSE|RCC_OSCILLATORTYPE_MSI;
  RCC_OscInitStruct.LSEState = RCC_LSE_ON;
  RCC_OscInitStruct.MSIState = RCC_MSI_ON;
  RCC_OscInitStruct.MSICalibrationValue = 0;
  RCC_OscInitStruct.MSIClockRange = RCC_MSIRANGE_6;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_MSI;
  RCC_OscInitStruct.PLL.PLLM = 1;
  RCC_OscInitStruct.PLL.PLLN = 40;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV7;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }

  /** Enable MSI Auto calibration
  */
  HAL_RCCEx_EnableMSIPLLMode();
}

/**
  * @brief DFSDM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_DFSDM1_Init(void)
{

  /* USER CODE BEGIN DFSDM1_Init 0 */

  /* USER CODE END DFSDM1_Init 0 */

  /* USER CODE BEGIN DFSDM1_Init 1 */

  /* USER CODE END DFSDM1_Init 1 */
  hdfsdm1_channel1.Instance = DFSDM1_Channel1;
  hdfsdm1_channel1.Init.OutputClock.Activation = ENABLE;
  hdfsdm1_channel1.Init.OutputClock.Selection = DFSDM_CHANNEL_OUTPUT_CLOCK_SYSTEM;
  hdfsdm1_channel1.Init.OutputClock.Divider = 2;
  hdfsdm1_channel1.Init.Input.Multiplexer = DFSDM_CHANNEL_EXTERNAL_INPUTS;
  hdfsdm1_channel1.Init.Input.DataPacking = DFSDM_CHANNEL_STANDARD_MODE;
  hdfsdm1_channel1.Init.Input.Pins = DFSDM_CHANNEL_FOLLOWING_CHANNEL_PINS;
  hdfsdm1_channel1.Init.SerialInterface.Type = DFSDM_CHANNEL_SPI_RISING;
  hdfsdm1_channel1.Init.SerialInterface.SpiClock = DFSDM_CHANNEL_SPI_CLOCK_INTERNAL;
  hdfsdm1_channel1.Init.Awd.FilterOrder = DFSDM_CHANNEL_FASTSINC_ORDER;
  hdfsdm1_channel1.Init.Awd.Oversampling = 1;
  hdfsdm1_channel1.Init.Offset = 0;
  hdfsdm1_channel1.Init.RightBitShift = 0x00;
  if (HAL_DFSDM_ChannelInit(&hdfsdm1_channel1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN DFSDM1_Init 2 */

  /* USER CODE END DFSDM1_Init 2 */

}

/**
  * @brief I2C2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C2_Init(void)
{

  /* USER CODE BEGIN I2C2_Init 0 */

  /* USER CODE END I2C2_Init 0 */

  /* USER CODE BEGIN I2C2_Init 1 */

  /* USER CODE END I2C2_Init 1 */
  hi2c2.Instance = I2C2;
  hi2c2.Init.Timing = 0x00000E14;
  hi2c2.Init.OwnAddress1 = 0;
  hi2c2.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c2.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c2.Init.OwnAddress2 = 0;
  hi2c2.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c2.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c2.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c2) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Analogue filter
  */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c2, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Digital filter
  */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c2, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C2_Init 2 */

  /* USER CODE END I2C2_Init 2 */

}

/**
  * @brief QUADSPI Initialization Function
  * @param None
  * @retval None
  */
static void MX_QUADSPI_Init(void)
{

  /* USER CODE BEGIN QUADSPI_Init 0 */

  /* USER CODE END QUADSPI_Init 0 */

  /* USER CODE BEGIN QUADSPI_Init 1 */

  /* USER CODE END QUADSPI_Init 1 */
  /* QUADSPI parameter configuration*/
  hqspi.Instance = QUADSPI;
  hqspi.Init.ClockPrescaler = 2;
  hqspi.Init.FifoThreshold = 4;
  hqspi.Init.SampleShifting = QSPI_SAMPLE_SHIFTING_HALFCYCLE;
  hqspi.Init.FlashSize = 23;
  hqspi.Init.ChipSelectHighTime = QSPI_CS_HIGH_TIME_1_CYCLE;
  hqspi.Init.ClockMode = QSPI_CLOCK_MODE_0;
  if (HAL_QSPI_Init(&hqspi) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN QUADSPI_Init 2 */

  /* USER CODE END QUADSPI_Init 2 */

}

/**
  * @brief SPI3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI3_Init(void)
{

  /* USER CODE BEGIN SPI3_Init 0 */

  /* USER CODE END SPI3_Init 0 */

  /* USER CODE BEGIN SPI3_Init 1 */

  /* USER CODE END SPI3_Init 1 */
  /* SPI3 parameter configuration*/
  hspi3.Instance = SPI3;
  hspi3.Init.Mode = SPI_MODE_MASTER;
  hspi3.Init.Direction = SPI_DIRECTION_2LINES;
  hspi3.Init.DataSize = SPI_DATASIZE_4BIT;
  hspi3.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi3.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi3.Init.NSS = SPI_NSS_SOFT;
  hspi3.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_2;
  hspi3.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi3.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi3.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi3.Init.CRCPolynomial = 7;
  hspi3.Init.CRCLength = SPI_CRC_LENGTH_DATASIZE;
  hspi3.Init.NSSPMode = SPI_NSS_PULSE_ENABLE;
  if (HAL_SPI_Init(&hspi3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI3_Init 2 */

  /* USER CODE END SPI3_Init 2 */

}

/**
  * @brief TIM15 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM15_Init(void)
{

  /* USER CODE BEGIN TIM15_Init 0 */

  /* USER CODE END TIM15_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM15_Init 1 */

  /* USER CODE END TIM15_Init 1 */
  htim15.Instance = TIM15;
  htim15.Init.Prescaler = 0;
  htim15.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim15.Init.Period = 65535;
  htim15.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim15.Init.RepetitionCounter = 0;
  htim15.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim15) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim15, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim15, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 0;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim15, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM15_Init 2 */

  /* USER CODE END TIM15_Init 2 */
  HAL_TIM_MspPostInit(&htim15);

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
  huart1.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * @brief USB_OTG_FS Initialization Function
  * @param None
  * @retval None
  */
static void MX_USB_OTG_FS_PCD_Init(void)
{

  /* USER CODE BEGIN USB_OTG_FS_Init 0 */

  /* USER CODE END USB_OTG_FS_Init 0 */

  /* USER CODE BEGIN USB_OTG_FS_Init 1 */

  /* USER CODE END USB_OTG_FS_Init 1 */
  hpcd_USB_OTG_FS.Instance = USB_OTG_FS;
  hpcd_USB_OTG_FS.Init.dev_endpoints = 6;
  hpcd_USB_OTG_FS.Init.speed = PCD_SPEED_FULL;
  hpcd_USB_OTG_FS.Init.phy_itface = PCD_PHY_EMBEDDED;
  hpcd_USB_OTG_FS.Init.Sof_enable = DISABLE;
  hpcd_USB_OTG_FS.Init.low_power_enable = DISABLE;
  hpcd_USB_OTG_FS.Init.lpm_enable = DISABLE;
  hpcd_USB_OTG_FS.Init.battery_charging_enable = DISABLE;
  hpcd_USB_OTG_FS.Init.use_dedicated_ep1 = DISABLE;
  hpcd_USB_OTG_FS.Init.vbus_sensing_enable = DISABLE;
  if (HAL_PCD_Init(&hpcd_USB_OTG_FS) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USB_OTG_FS_Init 2 */

  /* USER CODE END USB_OTG_FS_Init 2 */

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
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOE, M24SR64_Y_RF_DISABLE_Pin|M24SR64_Y_GPO_Pin|ISM43362_RST_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, ARD_D10_Pin|SPBTLE_RF_RST_Pin|ARD_D9_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, ARD_D8_Pin|ISM43362_BOOT0_Pin|ISM43362_WAKEUP_Pin|SPSGRF_915_SDN_Pin
                          |ARD_D5_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOD, USB_OTG_FS_PWR_EN_Pin|PMOD_RESET_Pin|STSAFE_A100_RESET_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(SPBTLE_RF_SPI3_CSN_GPIO_Port, SPBTLE_RF_SPI3_CSN_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, VL53L0X_XSHUT_Pin|LED3_WIFI__LED4_BLE_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(SPSGRF_915_SPI3_CSN_GPIO_Port, SPSGRF_915_SPI3_CSN_Pin, GPIO_PIN_SET);

  /*Configure GPIO pins : M24SR64_Y_RF_DISABLE_Pin M24SR64_Y_GPO_Pin ISM43362_RST_Pin */
  GPIO_InitStruct.Pin = M24SR64_Y_RF_DISABLE_Pin|M24SR64_Y_GPO_Pin|ISM43362_RST_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  /*Configure GPIO pins : USB_OTG_FS_OVRCR_EXTI3_Pin SPSGRF_915_GPIO3_EXTI5_Pin SPBTLE_RF_IRQ_EXTI6_Pin ISM43362_DRDY_EXTI1_Pin */
  GPIO_InitStruct.Pin = USB_OTG_FS_OVRCR_EXTI3_Pin|SPSGRF_915_GPIO3_EXTI5_Pin|SPBTLE_RF_IRQ_EXTI6_Pin|ISM43362_DRDY_EXTI1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  /*Configure GPIO pin : BUTTON_EXTI13_Pin */
  GPIO_InitStruct.Pin = BUTTON_EXTI13_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(BUTTON_EXTI13_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : ARD_A5_Pin ARD_A4_Pin ARD_A3_Pin ARD_A2_Pin
                           ARD_A1_Pin ARD_A0_Pin */
  GPIO_InitStruct.Pin = ARD_A5_Pin|ARD_A4_Pin|ARD_A3_Pin|ARD_A2_Pin
                          |ARD_A1_Pin|ARD_A0_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_ANALOG_ADC_CONTROL;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : ARD_D1_Pin ARD_D0_Pin */
  GPIO_InitStruct.Pin = ARD_D1_Pin|ARD_D0_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF8_UART4;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : ARD_D10_Pin SPBTLE_RF_RST_Pin ARD_D9_Pin */
  GPIO_InitStruct.Pin = ARD_D10_Pin|SPBTLE_RF_RST_Pin|ARD_D9_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : ARD_D4_Pin */
  GPIO_InitStruct.Pin = ARD_D4_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF1_TIM2;
  HAL_GPIO_Init(ARD_D4_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : ARD_D7_Pin */
  GPIO_InitStruct.Pin = ARD_D7_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_ANALOG_ADC_CONTROL;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(ARD_D7_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : ARD_D13_Pin ARD_D12_Pin ARD_D11_Pin */
  GPIO_InitStruct.Pin = ARD_D13_Pin|ARD_D12_Pin|ARD_D11_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF5_SPI1;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : ARD_D3_Pin */
  GPIO_InitStruct.Pin = ARD_D3_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(ARD_D3_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : ARD_D6_Pin */
  GPIO_InitStruct.Pin = ARD_D6_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_ANALOG_ADC_CONTROL;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(ARD_D6_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : ARD_D8_Pin ISM43362_BOOT0_Pin ISM43362_WAKEUP_Pin SPSGRF_915_SDN_Pin
                           ARD_D5_Pin SPSGRF_915_SPI3_CSN_Pin */
  GPIO_InitStruct.Pin = ARD_D8_Pin|ISM43362_BOOT0_Pin|ISM43362_WAKEUP_Pin|SPSGRF_915_SDN_Pin
                          |ARD_D5_Pin|SPSGRF_915_SPI3_CSN_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pins : INTERNAL_UART3_TX_Pin INTERNAL_UART3_RX_Pin */
  GPIO_InitStruct.Pin = INTERNAL_UART3_TX_Pin|INTERNAL_UART3_RX_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF7_USART3;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  /*Configure GPIO pins : LPS22HB_INT_DRDY_EXTI0_Pin LSM6DSL_INT1_EXTI11_Pin ARD_D2_Pin HTS221_DRDY_EXTI15_Pin
                           PMOD_IRQ_EXTI12_Pin */
  GPIO_InitStruct.Pin = LPS22HB_INT_DRDY_EXTI0_Pin|LSM6DSL_INT1_EXTI11_Pin|ARD_D2_Pin|HTS221_DRDY_EXTI15_Pin
                          |PMOD_IRQ_EXTI12_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  /*Configure GPIO pins : USB_OTG_FS_PWR_EN_Pin SPBTLE_RF_SPI3_CSN_Pin PMOD_RESET_Pin STSAFE_A100_RESET_Pin */
  GPIO_InitStruct.Pin = USB_OTG_FS_PWR_EN_Pin|SPBTLE_RF_SPI3_CSN_Pin|PMOD_RESET_Pin|STSAFE_A100_RESET_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  /*Configure GPIO pins : VL53L0X_XSHUT_Pin LED3_WIFI__LED4_BLE_Pin */
  GPIO_InitStruct.Pin = VL53L0X_XSHUT_Pin|LED3_WIFI__LED4_BLE_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : VL53L0X_GPIO1_EXTI7_Pin LSM3MDL_DRDY_EXTI8_Pin */
  GPIO_InitStruct.Pin = VL53L0X_GPIO1_EXTI7_Pin|LSM3MDL_DRDY_EXTI8_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pin : PMOD_SPI2_SCK_Pin */
  GPIO_InitStruct.Pin = PMOD_SPI2_SCK_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF5_SPI2;
  HAL_GPIO_Init(PMOD_SPI2_SCK_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : PMOD_UART2_CTS_Pin PMOD_UART2_RTS_Pin PMOD_UART2_TX_Pin PMOD_UART2_RX_Pin */
  GPIO_InitStruct.Pin = PMOD_UART2_CTS_Pin|PMOD_UART2_RTS_Pin|PMOD_UART2_TX_Pin|PMOD_UART2_RX_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF7_USART2;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  /*Configure GPIO pins : ARD_D15_Pin ARD_D14_Pin */
  GPIO_InitStruct.Pin = ARD_D15_Pin|ARD_D14_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_OD;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF4_I2C1;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : PE0 */
  GPIO_InitStruct.Pin = GPIO_PIN_0;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF14_TIM16;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI9_5_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(EXTI9_5_IRQn);

  HAL_NVIC_SetPriority(EXTI15_10_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
const char *StateName(StateMachineState s)//leaadd
{
    switch (s) {
        case IDLE:           return "IDLE";
        case STUDYING:       return "STUDYING";
        case PAUSE:          return "PAUSE";
        case BREAK:          return "BREAK";
        case FOCUS_REMINDER: return "FOCUS REMINDER";
        default:             return "UNKNOWN";
    }
}


void PrintMemoryUsage(void)
{
    //printf("--- Memory usage (stack free = words) ---\r\n");
   // printf("ButtonTask  free: %u / 256\r\n", (unsigned)uxTaskGetStackHighWaterMark(xButtonTaskHandle));
   // printf("StateTask   free: %u / 256\r\n", (unsigned)uxTaskGetStackHighWaterMark(xStateTaskHandle));
   // printf("WiFiTask    free: %u / 512\r\n", (unsigned)uxTaskGetStackHighWaterMark(xWiFiTaskHandle));
  //  printf("SensorTask  free: %u / 256\r\n", (unsigned)uxTaskGetStackHighWaterMark(xSensorTaskHandle));
  //  printf("Heap free now: %u B, min ever: %u B (of 20480)\r\n",
   //        (unsigned)xPortGetFreeHeapSize(), (unsigned)xPortGetMinimumEverFreeHeapSize());
}

void HandlePhoneCommand(char *cmd, char *reply, size_t replyLen)//leaadd
{
    int study, brk;

    /* 1. Check the format: "SET <study> <break>" */
    if (sscanf(cmd, "SET %d %d", &study, &brk) != 2) {
        snprintf(reply, replyLen, "ERROR: please send SET <study> <break>\r\n");
        return;
    }

    /* 2. Check the range */
    if (study < 1 || study > 60 || brk < 1 || brk > 30) {
        snprintf(reply, replyLen, "ERROR: study 1-60 min, break 1-30 min\r\n");
        return;
    }

    /* 3. Only allowed in IDLE (read shared state with the mutex) */
    StateMachineState state;
    xSemaphoreTake(xStatusMutex, portMAX_DELAY);
    state = currentState;
    xSemaphoreGive(xStatusMutex);
    if (state != IDLE) {
        snprintf(reply, replyLen, "ERROR: please set time in IDLE\r\n");
        return;
    }

    /* 4. Send SET_TIME event to the state machine */
    Event evt = { .type = EVT_CMD_SET_TIME, .value1 = study, .value2 = brk };
    if (xQueueSend(xEventQueue, &evt, 0) == pdTRUE) {
        snprintf(reply, replyLen, "OK: study %d min, break %d min\r\n", study, brk);
    } else {
        snprintf(reply, replyLen, "ERROR: busy, try again\r\n");
    }
}
void WiFiTask(void *pvParameters)//leaadd
{
    printf("WiFi task started\r\n");

    /* 1. Init Wi-Fi module */
    if (WIFI_Init() != WIFI_STATUS_OK) {
        printf("Wi-Fi init FAILED\r\n");
        vTaskDelete(NULL);   // stop this task, other tasks keep running
    }

    /* 2. Connect to phone hotspot (retry up to 5 times) */
    int tries = 0;
    while (WIFI_Connect(WIFI_SSID, WIFI_PASSWORD, WIFI_ECN_WPA2_PSK) != WIFI_STATUS_OK) {
        tries++;
        printf("Wi-Fi connect failed, retry %d\r\n", tries);
        if (tries >= 5) {
            printf("Wi-Fi connect FAILED, give up\r\n");
            vTaskDelete(NULL);
        }
        vTaskDelay(pdMS_TO_TICKS(2000));   // wait 2 s, then try again
    }

    uint8_t ip[4];
    WIFI_GetIP_Address(ip, sizeof(ip));
    printf("Wi-Fi connected, IP: %d.%d.%d.%d\r\n", ip[0], ip[1], ip[2], ip[3]);
    /* 3. Connect to the TCP server on the phone (retry) */
    printf("Connecting to %d.%d.%d.%d:%d ...\r\n",
           RemoteIP[0], RemoteIP[1], RemoteIP[2], RemoteIP[3], REMOTE_PORT);
    tries = 0;
    while (WIFI_OpenClientConnection(0, WIFI_TCP_PROTOCOL, "TCP_CLIENT",
                                     RemoteIP, REMOTE_PORT, 0) != WIFI_STATUS_OK) {
        tries++;
        printf("TCP connect failed, retry %d\r\n", tries);
        if (tries >= 10) {
            printf("TCP connect FAILED, give up\r\n");
            vTaskDelete(NULL);
        }
        WIFI_CloseClientConnection(0);
        vTaskDelay(pdMS_TO_TICKS(2000));
    }
    wifiSocket = 0;
    printf("TCP connected\r\n");

    /* 4. Say hello to the phone */
    char hello[] = "Pomodoro timer connected!\r\n";
    uint16_t sentLen;
   // WIFI_SendData(wifiSocket, (uint8_t *)hello, strlen(hello), &sentLen, WIFI_WRITE_TIMEOUT);
    if (WIFI_SendData(wifiSocket, (uint8_t *)hello, strlen(hello), &sentLen, WIFI_WRITE_TIMEOUT) == WIFI_STATUS_OK) {
        printf("Sent to phone: %s", hello);
    } else {
        printf("Send to phone FAILED\r\n");
    }
    printf("WiFi task free stack: %u words\r\n", (unsigned)uxTaskGetStackHighWaterMark(NULL));
    /* 5. Main loop: receive commands from the phone */
    static uint8_t rxData[128];
    uint16_t rxLen;
    char reply[80];
    StateMachineState lastState = IDLE;   // the state we sent last time
    for (;;) {

        static int memCount = 0; // formemory
        if (++memCount >= 100) {   // about every 10 s
            memCount = 0;
            PrintMemoryUsage();
        }


        if (WIFI_ReceiveData(wifiSocket, rxData, sizeof(rxData) - 1, &rxLen, WIFI_READ_TIMEOUT) == WIFI_STATUS_OK
            && rxLen > 0) {
            rxData[rxLen] = 0;                      // end the string
            printf("Received: %s\r\n", rxData);
            HandlePhoneCommand((char *)rxData, reply, sizeof(reply));
            WIFI_SendData(wifiSocket, (uint8_t *)reply, strlen(reply), &sentLen, WIFI_WRITE_TIMEOUT);
            printf("Sent: %s", reply);
        }

        /* 6. Send state changes to the phone */
        StateMachineState nowState;
        xSemaphoreTake(xStatusMutex, portMAX_DELAY);
        nowState = currentState;
        xSemaphoreGive(xStatusMutex);

        if (nowState != lastState) {
            char msg[48];
            snprintf(msg, sizeof(msg), "STATE: %s\r\n", StateName(nowState));
            WIFI_SendData(wifiSocket, (uint8_t *)msg, strlen(msg), &sentLen, WIFI_WRITE_TIMEOUT);
            printf("Sent: %s", msg);
            lastState = nowState;
        }

        vTaskDelay(pdMS_TO_TICKS(100));             // let other tasks run
    }
}
void UpdateLED(StateMachineState state){
    static uint32_t ledBrightness = 0;
    static int32_t breathingBrightness = 0;
    static int8_t breathingDirection = 1;
    static uint32_t blinkCounter = 0;

    if (state == IDLE)ledBrightness = 0;
    else if (state == STUDYING) ledBrightness = PWM_MAX_DUTY;
    else if (state == PAUSE) ledBrightness = 0;
    else if (state == BREAK){
    	breathingBrightness += breathingDirection * 500;

    	    if (breathingBrightness >= PWM_MAX_DUTY){
    	        breathingBrightness = PWM_MAX_DUTY;
    	        breathingDirection = -1;
    	    }
    	    else if (breathingBrightness <= 0){
    	        breathingBrightness = 0;
    	        breathingDirection = 1;
    	    }

    	    // Apply breathing brightness
    	    ledBrightness = breathingBrightness;
    }
    else if (state == FOCUS_REMINDER){
        blinkCounter++;
        // Toggle LED once the configured blink interval is reached
        if ((blinkCounter * PWM_UPDATE_MS) >= BLINK_INTERVAL_MS){
            blinkCounter = 0;
            ledBrightness = (ledBrightness == 0) ? PWM_MAX_DUTY : 0;
        }
    }
    else{
        ledBrightness = 0;
    }
    g_led = ledBrightness;//for testing
    __HAL_TIM_SET_COMPARE(&htim15, TIM_CHANNEL_1, ledBrightness);
}

uint32_t EventToFlag(Event *evt)//leaadd
{
    switch (evt->type){
   //     case EVT_CMD_START:
   //     case EVT_CMD_PAUSE:
    //    case EVT_CMD_RESUME:     return SHORT_PRESS_FLAG;   // same as short press
    //    case EVT_CMD_RESET:      return LONG_PRESS_FLAG;    // same as long press
        case EVT_PHONE_PLACED:   return PHONE_PLACED_FLAG;
        case EVT_PHONE_REMOVED:  return PHONE_REMOVED_FLAG;
        case EVT_CHEAT_DETECTED: return CHEAT_FLAG;
        default:                 return 0;
    }
}
void HandleSetTime(Event *evt)//leaadd
{
    if (xSemaphoreTake(xStatusMutex, portMAX_DELAY) == pdTRUE){
        if (currentState == IDLE){
            studyTimeMs = evt->value1 * 60UL * 1000UL;   // minutes -> ms
            breakTimeMs = evt->value2 * 60UL * 1000UL;   // minutes -> ms
            printf("SET_TIME: study %d min, break %d min\r\n", evt->value1, evt->value2);
        } else {
            printf("SET_TIME ignored: only allowed in IDLE\r\n");
        }
        xSemaphoreGive(xStatusMutex);
    }
}

void StateMachineTask(void *pvParameters)
{
    uint32_t event;
    printf("SM task started\r\n");    //
    for (;;){
    	//if (xTaskNotifyWait(0, UINT32_MAX, &event, 0) == pdTRUE){
    	Event evt;
    	BaseType_t gotEvent = xTaskNotifyWait(0, UINT32_MAX, &event, 0);
    	// If there is no notification, check the queue
    	/*
    	if (gotEvent != pdTRUE && xQueueReceive(xEventQueue, &evt, 0) == pdTRUE){
    	    event = EventToFlag(&evt);
    	    gotEvent = pdTRUE;
    	}*/
    	if (gotEvent != pdTRUE && xQueueReceive(xEventQueue, &evt, 0) == pdTRUE){ //leaadd
    	    if (evt.type == EVT_CMD_SET_TIME){
    	        HandleSetTime(&evt);          // SET_TIME: change durations
    	    } else {
    	        event = EventToFlag(&evt);    // other events: turn into a flag
    	        gotEvent = pdTRUE;
    	    }
    	}

    	if (gotEvent == pdTRUE){
        	if (xSemaphoreTake(xStatusMutex, portMAX_DELAY) == pdTRUE){
        		if (currentState == IDLE){
        		    if (event & PHONE_PLACED_FLAG){
        		        coverState = BOARD_COVERED;
        		        printf("Phone detected on board\r\n");
        		    }
        		    if (event & PHONE_REMOVED_FLAG){
        		        coverState = BOARD_NOT_COVERED;
        		        printf("Phone removed from board\r\n");
        		    }
        		    if (event & SHORT_PRESS_FLAG){
        		        if (coverState == BOARD_COVERED){
        		            currentState = STUDYING;
        		            remainingStudyTime = pdMS_TO_TICKS(studyTimeMs);

        		            xTimerChangePeriod(xStudyTimer, remainingStudyTime, 0);
        		        }
        		        else{
        		            printf("Place phone before starting\r\n");
        		        }
        		    }
        		}
				else if (currentState == STUDYING){
					if (event & SHORT_PRESS_FLAG){
						remainingStudyTime = xTimerGetExpiryTime(xStudyTimer) - xTaskGetTickCount();
						xTimerStop(xStudyTimer, 0);
						currentState = PAUSE;
					}
					else if (event & LONG_PRESS_FLAG){
						xTimerStop(xStudyTimer, 0);
						currentState = IDLE;
					}
					else if (event & STUDY_TIMER_FLAG){
						xTimerChangePeriod(xBreakTimer, pdMS_TO_TICKS(breakTimeMs), 0);
						currentState = BREAK;
					}
					else if (event & PHONE_REMOVED_FLAG){
					    printf("Phone removed - starting grace period\r\n");
					    xTimerStop(xGraceTimer, 0);
					    xTimerStart(xGraceTimer, 0);
					}
					else if (event & PHONE_PLACED_FLAG){
					    printf("Phone returned - stopping grace period\r\n");
					    xTimerStop(xGraceTimer, 0);
					}
					else if (event & GRACE_TIMER_FLAG){
					    printf("GRACE TIMER EXPIRED\n");
					    remainingStudyTime = xTimerGetExpiryTime(xStudyTimer) - xTaskGetTickCount();
					    xTimerStop(xStudyTimer, 0);
					    currentState = FOCUS_REMINDER;
					}
					else if (event & CHEAT_FLAG){
					    printf("Cheat detected: non-phone object\r\n");                              // 新加：测试证据
					    remainingStudyTime = xTimerGetExpiryTime(xStudyTimer) - xTaskGetTickCount(); // 新加：修 bug
					    xTimerStop(xStudyTimer, 0);
					    xTimerStop(xGraceTimer, 0);
					    currentState = FOCUS_REMINDER;
					}
				}
				else if (currentState == PAUSE){
					if (event & SHORT_PRESS_FLAG){
						xTimerChangePeriod(xStudyTimer, remainingStudyTime, 0);
						currentState = STUDYING;
					}
					else if (event & LONG_PRESS_FLAG){
						xTimerStop(xStudyTimer, 0);
						currentState = IDLE;
					}
				}
				else if (currentState == BREAK){
					if (event & LONG_PRESS_FLAG){
						xTimerStop(xBreakTimer, 0);
						currentState = IDLE;
					}
					else if (event & BREAK_TIMER_FLAG){
						currentState = IDLE;
					}
				}
				else if (currentState == FOCUS_REMINDER){
					if (event & PHONE_PLACED_FLAG){
					        printf("Phone returned\n");
					        xTimerChangePeriod(xStudyTimer, remainingStudyTime, 0);
					        currentState = STUDYING;
					    }
					    else if (event & LONG_PRESS_FLAG){
					        currentState = IDLE;
					    }
				}
				// Print the NEW state
				if (currentState == IDLE) printf("STATE: IDLE\r\n");
				else if (currentState == STUDYING) printf("STATE: STUDYING\r\n");
				else if (currentState == PAUSE) printf("STATE: PAUSE\r\n");
				else if (currentState == BREAK) printf("STATE: BREAK\r\n");
				else if (currentState == FOCUS_REMINDER) printf("STATE: FOCUS REMINDER\r\n");
				xSemaphoreGive(xStatusMutex);
			}
    	}
    	UpdateLED(currentState);
    	vTaskDelay(pdMS_TO_TICKS(PWM_UPDATE_MS));
    }
}

void ButtonTask(void *pvParameters)
{
    uint32_t notification;
    TickType_t startTime;

    for (;;){
        // Wait for button press notification
        if (xTaskNotifyWait(0, UINT32_MAX, &notification, portMAX_DELAY) == pdTRUE){
            // Record press start time
            startTime = xTaskGetTickCount();

            // Wait until button is released
            while (HAL_GPIO_ReadPin(BUTTON_EXTI13_GPIO_Port, BUTTON_EXTI13_Pin) == GPIO_PIN_RESET){
                vTaskDelay(pdMS_TO_TICKS(1));
            }

            // Determine press type
            notification = ((xTaskGetTickCount() - startTime) >= pdMS_TO_TICKS(LONG_PRESS_MS))
            ? LONG_PRESS_FLAG : SHORT_PRESS_FLAG;

            // TEST ONLY: long press sends a fake SET_TIME (1 min study, 1 min break)
         //   if (notification == LONG_PRESS_FLAG){//leaadd
         //       Event evt = { .type = EVT_CMD_SET_TIME, .value1 = 1, .value2 = 1 };
         //       xQueueSend(xEventQueue, &evt, 0);
        //    }


            // Notify state machine
            xTaskNotify(xStateTaskHandle, notification, eSetBits);


             // tested queue could work
           // Event evt = { .type = (notification == SHORT_PRESS_FLAG) ? EVT_CMD_START : EVT_CMD_RESET };
           // xQueueSend(xEventQueue, &evt, 0);//testleaadd
        }
    }
}


void SensorTask(void *pvParameters)
{
    uint8_t val;
    uint8_t cnt;
    uint8_t buff[2];

    uint16_t range_mm;
    int16_t magnetometerData[3];

    for (;;)
    {
        /* Read magnetometer */

    	BSP_MAGNETO_GetXYZ(magnetometerData);

    	float magnitude = sqrtf(
    	    (float)magnetometerData[0] * magnetometerData[0] +
    	    (float)magnetometerData[1] * magnetometerData[1] +
    	    (float)magnetometerData[2] * magnetometerData[2]
    	);

    	float difference = fabsf(magnitude - magneticBaseline);
    	g_magDiff = (uint32_t)difference;//for testing
    	uint8_t magneticChanged = 0;
    	uint8_t magnetTooStrong = 0;

    	if (difference >= PHONE_MAG_MIN &&
    	    difference <= PHONE_MAG_MAX)
    	{
    	    magneticChanged = 1;
    	}
    	else if (difference > MAGNET_CHEAT_LIMIT &&
    	         difference < PHONE_MAG_MIN)
    	{
    	    magnetTooStrong = 1;
    	}


//        printf("MAG X: %d | Y: %d | Z: %d | Magnitude: %.2f | Changed: %d\r\n",
//               magnetometerData[0],
//               magnetometerData[1],
//               magnetometerData[2],
//               magnitude,
//               magneticChanged);

        /* Read ToF sensor */
        val = 0;
        cnt = 0;

        VL53L0X_WrByte(&vl53_dev, 0x00, 0x01);

        while (cnt < 100) {
            VL53L0X_RdByte(&vl53_dev, 0x13, &val);
            cnt++;
            if ((val & 0x07) != 0) {
                break;
            }
        }

        if (cnt >= 100){
            vTaskDelay(pdMS_TO_TICKS(500));
            continue;
        }

        VL53L0X_ReadMulti(&vl53_dev, 0x1E, buff, 2);

        range_mm = ((uint16_t)buff[0] << 8) | buff[1];
        g_tofMm = range_mm;//for testing
        VL53L0X_WrByte(&vl53_dev, 0x0B, 0x01);

//        printf("ToF Distance: %u mm\r\n", range_mm);

        /* SENSOR FUSION */

        Event evt;
        uint8_t newStatus = 0;

        if (magnetTooStrong == 1 && range_mm < TOF_PHONE_PRESENT_MM){
            newStatus = EVT_CHEAT_DETECTED;
        }
        else if (magneticChanged == 1 && range_mm < TOF_PHONE_PRESENT_MM){
            newStatus = EVT_PHONE_PLACED;
        }
        else if (magneticChanged == 0 && range_mm < TOF_PHONE_PRESENT_MM){
            newStatus = EVT_CHEAT_DETECTED;
        }
        else if (range_mm > (TOF_PHONE_PRESENT_MM + TOF_HYSTERESIS_MM)){
            newStatus = EVT_PHONE_REMOVED;
        }
        else{
            newStatus = 255;
        }

        if (newStatus != 255 && newStatus != previousSensorStatus){
            evt.type = newStatus;
            evt.value1 = 0;
            evt.value2 = 0;

            if (xQueueSend(xEventQueue, &evt, 0) == pdTRUE){
                previousSensorStatus = newStatus;
            }
        }

// anti-shake
        /* Debounce: send an event only after 2 same readings in a row (about 1 s) */
        /*
        static uint8_t candidate = 255;
        static uint8_t sameCount = 0;

        if (newStatus != 255 && newStatus != previousSensorStatus){
            if (newStatus == candidate){
                sameCount++;
            } else {
                candidate = newStatus;
                sameCount = 1;
            }

            if (sameCount >= ((newStatus == EVT_CHEAT_DETECTED) ? 4 : 2)){
                evt.type = newStatus;
                evt.value1 = 0;
                evt.value2 = 0;
                if (xQueueSend(xEventQueue, &evt, 0) == pdTRUE){
                    previousSensorStatus = newStatus;
                    printf("Sensor event %d (ToF %u mm, mag diff %d)\r\n",
                           newStatus, range_mm, (int)difference);
                }
                sameCount = 0;
            }
        } else {
            candidate = 255;
            sameCount = 0;
        }
*/
//        printf("Magnitude: %.2f | Difference: %.2f\r\n",
//               magnitude, difference);
        vTaskDelay(pdMS_TO_TICKS(500));
    }
}


void StudyTimerCallback(TimerHandle_t xTimer){
    xTaskNotify(xStateTaskHandle, STUDY_TIMER_FLAG, eSetBits);
}

void BreakTimerCallback(TimerHandle_t xTimer){
    xTaskNotify(xStateTaskHandle, BREAK_TIMER_FLAG, eSetBits);
}

void GraceTimerCallback(TimerHandle_t xTimer){
    xTaskNotify(xStateTaskHandle, GRACE_TIMER_FLAG, eSetBits);
}
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin) {
	BaseType_t xHigherPriorityTaskWoken = pdFALSE;
	if (GPIO_Pin == GPIO_PIN_13) {
		xTaskNotifyFromISR(xButtonTaskHandle, 1, eSetBits, &xHigherPriorityTaskWoken);
		// if a higher priority task is waiting, context switch to it
		portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
	}
	else if (GPIO_Pin == GPIO_PIN_1) {   // leaadd: Wi-Fi module DRDY pin (PE1)
			SPI_WIFI_ISR();
		}

}
/* USER CODE END 4 */

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
//void StartDefaultTask(void *argument)
//{
//  /* USER CODE BEGIN 5 */
////////  /* Infinite loop */
////////  for(;;)
////////  {
////////    osDelay(1);
////////  }
//  /* USER CODE END 5 */
//}

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM6 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM6)
  {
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
#ifdef USE_FULL_ASSERT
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
