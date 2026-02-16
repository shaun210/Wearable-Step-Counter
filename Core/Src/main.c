/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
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
#include "main.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include "string.h"
#include "stm32l475e_iot01.h"
#include "stm32l475e_iot01_gyro.h"
#include "stm32l475e_iot01_accelero.h"
#include <stdio.h>
#include "stm32l4xx_hal.h"
#include <float.h>
#include <math.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */


// SMA filter
#define SMA_WINDOW_SIZE 8

// Dynamic threshold
#define DYNAMIC_T_BUFFER_WINDOW 20
static float dynamic_t_buffer[DYNAMIC_T_BUFFER_WINDOW] = {0};
static uint8_t t_index = 0;
static uint8_t t_count = 0; // number of valid entries
static float current_threshold = 0.0f;
static float current_amplitude = 0;


// counter
#define STEP_MIN_INTERVAL_MS 250
static uint32_t last_step_time = 0;
static uint32_t step_count = 0;
static float min =0;
static float max = 0;

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c2;

TIM_HandleTypeDef htim2;

UART_HandleTypeDef huart1;

/* Definitions for defaultTask */

/* USER CODE BEGIN PV */


QueueHandle_t my_queue_handle;
QueueHandle_t uart_queue_handle;

static float sma_array[SMA_WINDOW_SIZE];
static int16_t sma_array_index = 0;
static float sum_sma_array = 0;

typedef struct {
    int16_t x; // 2 bytes
    int16_t y; // 2 bytes
    int16_t z; // 2 bytes
} AccelData;

typedef struct {
    char buffer[64]; // Holds the actual text string
} UartData;



/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_TIM2_Init(void);
static void MX_I2C2_Init(void);
void StartDefaultTask(void *argument);

/* USER CODE BEGIN PFP */



/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

static float sma_filter_add(float new_value) {

	sum_sma_array -= sma_array[sma_array_index];
	sma_array[sma_array_index] = new_value;


	sum_sma_array += new_value;
	sma_array_index= (sma_array_index + 1) % SMA_WINDOW_SIZE;

	return sum_sma_array/SMA_WINDOW_SIZE;
}


static void dynamic_threshold_update(float filter_magnitude)
{
    // 1. Insert new value into circular buffer
    dynamic_t_buffer[t_index] = filter_magnitude;
    t_index = (t_index + 1) % DYNAMIC_T_BUFFER_WINDOW;


    // 3. Find min and max in the buffer
    float min_val = dynamic_t_buffer[0];
    float max_val = dynamic_t_buffer[0];
    for (uint8_t i = 1; i < DYNAMIC_T_BUFFER_WINDOW; i++) {
        if (dynamic_t_buffer[i] < min_val)
            min_val = dynamic_t_buffer[i];
        if (dynamic_t_buffer[i] > max_val)
            max_val = dynamic_t_buffer[i];
    }

    // 4. Set current threshold as midpoint between min and max
    current_threshold = (min_val + max_val) / 2.0f;

    current_amplitude = max_val - min_val;
    min = min_val;
    max = max_val;

}


uint32_t get_steps() {
	return step_count;
}



void SensorTask(void *pvParameters) {

    AccelData sent_data;
    TickType_t xLastWakeTime = xTaskGetTickCount();
    int16_t accel_xyz[3] = {0, 0, 0};

    // Counter to throttle prints (initializes to 0 once)
    static int sensor_debug_count = 0;

    printf("DEBUG: Sensor Task Started\r\n");

    while (1) {
        BSP_ACCELERO_AccGetXYZ(accel_xyz);
        sent_data.x = accel_xyz[0];
        sent_data.y = accel_xyz[1];
        sent_data.z = accel_xyz[2];

        // --- DEBUG PRINT (Every 20 loops / ~400ms) ---
        if (sensor_debug_count++ % 20 == 0) {
             printf("Sensor Sent -> X:%d | Y:%d | Z:%d\r\n",
                    sent_data.x, sent_data.y, sent_data.z);
        }

        xQueueSend(my_queue_handle, &sent_data, 0);
        vTaskDelayUntil( &xLastWakeTime, pdMS_TO_TICKS(10) ); // 100Hz loop
    }
}

/* 2. Step Counter Task with Throttled Debugging */
void StepCounterTask(void *pvParameters)
{
    float prev_magnitude = 0.0f;
    AccelData received_data;
    UartData msg_to_send;

    static int algo_debug_count = 0;

    printf("DEBUG: Algo Task Started\r\n");

    while (1)
    {
        // 1. Wait for Data
        xQueueReceive(my_queue_handle, &received_data, portMAX_DELAY);

        // 2. Prepare Data
        float x = (float)received_data.x;
        float y = (float)received_data.y;
        float z = (float)received_data.z;
        float raw_mag = sqrtf(x*x + y*y + z*z) / 1000.0f;

        // --- DEBUG PRINT (Every 20 loops) ---
//        if (algo_debug_count++ % 20 == 0) {
//            printf("Algo Rx -> Mag: %.2f | Steps: %lu\r\n", raw_mag, step_count);
//        }

        // 3. Step Counting Logic
        float filtered_mag = sma_filter_add(raw_mag);
        float step_algo_mag = fabsf(filtered_mag - 1.0f);

        dynamic_threshold_update(step_algo_mag);

        if ((prev_magnitude < current_threshold) && (step_algo_mag > current_threshold)) {
            if (current_amplitude > 0.030f) {
                uint32_t now = HAL_GetTick();
                if (now - last_step_time > STEP_MIN_INTERVAL_MS) {
                    step_count++;
                    last_step_time = now;
                    // Print IMMEDIATELY when a step is found (don't throttle this!)
                    printf(">>> STEP DETECTED! Total: %lu <<<\r\n", step_count);
                }
            }
        }
        prev_magnitude = step_algo_mag;

        // 4. Send Packet to UART (Formatted for Python)
        snprintf(msg_to_send.buffer, sizeof(msg_to_send.buffer),
                 "%.3f,%.3f,%.3f,%.3f\r\n",
                 raw_mag, x, y, z);

        xQueueSend(uart_queue_handle, &msg_to_send, 0);
    }
}

/* 3. UART Task (No changes needed, but added startup print) */
void UartTask(void *pvParameters) {

    UartData received_msg;
    printf("DEBUG: UART Task Started\r\n");

    while (1) {
        xQueueReceive(uart_queue_handle, &received_msg, portMAX_DELAY);
        HAL_UART_Transmit(&huart1, (uint8_t*)received_msg.buffer, strlen(received_msg.buffer), HAL_MAX_DELAY);
    }
}


void send_uart_message(const char *msg)
{
    HAL_UART_Transmit(&huart1, (uint8_t *)msg, strlen(msg), HAL_MAX_DELAY);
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
  MX_USART1_UART_Init();
  MX_TIM2_Init();
  MX_I2C2_Init();
  /* USER CODE BEGIN 2 */
  BSP_GYRO_Init();
  BSP_ACCELERO_Init();


//  HAL_TIM_Base_Start_IT(&htim2);

//  send_uart_message("UART test started\r\n");

  my_queue_handle = xQueueCreate(10, sizeof(AccelData));
  uart_queue_handle = xQueueCreate(5, sizeof(UartData));

  // Sensor Task (You need to write this one's wrapper too!)
  xTaskCreate(SensorTask, "Sensor", 256, NULL, 3, NULL);

  // Algorithm Task (The one we just wrote)
  xTaskCreate(StepCounterTask, "StepAlgo", 256, NULL, 2, NULL);

  // UART Task
  if (xTaskCreate(UartTask, "UART", 256, NULL, 1, NULL) != pdPASS) {
      printf("ERROR: UART Task Creation Failed!\r\n"); // <--- Do you see this?
  }

  printf("Starting Scheduler...\r\n");

  // 4. Start the RTOS!
  vTaskStartScheduler();

  /* USER CODE END 2 */

  /* Init scheduler */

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

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_MSI;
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
  hi2c2.Init.Timing = 0x10D19CE4;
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

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 7999;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 9999;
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
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */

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
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_RESET);

  /*Configure GPIO pin : PC13 */
  GPIO_InitStruct.Pin = GPIO_PIN_13;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pin : PA5 */
  GPIO_InitStruct.Pin = GPIO_PIN_5;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI15_10_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

int _write(int file, char *ptr, int len)
{
  (void)file;
  int DataIdx;

  for (DataIdx = 0; DataIdx < len; DataIdx++)
  {
    ITM_SendChar(*ptr++);
  }
  return len;
}








void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  if (GPIO_Pin == GPIO_PIN_13) // Change this pin to your button’s pin
  {
    printf("Button pressed!\r\n");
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
//  /* Infinite loop */
//  for(;;)
//  {
//    osDelay(1);
//  }
//  /* USER CODE END 5 */
//}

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
