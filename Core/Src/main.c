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

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <string.h>
#include <math.h>
#include "bmi160.h"
#include "bmi160_interface.h" // Provides the SPI functions for BMI160
#include "bmp3.h"
#include "bmp3_interface.h"   // Provides the SPI functions for BMP388
#include "MahonyAHRS.h"
#include <ibus.h>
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

SPI_HandleTypeDef hspi1;
SPI_HandleTypeDef hspi2;
DMA_HandleTypeDef hdma_spi1_tx;
DMA_HandleTypeDef hdma_spi1_rx;

UART_HandleTypeDef huart2;
DMA_HandleTypeDef hdma_usart2_rx;

/* USER CODE BEGIN PV */



// --- A flag to know when to print ---

volatile uint32_t uart_hardware_status;

volatile uint8_t while_loop_counter = 0;
volatile uint8_t bmi160_dma_counter = 0;
static struct bmi160_dev bmi160_sensor;
static struct bmp3_dev bmp3_sensor;
volatile uint8_t bmi160_new_data_flag = 0;
volatile uint8_t bmp3_new_data_flag = 0;
static struct bmi160_sensor_data imu_accel_data;
static struct bmi160_sensor_data imu_gyro_data;
static struct bmp3_data baro_data;
static float fused_altitude_m = 0.0f;
static float vertical_velocity_m_s = 0.0f;
static float baro_altitude_m = 0.0f;


// --- DMA Buffers ---
ALIGN_32BYTES (static uint8_t imu_dma_rx_buffer[12]);




/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_SPI1_Init(void);
static void MX_SPI2_Init(void);
static void MX_USART2_UART_Init(void);
/* USER CODE BEGIN PFP */
static int8_t Application_Init(void);
static void IMU_Process(void);
static void Barometer_Process(void);
static void Altitude_Fusion_Update(float vertical_accel_g, float dt);


/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
int _write(int file, char *ptr, int len)
{
  (void)file; // Unused parameter
  int DataIdx;

  for (DataIdx = 0; DataIdx < len; DataIdx++)
  {
    // The core of the function, sends a single character to the ITM
    ITM_SendChar(*ptr++);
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

  /* Enable the CPU Cache */

  /* Enable I-Cache---------------------------------------------------------*/
  SCB_EnableICache();

  /* Enable D-Cache---------------------------------------------------------*/
  SCB_EnableDCache();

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
  MX_SPI1_Init();
  MX_SPI2_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */
  if (Application_Init() != 0) {
        // If initialization fails, hang here.
        Error_Handler();
    }


  ibus_init(&huart2);

    // Start listening for a fixed 32-byte packet.
    // We use the standard HAL_UART_Receive_DMA for this test.

/*
  volatile uint32_t *DEMCR = (uint32_t *)0xE000EDFC;
  volatile uint32_t *LAR = (uint32_t *)0xE0000FB0;
  volatile uint32_t *TCR = (uint32_t *)0xE0000E80;
  volatile uint32_t *TER = (uint32_t *)0xE0000E00;

  *DEMCR = *DEMCR | 0x01000000; // Enable TRCENA
  *LAR = 0xC5ACCE55;            // Unlock ITM access
  *TCR = *TCR | 0x00000001;     // Enable ITM
  *TER = *TER | 0x00000001;     // Enable stimulus port 0
*/

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */

  while (1)
  {

	  ibus_process();

	  if (bmi160_new_data_flag) {  IMU_Process();         }

	  if (bmp3_new_data_flag)   {  Barometer_Process();   }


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

  /** Supply configuration update enable
  */
  HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);

  /** Configure the main internal regulator output voltage
  */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE0);

  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 2;
  RCC_OscInitStruct.PLL.PLLN = 40;
  RCC_OscInitStruct.PLL.PLLP = 1;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  RCC_OscInitStruct.PLL.PLLR = 2;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_3;
  RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;
  RCC_OscInitStruct.PLL.PLLFRACN = 0;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_D3PCLK1|RCC_CLOCKTYPE_D1PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV2;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV2;
  RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief SPI1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI1_Init(void)
{

  /* USER CODE BEGIN SPI1_Init 0 */

  /* USER CODE END SPI1_Init 0 */

  /* USER CODE BEGIN SPI1_Init 1 */

  /* USER CODE END SPI1_Init 1 */
  /* SPI1 parameter configuration*/
  hspi1.Instance = SPI1;
  hspi1.Init.Mode = SPI_MODE_MASTER;
  hspi1.Init.Direction = SPI_DIRECTION_2LINES;
  hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi1.Init.CLKPolarity = SPI_POLARITY_HIGH;
  hspi1.Init.CLKPhase = SPI_PHASE_2EDGE;
  hspi1.Init.NSS = SPI_NSS_SOFT;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_64;
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 0x0;
  hspi1.Init.NSSPMode = SPI_NSS_PULSE_ENABLE;
  hspi1.Init.NSSPolarity = SPI_NSS_POLARITY_LOW;
  hspi1.Init.FifoThreshold = SPI_FIFO_THRESHOLD_01DATA;
  hspi1.Init.TxCRCInitializationPattern = SPI_CRC_INITIALIZATION_ALL_ZERO_PATTERN;
  hspi1.Init.RxCRCInitializationPattern = SPI_CRC_INITIALIZATION_ALL_ZERO_PATTERN;
  hspi1.Init.MasterSSIdleness = SPI_MASTER_SS_IDLENESS_00CYCLE;
  hspi1.Init.MasterInterDataIdleness = SPI_MASTER_INTERDATA_IDLENESS_00CYCLE;
  hspi1.Init.MasterReceiverAutoSusp = SPI_MASTER_RX_AUTOSUSP_DISABLE;
  hspi1.Init.MasterKeepIOState = SPI_MASTER_KEEP_IO_STATE_DISABLE;
  hspi1.Init.IOSwap = SPI_IO_SWAP_DISABLE;
  if (HAL_SPI_Init(&hspi1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI1_Init 2 */

  /* USER CODE END SPI1_Init 2 */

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
  hspi2.Init.CLKPolarity = SPI_POLARITY_HIGH;
  hspi2.Init.CLKPhase = SPI_PHASE_2EDGE;
  hspi2.Init.NSS = SPI_NSS_SOFT;
  hspi2.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_64;
  hspi2.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi2.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi2.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi2.Init.CRCPolynomial = 0x0;
  hspi2.Init.NSSPMode = SPI_NSS_PULSE_ENABLE;
  hspi2.Init.NSSPolarity = SPI_NSS_POLARITY_LOW;
  hspi2.Init.FifoThreshold = SPI_FIFO_THRESHOLD_01DATA;
  hspi2.Init.TxCRCInitializationPattern = SPI_CRC_INITIALIZATION_ALL_ZERO_PATTERN;
  hspi2.Init.RxCRCInitializationPattern = SPI_CRC_INITIALIZATION_ALL_ZERO_PATTERN;
  hspi2.Init.MasterSSIdleness = SPI_MASTER_SS_IDLENESS_00CYCLE;
  hspi2.Init.MasterInterDataIdleness = SPI_MASTER_INTERDATA_IDLENESS_00CYCLE;
  hspi2.Init.MasterReceiverAutoSusp = SPI_MASTER_RX_AUTOSUSP_DISABLE;
  hspi2.Init.MasterKeepIOState = SPI_MASTER_KEEP_IO_STATE_DISABLE;
  hspi2.Init.IOSwap = SPI_IO_SWAP_DISABLE;
  if (HAL_SPI_Init(&hspi2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI2_Init 2 */

  /* USER CODE END SPI2_Init 2 */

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
  huart2.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart2.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart2.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&huart2, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&huart2, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Stream2_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream2_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream2_IRQn);
  /* DMA1_Stream3_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream3_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream3_IRQn);
  /* DMA1_Stream4_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream4_IRQn, 7, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream4_IRQn);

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
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOG_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, BMP3_CS_PORT_Pin|BMI160_CS_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(LED_DEBUG_GPIO_Port, LED_DEBUG_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin : BMP3_CS_PORT_Pin */
  GPIO_InitStruct.Pin = BMP3_CS_PORT_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(BMP3_CS_PORT_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : BMI160_INT1_Pin */
  GPIO_InitStruct.Pin = BMI160_INT1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(BMI160_INT1_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : BMI160_CS_Pin */
  GPIO_InitStruct.Pin = BMI160_CS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(BMI160_CS_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : LED_DEBUG_Pin */
  GPIO_InitStruct.Pin = LED_DEBUG_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LED_DEBUG_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : BMP3_INT1_Pin */
  GPIO_InitStruct.Pin = BMP3_INT1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(BMP3_INT1_GPIO_Port, &GPIO_InitStruct);

  /*AnalogSwitch Config */
  HAL_SYSCFG_AnalogSwitchConfig(SYSCFG_SWITCH_PA1, SYSCFG_SWITCH_PA1_CLOSE);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(BMI160_INT1_EXTI_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(BMI160_INT1_EXTI_IRQn);

  HAL_NVIC_SetPriority(BMP3_INT1_EXTI_IRQn, 6, 0);
  HAL_NVIC_EnableIRQ(BMP3_INT1_EXTI_IRQn);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

int8_t Application_Init(void) {
    int8_t rslt;
    // --- Initialize BMP388 First (As it seemed to be the source of the conflict) ---
    bmp3_sensor.intf_ptr = &hspi2;
    bmp3_sensor.intf = BMP3_SPI_INTF;
    bmp3_sensor.read = bmp3_spi_read;
    bmp3_sensor.write = bmp3_spi_write;
    bmp3_sensor.delay_us = bmp3_delay_us;
    rslt = bmp3_init(&bmp3_sensor);
    if (rslt != BMP3_OK) return -2;
    struct bmp3_settings settings_388 = {0};
    uint32_t desired_settings = BMP3_SEL_PRESS_EN | BMP3_SEL_TEMP_EN | BMP3_SEL_PRESS_OS |
                                BMP3_SEL_TEMP_OS | BMP3_SEL_IIR_FILTER | BMP3_SEL_ODR |
                                BMP3_SEL_DRDY_EN | BMP3_SEL_OUTPUT_MODE | BMP3_SEL_LEVEL | BMP3_SEL_LATCH;
    settings_388.press_en = BMP3_ENABLE;
    settings_388.temp_en = BMP3_DISABLE;
    settings_388.odr_filter.press_os = BMP3_OVERSAMPLING_8X;
    settings_388.odr_filter.temp_os = BMP3_NO_OVERSAMPLING;
    settings_388.odr_filter.iir_filter = BMP3_IIR_FILTER_COEFF_1;
    settings_388.odr_filter.odr = BMP3_ODR_50_HZ;
    settings_388.int_settings.drdy_en = BMP3_ENABLE;
    settings_388.int_settings.level = BMP3_INT_PIN_ACTIVE_HIGH;
    settings_388.int_settings.latch = BMP3_INT_PIN_NON_LATCH;
    settings_388.int_settings.output_mode = BMP3_INT_PIN_PUSH_PULL;
    rslt = bmp3_set_sensor_settings(desired_settings, &settings_388, &bmp3_sensor);
    if (rslt != BMP3_OK) return -2;
    settings_388.op_mode = BMP3_MODE_NORMAL;
    rslt = bmp3_set_op_mode(&settings_388, &bmp3_sensor);
    if (rslt != BMP3_OK) return -2;

    // --- Initialize BMI160 Second ---
    bmi160_interface_init();
    bmi160_sensor.id = 0;
    bmi160_sensor.intf = BMI160_SPI_INTF;
    bmi160_sensor.read = bmi160_spi_read;
    bmi160_sensor.write = bmi160_spi_write;
    bmi160_sensor.delay_ms = bmi160_delay_ms;
    rslt = bmi160_init(&bmi160_sensor);
    if (rslt != BMI160_OK) return -1;
    bmi160_sensor.accel_cfg.odr = BMI160_ACCEL_ODR_800HZ;
    bmi160_sensor.accel_cfg.range = BMI160_ACCEL_RANGE_16G;
    bmi160_sensor.accel_cfg.bw = BMI160_ACCEL_BW_NORMAL_AVG4;
    bmi160_sensor.accel_cfg.power = BMI160_ACCEL_NORMAL_MODE;
    bmi160_sensor.gyro_cfg.odr = BMI160_GYRO_ODR_800HZ;
    bmi160_sensor.gyro_cfg.range = BMI160_GYRO_RANGE_2000_DPS;
    bmi160_sensor.gyro_cfg.bw = BMI160_GYRO_BW_NORMAL_MODE;
    bmi160_sensor.gyro_cfg.power = BMI160_GYRO_NORMAL_MODE;
    rslt = bmi160_set_sens_conf(&bmi160_sensor);
    if (rslt != BMI160_OK) return -1;
    struct bmi160_int_settg int_cfg_160;
    memset(&int_cfg_160, 0, sizeof(int_cfg_160));
    int_cfg_160.int_channel = BMI160_INT_CHANNEL_1;
    int_cfg_160.int_type = BMI160_ACC_GYRO_DATA_RDY_INT;
    int_cfg_160.int_pin_settg.output_en = BMI160_ENABLE;
    int_cfg_160.int_pin_settg.output_mode = BMI160_DISABLE;
    int_cfg_160.int_pin_settg.output_type = BMI160_DISABLE;
    int_cfg_160.int_pin_settg.edge_ctrl = BMI160_ENABLE;
    int_cfg_160.int_pin_settg.input_en = BMI160_DISABLE;
    rslt = bmi160_set_int_config(&int_cfg_160, &bmi160_sensor);
    if (rslt != BMI160_OK) return -1;

    q0 = 1.0f; q1 = 0.0f; q2 = 0.0f; q3 = 0.0f;
    return 0;
}

void IMU_Process(void) {
    bmi160_new_data_flag = 0;
    float ax = (float)imu_accel_data.x / 2048.0f;
    float ay = (float)imu_accel_data.y / 2048.0f;
    float az = (float)imu_accel_data.z / 2048.0f;
    float gx = ((float)imu_gyro_data.x / 16.4f) * (M_PI / 180.0f);
    float gy = ((float)imu_gyro_data.y / 16.4f) * (M_PI / 180.0f);
    float gz = ((float)imu_gyro_data.z / 16.4f) * (M_PI / 180.0f);
    MahonyAHRSupdateIMU(gx, gy, gz, ax, ay, az);
    float earth_accel_z = 2.0f * (q1 * q3 - q0 * q2) * ax + 2.0f * (q0 * q1 + q2 * q3) * ay + (q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3) * az - 1.0f;
    Altitude_Fusion_Update(earth_accel_z, 1.0f / 800.0f);
}

void Barometer_Process(void) {
    bmp3_new_data_flag = 0;
    if (bmp3_get_sensor_data(BMP3_PRESS, &baro_data, &bmp3_sensor) == BMP3_OK) {
        float pressure_Pa = (float)baro_data.pressure / 100.0f;
        baro_altitude_m = 44330.0f * (1.0f - powf(pressure_Pa / 101325.0f, 0.1903f));
    }
}

void Altitude_Fusion_Update(float vertical_accel_g, float dt) {
	// --- PREDICTION STEP (based on accelerometer) ---
	    // Integrate acceleration to get velocity, then integrate velocity to get a change in altitude.
	    // This is the fast-reacting, but drifty, part of our estimate.
	    vertical_velocity_m_s += vertical_accel_g * 9.80665f * dt;
	    float predicted_altitude = fused_altitude_m + vertical_velocity_m_s * dt;

	    // --- CORRECTION STEP (based on barometer) ---
	    // The barometer provides the stable, long-term, drift-free reference.
	    // We blend our fast-moving prediction with the stable barometer reading.

	    // This is the complementary filter gain, often called 'alpha'.
	    // A value of 0.98 means we trust the IMU prediction 98% and correct it with the barometer 2%.
	    // This is a good starting point for an 800Hz loop.
	    const float alpha = 0.96f;

	    fused_altitude_m = alpha * predicted_altitude + (1.0f - alpha) * baro_altitude_m;

	    // --- Velocity Drift Correction ---
	    // We must also correct the velocity to prevent it from drifting away over time.
	    // We calculate the error between our fused altitude and the raw prediction,
	    // and use that to nudge the velocity back on track.
	    float altitude_error = fused_altitude_m - predicted_altitude;
	    vertical_velocity_m_s += altitude_error * 10.0f * dt; // The '10.0f' is a gain for velocity correction.
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin) {
    if (GPIO_Pin == BMI160_INT1_Pin) {
        uint8_t dummy_status[4];
        bmi160_get_regs(BMI160_INT_STATUS_ADDR, dummy_status, 4, &bmi160_sensor);
    	uint8_t reg_addr = BMI160_GYRO_DATA_ADDR | 0x80;
    	        select_sensor_bmi160();
    	        HAL_SPI_Transmit(&hspi1, &reg_addr, 1, 10);
    	        HAL_SPI_Receive_DMA(&hspi1, imu_dma_rx_buffer, 12);
    }
    if (GPIO_Pin == BMP3_INT1_Pin) {
        bmp3_new_data_flag = 1;
    }
}

void HAL_SPI_RxCpltCallback(SPI_HandleTypeDef *hspi) {
    if (hspi->Instance == SPI1) {
        deselect_sensor_bmi160();
        SCB_InvalidateDCache_by_Addr((uint32_t*)imu_dma_rx_buffer, sizeof(imu_dma_rx_buffer));
        imu_gyro_data.x = (int16_t)(((uint16_t)imu_dma_rx_buffer[1] << 8) | imu_dma_rx_buffer[0]);
        imu_gyro_data.y = (int16_t)(((uint16_t)imu_dma_rx_buffer[3] << 8) | imu_dma_rx_buffer[2]);
        imu_gyro_data.z = (int16_t)(((uint16_t)imu_dma_rx_buffer[5] << 8) | imu_dma_rx_buffer[4]);
        imu_accel_data.x = (int16_t)(((uint16_t)imu_dma_rx_buffer[7] << 8) | imu_dma_rx_buffer[6]);
        imu_accel_data.y = (int16_t)(((uint16_t)imu_dma_rx_buffer[9] << 8) | imu_dma_rx_buffer[8]);
        imu_accel_data.z = (int16_t)(((uint16_t)imu_dma_rx_buffer[11] << 8) | imu_dma_rx_buffer[10]);
        bmi160_new_data_flag = 1;
    }
}



/**
  * @brief  UART Error Callbacks.
  * @param  huart UART handle
  * @retval None
  */


/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1);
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
