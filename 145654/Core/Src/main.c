/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : MS5837 Pressure Sensor @ 100Hz
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include <string.h>
#include <stdio.h>
#include <stdbool.h>

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
const uint8_t MS5837_ADDR 		= 0xEC;

const uint8_t CMD_RESET 		= 0x1E;
const uint8_t CMD_ADC_READ   	= 0x00;
const uint8_t CMD_PROM_READ  	= 0xA0;

/*
 * 	OSR			CMD			delay
	256		0x40 / 0x50		0.7 ms
 	512    	0x42 / 0x52    	1.5 ms
	1024   	0x44 / 0x54    	3   ms
	2048   	0x46 / 0x56    	6   ms
	4096   	0x48 / 0x58    	10  ms
	8192   	0x4A / 0x5A    	18  ms
 */

const uint8_t CMD_CONVERT_D1 	= 0x44;
const uint8_t CMD_CONVERT_D2 	= 0x54;
const uint8_t D1_DELAY			= 4;
const uint8_t D2_DELAY			= 4;

const uint8_t MODEL_30BA      	= 2;
const uint8_t MODEL_02BA      	= 1;
const uint8_t MODEL_UNKNOWN   	= 0;

const float SEALEVEL_PRESSURE  	= 101325.0f;
const float GRAVITY            	= 9.80665f;
const float WATER_DENSITY_SEA  	= 1029.0f;
const float WATER_DENSITY_FRESH = 997.0f;

const uint16_t MS5837_30BA_MIN 	= 26000;
const uint16_t MS5837_02BA_MAX 	= 49000;
const uint16_t MS5837_SEPARATION= 37000;

uint16_t C[8] = {0};

uint32_t D1 = 0;
uint32_t D2 = 0;

int32_t TEMP = 0;
int32_t PRESS = 0;
int32_t DEPTH = 0;

uint8_t MODEL = MODEL_UNKNOWN;
uint32_t i2c_error_count = 0;

uint8_t cmd;
char uart_buf[128];

volatile bool sample_flag = false;
volatile bool uart_ready = true;

/* USER CODE END Includes */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;
TIM_HandleTypeDef htim2;
UART_HandleTypeDef huart1;
DMA_HandleTypeDef hdma_usart1_tx;

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_I2C1_Init(void);
static void MX_TIM2_Init(void);

/* USER CODE BEGIN PFP */
static uint8_t MS5837_CRC(uint16_t prom[]);
static bool MS5837_Init(void);
static uint32_t read_adc(void);
static void MS5837_Read(void);
static void MS5837_Calculate(void);
static void MS5837_Print(void);
/* USER CODE END PFP */

/* USER CODE BEGIN 0 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM2)
        sample_flag = true;
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)
        uart_ready = true;
}

static uint8_t MS5837_CRC(uint16_t prom[])
{
    uint16_t n_rem = 0;
    uint16_t n_prom[8];

    for (int i = 0; i < 8; i++)
        n_prom[i] = prom[i];

    n_prom[0] = (n_prom[0] & 0x0FFF);
    n_prom[7] = 0;

    for (int i = 0; i < 16; i++)
    {
        if (i % 2 == 1)
            n_rem ^= (uint16_t)((n_prom[i >> 1]) & 0x00FF);
        else
            n_rem ^= (uint16_t)(n_prom[i >> 1] >> 8);

        for (int n_bit = 8; n_bit > 0; n_bit--)
        {
            if (n_rem & 0x8000)
                n_rem = (n_rem << 1) ^ 0x3000;
            else
                n_rem = (n_rem << 1);
        }
    }

    n_rem = (n_rem >> 12) & 0x000F;
    return n_rem ^ 0x00;
}

static bool MS5837_Init(void)
{
    cmd = CMD_RESET;
    if (HAL_I2C_Master_Transmit(&hi2c1, MS5837_ADDR, &cmd, 1, 100) != HAL_OK)
        return false;
    HAL_Delay(10);

    for (int i = 0; i < 7; i++)
    {
        uint8_t buf[2];
        cmd = CMD_PROM_READ + i * 2;

        if (HAL_I2C_Master_Transmit(&hi2c1, MS5837_ADDR, &cmd, 1, 100) != HAL_OK)
            return false;

        if (HAL_I2C_Master_Receive(&hi2c1, MS5837_ADDR, buf, 2, 100) != HAL_OK)
            return false;

        C[i] = (buf[0] << 8) | buf[1];
    }

    C[7] = 0;

    uint8_t crc_read = (C[0] >> 12) & 0x0F;
    uint8_t crc_calc = MS5837_CRC(C);
    if (crc_calc != crc_read)
        return false;

    if (C[1] < MS5837_30BA_MIN || C[1] > MS5837_02BA_MAX)
        MODEL = MODEL_UNKNOWN;
    else if (C[1] > MS5837_SEPARATION)
        MODEL = MODEL_02BA;
    else
        MODEL = MODEL_30BA;

    return true;
}

static uint32_t read_adc(void)
{
    uint8_t buf[3];
    uint8_t adc_cmd = CMD_ADC_READ;

    for (int retry = 0; retry < 3; retry++)
    {
        if (HAL_I2C_Master_Transmit(&hi2c1, MS5837_ADDR, &adc_cmd, 1, 100) == HAL_OK)
        {
            if (HAL_I2C_Master_Receive(&hi2c1, MS5837_ADDR, buf, 3, 100) == HAL_OK)
            {
                return ((uint32_t)buf[0] << 16) | ((uint32_t)buf[1] << 8) | buf[2];
            }
        }
        HAL_Delay(1);
    }

    i2c_error_count++;
    return 0;
}

static void MS5837_Read(void)
{
    cmd = CMD_CONVERT_D1;
    if (HAL_I2C_Master_Transmit(&hi2c1, MS5837_ADDR, &cmd, 1, 100) != HAL_OK)
    {
        i2c_error_count++;
        return;
    }
    HAL_Delay(D1_DELAY);

    D1 = read_adc();
    if (D1 == 0) return;

    cmd = CMD_CONVERT_D2;
    if (HAL_I2C_Master_Transmit(&hi2c1, MS5837_ADDR, &cmd, 1, 100) != HAL_OK)
    {
        i2c_error_count++;
        return;
    }
    HAL_Delay(D2_DELAY);

    D2 = read_adc();
    if (D2 == 0) return;

    if (i2c_error_count > 0) i2c_error_count--;

    MS5837_Calculate();
}

static void MS5837_Calculate(void)
{
    int32_t dT = D2 - ((uint32_t)C[5] * 256);
    int64_t SENS, OFF;
    int32_t P;

    TEMP = 2000 + ((int64_t)dT * C[6]) / 8388608;

    if (MODEL == MODEL_02BA)
    {
        SENS = (int64_t)C[1] * 65536 + ((int64_t)C[3] * dT) / 128;
        OFF  = (int64_t)C[2] * 131072 + ((int64_t)C[4] * dT) / 64;
        P = (D1 * SENS / 2097152 - OFF) / 32768;
    }
    else
    {
        SENS = (int64_t)C[1] * 32768 + ((int64_t)C[3] * dT) / 256;
        OFF  = (int64_t)C[2] * 65536 + ((int64_t)C[4] * dT) / 128;
        P = (D1 * SENS / 2097152 - OFF) / 8192;
    }

    PRESS = P;

    int32_t Ti = 0, OFFi = 0, SENSi = 0;

    if (MODEL == MODEL_02BA)
    {
        if (TEMP < 2000)
        {
            Ti = (11 * (int64_t)dT * dT) / 34359738368LL;
            OFFi = (31 * (TEMP - 2000) * (TEMP - 2000)) / 8;
            SENSi = (63 * (TEMP - 2000) * (TEMP - 2000)) / 32;
        }
    }
    else // 30BA
    {
        if (TEMP < 2000)
        {
            Ti = (3 * (int64_t)dT * dT) / 8589934592LL;
            OFFi = (3 * (TEMP - 2000) * (TEMP - 2000)) / 2;
            SENSi = (5 * (TEMP - 2000) * (TEMP - 2000)) / 8;
            if (TEMP < -1500)
            {
                OFFi += 7 * (TEMP + 1500) * (TEMP + 1500);
                SENSi += 4 * (TEMP + 1500) * (TEMP + 1500);
            }
        }
        else if (TEMP >= 2000)
        {
            Ti = 2 * ((int64_t)dT * dT) / 137438953472LL;
            OFFi = (1 * (TEMP - 2000) * (TEMP - 2000)) / 16;
        }
    }

    int64_t OFF2 = OFF - OFFi;
    int64_t SENS2 = SENS - SENSi;
    TEMP = TEMP - Ti;

    if (MODEL == MODEL_02BA)
        PRESS = (D1 * SENS2 / 2097152 - OFF2) / 32768;
    else
        PRESS = (D1 * SENS2 / 2097152 - OFF2) / 8192;

    float pressure_mbar;
    if (MODEL == MODEL_02BA)
        pressure_mbar = PRESS / 100.0f;
    else
        pressure_mbar = PRESS / 10.0f;

    float pressure_pa = pressure_mbar * 100.0f;
    float depth_m = (pressure_pa - SEALEVEL_PRESSURE) / (WATER_DENSITY_FRESH * GRAVITY);
    if (depth_m < 0) depth_m = 0;
    DEPTH = (int32_t)(depth_m * 100.0f + 0.5f);
}

static void MS5837_Print(void)
{
    if (!uart_ready) return;
    int len;
    int32_t temp_int = TEMP / 100;
    int32_t temp_frac = (TEMP >= 0) ? (TEMP % 100) : (-TEMP % 100);

    if (MODEL == MODEL_02BA)
    {
        len = snprintf(uart_buf, sizeof(uart_buf),
                "P=%ld.%02ld mbar (02BA) T=%ld.%02ld C D=%ld cm Err=%lu\r\n",
                PRESS / 100, PRESS % 100,
                temp_int, temp_frac,
                DEPTH,
                i2c_error_count);
    }
    else
    {
        len = snprintf(uart_buf, sizeof(uart_buf),
                "P=%ld mbar T=%ld.%02ld C D=%ld cm Err=%lu\r\n",
                PRESS,
                temp_int, temp_frac,
                DEPTH,
                i2c_error_count);
    }

    if (len > 0)
    {
        uart_ready = false;
        HAL_UART_Transmit_DMA(&huart1, (uint8_t*)uart_buf, len);
    }
}

int main(void)
{
    HAL_Init();
    SystemClock_Config();

    MX_GPIO_Init();
    MX_DMA_Init();
    MX_I2C1_Init();
    MX_USART1_UART_Init();
    MX_TIM2_Init();

    /* USER CODE BEGIN 2 */
    HAL_TIM_Base_Start_IT(&htim2);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8, GPIO_PIN_SET);

    HAL_Delay(500);

    char msg[] = "\r\n=== MS5837 Sensor 100Hz ===\r\n";
    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);

    if (!MS5837_Init())
    {
        char err[] = "MS5837 INIT FAILED!\r\n";
        HAL_UART_Transmit(&huart1, (uint8_t*)err, strlen(err), 100);
        while (1)
        {
            HAL_Delay(200);
        }
    }

    if (MODEL == MODEL_30BA)
        sprintf(uart_buf, "MS5837-30BA detected (C1=%u)\r\n", C[1]);
    else if (MODEL == MODEL_02BA)
        sprintf(uart_buf, "MS5837-02BA detected (C1=%u)\r\n", C[1]);
    else
        sprintf(uart_buf, "Unknown model (C1=%u), using 30BA formulas\r\n", C[1]);

    HAL_UART_Transmit(&huart1, (uint8_t*)uart_buf, strlen(uart_buf), 100);

    cmd = CMD_CONVERT_D1;
    HAL_I2C_Master_Transmit(&hi2c1, MS5837_ADDR, &cmd, 1, 100);

    uint32_t last_print = HAL_GetTick();


    /* USER CODE END 2 */

    while (1)
    {
        if (sample_flag)
        {
            sample_flag = false;

            MS5837_Read();

            if (HAL_GetTick() - last_print >= 10)
            {
                MS5837_Print();
                last_print = HAL_GetTick();
            }

            cmd = CMD_CONVERT_D1;
            HAL_I2C_Master_Transmit(&hi2c1, MS5837_ADDR, &cmd, 1, 100);
        }
    }
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    RCC_OscInitStruct.HSEState = RCC_HSE_ON;
    RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
    RCC_OscInitStruct.HSIState = RCC_HSI_ON;
    RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
    RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;

    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
        Error_Handler();

    RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
                                | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
        Error_Handler();
}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{
    hi2c1.Instance = I2C1;
    hi2c1.Init.ClockSpeed = 400000;
    hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
    hi2c1.Init.OwnAddress1 = 0;
    hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
    hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
    hi2c1.Init.OwnAddress2 = 0;
    hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
    hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;

    if (HAL_I2C_Init(&hi2c1) != HAL_OK)
        Error_Handler();
}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{
    TIM_ClockConfigTypeDef sClockSourceConfig = {0};
    TIM_MasterConfigTypeDef sMasterConfig = {0};

    htim2.Instance = TIM2;
    htim2.Init.Prescaler = 7200 - 1;
    htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim2.Init.Period = 100 - 1;
    htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;

    if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
        Error_Handler();

    sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
    if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
        Error_Handler();

    sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
    sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
    if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
        Error_Handler();
}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{
    huart1.Instance = USART1;
    huart1.Init.BaudRate = 115200;
    huart1.Init.WordLength = UART_WORDLENGTH_8B;
    huart1.Init.StopBits = UART_STOPBITS_1;
    huart1.Init.Parity = UART_PARITY_NONE;
    huart1.Init.Mode = UART_MODE_TX_RX;
    huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    huart1.Init.OverSampling = UART_OVERSAMPLING_16;

    if (HAL_UART_Init(&huart1) != HAL_OK)
        Error_Handler();
}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{
    __HAL_RCC_DMA1_CLK_ENABLE();
    HAL_NVIC_SetPriority(DMA1_Channel4_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(DMA1_Channel4_IRQn);
}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    __HAL_RCC_GPIOD_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();

    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8, GPIO_PIN_RESET);

    GPIO_InitStruct.Pin = GPIO_PIN_8;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
    __disable_irq();
    while (1)
    {
    }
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
    /* User can add his own implementation */
}
#endif /* USE_FULL_ASSERT */
