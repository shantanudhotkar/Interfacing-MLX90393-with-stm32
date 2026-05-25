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
#include "i2c.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <string.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
// I2C Address - ABA-011, A0=GND, A1=GND → 0x0C
// HAL needs it shifted left by 1
#define MLX_ADDR         (0x0C << 1)

// Commands
#define MLX_CMD_EX       0x80
#define MLX_CMD_RT       0xF0
#define MLX_CMD_SM_XYZT  0x3F
#define MLX_CMD_RM_XYZT  0x4F
#define MLX_CMD_RR       0x50
#define MLX_CMD_WR       0x60

// Register
#define MLX_REG_CONF3    0x02

// Sensitivity (GAIN_SEL=7, RES=0, HALLCONF=0xC, 25°C)
#define MLX_SENS_XY      0.150f
#define MLX_SENS_Z       0.242f
#define MLX_T25          46244.0f
#define MLX_TRES         45.2f
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

// Printf redirect to USART1
int __io_putchar(int ch)
{
    HAL_UART_Transmit(&huart1, (uint8_t *)&ch, 1, HAL_MAX_DELAY);
    return ch;
}

// Send 1-byte command, get 1-byte status
HAL_StatusTypeDef MLX_SendCmd(uint8_t cmd, uint8_t *status)
{
    HAL_StatusTypeDef ret;
    ret = HAL_I2C_Master_Transmit(&hi2c1, MLX_ADDR, &cmd, 1, 100);
    if (ret != HAL_OK) return ret;
    return HAL_I2C_Master_Receive(&hi2c1, MLX_ADDR, status, 1, 100);
}

// Write register: [0x60][DataMSB][DataLSB][Reg<<2] → read [Status]
HAL_StatusTypeDef MLX_WriteReg(uint8_t reg, uint16_t value, uint8_t *status)
{
    uint8_t tx[4];
    tx[0] = MLX_CMD_WR;
    tx[1] = (uint8_t)(value >> 8);
    tx[2] = (uint8_t)(value & 0xFF);
    tx[3] = (uint8_t)(reg << 2);

    HAL_StatusTypeDef ret;
    ret = HAL_I2C_Master_Transmit(&hi2c1, MLX_ADDR, tx, 4, 100);
    if (ret != HAL_OK) return ret;
    return HAL_I2C_Master_Receive(&hi2c1, MLX_ADDR, status, 1, 100);
}

// Read register: [0x50][Reg<<2] → read [Status][DataMSB][DataLSB]
HAL_StatusTypeDef MLX_ReadReg(uint8_t reg, uint16_t *value, uint8_t *status)
{
    uint8_t tx[2] = { MLX_CMD_RR, (uint8_t)(reg << 2) };
    uint8_t rx[3] = {0};

    HAL_StatusTypeDef ret;
    ret = HAL_I2C_Master_Transmit(&hi2c1, MLX_ADDR, tx, 2, 100);
    if (ret != HAL_OK) return ret;
    ret = HAL_I2C_Master_Receive(&hi2c1, MLX_ADDR, rx, 3, 100);
    if (ret != HAL_OK) return ret;

    if (status) *status = rx[0];
    if (value)  *value  = ((uint16_t)rx[1] << 8) | rx[2];
    return HAL_OK;
}

// Initialize MLX90393
HAL_StatusTypeDef MLX_Init(void)
{
    uint8_t status;
    uint16_t conf3;

    // Exit any running mode
    MLX_SendCmd(MLX_CMD_EX, &status);
    HAL_Delay(1);

    // Soft reset
    MLX_SendCmd(MLX_CMD_RT, &status);
    HAL_Delay(2);

    // Read CONF3 and set DIG_FILT=4, OSR=0
    // Default DIG_FILT=0 with HALLCONF=0xC is ILLEGAL
    MLX_ReadReg(MLX_REG_CONF3, &conf3, &status);
    conf3 &= ~0x001F;           // clear OSR[1:0] and DIG_FILT[2:0]
    conf3 |= (4U << 2) | 0U;   // DIG_FILT=4, OSR=0
    MLX_WriteReg(MLX_REG_CONF3, conf3, &status);

    // Verify write
    uint16_t verify;
    MLX_ReadReg(MLX_REG_CONF3, &verify, &status);
    if ((verify & 0x001F) != (4U << 2))
        return HAL_ERROR;

    return HAL_OK;
}

// Data structure
typedef struct {
    float x_uT;
    float y_uT;
    float z_uT;
    float temp_C;
} MLX_Data_t;

// Trigger single measurement and read XYZT
HAL_StatusTypeDef MLX_ReadXYZT(MLX_Data_t *d)
{
    uint8_t cmd, status;
    uint8_t rx[9]; // 1 status + 2T + 2X + 2Y + 2Z

    // Start single measurement
    cmd = MLX_CMD_SM_XYZT;
    HAL_I2C_Master_Transmit(&hi2c1, MLX_ADDR, &cmd, 1, 100);
    HAL_I2C_Master_Receive (&hi2c1, MLX_ADDR, &status, 1, 100);

    // Wait for conversion (DIG_FILT=4, OSR=0 → ~4×4.15ms + overhead)
    HAL_Delay(25);

    // Read measurement
    cmd = MLX_CMD_RM_XYZT;
    HAL_I2C_Master_Transmit(&hi2c1, MLX_ADDR, &cmd, 1, 100);
    HAL_StatusTypeDef ret =
        HAL_I2C_Master_Receive(&hi2c1, MLX_ADDR, rx, 9, 100);
    if (ret != HAL_OK) return ret;

    // rx[0]    = status
    // rx[1..2] = T
    // rx[3..4] = X
    // rx[5..6] = Y
    // rx[7..8] = Z
    uint16_t raw_t = ((uint16_t)rx[1] << 8) | rx[2];
    int16_t  raw_x = (int16_t)(((uint16_t)rx[3] << 8) | rx[4]);
    int16_t  raw_y = (int16_t)(((uint16_t)rx[5] << 8) | rx[6]);
    int16_t  raw_z = (int16_t)(((uint16_t)rx[7] << 8) | rx[8]);

    d->x_uT   = raw_x * MLX_SENS_XY;
    d->y_uT   = raw_y * MLX_SENS_XY;
    d->z_uT   = raw_z * MLX_SENS_Z;
    d->temp_C = ((float)raw_t - MLX_T25) / MLX_TRES + 25.0f;

    return HAL_OK;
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
  MX_I2C1_Init();
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */
    HAL_Delay(10); // sensor power-up

    // Optional: I2C bus scan to confirm address
    printf("Scanning I2C bus...\r\n");
    for (uint8_t a = 1; a < 128; a++) {
        if (HAL_I2C_IsDeviceReady(&hi2c1, a << 1, 1, 5) == HAL_OK)
            printf("Device found at 0x%02X\r\n", a);
    }

    if (MLX_Init() != HAL_OK)
    {
        printf("MLX90393 init FAILED! Check wiring.\r\n");
        while(1);
    }
    printf("MLX90393 OK\r\n");
    printf("X(uT)      Y(uT)      Z(uT)      Temp(C)\r\n");
    /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
	  MLX_Data_t data;

	      if (MLX_ReadXYZT(&data) == HAL_OK)
	      {
	          printf("%-10.2f %-10.2f %-10.2f \r\n",
	                 data.x_uT, data.y_uT, data.z_uT);
	      }
	      else
	      {
	          printf("Read error!\r\n");
	      }

	      HAL_Delay(100);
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
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 360;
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

/* USER CODE BEGIN 4 */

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
