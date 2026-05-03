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
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "sensorSlave.h"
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

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static uint8_t           rx_buf;
static uint8_t           tx_byte;        // static — ไม่ให้ pointer ชี้ stack ที่หมดอายุ
I2C_Slave_t              slave  = {0};
volatile I2C_WriteEvent_t write_event = {0};
volatile uint8_t         timer_flag   = 0;

Compass_State_t compass = {0};

volatile uint32_t divI2cSlaveCouter = 0;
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
  MX_I2C1_Init();
  MX_TIM2_Init();
  /* USER CODE BEGIN 2 */

  DRDY_Set(0);
  slaveInit(&slave);
  HAL_I2C_EnableListen_IT(&hi2c1);
  HAL_TIM_Base_Start_IT(&htim2);

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
	  if (write_event.pending)
	  {
		  write_event.pending = 0;
		  slaveDispatch(&slave, (I2C_WriteEvent_t *)&write_event);
	  }
	  if (timer_flag)
	  {
		  timer_flag = 0;
	      uint8_t mode = slaveGetMode(&slave);
	      compass.heading_deg = readMySensor_mockup();

	      if (mode == 0U)
	      {
	          /* STREAMING: rate-divided output */
	          if (divI2cSlaveCouter % slaveGetRateDiv(&slave) == 0U)
	          {
	              slaveUpdateAndSwap(&slave, &compass);
	          }
	      }
	      else
	      {
	          /* ON_REQUEST: only output when master has fetched */
	          /* fetch_pending is stored in bank[back][REG_FETCH] by slaveDispatch */
	          uint8_t back = 1U - slave.active_bank;
	          if (slave.bank[back][REG_FETCH] == 1U)
	          {
	              slave.bank[back][REG_FETCH] = 0U;   /* clear before swap */
	              slave.bank[slave.active_bank][REG_FETCH] = 0U;
	              slaveUpdateAndSwap(&slave, &compass);
	          }
	      }
	      divI2cSlaveCouter++;
	  }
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
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE2);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 25;
  RCC_OscInitStruct.PLL.PLLN = 168;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

volatile uint32_t HAL_I2C_AddrCallback_couter = 0;
volatile uint32_t HAL_I2C_SlaveRxCpltCallback_couter = 0;
volatile uint32_t HAL_I2C_SlaveTxCpltCallback_couter = 0;
volatile uint32_t HAL_I2C_ErrorCallback_couter = 0;
volatile uint32_t HAL_I2C_ListenCpltCallback_couter = 0;

void HAL_I2C_AddrCallback(I2C_HandleTypeDef *hi2c, uint8_t TransferDirection, uint16_t AddrMatchCode)
{
	if( hi2c->Instance == I2C1 )
	{
		HAL_I2C_AddrCallback_couter++;
		if (TransferDirection == I2C_DIRECTION_TRANSMIT) {
			slave.is_first_byte = 1;
			HAL_I2C_Slave_Seq_Receive_IT(hi2c, &rx_buf, 1, I2C_FIRST_FRAME);
		} else {
            /* Always read from the ACTIVE (front) bank */
            const uint8_t *front = slaveGetFrontBank(&slave);
            tx_byte = (slave.reg_ptr < REG_MAP_SIZE &&
                      (slave.reg_perm[slave.reg_ptr] & REG_PERM_R))
                      ? front[slave.reg_ptr] : 0x00;

            HAL_I2C_Slave_Seq_Transmit_IT(hi2c, &tx_byte, 1, I2C_FIRST_FRAME);
		}
	}
}

void HAL_I2C_SlaveRxCpltCallback(I2C_HandleTypeDef *hi2c)
{
    if (hi2c->Instance == I2C1 )
    {
        HAL_I2C_SlaveRxCpltCallback_couter++;
        if (slave.is_first_byte)
        {
            slave.reg_ptr       = rx_buf;
            slave.is_first_byte = 0;
            /* Clear DRDY when master addresses a data register */
            if (slave.reg_ptr >= REG_STATUS && slave.reg_ptr <= REG_B_L)
            {
                DRDY_Set(0);
            }
        }
        else
        {
            if (slave.reg_ptr < REG_MAP_SIZE &&
                (slave.reg_perm[slave.reg_ptr] & REG_PERM_W))
            {
                /* Write to BOTH banks so the value is visible regardless
                 * of which bank is active after the next swap.
                 * Config/ctrl registers are mirrored this way.            */
                slave.bank[0][slave.reg_ptr] = rx_buf;
                slave.bank[1][slave.reg_ptr] = rx_buf;

                write_event.reg     = slave.reg_ptr;
                write_event.val     = rx_buf;
                write_event.pending = 1;
            }
            slave.reg_ptr++;
        }
        HAL_I2C_Slave_Seq_Receive_IT(hi2c, &rx_buf, 1, I2C_NEXT_FRAME);
    }
}

void HAL_I2C_SlaveTxCpltCallback(I2C_HandleTypeDef *hi2c)
{
	if( hi2c->Instance == I2C1 )
	{
		HAL_I2C_SlaveTxCpltCallback_couter++;
		slave.reg_ptr++;
		/* Read from the active (front) bank — same bank captured at AddrCallback */
		HAL_I2C_Slave_Seq_Transmit_IT(hi2c,
				&slave.bank[slave.active_bank][slave.reg_ptr],
				1,
				I2C_NEXT_FRAME);
	}
}

void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c)
{
	if( hi2c->Instance == I2C1 )
	{
		HAL_I2C_ErrorCallback_couter++;

		HAL_I2C_EnableListen_IT(hi2c);
	}
}

void HAL_I2C_ListenCpltCallback(I2C_HandleTypeDef *hi2c)
{
	if( hi2c->Instance == I2C1 )
	{
		HAL_I2C_ListenCpltCallback_couter++;
		HAL_I2C_EnableListen_IT(hi2c);
	}
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM2) timer_flag = 1;
}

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
