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

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdbool.h>
#include <stdint.h>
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

UART_HandleTypeDef huart6;

/* USER CODE BEGIN PV */
#define PS4_UART_HANDLE         huart6
#define PS4_PACKET_HEADER_1     0xAAU
#define PS4_PACKET_HEADER_2     0x55U
#define PS4_PAYLOAD_LEN         8U

typedef enum {
  UART_RX_WAIT_HEADER1 = 0,
  UART_RX_WAIT_HEADER2,
  UART_RX_READ_PAYLOAD,
  UART_RX_READ_CHECKSUM
} UartRxState_t;

typedef struct {
  uint8_t lx;
  uint8_t ly;
  uint8_t rx;
  uint8_t ry;
  bool cross;
  bool circle;
  bool square;
  bool triangle;
  bool l1;
  bool r1;
  bool l2_btn;
  bool r2_btn;
  bool up;
  bool down;
  bool left;
  bool right;
  bool options;
  bool share;
  uint8_t l2_analog;
  uint8_t r2_analog;
  uint32_t last_rx_tick;
  uint32_t rx_ok_count;
  uint32_t checksum_err_count;
} Ps4UartState_t;

volatile Ps4UartState_t g_ps4_state = {0};

static volatile uint8_t s_rx_byte = 0;
static UartRxState_t s_rx_state = UART_RX_WAIT_HEADER1;
static uint8_t s_payload_buf[PS4_PAYLOAD_LEN] = {0};
static uint8_t s_payload_idx = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART6_UART_Init(void);
/* USER CODE BEGIN PFP */
static void Ps4Uart_StartReceive(void);
static uint8_t Ps4Uart_CalcChecksum(const uint8_t *data, uint8_t len);
static void Parse_Ps4Payload(const uint8_t data[8]);
static void Ps4Uart_ProcessByte(uint8_t byte);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static void Ps4Uart_StartReceive(void) {
  if (HAL_UART_Receive_IT(&PS4_UART_HANDLE, (uint8_t *)&s_rx_byte, 1U) != HAL_OK) {
    Error_Handler();
  }
}

static uint8_t Ps4Uart_CalcChecksum(const uint8_t *data, uint8_t len) {
  uint8_t sum = 0U;
  for (uint8_t i = 0U; i < len; ++i) {
    sum = (uint8_t)(sum + data[i]);
  }
  return sum;
}

static void Parse_Ps4Payload(const uint8_t data[8]) {
  uint8_t b4 = data[4];
  uint8_t b5 = data[5];

  g_ps4_state.lx = data[0];
  g_ps4_state.ly = data[1];
  g_ps4_state.rx = data[2];
  g_ps4_state.ry = data[3];

  g_ps4_state.cross    = (b4 & (1U << 0)) != 0U;
  g_ps4_state.circle   = (b4 & (1U << 1)) != 0U;
  g_ps4_state.square   = (b4 & (1U << 2)) != 0U;
  g_ps4_state.triangle = (b4 & (1U << 3)) != 0U;
  g_ps4_state.l1       = (b4 & (1U << 4)) != 0U;
  g_ps4_state.r1       = (b4 & (1U << 5)) != 0U;
  g_ps4_state.l2_btn   = (b4 & (1U << 6)) != 0U;
  g_ps4_state.r2_btn   = (b4 & (1U << 7)) != 0U;

  g_ps4_state.up       = (b5 & (1U << 0)) != 0U;
  g_ps4_state.down     = (b5 & (1U << 1)) != 0U;
  g_ps4_state.left     = (b5 & (1U << 2)) != 0U;
  g_ps4_state.right    = (b5 & (1U << 3)) != 0U;
  g_ps4_state.options  = (b5 & (1U << 4)) != 0U;
  g_ps4_state.share    = (b5 & (1U << 5)) != 0U;

  g_ps4_state.l2_analog = data[6];
  g_ps4_state.r2_analog = data[7];
  g_ps4_state.last_rx_tick = HAL_GetTick();
  g_ps4_state.rx_ok_count++;
}

static void Ps4Uart_ProcessByte(uint8_t byte) {
  switch (s_rx_state) {
    case UART_RX_WAIT_HEADER1:
      if (byte == PS4_PACKET_HEADER_1) {
        s_rx_state = UART_RX_WAIT_HEADER2;
      }
      break;

    case UART_RX_WAIT_HEADER2:
      if (byte == PS4_PACKET_HEADER_2) {
        s_payload_idx = 0U;
        s_rx_state = UART_RX_READ_PAYLOAD;
      } else if (byte == PS4_PACKET_HEADER_1) {
        s_rx_state = UART_RX_WAIT_HEADER2;
      } else {
        s_rx_state = UART_RX_WAIT_HEADER1;
      }
      break;

    case UART_RX_READ_PAYLOAD:
      s_payload_buf[s_payload_idx++] = byte;
      if (s_payload_idx >= PS4_PAYLOAD_LEN) {
        s_rx_state = UART_RX_READ_CHECKSUM;
      }
      break;

    case UART_RX_READ_CHECKSUM: {
      uint8_t expected = Ps4Uart_CalcChecksum(s_payload_buf, PS4_PAYLOAD_LEN);
      if (byte == expected) {
        Parse_Ps4Payload(s_payload_buf);
        s_rx_state = UART_RX_WAIT_HEADER1;
      } else {
        g_ps4_state.checksum_err_count++;
        if (byte == PS4_PACKET_HEADER_1) {
          s_rx_state = UART_RX_WAIT_HEADER2;
        } else {
          s_rx_state = UART_RX_WAIT_HEADER1;
        }
      }
      break;
    }

    default:
      s_rx_state = UART_RX_WAIT_HEADER1;
      break;
  }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
  if (huart->Instance == PS4_UART_HANDLE.Instance) {
    Ps4Uart_ProcessByte(s_rx_byte);
    (void)HAL_UART_Receive_IT(&PS4_UART_HANDLE, (uint8_t *)&s_rx_byte, 1U);
  }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart) {
  if (huart->Instance != PS4_UART_HANDLE.Instance) {
    return;
  }
  /* オーバーラン等で受信が止まったあと、READY なら受信を再開する */
  if ((__HAL_UART_GET_FLAG(huart, UART_FLAG_ORE) != RESET) ||
      (__HAL_UART_GET_FLAG(huart, UART_FLAG_NE) != RESET) ||
      (__HAL_UART_GET_FLAG(huart, UART_FLAG_FE) != RESET)) {
    __HAL_UART_CLEAR_OREFLAG(huart);
    __HAL_UART_CLEAR_NEFLAG(huart);
    __HAL_UART_CLEAR_FEFLAG(huart);
  }
  if (huart->RxState == HAL_UART_STATE_READY) {
    s_rx_state = UART_RX_WAIT_HEADER1;
    s_payload_idx = 0U;
    (void)HAL_UART_Receive_IT(&PS4_UART_HANDLE, (uint8_t *)&s_rx_byte, 1U);
  }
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
  MX_USART6_UART_Init();
  /* USER CODE BEGIN 2 */
  Ps4Uart_StartReceive();
  /* USER CODE END 2 */

  /* Initialize leds */
  BSP_LED_Init(LED2);

  /* Initialize USER push-button, will be used to trigger an interrupt each time it's pressed.*/
  BSP_PB_Init(BUTTON_USER, BUTTON_MODE_EXTI);

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    uint32_t age = HAL_GetTick() - g_ps4_state.last_rx_tick;
    if ((g_ps4_state.rx_ok_count > 0U) && (age < 100U)) {
      BSP_LED_On(LED2);
    } else {
      BSP_LED_Off(LED2);
    }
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
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE3);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 16;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV4;
  RCC_OscInitStruct.PLL.PLLQ = 2;
  RCC_OscInitStruct.PLL.PLLR = 2;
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

/**
  * @brief USART6 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART6_UART_Init(void)
{

  /* USER CODE BEGIN USART6_Init 0 */

  /* USER CODE END USART6_Init 0 */

  /* USER CODE BEGIN USART6_Init 1 */

  /* USER CODE END USART6_Init 1 */
  huart6.Instance = USART6;
  huart6.Init.BaudRate = 115200;
  huart6.Init.WordLength = UART_WORDLENGTH_8B;
  huart6.Init.StopBits = UART_STOPBITS_1;
  huart6.Init.Parity = UART_PARITY_NONE;
  huart6.Init.Mode = UART_MODE_TX_RX;
  huart6.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart6.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart6) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART6_Init 2 */

  /* USER CODE END USART6_Init 2 */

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

  /* USART6 (PC6/PC7) は HAL_UART_MspInit で設定 */

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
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
