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
#include "string.h"
#include "stdio.h"
#include "stdlib.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define PASOS_POR_VUELTA       2048.0f
#define GRADOS_POR_PASO        (360.0f / PASOS_POR_VUELTA)
#define INTERVALO_PASO_MS      5U

#define MOTOR_IN1_GPIO_Port    COIL1_GPIO_Port
#define MOTOR_IN1_Pin          COIL1_Pin
#define MOTOR_IN2_GPIO_Port    COIL2_GPIO_Port
#define MOTOR_IN2_Pin          COIL2_Pin
#define MOTOR_IN3_GPIO_Port    COIL3_GPIO_Port
#define MOTOR_IN3_Pin          COIL3_Pin
#define MOTOR_IN4_GPIO_Port    COIL4_GPIO_Port
#define MOTOR_IN4_Pin          COIL4_Pin

#define RX_CMD_MAX_LEN 64U
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */

//modos del sistema
typedef enum
{
  MODO_MANUAL = 0,
  MODO_BARRIDO,
  MODO_ALARMA,
  MODO_FALLA
} ModoSistema_t;

//telemetria, lectura y cambio de linea de comando
static volatile uint8_t byte_rx = 0;
static volatile uint8_t linea_rx_lista = 0;
static char buffer_rx_trabajo[RX_CMD_MAX_LEN];
static uint16_t indice_rx_trabajo = 0;
static char buffer_rx_listo[RX_CMD_MAX_LEN];

//modos de motor y angulos
static ModoSistema_t modo_actual = MODO_MANUAL;
static ModoSistema_t modo_activo_anterior = MODO_MANUAL;
static float angulo_objetivo_grados = 0.0f;
static float angulo_actual_grados = 0.0f;

//para temperatura y distancia
static float ultima_temp_c = 20.0f;
static float umbral_cm = 50.0f;

//movimiento de motor paso a paso
static uint32_t ultimo_tick_paso = 0U;
static uint8_t indice_paso_bobina = 0U;
static int32_t paso_actual_acumulado = 0;


static const uint8_t secuencia_pasos[4][4] = {
  {1U, 0U, 0U, 0U},
  {0U, 1U, 0U, 0U},
  {0U, 0U, 1U, 0U},
  {0U, 0U, 0U, 1U}
};

//barrido de motor 
static float barrido_min_grados = 0.0f;

static float barrido_max_grados = 180.0f;

static uint8_t barrido_hacia_max = 1U;




/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART2_UART_Init(void);
/* USER CODE BEGIN PFP */

static void UART_EnviarCadena(const char *msg);
static const char* ModoATexto(ModoSistema_t modo);
static void Procesar_Comando_UART(char *cmd);

static void Motor_ApagarBobinas(void);
static void Motor_AplicarPaso(uint8_t idx_fase);
static void Motor_ActualizarNoBloqueante(uint32_t ahora_ms);

//para barrido de motor
static void Barrido_ActualizarNoBloqueante(void);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

static void Formatear_1Decimal(float valor, int *entero, int *decima)
{
  int escalado = (int)((valor >= 0.0f) ? (valor * 10.0f + 0.5f) : (valor * 10.0f - 0.5f));
  *entero = escalado / 10;
  *decima = abs(escalado % 10);
}

static void UART_EnviarCadena(const char *msg)
{
  if (msg != NULL)
  {
    (void)HAL_UART_Transmit(&huart2, (uint8_t *)msg, (uint16_t)strlen(msg), 50U);
  }
}

static const char* ModoATexto(ModoSistema_t modo)
{
  switch (modo)
  {
    case MODO_MANUAL:  return "MAN";
    case MODO_BARRIDO: return "SCAN";
    case MODO_ALARMA:  return "ALARM";
    case MODO_FALLA:   return "FALLA";
    default:           return "MAN";
  }
}

static void Procesar_Comando_UART(char *cmd)
{
  char resp[128];
  size_t len = strlen(cmd);

  while (len > 0U && (cmd[len - 1U] == '\r' || cmd[len - 1U] == '\n' || cmd[len - 1U] == ' '))
  {
    cmd[len - 1U] = '\0';
    len--;
  }

  if (len == 0U)
  {
    return;
  }

  if (strcmp(cmd, "MODE MAN") == 0)
  {
    if (modo_actual == MODO_FALLA)
    {
      UART_EnviarCadena("ERR 2\r\n");
      return;
    }
    modo_actual = MODO_MANUAL;
    modo_activo_anterior = MODO_MANUAL;
    UART_EnviarCadena("OK\r\n");
  }
  
  else if (strcmp(cmd, "MODE SCAN") == 0)
  {
    if (modo_actual == MODO_FALLA)
    {
      UART_EnviarCadena("ERR 2\r\n");
      return;
    }
    modo_actual = MODO_BARRIDO;
    modo_activo_anterior = MODO_BARRIDO;
    barrido_hacia_max = 1U;
    angulo_objetivo_grados = barrido_max_grados;
    UART_EnviarCadena("OK\r\n");
  }

  else if (strcmp(cmd, "MODE ALARM") == 0)
  {
    if (modo_actual == MODO_FALLA)
    {
      UART_EnviarCadena("ERR 2\r\n");
      return;
    }
    modo_actual = MODO_ALARMA;
    modo_activo_anterior = MODO_ALARMA;
    UART_EnviarCadena("OK\r\n");
  }

  else if (strncmp(cmd, "GOTO ", 5U) == 0)
  {

    

    int angulo_val = 0;
    char extra = '\0';
    if (modo_actual == MODO_FALLA)
    {
      UART_EnviarCadena("ERR 2\r\n");
      return;
    }

    if (sscanf(cmd + 5, "%d %c", &angulo_val, &extra) != 1 || angulo_val < 0 || angulo_val > 180)
    {
      UART_EnviarCadena("ERR 2\r\n");
      return;
    }

    angulo_objetivo_grados = (float)angulo_val;
    UART_EnviarCadena("OK\r\n");
  }

  else if (strcmp(cmd, "TEMP") == 0)
  {
    float velocidad_sonido = 331.3f + (0.606f * ultima_temp_c);
    snprintf(resp, sizeof(resp), "TEMP:%.1fC,V:%.2fm/s\r\n", ultima_temp_c, velocidad_sonido);
    UART_EnviarCadena(resp);
    UART_EnviarCadena("OK\r\n");
  }

  else if (strcmp(cmd, "STATUS") == 0)
  {
   int ang_e, ang_d, thr_e, thr_d, tmp_e, tmp_d;
    Formatear_1Decimal(angulo_actual_grados, &ang_e, &ang_d);
    Formatear_1Decimal(umbral_cm, &thr_e, &thr_d);
    Formatear_1Decimal(ultima_temp_c, &tmp_e, &tmp_d);

    snprintf(resp, sizeof(resp), "MODE:%s,ANG:%d.%d,THR:%d.%d,TEMP:%d.%d\r\n",
         ModoATexto(modo_actual), ang_e, ang_d, thr_e, thr_d, tmp_e, tmp_d);
    UART_EnviarCadena(resp);
    UART_EnviarCadena("OK\r\n");
  }
  else if (strcmp(cmd, "MEAS") == 0)
  {
    snprintf(resp, sizeof(resp), "D,%lu,%.1f,---,%.1f\r\n",
             (unsigned long)HAL_GetTick(), angulo_actual_grados, ultima_temp_c);
    UART_EnviarCadena(resp);
    UART_EnviarCadena("OK\r\n");
  }


  else if (strcmp(cmd, "STOP") == 0)
  {
    angulo_objetivo_grados = angulo_actual_grados;
    Motor_ApagarBobinas();
    if (modo_actual != MODO_FALLA)
    {
      modo_actual = MODO_MANUAL;
      modo_activo_anterior = MODO_MANUAL;
    }
    UART_EnviarCadena("OK\r\n");
  }
  
  else if (strcmp(cmd, "RESET") == 0)
  {
    modo_actual = modo_activo_anterior;
    HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_RESET);
    UART_EnviarCadena("OK\r\n");
  }
  else
  {
    UART_EnviarCadena("ERR 1\r\n");
  }
}

static void Motor_ApagarBobinas(void)
{
  HAL_GPIO_WritePin(MOTOR_IN1_GPIO_Port, MOTOR_IN1_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(MOTOR_IN2_GPIO_Port, MOTOR_IN2_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(MOTOR_IN3_GPIO_Port, MOTOR_IN3_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(MOTOR_IN4_GPIO_Port, MOTOR_IN4_Pin, GPIO_PIN_RESET);
}

static void Motor_AplicarPaso(uint8_t idx_fase)
{
  const uint8_t *fase = secuencia_pasos[idx_fase & 0x03U];
  HAL_GPIO_WritePin(MOTOR_IN1_GPIO_Port, MOTOR_IN1_Pin, (fase[0] != 0U) ? GPIO_PIN_SET : GPIO_PIN_RESET);
  HAL_GPIO_WritePin(MOTOR_IN2_GPIO_Port, MOTOR_IN2_Pin, (fase[1] != 0U) ? GPIO_PIN_SET : GPIO_PIN_RESET);
  HAL_GPIO_WritePin(MOTOR_IN3_GPIO_Port, MOTOR_IN3_Pin, (fase[2] != 0U) ? GPIO_PIN_SET : GPIO_PIN_RESET);
  HAL_GPIO_WritePin(MOTOR_IN4_GPIO_Port, MOTOR_IN4_Pin, (fase[3] != 0U) ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void Motor_ActualizarNoBloqueante(uint32_t ahora_ms)
{
  int32_t paso_objetivo;

  if (modo_actual == MODO_FALLA)
  {
    Motor_ApagarBobinas();
    return;
  }

  paso_objetivo = (int32_t)((angulo_objetivo_grados / GRADOS_POR_PASO) +
                            ((angulo_objetivo_grados >= 0.0f) ? 0.5f : -0.5f));

  if (paso_actual_acumulado == paso_objetivo)
  {
    Motor_ApagarBobinas();
    angulo_actual_grados = (float)paso_actual_acumulado * GRADOS_POR_PASO;
    return;
  }

  if ((ahora_ms - ultimo_tick_paso) >= INTERVALO_PASO_MS)
  {
    ultimo_tick_paso = ahora_ms;

    if (paso_actual_acumulado < paso_objetivo)
    {
      paso_actual_acumulado++;
      indice_paso_bobina = (uint8_t)((indice_paso_bobina + 1U) & 0x03U);
    }
    else
    {
      paso_actual_acumulado--;
      indice_paso_bobina = (uint8_t)((indice_paso_bobina + 3U) & 0x03U);
    }

    Motor_AplicarPaso(indice_paso_bobina);
    angulo_actual_grados = (float)paso_actual_acumulado * GRADOS_POR_PASO;
  }
}

// barrido de motor 
static void Barrido_ActualizarNoBloqueante(void)
{
  int32_t paso_min;
  int32_t paso_max;

  if (modo_actual != MODO_BARRIDO)
  {
    return;
  }

  paso_min = (int32_t)((barrido_min_grados / GRADOS_POR_PASO) + ((barrido_min_grados >= 0.0f) ? 0.5f : -0.5f));

  paso_max = (int32_t)((barrido_max_grados / GRADOS_POR_PASO) + ((barrido_max_grados >= 0.0f) ? 0.5f : -0.5f));

  if (barrido_hacia_max != 0U)
  {
    angulo_objetivo_grados = barrido_max_grados;
    if (paso_actual_acumulado >= paso_max)
    {
      barrido_hacia_max = 0U;
      angulo_objetivo_grados = barrido_min_grados;
    }
  }
  else
  {
    angulo_objetivo_grados = barrido_min_grados;
    if (paso_actual_acumulado <= paso_min)
    {
      barrido_hacia_max = 1U;
      angulo_objetivo_grados = barrido_max_grados;
    }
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
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */

  Motor_ApagarBobinas();
  UART_EnviarCadena("Placa encendida\r\n");
  (void)HAL_UART_Receive_IT(&huart2, (uint8_t *)&byte_rx, 1U);

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {

    
    if (linea_rx_lista != 0U)
    {
      char cmd_local[RX_CMD_MAX_LEN];
      __disable_irq();
      strncpy(cmd_local, buffer_rx_listo, RX_CMD_MAX_LEN);
      cmd_local[RX_CMD_MAX_LEN - 1U] = '\0';
      linea_rx_lista = 0U;
      __enable_irq();

      Procesar_Comando_UART(cmd_local);
    }

    Motor_ActualizarNoBloqueante(HAL_GetTick());
    Barrido_ActualizarNoBloqueante();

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

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_BYPASS;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSE;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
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
  huart2.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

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
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, COIL1_Pin|COIL2_Pin|COIL3_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, COIL4_Pin|LED_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : B1_Pin */
  GPIO_InitStruct.Pin = B1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(B1_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : COIL1_Pin COIL2_Pin COIL3_Pin */
  GPIO_InitStruct.Pin = COIL1_Pin|COIL2_Pin|COIL3_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : COIL4_Pin LED_Pin */
  GPIO_InitStruct.Pin = COIL4_Pin|LED_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  
  if (huart->Instance == USART2)
  {
    if (linea_rx_lista == 0U)
    {
      if (byte_rx == '\n' || byte_rx == '\r')
      {
        buffer_rx_trabajo[indice_rx_trabajo] = '\0';
        strncpy(buffer_rx_listo, buffer_rx_trabajo, RX_CMD_MAX_LEN);
        buffer_rx_listo[RX_CMD_MAX_LEN - 1U] = '\0';
        indice_rx_trabajo = 0U;
        linea_rx_lista = 1U;
        

      }
      else if (indice_rx_trabajo < (RX_CMD_MAX_LEN - 1U))
      {
        buffer_rx_trabajo[indice_rx_trabajo++] = (char)byte_rx;
      }
      else
      {
        indice_rx_trabajo = 0U;
      }
    }

    (void)HAL_UART_Receive_IT(&huart2, (uint8_t *)&byte_rx, 1U);
  }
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
