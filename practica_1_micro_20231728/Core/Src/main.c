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
#include "keypad.h"
#include "lcd.h"
#include "salida_dac.h"
#include "string.h"
#include "stdio.h"
#include "stdlib.h"
#include "math.h"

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

#define UMBRAL_MIN_CM          5.0f
#define UMBRAL_MAX_CM          200.0f
#define INTERVALO_ADC_MS       100U

#define NUM_MUESTRAS_ADC       8U
#define INTERVALO_MUESTRA_ADC_MS 20U

#define NTC_ADC_CHANNEL        ADC_CHANNEL_10
#define POT_ADC_CHANNEL        ADC_CHANNEL_6
#define NTC_R_FIJA_OHM         10000.0f
#define NTC_R0_OHM             10000.0f
#define NTC_T0_K               298.15f
#define NTC_BETA_K             3950.0f
#define INTERVALO_TEMP_MS      1000U
#define TEMP_FALLBACK_C        20.0f


#define RX_CMD_MAX_LEN 64U


/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;
DMA_HandleTypeDef hdma_adc1;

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
static volatile ModoSistema_t modo_actual = MODO_MANUAL;
static ModoSistema_t modo_activo_anterior = MODO_MANUAL;
static float angulo_objetivo_grados = 0.0f;
static float angulo_actual_grados = 0.0f;

//para temperatura y distancia
static float ultima_temp_c = 20.0f;
static float umbral_cm = 50.0f;

//movimiento de motor paso a paso
static uint32_t ultimo_tick_paso = 0U;
static uint8_t indice_paso_bobina = 0U;
static volatile int32_t paso_actual_acumulado = 0;
static volatile int32_t paso_objetivo_motor = 0;
static volatile uint32_t tick_motor_ms = 0;
static volatile uint8_t paro_b1_pendiente = 0U;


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

// Sensor ultrasonico
static float ultima_distancia_cm = -1.0f;
static uint8_t distancia_valida = 0U;
static uint32_t ultimo_tick_ultrasónico = 0U;
static uint8_t fallos_ultrasonico = 0U;

//lectura adc

static uint32_t ultimo_tick_adc = 0U;
static uint32_t acumulador_adc = 0U;
static uint8_t cuenta_muestras_adc = 0U;

//temperatura
static uint32_t ultimo_tick_temp = 0U;


static uint16_t adc_dma_buffer[2];

static volatile uint8_t adc_dma_ocupado = 0U;
static volatile uint8_t adc_dma_lista = 0U;


/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_ADC1_Init(void);
/* USER CODE BEGIN PFP */

static void UART_EnviarCadena(const char *msg);
static const char* ModoATexto(ModoSistema_t modo);
static void Procesar_Comando_UART(char *cmd);

//driver para motor paso a paso
static void Motor_ApagarBobinas(void);
static void Motor_AplicarPaso(uint8_t idx_fase);
static void Motor_ActualizarNoBloqueante(uint32_t ahora_ms);

//driver para sensor ultrasonico
static void DWT_Init_Micros(void);
static void Ultrasonido_ActualizarNoBloqueante(uint32_t ahora_ms);

//para barrido de motor
static void Barrido_ActualizarNoBloqueante(void);



static uint32_t ultimo_raw_ntc = 2048U;
static uint8_t adc_secuencia_lista = 0U;


static void ADC1_LeerSecuenciaNoBloqueante(uint32_t ahora_ms);
static void ADC1_ProcesarResultados(void);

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
int ang_e, ang_d, tmp_e, tmp_d;
    Formatear_1Decimal(angulo_actual_grados, &ang_e, &ang_d);
    Formatear_1Decimal(ultima_temp_c, &tmp_e, &tmp_d);

    if (distancia_valida != 0U)
    {
      int dist_e, dist_d;
      Formatear_1Decimal(ultima_distancia_cm, &dist_e, &dist_d);
      snprintf(resp, sizeof(resp), "D,%lu,%d.%d,%d.%d,%d.%d\r\n",
               (unsigned long)HAL_GetTick(), ang_e, ang_d, dist_e, dist_d, tmp_e, tmp_d);
    }
    else
    {
      snprintf(resp, sizeof(resp), "D,%lu,%d.%d,---,%d.%d\r\n",
               (unsigned long)HAL_GetTick(), ang_e, ang_d, tmp_e, tmp_d);
    }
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
    fallos_ultrasonico = 0U;
    HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_RESET);
    UART_EnviarCadena("OK\r\n");
  }
  else
  {
    UART_EnviarCadena("ERR 1\r\n");
  }
}

static void Teclado_Actualizar(uint32_t ahora)
{
  static char orden[9] = "GOTO ";
  static unsigned digitos;
  char tecla = Keypad_Poll(ahora);
  if (modo_actual != MODO_MANUAL) digitos = 0;
  if (!tecla) return;
  if (tecla == '*')
  {
    digitos = 0;
    if (modo_actual == MODO_FALLA) Procesar_Comando_UART("RESET");
    return;
  }
  if (modo_actual == MODO_FALLA) return;
  if (tecla >= 'A' && tecla <= 'C')
  {
    static char modos[][11] = {"MODE MAN", "MODE SCAN", "MODE ALARM"};
    digitos = 0;
    Procesar_Comando_UART(modos[tecla - 'A']);
    return;
  }
  if (modo_actual != MODO_MANUAL) return;
  if (tecla >= '0' && tecla <= '9')
  {
    if (digitos < 3U) orden[5U + digitos++] = tecla;
    else digitos = 4U;
  }
  else if (tecla == '#')
  {
    if (digitos > 0U && digitos <= 3U)
    {
      orden[5U + digitos] = 0;
      Procesar_Comando_UART(orden);
    }
    else UART_EnviarCadena("ERR 2\r\n");
    digitos = 0;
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
  int32_t paso_objetivo = paso_objetivo_motor;
  if (modo_actual == MODO_FALLA || paro_b1_pendiente != 0U)
  {
    Motor_ApagarBobinas();
    return;
  }

  if (paso_actual_acumulado == paso_objetivo)
  {
    Motor_ApagarBobinas();
    return;
  }

  if ((ahora_ms - ultimo_tick_paso) >= INTERVALO_PASO_MS)
  {
    // Protege la escritura de las cuatro fases frente al paro por B1.
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (paro_b1_pendiente != 0U)
    {
      __set_PRIMASK(primask);
      return;
    }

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
    __set_PRIMASK(primask);
  }
}

static void Motor_TimerInit(void)
{
  __HAL_RCC_TIM2_CLK_ENABLE();
  /* APB1 dividido por dos: el reloj del temporizador equivale a HCLK. */
  TIM2->PSC = HAL_RCC_GetHCLKFreq() / 1000000U - 1U;
  TIM2->ARR = 999U;
  TIM2->EGR = TIM_EGR_UG;
  TIM2->SR = 0;
  TIM2->DIER = TIM_DIER_UIE;
  HAL_NVIC_SetPriority(TIM2_IRQn, 2, 0);
  HAL_NVIC_EnableIRQ(TIM2_IRQn);
  TIM2->CR1 = TIM_CR1_CEN;
}

void TIM2_IRQHandler(void)
{
  if ((TIM2->SR & TIM_SR_UIF) != 0U)
  {
    TIM2->SR = 0;
    Motor_ActualizarNoBloqueante(++tick_motor_ms);
  }
}

static void Paro_B1_Actualizar(void)
{
  if (paro_b1_pendiente == 0U)
  {
    return;
  }

  modo_activo_anterior = MODO_MANUAL;
  modo_actual = MODO_FALLA;
  angulo_objetivo_grados = angulo_actual_grados;
  HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_SET);
  paro_b1_pendiente = 0U;
}

static void LEDs_Estado_Actualizar(uint32_t ahora_ms)
{
  const uint32_t periodo_falla_ms = 500U;
  const float margen_advertencia_cm = 10.0f;
  GPIO_PinState rojo = GPIO_PIN_RESET;
  GPIO_PinState amarillo = GPIO_PIN_RESET;
  GPIO_PinState verde = GPIO_PIN_RESET;

  if (modo_actual == MODO_FALLA)
  {
    if ((ahora_ms % periodo_falla_ms) < (periodo_falla_ms / 2U))
    {
      rojo = GPIO_PIN_SET;
    }
  }
  else if (distancia_valida == 0U)
  {
    amarillo = GPIO_PIN_SET;
  }
  else if (modo_actual == MODO_ALARMA && ultima_distancia_cm < umbral_cm)
  {
    rojo = GPIO_PIN_SET;
  }
  else if (ultima_distancia_cm <= umbral_cm + margen_advertencia_cm)
  {
    amarillo = GPIO_PIN_SET;
  }
  else
  {
    verde = GPIO_PIN_SET;
  }

  HAL_GPIO_WritePin(LED_FALLA_GPIO_Port, LED_FALLA_Pin, rojo);
  HAL_GPIO_WritePin(LED_AMARILLO_GPIO_Port, LED_AMARILLO_Pin, amarillo);
  HAL_GPIO_WritePin(LED_VERDE_GPIO_Port, LED_VERDE_Pin, verde);
}

static void DWT_Init_Micros(void)
{
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0U;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

static void Ultrasonido_Init(void)
{
  __HAL_RCC_TIM1_CLK_ENABLE();
  GPIO_InitTypeDef pin = {0};
  pin.Pin = ECHO_Pin;
  pin.Mode = GPIO_MODE_AF_PP;
  pin.Alternate = GPIO_AF6_TIM1;
  HAL_GPIO_Init(ECHO_GPIO_Port, &pin);

  /* APB2 sin divisor. Ambos canales capturan la misma entrada TI1. */
  TIM1->PSC = HAL_RCC_GetPCLK2Freq() / 1000000U - 1U;
  TIM1->ARR = 65535U;
  TIM1->CCMR1 = TIM_CCMR1_CC1S_0 | TIM_CCMR1_CC2S_1;
  TIM1->EGR = TIM_EGR_UG;
  TIM1->CR1 = TIM_CR1_CEN;
}

static void Ultrasonido_ActualizarNoBloqueante(uint32_t ahora_ms)
{
  static uint8_t midiendo;
  if (!midiendo)
  {
    if (ahora_ms - ultimo_tick_ultrasónico < 65U) return;
    ultimo_tick_ultrasónico = ahora_ms;
    TIM1->CNT = 0;
    TIM1->SR = 0;
    TIM1->CCER = TIM_CCER_CC1E | TIM_CCER_CC2E | TIM_CCER_CC2P;
    HAL_GPIO_WritePin(TRIGG_GPIO_Port, TRIGG_Pin, GPIO_PIN_SET);
    uint32_t comienzo = DWT->CYCCNT;
    while ((uint32_t)(DWT->CYCCNT - comienzo) < SystemCoreClock / 100000U) {}
    HAL_GPIO_WritePin(TRIGG_GPIO_Port, TRIGG_Pin, GPIO_PIN_RESET);
    midiendo = 1;
    return;
  }

  const uint32_t capturas = TIM_SR_CC1IF | TIM_SR_CC2IF;
  uint32_t estado = TIM1->SR;
  if ((estado & capturas) != capturas &&
      ahora_ms - ultimo_tick_ultrasónico < 30U) return;

  TIM1->CCER = 0;
  uint32_t subida = TIM1->CCR1;
  uint32_t bajada = TIM1->CCR2;
  midiendo = 0;
  float lectura_cm = -1.0f;
  if ((estado & capturas) == capturas &&
      !(estado & (TIM_SR_CC1OF | TIM_SR_CC2OF)) &&
      bajada > subida && bajada <= 30000U)
  {
    lectura_cm = (float)(bajada - subida) * (331.3f + 0.606f * ultima_temp_c)
                 / 20000.0f;
  }
  if (lectura_cm >= 2.0f && lectura_cm <= 400.0f)
  {
    ultima_distancia_cm = lectura_cm;
    distancia_valida = 1U;
    fallos_ultrasonico = 0U;
  }
  else
  {
    distancia_valida = 0U;
    if (fallos_ultrasonico < 5U) fallos_ultrasonico++;

    // si pasan 5 fallos seguidos, entra en estado falla
    if (fallos_ultrasonico >= 5U && modo_actual != MODO_FALLA)
    {
      modo_activo_anterior = modo_actual;
      modo_actual = MODO_FALLA;
      Motor_ApagarBobinas();
      HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_SET);
    }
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

//temperatura
static void ADC1_LeerSecuenciaNoBloqueante(uint32_t ahora_ms)
{
    if (adc_dma_ocupado || adc_dma_lista)
        return;

    if ((ahora_ms - ultimo_tick_adc) < INTERVALO_MUESTRA_ADC_MS)
        return;

    ultimo_tick_adc = ahora_ms;
    adc_dma_ocupado = 1U;

    if (HAL_ADC_Start_DMA(&hadc1,
                          (uint32_t *)adc_dma_buffer,
                          2U) != HAL_OK)
    {
        adc_dma_ocupado = 0U;
    }
}
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance == ADC1)
    {
        adc_dma_ocupado = 0U;
        adc_dma_lista = 1U;
    }
}
static void ADC1_ProcesarResultados(void)
{
    if (adc_dma_lista == 0U)
        return;

    uint16_t raw_pot = adc_dma_buffer[0];
    uint16_t raw_ntc = adc_dma_buffer[1];

    adc_dma_lista = 0U;

    // Promedio del potenciómetro
    acumulador_adc += raw_pot;
    cuenta_muestras_adc++;

    if (cuenta_muestras_adc >= NUM_MUESTRAS_ADC)
    {
        float promedio = (float)acumulador_adc /
                         (float)NUM_MUESTRAS_ADC;

        float frac = promedio / 4095.0f;

        umbral_cm = UMBRAL_MIN_CM +
            frac * (UMBRAL_MAX_CM - UMBRAL_MIN_CM);

        acumulador_adc = 0U;
        cuenta_muestras_adc = 0U;
    }

    // Guardar última lectura del NTC
    ultimo_raw_ntc = raw_ntc;
    adc_secuencia_lista = 1U;
}

static float NTC_RawACelsius(uint32_t raw_adc)
{
  if (raw_adc == 0U)
  {
    raw_adc = 1U;
  }
  else if (raw_adc >= 4095U)
  {
    raw_adc = 4094U;
  }

  float frac = (float)raw_adc / 4095.0f;

  float r_ntc = NTC_R_FIJA_OHM * (frac / (1.0f - frac));

  float inv_t = (1.0f / NTC_T0_K) + ((1.0f / NTC_BETA_K) * logf(r_ntc / NTC_R0_OHM));
  float temp_c = (1.0f / inv_t) - 273.15f;

  if (temp_c < -40.0f || temp_c > 125.0f)
  {
    return TEMP_FALLBACK_C;
  }
  return temp_c;
}


static void Temp_NTC_ActualizarNoBloqueante(uint32_t ahora_ms)
{
  if ((ahora_ms - ultimo_tick_temp) < INTERVALO_TEMP_MS)
        return;
  ultimo_tick_temp = ahora_ms;

  if (adc_secuencia_lista != 0U)
  {
    ultima_temp_c = NTC_RawACelsius(ultimo_raw_ntc);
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
  MX_DMA_Init();
  MX_USART2_UART_Init();
  MX_ADC1_Init();
  /* USER CODE BEGIN 2 */
  Keypad_Init();

  Motor_ApagarBobinas();
  UART_EnviarCadena("Placa encendida\r\n");
  (void)HAL_UART_Receive_IT(&huart2, (uint8_t *)&byte_rx, 1U);
  DWT_Init_Micros();
  Ultrasonido_Init();
  SalidaDAC_Init();
  LCD_Init();
  Motor_TimerInit();

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
{
    angulo_actual_grados = (float)paso_actual_acumulado * GRADOS_POR_PASO;
    Paro_B1_Actualizar();

    if (linea_rx_lista != 0U)
    {
        char cmd_local[RX_CMD_MAX_LEN];

        __disable_irq();

        memcpy(cmd_local, buffer_rx_listo, RX_CMD_MAX_LEN);
        cmd_local[RX_CMD_MAX_LEN - 1U] = '\0';

        linea_rx_lista = 0U;

        __enable_irq();

        Procesar_Comando_UART(cmd_local);
    }

    uint32_t ahora_ms = HAL_GetTick();

    Teclado_Actualizar(ahora_ms);
    LCD_Actualizar(ahora_ms, ModoATexto(modo_actual), angulo_actual_grados,
                   distancia_valida ? ultima_distancia_cm : -1.0f, ultima_temp_c);
    Barrido_ActualizarNoBloqueante();
    paso_objetivo_motor = (int32_t)(angulo_objetivo_grados / GRADOS_POR_PASO + 0.5f);
    Ultrasonido_ActualizarNoBloqueante(ahora_ms);
    LEDs_Estado_Actualizar(ahora_ms);
    SalidaDAC_Actualizar(distancia_valida ? ultima_distancia_cm : 0.0f,
                         modo_actual == MODO_ALARMA && distancia_valida &&
                         ultima_distancia_cm < umbral_cm);

    ADC1_LeerSecuenciaNoBloqueante(ahora_ms);
    ADC1_ProcesarResultados();
    Temp_NTC_ActualizarNoBloqueante(ahora_ms);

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
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI|RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_BYPASS;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL16;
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
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_ADC1;
  PeriphClkInit.Adc1ClockSelection = RCC_ADC1PLLCLK_DIV1;

  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Common config
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_ASYNC_DIV1;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.ScanConvMode = ADC_SCAN_ENABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 2;
  hadc1.Init.DMAContinuousRequests = DISABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  hadc1.Init.LowPowerAutoWait = DISABLE;
  hadc1.Init.Overrun = ADC_OVR_DATA_OVERWRITTEN;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_6;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SingleDiff = ADC_SINGLE_ENDED;
  sConfig.SamplingTime = ADC_SAMPLETIME_61CYCLES_5;
  sConfig.OffsetNumber = ADC_OFFSET_NONE;
  sConfig.Offset = 0;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_10;
  sConfig.Rank = ADC_REGULAR_RANK_2;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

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
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Channel1_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel1_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel1_IRQn);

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
  HAL_GPIO_WritePin(GPIOA, COIL1_Pin|COIL2_Pin|TRIGG_Pin|LED_VERDE_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(LED_AMARILLO_GPIO_Port, LED_AMARILLO_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, COIL3_Pin|COIL4_Pin|LED_Pin|LED_FALLA_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : B1_Pin */
  GPIO_InitStruct.Pin = B1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(B1_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : COIL1_Pin COIL2_Pin TRIGG_Pin LED_VERDE_Pin */
  GPIO_InitStruct.Pin = COIL1_Pin|COIL2_Pin|TRIGG_Pin|LED_VERDE_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : LED_AMARILLO_Pin */
  GPIO_InitStruct.Pin = LED_AMARILLO_Pin;
  HAL_GPIO_Init(LED_AMARILLO_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : COIL3_Pin COIL4_Pin LED_Pin LED_FALLA_Pin */
  GPIO_InitStruct.Pin = COIL3_Pin|COIL4_Pin|LED_Pin|LED_FALLA_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : ECHO_Pin */
  GPIO_InitStruct.Pin = ECHO_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(ECHO_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : PB8 PB9 */
  GPIO_InitStruct.Pin = GPIO_PIN_8|GPIO_PIN_9;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_OD;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF4_I2C1;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */
  if (HAL_GPIO_ReadPin(B1_GPIO_Port, B1_Pin) == GPIO_PIN_RESET)
  {
    paro_b1_pendiente = 1U;
  }
  /* USER CODE END MX_GPIO_Init_2 */

  HAL_NVIC_SetPriority(EXTI15_10_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);
}

/* USER CODE BEGIN 4 */

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  if (GPIO_Pin == B1_Pin)
  {
    paro_b1_pendiente = 1U;
    Motor_ApagarBobinas();
  }
}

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
