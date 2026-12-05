#include "main.h"
#include "salida_dac.h"

/* VDDA nominal de 3,3 V. Cada centímetro equivale a 10 mV. */
static volatile uint32_t niveles;
static uint8_t fase;

static uint32_t codigo(float cm)
{
  if (!(cm > 0.0f)) return 0;
  if (cm > 300.0f) cm = 300.0f;
  return (uint32_t)(cm * (4095.0f / 330.0f) + 0.5f);
}

void SalidaDAC_Init(void)
{
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_DAC1_CLK_ENABLE();
  __HAL_RCC_TIM6_CLK_ENABLE();
  GPIO_InitTypeDef pin = {0};
  pin.Pin = GPIO_PIN_4;
  pin.Mode = GPIO_MODE_ANALOG;
  pin.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOA, &pin);
  DAC1->DHR12R1 = 0;
  DAC1->CR = DAC_CR_EN1;

  /* Con APB1 dividido por dos, TIM6 recibe el reloj HCLK.
     Dos actualizaciones por periodo del tono de 1 kHz. */
  TIM6->CR1 = 0;
  TIM6->PSC = 0;
  TIM6->ARR = HAL_RCC_GetHCLKFreq() / 2000U - 1U;
  TIM6->EGR = TIM_EGR_UG;
  TIM6->SR = 0;
  TIM6->DIER = TIM_DIER_UIE;
  HAL_NVIC_SetPriority(TIM6_DAC_IRQn, 3, 0);
  HAL_NVIC_EnableIRQ(TIM6_DAC_IRQn);
}

void SalidaDAC_Actualizar(float cm, uint8_t alarma)
{
  uint32_t centro = codigo(cm);
  if (!alarma || !centro)
  {
    TIM6->CR1 = 0;
    TIM6->SR = 0;
    DAC1->DHR12R1 = centro;
    return;
  }
  /* Alternar simétricamente conserva el valor medio de la distancia. */
  uint32_t amplitud = centro < 620U ? centro : 620U;
  if (amplitud > 4095U - centro) amplitud = 4095U - centro;
  niveles = ((centro + amplitud) << 16) | (centro - amplitud);
  if (!(TIM6->CR1 & TIM_CR1_CEN))
  {
    fase = 0;
    DAC1->DHR12R1 = centro - amplitud;
    TIM6->CNT = 0;
    TIM6->CR1 = TIM_CR1_CEN;
  }
}

void TIM6_DAC_IRQHandler(void)
{
  if (TIM6->SR & TIM_SR_UIF)
  {
    TIM6->SR = 0;
    fase ^= 1U;
    DAC1->DHR12R1 = fase ? (niveles >> 16) : (niveles & 0xFFFFU);
  }
}
