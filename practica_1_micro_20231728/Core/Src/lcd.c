#include "lcd.h"
#include "main.h"
#include <stdio.h>
#include <string.h>

/* HD44780: RS PC1, E PC2, D4..D7 PC3..PC6, RW a tierra. */
#define RS GPIO_PIN_1
#define EN GPIO_PIN_2
#define DATOS (GPIO_PIN_3 | GPIO_PIN_4 | GPIO_PIN_5 | GPIO_PIN_6)
static uint32_t inicio, refresco, ultimo;
static char objetivo[32], visible[32];
static unsigned cursor;

static void pulso(uint8_t valor)
{
  HAL_GPIO_WritePin(GPIOC, DATOS, GPIO_PIN_RESET);
  GPIOC->BSRR = ((uint32_t)valor & 15U) << 3;
  HAL_GPIO_WritePin(GPIOC, EN, GPIO_PIN_SET);
  uint32_t t = DWT->CYCCNT;
  while ((uint32_t)(DWT->CYCCNT - t) < SystemCoreClock / 1000000U) {}
  HAL_GPIO_WritePin(GPIOC, EN, GPIO_PIN_RESET);
}

static void enviar(uint8_t dato, GPIO_PinState rs)
{
  HAL_GPIO_WritePin(GPIOC, RS, rs);
  pulso(dato >> 4);
  pulso(dato);
}

void LCD_Init(void)
{
  __HAL_RCC_GPIOC_CLK_ENABLE();
  GPIO_InitTypeDef io = {0};
  io.Pin = RS | EN | DATOS;
  io.Mode = GPIO_MODE_OUTPUT_PP;
  io.Speed = GPIO_SPEED_FREQ_LOW;
  io.Pull = GPIO_NOPULL;
  HAL_GPIO_WritePin(GPIOC, io.Pin, GPIO_PIN_RESET);
  HAL_GPIO_Init(GPIOC, &io);
  HAL_Delay(50);
  pulso(3); HAL_Delay(5);
  pulso(3); HAL_Delay(1);
  pulso(3); HAL_Delay(1);
  pulso(2); HAL_Delay(1);
  enviar(0x28, GPIO_PIN_RESET); HAL_Delay(1);
  enviar(0x08, GPIO_PIN_RESET); HAL_Delay(1);
  enviar(0x01, GPIO_PIN_RESET); HAL_Delay(2);
  enviar(0x06, GPIO_PIN_RESET); HAL_Delay(1);
  enviar(0x0C, GPIO_PIN_RESET); HAL_Delay(1);
  memset(visible, ' ', sizeof visible);
  memcpy(visible + 3, "SonarStep", 9);
  for (unsigned i = 0; i < 12; ++i)
  {
    enviar(visible[i], GPIO_PIN_SET);
    HAL_Delay(1);
  }
  cursor = 32;
  inicio = ultimo = refresco = HAL_GetTick();
}

void LCD_Actualizar(uint32_t ahora, const char *modo, float angulo,
                    float distancia, float temperatura)
{
  if (ahora - inicio < 1000U || ahora == ultimo) return;
  ultimo = ahora;
  if (ahora - refresco >= 100U)
  {
    refresco = ahora;
    char linea[48], medida[24] = "---.-";
    int a = (int)(angulo * 10 + 0.5f);
    int t = (int)(temperatura * 10 + (temperatura < 0 ? -0.5f : 0.5f));
    int magnitud = t < 0 ? -t : t;
    if (distancia >= 0)
    {
      int d = (int)(distancia * 10 + 0.5f);
      snprintf(medida, sizeof medida, "%3d.%d", d / 10, d % 10);
    }
    snprintf(linea, sizeof linea, "%s ANG:%03d.%d    ", modo, a / 10, a % 10);
    memcpy(objetivo, linea, 16);
    snprintf(linea, sizeof linea, "D:%.5scm T:%s%d.%d    ", medida,
             t < 0 ? "-" : "", magnitud / 10, magnitud % 10);
    if (t >= 1000 || t <= -100)
      snprintf(linea, sizeof linea, "D:%.5scmT:%s%d.%d ", medida,
               t < 0 ? "-" : "", magnitud / 10, magnitud % 10);
    memcpy(objetivo + 16, linea, 16);
  }
  /* Una operación por milisegundo, sin borrar la pantalla. */
  if (cursor < 32)
  {
    enviar(objetivo[cursor], GPIO_PIN_SET);
    visible[cursor] = objetivo[cursor];
    cursor = 32;
    return;
  }
  for (unsigned i = 0; i < 32; ++i)
  {
    if (visible[i] == objetivo[i]) continue;
    cursor = i;
    enviar(0x80U | (i < 16 ? i : 0x40U + i - 16U), GPIO_PIN_RESET);
    break;
  }
}
