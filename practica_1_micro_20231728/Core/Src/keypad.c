#include "keypad.h"
#include "main.h"

static const uint16_t filas[] = {GPIO_PIN_4, GPIO_PIN_10, GPIO_PIN_6, GPIO_PIN_15};
static const uint16_t columnas[] = {GPIO_PIN_10, GPIO_PIN_11, GPIO_PIN_12, GPIO_PIN_2};
static const char mapa[4][4] = {
  {'1','2','3','A'}, {'4','5','6','B'},
  {'7','8','9','C'}, {'*','0','#','D'}
};
static uint32_t ultimo, desde;
static unsigned fila, cantidad;
static char lectura, candidata;
static uint8_t armado;

void Keypad_Init(void)
{
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  GPIO_InitTypeDef io = {0};
  io.Pin = filas[0] | filas[1] | filas[2] | filas[3];
  io.Mode = GPIO_MODE_OUTPUT_OD;
  io.Pull = GPIO_NOPULL;
  io.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_WritePin(GPIOB, io.Pin, GPIO_PIN_SET);
  HAL_GPIO_Init(GPIOB, &io);
  io.Mode = GPIO_MODE_INPUT;
  io.Pull = GPIO_PULLUP;
  io.Pin = columnas[0] | columnas[1] | columnas[2];
  HAL_GPIO_Init(GPIOC, &io);
  io.Pin = columnas[3];
  HAL_GPIO_Init(GPIOD, &io);
  fila = cantidad = 0;
  lectura = candidata = 0;
  armado = 1;
  HAL_GPIO_WritePin(GPIOB, filas[0], GPIO_PIN_RESET);
  ultimo = desde = HAL_GetTick();
}

char Keypad_Poll(uint32_t ahora)
{
  if (ahora == ultimo) return 0;
  ultimo = ahora;
  /* La fila se activó en la llamada anterior. Las demás quedan flotantes. */
  for (unsigned c = 0; c < 4; ++c)
  {
    if (HAL_GPIO_ReadPin(c == 3 ? GPIOD : GPIOC, columnas[c]) == GPIO_PIN_RESET)
    {
      lectura = mapa[fila][c];
      ++cantidad;
    }
  }
  HAL_GPIO_WritePin(GPIOB, filas[fila], GPIO_PIN_SET);
  fila = (fila + 1U) % 4U;
  HAL_GPIO_WritePin(GPIOB, filas[fila], GPIO_PIN_RESET);
  if (fila != 0) return 0;

  if (cantidad > 1) armado = 0;
  char tecla = cantidad == 0 ? 0 : lectura;
  cantidad = 0;
  if (tecla != candidata)
  {
    candidata = tecla;
    desde = ahora;
    return 0;
  }
  if (ahora - desde < 20U) return 0;
  if (!tecla) armado = 1;
  else if (armado)
  {
    armado = 0;
    return tecla;
  }
  return 0;
}
