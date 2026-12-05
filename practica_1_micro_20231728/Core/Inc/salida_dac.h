#ifndef SALIDA_DAC_H
#define SALIDA_DAC_H
#include <stdint.h>
void SalidaDAC_Init(void);
void SalidaDAC_Actualizar(float cm, uint8_t alarma);
#endif
