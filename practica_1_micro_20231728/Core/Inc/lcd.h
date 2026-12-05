#ifndef SONAR_LCD_H
#define SONAR_LCD_H
#include <stdint.h>
void LCD_Init(void);
void LCD_Actualizar(uint32_t ahora, const char *modo, float angulo,
                    float distancia, float temperatura);
#endif
