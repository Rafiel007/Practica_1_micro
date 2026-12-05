#ifndef KEYPAD_H
#define KEYPAD_H
#include <stdint.h>

void Keypad_Init(void);
/* Devuelve una tecla por pulsación estable o cero si no hay evento. */
char Keypad_Poll(uint32_t ahora);
#endif
