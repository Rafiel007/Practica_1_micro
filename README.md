# SonarStep

Sistema de medición ultrasónica y posicionamiento angular para la **NUCLEO-F302R8**. El HC-SR04 mide la distancia, el firmware compensa la velocidad del sonido con la temperatura del NTC y el motor orienta el sensor. El LCD muestra el modo, el ángulo, la distancia y la temperatura.

## Compilación y uso

Abre el proyecto CMake de la carpeta `practica_1_micro_20231728` en STM32CubeIDE, compila y carga el archivo ELF mediante ST-LINK. Abre el puerto serie virtual a **115200 baud, 8N1**, con comandos terminados en Enter.

| Modo | Tecla | Comando | Operación |
|---|---|---|---|
| Manual | A | `MODE MAN` | Introduce un ángulo de 0 a 180 y pulsa `#`, o usa `GOTO 135`. |
| Barrido | B | `MODE SCAN` | Recorre el rango angular. |
| Alarma | C | `MODE ALARM` | Activa el tono y el LED rojo si la distancia cae por debajo del umbral. |
| Falla | B1 o cinco mediciones fallidas consecutivas | `RESET` para salir | Apaga las bobinas y hace parpadear el LED rojo. También se puede salir con `*`. |

En manual, `*` borra el ángulo introducido. Por UART, `MEAS` devuelve una lectura en formato CSV, `TEMP` devuelve temperatura y velocidad del sonido, `STATUS` muestra el estado y `STOP` detiene el movimiento.

## Mapa de pines

Dirección indicada desde el STM32. Los números CN7 y CN10 corresponden al [manual UM1724 de ST](https://www.st.com/resource/en/user_manual/dm00105823.pdf), tabla del conector Morpho para la NUCLEO-F302R8.

| Señal | Pin MCU | Conector | Periférico | Dirección |
|---|---|---|---|---|
| Motor IN1 | PA0 | A0 | GPIO | Salida |
| Motor IN2 | PA1 | A1 | GPIO | Salida |
| Motor IN3 | PB14 | D12 | GPIO | Salida |
| Motor IN4 | PB0 | A3 | GPIO | Salida |
| HC-SR04 TRIG | PA9 | D8 | GPIO | Salida |
| HC-SR04 ECHO | PA8 | D7 | TIM1 TI1 | Entrada |
| Potenciómetro de umbral | PC0 | CN7-38, según puentes de soldadura | ADC1 | Entrada |
| NTC | PA6 | CN10-28 | ADC1 | Entrada |
| Salida de distancia y tono | PA4 | A2 | DAC1 CH1 | Salida |
| B1 | PC13 | Botón USER | GPIO EXTI | Entrada |
| LED rojo | PB5 | D4 | GPIO | Salida |
| LED verde | PA10 | D2 | GPIO | Salida |
| LED amarillo | PC7 | D9 | GPIO | Salida |
| LED integrado | PB13 | D13 | GPIO | Salida |
| UART TX | PA2 | ST-LINK VCP | USART2 | Salida |
| UART RX | PA3 | ST-LINK VCP | USART2 | Entrada |
| Teclado F1 | PB4 | D5 | GPIO | Salida |
| Teclado F2 | PB10 | D6 | GPIO | Salida |
| Teclado F3 | PB6 | D10 | GPIO | Salida |
| Teclado F4 | PB15 | D11 | GPIO | Salida |
| Teclado C1 | PC10 | CN7-1 | GPIO | Entrada |
| Teclado C2 | PC11 | CN7-2 | GPIO | Entrada |
| Teclado C3 | PC12 | CN7-3 | GPIO | Entrada |
| Teclado C4 | PD2 | CN7-4 | GPIO | Entrada |
| LCD RS | PC1 | CN7-36, según puentes de soldadura | GPIO | Salida |
| LCD E | PC2 | CN7-35 | GPIO | Salida |
| LCD D4 | PC3 | CN7-37 | GPIO | Salida |
| LCD D5 | PC4 | CN10-34 | GPIO | Salida |
| LCD D6 | PC5 | CN10-6 | GPIO | Salida |
| LCD D7 | PC6 | CN10-4 | GPIO | Salida |

### Cableado

- Usa tierra común. Alimenta el HC-SR04 a 5 V y conecta ECHO mediante un divisor de 1 kΩ entre ECHO y D7 y 2 kΩ entre D7 y tierra.
- Conecta las fases del motor mediante el ULN2003. Usa una fuente de 5 V apropiada para el motor. En esta versión, IN3 va a D12 y A2 queda reservado al DAC.
- Conecta RW del LCD a tierra y usa un potenciómetro en VO para el contraste. Si el LCD requiere niveles altos superiores a 3,3 V, usa un adaptador de nivel en sus entradas.
- Usa una etapa de alta impedancia entre el DAC y el zumbador. El DAC genera un tono de 1 kHz en alarma y una salida nominal de 10 mV/cm hasta 300 cm.
- CN7-36 y CN7-38 pueden estar conectados a PB9 y PB8 en vez de PC1 y PC0. Comprueba los puentes de soldadura en la placa antes de cablear esos puntos.

## Adaptaciones al enunciado

Esta versión usa STM32 HAL. El NTC se lee por ADC y sustituye el P3T1755, por lo que la implementación no cumple I2C-01. TIM1 captura los flancos de ECHO con resolución de 1 µs y límite de 30 ms. TIM2 genera el tick de 1 ms que controla los pasos del motor. TIM6 marca el ritmo del tono del DAC.
