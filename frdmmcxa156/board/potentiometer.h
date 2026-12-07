#ifndef POTENTIOMETER_H
#define POTENTIOMETER_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ADC1 debe estar inicializado previamente por BOARD_InitHardware(). */
void Potentiometer_Init(void);

/* Inicia conversiones periódicas sin bloquear; llamar continuamente desde main. */
void Potentiometer_Task(void);

/* Invocar desde el callback de CTIMER0 configurado a 1 ms. */
void Potentiometer_Tick1ms(void);

/* Última lectura promediada: 0..4095. */
uint16_t Potentiometer_GetRaw(void);

/* Última lectura convertida a porcentaje: 0..100. */
uint8_t Potentiometer_GetPercent(void);

/* Indica si ya se completó el primer promedio. */
bool Potentiometer_IsReady(void);

#ifdef __cplusplus
}
#endif

#endif /* POTENTIOMETER_H */