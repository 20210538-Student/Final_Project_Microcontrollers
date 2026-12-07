#ifndef MAX7219_H
#define MAX7219_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Inicializa el MAX7219 por LPSPI1 (PCS0, 500 kHz, modo 0). */
bool MAX7219_Init(void);

/* Avanza la animaci?n sin usar retardos ni esperar en el bucle principal. */
void MAX7219_Task(uint32_t nowMs);

/* Estado del controlador SPI: las transferencias recientes finalizaron bien. */
bool MAX7219_IsReady(void);

#ifdef __cplusplus
}
#endif

#endif /* MAX7219_H */
