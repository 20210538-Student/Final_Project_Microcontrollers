#ifndef MAX7219_H
#define MAX7219_H
#include <stdbool.h>
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
bool MAX7219_Init(void);
void MAX7219_SetTilt(int16_t accelX, int16_t accelY);
void MAX7219_SetMotion(int16_t accelX, int16_t accelY, int16_t gyroX, int16_t gyroY);
void MAX7219_Task(uint32_t nowMs, uint16_t periodMs);
bool MAX7219_IsReady(void);
#ifdef __cplusplus
}
#endif
#endif
