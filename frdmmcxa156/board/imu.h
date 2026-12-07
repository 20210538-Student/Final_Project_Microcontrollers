#ifndef IMU_H
#define IMU_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* MPU-9250 en LPI2C0, direccion 0x68 (AD0 conectado a GND). */
void IMU_Init(void);
void IMU_Task(void);
void IMU_Tick1ms(void);
bool IMU_GetAccelRaw(int16_t *x, int16_t *y, int16_t *z);
bool IMU_HasError(void);

#ifdef __cplusplus
}
#endif

#endif /* IMU_H */
