#ifndef IMU_H
#define IMU_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* MPU-9250/6500 sobre LPI2C0. Detecta 0x68 o 0x69 mediante WHO_AM_I. */
void IMU_Init(void);
void IMU_Task(void);
void IMU_Tick1ms(void);
bool IMU_GetAccelRaw(int16_t *x, int16_t *y, int16_t *z);
bool IMU_GetGyroRaw(int16_t *x, int16_t *y, int16_t *z);
bool IMU_HasError(void);
uint32_t IMU_GetErrorCode(void);
uint8_t IMU_GetErrorStage(void);
uint8_t IMU_GetDeviceAddress(void);
uint8_t IMU_GetWhoAmI(void);

#ifdef __cplusplus
}
#endif

#endif /* IMU_H */
