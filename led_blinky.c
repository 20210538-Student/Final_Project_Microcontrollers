/*
 * Copyright 2019 NXP
 * All rights reserved.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */
#include "board.h"
#include "app.h"
#include "peripherals.h"
#include "potentiometer.h"
#include "max7219.h"
#include "imu.h"
#include "fsl_lpuart.h"

#include <stdbool.h>
#include <stdint.h>

#define UART_TELEMETRY_PERIOD_MS 500U
#define UART_ERROR_PERIOD_MS     500U
#define UART_LINE_BUFFER_SIZE    96U
#define POT_ADC_MAX              4095U
#define MATRIX_PERIOD_SLOW_MS    300U
#define MATRIX_PERIOD_FAST_MS    40U

static volatile uint32_t s_milliseconds;
static volatile bool s_uartTxBusy;
static lpuart_handle_t s_uartHandle;
static uint8_t s_uartLine[UART_LINE_BUFFER_SIZE];

void CTIMER0_TimebaseCB(uint32_t flags)
{
    (void)flags;
    ++s_milliseconds;
    Potentiometer_Tick1ms();
    IMU_Tick1ms();
}

static void UartTxCallback(LPUART_Type *base,
                           lpuart_handle_t *handle,
                           status_t status,
                           void *userData)
{
    (void)base;
    (void)handle;
    (void)status;
    (void)userData;
    s_uartTxBusy = false;
}

static void AppendChar(uint8_t *buffer, uint8_t *length, char value)
{
    if (*length < UART_LINE_BUFFER_SIZE)
    {
        buffer[(*length)++] = (uint8_t)value;
    }
}

static void AppendString(uint8_t *buffer, uint8_t *length, const char *value)
{
    while ((*value != '\0') && (*length < UART_LINE_BUFFER_SIZE))
    {
        buffer[(*length)++] = (uint8_t)*value++;
    }
}

static void AppendUnsigned(uint8_t *buffer, uint8_t *length, uint32_t value)
{
    uint8_t digits[10];
    uint8_t count = 0U;

    do
    {
        digits[count++] = (uint8_t)('0' + (value % 10U));
        value /= 10U;
    } while ((value > 0U) && (count < sizeof(digits)));

    while (count > 0U)
    {
        AppendChar(buffer, length, (char)digits[--count]);
    }
}

static void AppendSigned(uint8_t *buffer, uint8_t *length, int16_t value)
{
    int32_t extended = value;
    uint32_t magnitude;

    if (extended < 0)
    {
        AppendChar(buffer, length, '-');
        magnitude = (uint32_t)(-extended);
    }
    else
    {
        magnitude = (uint32_t)extended;
    }

    AppendUnsigned(buffer, length, magnitude);
}

static uint16_t MatrixPeriodFromPot(void)
{
    uint32_t raw = Potentiometer_GetRaw();

    if (raw > POT_ADC_MAX)
    {
        raw = POT_ADC_MAX;
    }

    return (uint16_t)(MATRIX_PERIOD_SLOW_MS -
                      ((raw * (MATRIX_PERIOD_SLOW_MS - MATRIX_PERIOD_FAST_MS)) / POT_ADC_MAX));
}

/* Formatea en RAM y env?a mediante la transferencia UART no bloqueante. */
static bool Uart_TrySendTelemetry(void)
{
    lpuart_transfer_t transfer;
    int16_t x;
    int16_t y;
    int16_t z;
    uint8_t length = 0U;
    uint16_t adc = Potentiometer_GetRaw();
    uint16_t matrixPeriod = MatrixPeriodFromPot();

    if (s_uartTxBusy)
    {
        return false;
    }

    if (IMU_HasError())
    {
        AppendString(s_uartLine, &length, "IMU:ERR P:");
        AppendUnsigned(s_uartLine, &length, IMU_GetErrorStage());
        AppendString(s_uartLine, &length, " S:");
        AppendUnsigned(s_uartLine, &length, IMU_GetErrorCode());
        AppendString(s_uartLine, &length, " A:");
        AppendUnsigned(s_uartLine, &length, IMU_GetDeviceAddress());
    }
    else if (IMU_GetAccelRaw(&x, &y, &z))
    {
        AppendString(s_uartLine, &length, "IMU X:");
        AppendSigned(s_uartLine, &length, x);
        AppendString(s_uartLine, &length, " Y:");
        AppendSigned(s_uartLine, &length, y);
        AppendString(s_uartLine, &length, " Z:");
        AppendSigned(s_uartLine, &length, z);
    }
    else
    {
        AppendString(s_uartLine, &length, "IMU:WAIT");
    }

    AppendString(s_uartLine, &length, " ADC:");
    AppendUnsigned(s_uartLine, &length, adc);
    AppendString(s_uartLine, &length, " MATRIX_MS:");
    AppendUnsigned(s_uartLine, &length, matrixPeriod);
    AppendString(s_uartLine, &length, MAX7219_IsReady() ? " SPI:OK\r\n" : " SPI:ERR\r\n");

    transfer.data = s_uartLine;
    transfer.dataSize = length;

    s_uartTxBusy = true;
    if (LPUART_TransferSendNonBlocking(LPUART0, &s_uartHandle, &transfer) != kStatus_Success)
    {
        s_uartTxBusy = false;
        return false;
    }

    return true;
}

void LPUART0_IRQHandler(void)
{
    LPUART_TransferHandleIRQ(LPUART0, &s_uartHandle);
}

int main(void)
{
    uint32_t lastSerialMs = 0U;

    BOARD_InitHardware();
    EnableIRQ(CTIMER0_TIMER_IRQN);

    Potentiometer_Init();
    IMU_Init();
    LPUART_TransferCreateHandle(LPUART0, &s_uartHandle, UartTxCallback, NULL);
    (void)MAX7219_Init();

    while (1)
    {
        uint32_t now;
        uint32_t serialPeriod;
        int16_t x;
        int16_t y;
        int16_t z;
        int16_t gyroX;
        int16_t gyroY;
        int16_t gyroZ;
        Potentiometer_Task();
        IMU_Task();
        now = s_milliseconds;

        if (!IMU_HasError() && IMU_GetAccelRaw(&x, &y, &z) && IMU_GetGyroRaw(&gyroX, &gyroY, &gyroZ))
        {
            MAX7219_SetMotion(x, y, gyroX, gyroY);
            MAX7219_Task(now, MatrixPeriodFromPot());
        }

        serialPeriod = IMU_HasError() ? UART_ERROR_PERIOD_MS : UART_TELEMETRY_PERIOD_MS;
        if ((uint32_t)(now - lastSerialMs) >= serialPeriod)
        {
            if (Uart_TrySendTelemetry())
            {
                lastSerialMs = now;
            }
        }
    }
}
