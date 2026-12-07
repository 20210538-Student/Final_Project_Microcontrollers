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
<<<<<<< HEAD
#include "max7219.h"
=======
#include "imu.h"
>>>>>>> B_LPI2C
#include "fsl_lpuart.h"

#include <stdbool.h>
#include <stdint.h>

<<<<<<< HEAD
#define UART_TELEMETRY_PERIOD_MS 1000U
#define UART_LINE_BUFFER_SIZE    32U
=======
#define UART_TELEMETRY_PERIOD_MS 500U
#define UART_ERROR_PERIOD_MS     500U
#define UART_LINE_BUFFER_SIZE    64U
>>>>>>> B_LPI2C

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
    (void)userData;

    if (status == kStatus_LPUART_TxIdle)
        s_uartTxBusy = false;
}

<<<<<<< HEAD
/* Env?a estado SPI y ADC con la transferencia UART no bloqueante existente. */
static bool Uart_TrySendStatus(uint16_t value)
{
    uint8_t reversedDigits[4];
    uint8_t digitCount = 0U;
    uint8_t length = 0U;
    uint16_t remaining = value;
    lpuart_transfer_t transfer;
    const char *spiStatus = MAX7219_IsReady() ? "SPI1:TX_OK ADC:" : "SPI1:TX_ERR ADC:";
    uint8_t index;

    if (s_uartTxBusy)
=======
static void AppendChar(uint8_t *buffer, uint8_t *length, char value)
{
    if (*length < UART_LINE_BUFFER_SIZE)
        buffer[(*length)++] = (uint8_t)value;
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
        AppendChar(buffer, length, (char)digits[--count]);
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
        magnitude = (uint32_t)extended;

    AppendUnsigned(buffer, length, magnitude);
}

static bool Uart_TrySendImu(void)
{
    lpuart_transfer_t transfer;
    int16_t x;
    int16_t y;
    int16_t z;
    uint8_t length = 0U;

    if (s_uartTxBusy)
        return false;

    if (IMU_HasError())
    {
        AppendChar(s_uartLine, &length, 'E');
        AppendChar(s_uartLine, &length, 'R');
        AppendChar(s_uartLine, &length, 'R');
        AppendChar(s_uartLine, &length, ' ');
        AppendChar(s_uartLine, &length, 'P');
        AppendChar(s_uartLine, &length, ':');
        AppendUnsigned(s_uartLine, &length, IMU_GetErrorStage());
        AppendChar(s_uartLine, &length, ' ');
        AppendChar(s_uartLine, &length, 'S');
        AppendChar(s_uartLine, &length, ':');
        AppendUnsigned(s_uartLine, &length, IMU_GetErrorCode());
        AppendChar(s_uartLine, &length, ' ');
        AppendChar(s_uartLine, &length, 'A');
        AppendChar(s_uartLine, &length, ':');
        AppendUnsigned(s_uartLine, &length, IMU_GetDeviceAddress());
        AppendChar(s_uartLine, &length, '\r');
        AppendChar(s_uartLine, &length, '\n');
    }
    else if (IMU_GetAccelRaw(&x, &y, &z))
    {
        AppendChar(s_uartLine, &length, 'I');
        AppendChar(s_uartLine, &length, 'D');
        AppendChar(s_uartLine, &length, ':');
        AppendUnsigned(s_uartLine, &length, IMU_GetWhoAmI());
        AppendChar(s_uartLine, &length, ' ');
        AppendChar(s_uartLine, &length, 'A');
        AppendChar(s_uartLine, &length, ':');
        AppendUnsigned(s_uartLine, &length, IMU_GetDeviceAddress());
        AppendChar(s_uartLine, &length, ' ');
        AppendChar(s_uartLine, &length, 'X');
        AppendChar(s_uartLine, &length, ':');
        AppendSigned(s_uartLine, &length, x);
        AppendChar(s_uartLine, &length, ' ');
        AppendChar(s_uartLine, &length, 'Y');
        AppendChar(s_uartLine, &length, ':');
        AppendSigned(s_uartLine, &length, y);
        AppendChar(s_uartLine, &length, ' ');
        AppendChar(s_uartLine, &length, 'Z');
        AppendChar(s_uartLine, &length, ':');
        AppendSigned(s_uartLine, &length, z);
        AppendChar(s_uartLine, &length, '\r');
        AppendChar(s_uartLine, &length, '\n');
    }
    else
>>>>>>> B_LPI2C
    {
        return false;
    }

<<<<<<< HEAD
    for (index = 0U; spiStatus[index] != '\0'; ++index)
    {
        s_uartLine[length++] = (uint8_t)spiStatus[index];
    }

    do
    {
        reversedDigits[digitCount++] = (uint8_t)('0' + (remaining % 10U));
        remaining /= 10U;
    } while (remaining > 0U);

    while (digitCount > 0U)
    {
        s_uartLine[length++] = reversedDigits[--digitCount];
    }

    s_uartLine[length++] = '\r';
    s_uartLine[length++] = '\n';

    transfer.data = s_uartLine;
    transfer.dataSize = length;

    /* El buffer permanece intacto hasta que finaliza la IRQ de transmisi?n. */
=======
    transfer.data = s_uartLine;
    transfer.dataSize = length;

>>>>>>> B_LPI2C
    s_uartTxBusy = true;
    if (LPUART_TransferSendNonBlocking(LPUART0, &s_uartHandle, &transfer) != kStatus_Success)
    {
        s_uartTxBusy = false;
        return false;
    }

    return true;
}

int main(void)
{
    uint32_t lastSerialMs = 0U;

    BOARD_InitHardware();
    EnableIRQ(CTIMER0_TIMER_IRQN); /* Activar el timebase IRQ usado por ADC y telemetr?a. */
    Potentiometer_Init();
    IMU_Init();
    LPUART_TransferCreateHandle(LPUART0, &s_uartHandle, UartTxCallback, NULL);
    (void)MAX7219_Init();

    while (1)
    {
        uint32_t now;
        uint32_t serialPeriod;

        Potentiometer_Task();
        IMU_Task();
        now = s_milliseconds;
        serialPeriod = IMU_HasError() ? UART_ERROR_PERIOD_MS : UART_TELEMETRY_PERIOD_MS;

<<<<<<< HEAD
        /* La animaci?n se agenda con CTIMER; no hay delay ni bucle de espera. */
        MAX7219_Task(now);

        if ((uint32_t)(now - lastSerialMs) >= UART_TELEMETRY_PERIOD_MS)
        {
            if (Uart_TrySendStatus(s_potentiometerRaw))
            {
=======
        if ((uint32_t)(now - lastSerialMs) >= serialPeriod)
        {
            if (Uart_TrySendImu())
>>>>>>> B_LPI2C
                lastSerialMs = now;
        }
    }
}
