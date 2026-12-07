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
#include "fsl_lpuart.h"

#include <stdbool.h>
#include <stdint.h>

#define UART_TELEMETRY_PERIOD_MS 1000U
#define UART_LINE_BUFFER_SIZE    10U

static volatile uint32_t s_milliseconds;
static volatile bool s_uartTxBusy;
static volatile uint16_t s_potentiometerRaw;
static lpuart_handle_t s_uartHandle;
static uint8_t s_uartLine[UART_LINE_BUFFER_SIZE];

/* CTIMER0 llama este callback cada 1 ms. */
void CTIMER0_TimebaseCB(uint32_t flags)
{
    (void)flags;
    ++s_milliseconds;
    Potentiometer_Tick1ms();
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
    {
        s_uartTxBusy = false;
    }
}

/* Prepara "ADC:0..4095\r\n" y lo transmite mediante la IRQ de LPUART0. */
static bool Uart_TrySendAdc(uint16_t value)
{
    uint8_t reversedDigits[4];
    uint8_t digitCount = 0U;
    uint8_t length = 0U;
    uint16_t remaining = value;
    lpuart_transfer_t transfer;

    if (s_uartTxBusy || !Potentiometer_IsReady())
    {
        return false;
    }

    s_uartLine[length++] = 'A';
    s_uartLine[length++] = 'D';
    s_uartLine[length++] = 'C';
    s_uartLine[length++] = ':';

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

    /* Marcar ocupado antes de habilitar TX IRQ evita una carrera con el callback. */
    s_uartTxBusy = true;
    if (LPUART_TransferSendNonBlocking(LPUART0, &s_uartHandle, &transfer) != kStatus_Success)
    {
        s_uartTxBusy = false;
        return false;
    }

    return true;
}

/*!
 * @brief Main function
 */
int main(void)
{
    uint32_t lastSerialMs = 0U;

    BOARD_InitHardware();
    Potentiometer_Init();
    LPUART_TransferCreateHandle(LPUART0, &s_uartHandle, UartTxCallback, NULL);

    while (1)
    {
        uint32_t now;

        Potentiometer_Task();
        s_potentiometerRaw = Potentiometer_GetRaw();
        now = s_milliseconds;

        if ((uint32_t)(now - lastSerialMs) >= UART_TELEMETRY_PERIOD_MS)
        {
            if (Uart_TrySendAdc(s_potentiometerRaw))
            {
                lastSerialMs = now;
            }
        }
    }
}