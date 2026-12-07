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
#include "fsl_lpuart.h"

#include <stdbool.h>
#include <stdint.h>

#define UART_TELEMETRY_PERIOD_MS 1000U
#define UART_LINE_BUFFER_SIZE    32U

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
    {
        return false;
    }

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
    LPUART_TransferCreateHandle(LPUART0, &s_uartHandle, UartTxCallback, NULL);
    (void)MAX7219_Init();

    while (1)
    {
        uint32_t now;

        Potentiometer_Task();
        s_potentiometerRaw = Potentiometer_GetRaw();
        now = s_milliseconds;

        /* La animaci?n se agenda con CTIMER; no hay delay ni bucle de espera. */
        MAX7219_Task(now);

        if ((uint32_t)(now - lastSerialMs) >= UART_TELEMETRY_PERIOD_MS)
        {
            if (Uart_TrySendStatus(s_potentiometerRaw))
            {
                lastSerialMs = now;
            }
        }
    }
}
