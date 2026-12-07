#include "max7219.h"
#include "peripherals.h"
#include "fsl_lpspi.h"

#define MAX7219_REG_DECODE       0x09U
#define MAX7219_REG_INTENSITY    0x0AU
#define MAX7219_REG_SCAN_LIMIT   0x0BU
#define MAX7219_REG_SHUTDOWN     0x0CU
#define MAX7219_REG_DISPLAY_TEST 0x0FU
#define MAX7219_REG_DIGIT0       0x01U
#define MAX7219_ROWS             8U
#define MAX7219_COLUMNS          8U
#define MAX7219_PIXEL_COUNT      (MAX7219_ROWS * MAX7219_COLUMNS)
#define MAX7219_FRAME_PERIOD_MS  150U

static bool s_ready;
static uint32_t s_lastFrameMs;
static uint8_t s_position;
static int8_t s_direction;

static bool MAX7219_WriteRegister(uint8_t address, uint8_t value)
{
    uint8_t bytes[2] = {address, value};
    lpspi_transfer_t transfer = {0};

    transfer.txData = bytes;
    transfer.rxData = NULL;
    transfer.dataSize = sizeof(bytes);
    transfer.configFlags = kLPSPI_MasterPcs0 | kLPSPI_MasterPcsContinuous;
    return LPSPI_MasterTransferBlocking(LPSPI1_PERIPHERAL, &transfer) == kStatus_Success;
}

bool MAX7219_Init(void)
{
    uint8_t row;

    s_ready = false;
    s_position = 0U;
    s_direction = 1;

    if (!MAX7219_WriteRegister(MAX7219_REG_DISPLAY_TEST, 0U) ||
        !MAX7219_WriteRegister(MAX7219_REG_SHUTDOWN, 0U) ||
        !MAX7219_WriteRegister(MAX7219_REG_DECODE, 0U) ||
        !MAX7219_WriteRegister(MAX7219_REG_SCAN_LIMIT, 7U) ||
        !MAX7219_WriteRegister(MAX7219_REG_INTENSITY, 2U))
    {
        return false;
    }

    for (row = 0U; row < MAX7219_ROWS; ++row)
    {
        if (!MAX7219_WriteRegister((uint8_t)(MAX7219_REG_DIGIT0 + row), 0U))
        {
            return false;
        }
    }

    s_ready = MAX7219_WriteRegister(MAX7219_REG_SHUTDOWN, 1U);
    return s_ready;
}

void MAX7219_Task(uint32_t nowMs)
{
    uint8_t row;
    uint8_t pixelRow;
    uint8_t pixelColumn;
    uint8_t pixelMask;

    if (!s_ready || ((uint32_t)(nowMs - s_lastFrameMs) < MAX7219_FRAME_PERIOD_MS))
    {
        return;
    }

    s_lastFrameMs = nowMs;
    pixelRow = (uint8_t)(s_position / MAX7219_COLUMNS);
    pixelColumn = (uint8_t)(s_position % MAX7219_COLUMNS);

    /* Recorre las filas en zigzag, de arriba abajo; luego vuelve por el camino. */
    if ((pixelRow & 0x01U) != 0U)
    {
        pixelColumn = (uint8_t)((MAX7219_COLUMNS - 1U) - pixelColumn);
    }
    pixelMask = (uint8_t)(1U << pixelColumn);

    for (row = 0U; row < MAX7219_ROWS; ++row)
    {
        const uint8_t rowData = (row == pixelRow) ? pixelMask : 0U;
        if (!MAX7219_WriteRegister((uint8_t)(MAX7219_REG_DIGIT0 + row), rowData))
        {
            s_ready = false;
            return;
        }
    }

    if (s_direction > 0)
    {
        if (s_position == (MAX7219_PIXEL_COUNT - 1U))
        {
            s_direction = -1;
            --s_position;
        }
        else
        {
            ++s_position;
        }
    }
    else if (s_position == 0U)
    {
        s_direction = 1;
        ++s_position;
    }
    else
    {
        --s_position;
    }
}

bool MAX7219_IsReady(void)
{
    return s_ready;
}
