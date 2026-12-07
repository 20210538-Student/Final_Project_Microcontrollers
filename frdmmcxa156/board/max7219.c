#include "max7219.h"
#include "peripherals.h"
#include "fsl_lpspi.h"
#define MAX7219_REG_DECODE 0x09U
#define MAX7219_REG_INTENSITY 0x0AU
#define MAX7219_REG_SCAN_LIMIT 0x0BU
#define MAX7219_REG_SHUTDOWN 0x0CU
#define MAX7219_REG_DISPLAY_TEST 0x0FU
#define MAX7219_REG_DIGIT0 0x01U
#define MAX7219_ROWS 8U
#define MAX7219_COLUMNS 8U
#define MAX7219_ACCEL_DEADZONE 2500
#define MAX7219_RIPPLE_RAW 2200
static bool s_ready;
static uint32_t s_lastFrameMs;
static uint8_t s_wavePhase;
static int16_t s_accelX, s_accelY;
static const int8_t s_wave[8] = {0, 1, 2, 1, 0, -1, -2, -1};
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
    s_ready = false; s_lastFrameMs = 0U; s_wavePhase = 0U; s_accelX = 0; s_accelY = 0;
    if (!MAX7219_WriteRegister(MAX7219_REG_DISPLAY_TEST, 0U) ||
        !MAX7219_WriteRegister(MAX7219_REG_SHUTDOWN, 0U) ||
        !MAX7219_WriteRegister(MAX7219_REG_DECODE, 0U) ||
        !MAX7219_WriteRegister(MAX7219_REG_SCAN_LIMIT, 7U) ||
        !MAX7219_WriteRegister(MAX7219_REG_INTENSITY, 2U)) return false;
    for (row = 0U; row < MAX7219_ROWS; ++row)
        if (!MAX7219_WriteRegister((uint8_t)(MAX7219_REG_DIGIT0 + row), 0U)) return false;
    s_ready = MAX7219_WriteRegister(MAX7219_REG_SHUTDOWN, 1U);
    return s_ready;
}
void MAX7219_SetTilt(int16_t accelX, int16_t accelY)
{
    s_accelX = accelX;
    s_accelY = accelY;
}
void MAX7219_Task(uint32_t nowMs, uint16_t periodMs)
{
    const uint8_t defaultSurfaceRow = 4U;
    uint8_t row;
    int32_t magnitude = (s_accelX < 0 ? -(int32_t)s_accelX : s_accelX) +
                        (s_accelY < 0 ? -(int32_t)s_accelY : s_accelY);
    if (!s_ready) return;
    if (periodMs < 20U) periodMs = 20U;
    if ((uint32_t)(nowMs - s_lastFrameMs) < periodMs) return;
    s_lastFrameMs = nowMs;
    s_wavePhase = (uint8_t)((s_wavePhase + 1U) & 7U);
    for (row = 0U; row < MAX7219_ROWS; ++row)
    {
        uint8_t column, rowData = 0U;
        for (column = 0U; column < MAX7219_COLUMNS; ++column)
        {
            int32_t wave = (int32_t)s_wave[(column + s_wavePhase) & 7U] * MAX7219_RIPPLE_RAW;
            bool pixelOn;
            if (magnitude < MAX7219_ACCEL_DEADZONE)
            {
                int32_t surface = ((int32_t)defaultSurfaceRow * 2 - 7) * 1024 + wave;
                int32_t pixel = ((int32_t)row * 2 - 7) * 1024;
                pixelOn = pixel >= surface;
            }
            else
            {
                int32_t projection = (int32_t)s_accelX * ((int32_t)column * 2 - 7) +
                                     (int32_t)s_accelY * ((int32_t)row * 2 - 7);
                pixelOn = projection >= wave;
            }
            if (pixelOn) rowData |= (uint8_t)(1U << column);
        }
        if (!MAX7219_WriteRegister((uint8_t)(MAX7219_REG_DIGIT0 + row), rowData))
        {
            s_ready = false;
            return;
        }
    }
}
bool MAX7219_IsReady(void) { return s_ready; }
