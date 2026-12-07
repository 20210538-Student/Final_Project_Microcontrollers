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
#define MAX7219_TILT_DEADZONE    500
#define MAX7219_INITIAL_FILL_ROWS 3U
#define MAX7219_GRAVITY_BIAS    4096
#define MAX7219_ACCEL_DIVISOR   32
#define MAX7219_DRAG_Q8         220
#define MAX7219_VELOCITY_LIMIT  768
#define MAX7219_MOVE_THRESHOLD  128
#define MAX7219_MOVES_PER_FRAME 8U

static bool s_ready;
static bool s_referenceReady;
static bool s_inputReady;
static uint32_t s_lastFrameMs;
static uint8_t s_fluidFrameParity;

static int16_t s_referenceX, s_referenceY;
static int16_t s_lastInputX, s_lastInputY;
static int32_t s_targetX, s_targetY;
static int32_t s_tiltX, s_tiltY;
static uint8_t s_fluidRows[MAX7219_ROWS];
static int16_t s_velocityX[MAX7219_ROWS][MAX7219_COLUMNS];
static int16_t s_velocityY[MAX7219_ROWS][MAX7219_COLUMNS];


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
    uint8_t column;

    s_ready = false;
    s_referenceReady = false;
    s_inputReady = false;
    s_lastFrameMs = 0U;
    s_fluidFrameParity = 0U;

    s_referenceX = 0;
    s_referenceY = 0;
    s_lastInputX = 0;
    s_lastInputY = 0;
    s_targetX = 0;
    s_targetY = 0;
    s_tiltX = 0;
    s_tiltY = 0;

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
        s_fluidRows[row] = (row >= (MAX7219_ROWS - MAX7219_INITIAL_FILL_ROWS)) ? 0xFFU : 0U;
        for (column = 0U; column < MAX7219_COLUMNS; ++column)
        {
            s_velocityX[row][column] = 0;
            s_velocityY[row][column] = 0;
        }
        if (!MAX7219_WriteRegister((uint8_t)(MAX7219_REG_DIGIT0 + row), 0U))
        {
            return false;
        }
    }

    s_ready = MAX7219_WriteRegister(MAX7219_REG_SHUTDOWN, 1U);
    return s_ready;
}

void MAX7219_SetTilt(int16_t accelX, int16_t accelY)
{
    int32_t deltaX;
    int32_t deltaY;

    if (!s_referenceReady)
    {
        /* La postura de encendido es la referencia nivelada. */
        s_referenceX = accelX;
        s_referenceY = accelY;
        s_referenceReady = true;
        s_lastInputX = accelX;
        s_lastInputY = accelY;
        s_inputReady = true;
        return;
    }

    /* El IMU entrega muestras cada 100 ms; no reprocesar la misma muestra del main. */
    if (s_inputReady && (accelX == s_lastInputX) && (accelY == s_lastInputY))
    {
        return;
    }
    s_lastInputX = accelX;
    s_lastInputY = accelY;
    s_inputReady = true;

    /* X conserva su sentido; Y se invierte porque el modulo esta montado de cabeza. */
    deltaX = (int32_t)s_referenceX - accelX;
    deltaY = (int32_t)accelY - s_referenceY;

    /* Filtrado aplicado una vez por muestra nueva, no en cada vuelta del while. */
    s_targetX = deltaX;
    s_targetY = deltaY;
    s_tiltX += (s_targetX - s_tiltX) / 2;
    s_tiltY += (s_targetY - s_tiltY) / 2;

    if ((s_tiltX > -MAX7219_TILT_DEADZONE) && (s_tiltX < MAX7219_TILT_DEADZONE))
    {
        s_tiltX = 0;
    }
    if ((s_tiltY > -MAX7219_TILT_DEADZONE) && (s_tiltY < MAX7219_TILT_DEADZONE))
    {
        s_tiltY = 0;
    }
}

static uint8_t MAX7219_CountNeighbors(const uint8_t rows[MAX7219_ROWS], int8_t row, int8_t column)
{
    int8_t rowOffset;
    int8_t columnOffset;
    uint8_t count = 0U;

    for (rowOffset = -1; rowOffset <= 1; ++rowOffset)
    {
        for (columnOffset = -1; columnOffset <= 1; ++columnOffset)
        {
            int8_t neighborRow;
            int8_t neighborColumn;

            if ((rowOffset == 0) && (columnOffset == 0)) continue;
            neighborRow = row + rowOffset;
            neighborColumn = column + columnOffset;
            if ((neighborRow < 0) || (neighborRow >= MAX7219_ROWS) ||
                (neighborColumn < 0) || (neighborColumn >= MAX7219_COLUMNS)) continue;
            if ((rows[(uint8_t)neighborRow] & (uint8_t)(1U << (uint8_t)neighborColumn)) != 0U)
            {
                ++count;
            }
        }
    }

    return count;
}

void MAX7219_Task(uint32_t nowMs, uint16_t periodMs)
{
    uint8_t nextRows[MAX7219_ROWS];
    uint8_t physicalRows[MAX7219_ROWS] = {0U};
    int16_t nextVelocityX[MAX7219_ROWS][MAX7219_COLUMNS] = {{0}};
    int16_t nextVelocityY[MAX7219_ROWS][MAX7219_COLUMNS] = {{0}};
    static const int8_t directionX[8] = {0, 1, -1, 0, 1, -1, 1, -1};
    static const int8_t directionY[8] = {1, 0, 0, -1, 1, 1, -1, -1};
    int32_t gravityX;
    int32_t gravityY;
    int32_t accelX;
    int32_t accelY;
    int8_t rowStart;
    int8_t rowEnd;
    int8_t rowStep;
    int8_t columnStart;
    int8_t columnEnd;
    int8_t columnStep;
    uint8_t row;
    uint8_t movedCount = 0U;

    if (!s_ready || !s_referenceReady) return;
    if (periodMs < 20U) periodMs = 20U;
    if ((uint32_t)(nowMs - s_lastFrameMs) < periodMs) return;
    s_lastFrameMs = nowMs;
    s_fluidFrameParity ^= 1U;

    /* La gravedad de pantalla combina la inclinacion X/Y con el reposo hacia abajo. */
    gravityX = s_tiltY;
    gravityY = MAX7219_GRAVITY_BIAS + s_tiltX;
    if (gravityX > 16384) gravityX = 16384;
    if (gravityX < -16384) gravityX = -16384;
    if (gravityY > 16384) gravityY = 16384;
    if (gravityY < -16384) gravityY = -16384;
    accelX = gravityX / MAX7219_ACCEL_DIVISOR;
    accelY = gravityY / MAX7219_ACCEL_DIVISOR;

    for (row = 0U; row < MAX7219_ROWS; ++row)
    {
        nextRows[row] = s_fluidRows[row];
    }

    /* Barrido corriente abajo; alternar empates reduce el sesgo de escaneo. */
    rowStart = (accelY >= 0) ? (MAX7219_ROWS - 1) : 0;
    rowEnd = (accelY >= 0) ? -1 : MAX7219_ROWS;
    rowStep = (accelY >= 0) ? -1 : 1;
    if (accelX > 0)
    {
        columnStart = MAX7219_COLUMNS - 1;
        columnEnd = -1;
        columnStep = -1;
    }
    else if (accelX < 0)
    {
        columnStart = 0;
        columnEnd = MAX7219_COLUMNS;
        columnStep = 1;
    }
    else if (s_fluidFrameParity != 0U)
    {
        columnStart = MAX7219_COLUMNS - 1;
        columnEnd = -1;
        columnStep = -1;
    }
    else
    {
        columnStart = 0;
        columnEnd = MAX7219_COLUMNS;
        columnStep = 1;
    }

    {
        int8_t currentRow;
        for (currentRow = rowStart; currentRow != rowEnd; currentRow += rowStep)
        {
            int8_t currentColumn;
            for (currentColumn = columnStart; currentColumn != columnEnd; currentColumn += columnStep)
            {
                uint8_t sourceRow = (uint8_t)currentRow;
                uint8_t sourceColumn = (uint8_t)currentColumn;
                int32_t velocityX;
                int32_t velocityY;
                int16_t bestScore = 0;
                int8_t bestDirection = -1;
                uint8_t directionOffset;

                if ((s_fluidRows[sourceRow] & (uint8_t)(1U << sourceColumn)) == 0U) continue;

                velocityX = ((int32_t)s_velocityX[sourceRow][sourceColumn] * MAX7219_DRAG_Q8) / 256 + accelX;
                velocityY = ((int32_t)s_velocityY[sourceRow][sourceColumn] * MAX7219_DRAG_Q8) / 256 + accelY;
                if (velocityX > MAX7219_VELOCITY_LIMIT) velocityX = MAX7219_VELOCITY_LIMIT;
                if (velocityX < -MAX7219_VELOCITY_LIMIT) velocityX = -MAX7219_VELOCITY_LIMIT;
                if (velocityY > MAX7219_VELOCITY_LIMIT) velocityY = MAX7219_VELOCITY_LIMIT;
                if (velocityY < -MAX7219_VELOCITY_LIMIT) velocityY = -MAX7219_VELOCITY_LIMIT;

                for (directionOffset = 0U; directionOffset < 8U; ++directionOffset)
                {
                    uint8_t direction = (uint8_t)((directionOffset + s_fluidFrameParity * 4U) & 7U);
                    int8_t destinationRow = (int8_t)sourceRow + directionY[direction];
                    int8_t destinationColumn = (int8_t)sourceColumn + directionX[direction];
                    int32_t projection;
                    int32_t score;
                    uint8_t destinationNeighbors;
                    uint8_t sourceNeighbors;

                    if ((destinationRow < 0) || (destinationRow >= MAX7219_ROWS) ||
                        (destinationColumn < 0) || (destinationColumn >= MAX7219_COLUMNS)) continue;
                    if ((nextRows[(uint8_t)destinationRow] &
                         (uint8_t)(1U << (uint8_t)destinationColumn)) != 0U) continue;

                    projection = (velocityX * directionX[direction]) + (velocityY * directionY[direction]);
                    if (projection <= 0) continue;
                    sourceNeighbors = MAX7219_CountNeighbors(nextRows, (int8_t)sourceRow, (int8_t)sourceColumn);

                    destinationNeighbors = MAX7219_CountNeighbors(nextRows, destinationRow, destinationColumn);
                    /* El origen cuenta como vecino del destino, pero desaparece al mover la gota. */
                    if (destinationNeighbors > 0U) --destinationNeighbors;
                    if (destinationNeighbors == 0U) continue;

                    /* La cohesion favorece que las gotas se junten; la gravedad decide el sentido. */
                    score = projection +
                            (((int32_t)destinationNeighbors - (int32_t)sourceNeighbors) * 96);
                    if (score > bestScore)
                    {
                        bestScore = (int16_t)score;
                        bestDirection = (int8_t)direction;
                    }
                }

                if ((bestDirection >= 0) &&
                    (bestScore > MAX7219_MOVE_THRESHOLD) &&
                    (movedCount < MAX7219_MOVES_PER_FRAME))
                {
                    int8_t destinationRow = (int8_t)sourceRow + directionY[(uint8_t)bestDirection];
                    int8_t destinationColumn = (int8_t)sourceColumn + directionX[(uint8_t)bestDirection];
                    nextRows[sourceRow] &= (uint8_t)~(1U << sourceColumn);
                    nextRows[(uint8_t)destinationRow] |= (uint8_t)(1U << (uint8_t)destinationColumn);
                    nextVelocityX[(uint8_t)destinationRow][(uint8_t)destinationColumn] = (int16_t)(velocityX * 3 / 4);
                    nextVelocityY[(uint8_t)destinationRow][(uint8_t)destinationColumn] = (int16_t)(velocityY * 3 / 4);
                    ++movedCount;
                }
                else
                {
                    nextVelocityX[sourceRow][sourceColumn] = (int16_t)(velocityX * 3 / 4);
                    nextVelocityY[sourceRow][sourceColumn] = (int16_t)(velocityY * 3 / 4);
                }
            }
        }
    }

    for (row = 0U; row < MAX7219_ROWS; ++row)
    {
        uint8_t column;
        s_fluidRows[row] = nextRows[row];
        for (column = 0U; column < MAX7219_COLUMNS; ++column)
        {
            s_velocityX[row][column] = nextVelocityX[row][column];
            s_velocityY[row][column] = nextVelocityY[row][column];
            if ((s_fluidRows[row] & (uint8_t)(1U << column)) != 0U)
            {
                physicalRows[column] |= (uint8_t)(1U << (MAX7219_ROWS - 1U - row));
            }
        }
    }

    for (row = 0U; row < MAX7219_ROWS; ++row)
    {
        if (!MAX7219_WriteRegister((uint8_t)(MAX7219_REG_DIGIT0 + row), physicalRows[row]))
        {
            s_ready = false;
            return;
        }
    }
}
bool MAX7219_IsReady(void)
{
    return s_ready;
}
