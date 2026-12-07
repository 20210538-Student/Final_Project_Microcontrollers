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
#define MAX7219_TILT_DEADZONE    120
#define MAX7219_REFERENCE_ACCEL_X (-405)
#define MAX7219_REFERENCE_ACCEL_Y 70
#define MAX7219_INITIAL_FILL_ROWS 3U
#define MAX7219_GRAVITY_BIAS    4096
#define MAX7219_ACCEL_DIVISOR   20
#define MAX7219_GYRO_DEADZONE    300
#define MAX7219_GYRO_DIVISOR    16
#define MAX7219_ACCEL_LIMIT       1024
#define MAX7219_MOVE_THRESHOLD 24
#define MAX7219_FLOW_LIMIT         512
#define MAX7219_GYRO_IMPULSE_DIVISOR 64
#define MAX7219_WAVE_STEP_MS 120U
#define MAX7219_FLOW_TIME_MS 800U

static bool s_ready;
static bool s_referenceReady;
static bool s_inputReady;
static uint32_t s_lastFrameMs;
static uint32_t s_lastWaveMs;
static uint8_t s_wavePhase;

static int16_t s_referenceX, s_referenceY;
static int16_t s_referenceGyroX, s_referenceGyroY;
static int16_t s_lastGyroX, s_lastGyroY;
static int16_t s_lastInputX, s_lastInputY;
static int32_t s_targetX, s_targetY;
static int32_t s_tiltX, s_tiltY;
static int32_t s_spinX, s_spinY;
static int32_t s_flowX, s_flowY;
static uint8_t s_fluidRows[MAX7219_ROWS];
static uint8_t s_displayRows[MAX7219_ROWS];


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
    s_referenceReady = false;
    s_inputReady = false;
    s_lastFrameMs = 0U;
    s_lastWaveMs = 0U;
    s_wavePhase = 0U;

    s_referenceX = MAX7219_REFERENCE_ACCEL_X;
    s_referenceY = MAX7219_REFERENCE_ACCEL_Y;
    s_referenceGyroX = 0;
    s_referenceGyroY = 0;
    s_lastGyroX = 0;
    s_lastGyroY = 0;
    s_lastInputX = 0;
    s_lastInputY = 0;
    s_targetX = 0;
    s_targetY = 0;
    s_tiltX = 0;
    s_tiltY = 0;
    s_spinX = 0;
    s_spinY = 0;
    s_flowX = 0;
    s_flowY = 0;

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
        s_displayRows[row] = 0U;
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
    MAX7219_SetMotion(accelX, accelY, 0, 0);
}

void MAX7219_SetMotion(int16_t accelX, int16_t accelY, int16_t gyroX, int16_t gyroY)
{
    int32_t deltaX;
    int32_t deltaY;
    int32_t spinDeltaX;
    int32_t spinDeltaY;

    if (!s_referenceReady)
    {
        s_referenceGyroX = gyroX;
        s_referenceGyroY = gyroY;
        s_referenceReady = true;
        s_lastInputX = accelX;
        s_lastInputY = accelY;
        s_lastGyroX = gyroX;
        s_lastGyroY = gyroY;
        s_inputReady = true;
        return;
    }

    if (s_inputReady && (accelX == s_lastInputX) && (accelY == s_lastInputY) &&
        (gyroX == s_lastGyroX) && (gyroY == s_lastGyroY)) return;
    s_lastInputX = accelX;
    s_lastInputY = accelY;
    s_lastGyroX = gyroX;
    s_lastGyroY = gyroY;
    s_inputReady = true;

    /* Se conserva la calibración de ejes que ya dio el sentido correcto. */
    deltaX = (int32_t)s_referenceX - accelX;
    deltaY = (int32_t)accelY - s_referenceY;
    s_targetX = deltaX;
    s_targetY = deltaY;
    s_tiltX += (s_targetX - s_tiltX) / 4;
    s_tiltY += (s_targetY - s_tiltY) / 4;

    /* El giroscopio aporta rapidez/sentido; la postura inicial elimina su sesgo. */
    spinDeltaX = (int32_t)gyroX - s_referenceGyroX;
    spinDeltaY = (int32_t)gyroY - s_referenceGyroY;
    if ((spinDeltaX > -MAX7219_GYRO_DEADZONE) && (spinDeltaX < MAX7219_GYRO_DEADZONE)) spinDeltaX = 0;
    if ((spinDeltaY > -MAX7219_GYRO_DEADZONE) && (spinDeltaY < MAX7219_GYRO_DEADZONE)) spinDeltaY = 0;
    s_spinX += (spinDeltaX - s_spinX) / 4;
    s_spinY += (spinDeltaY - s_spinY) / 4;

    if ((s_tiltX > -MAX7219_TILT_DEADZONE) && (s_tiltX < MAX7219_TILT_DEADZONE)) s_tiltX = 0;
    if ((s_tiltY > -MAX7219_TILT_DEADZONE) && (s_tiltY < MAX7219_TILT_DEADZONE)) s_tiltY = 0;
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
    uint8_t movedRows[MAX7219_ROWS] = {0U};
    static const int8_t directionX[8] = {0, 1, -1, 0, 1, -1, 1, -1};
    static const int8_t directionY[8] = {-1, 0, 0, 1, -1, -1, 1, 1};
    static const int8_t ripple[8] = {0, 1, 2, 1, 0, -1, -2, -1};
    int32_t forceX;
    int32_t forceY;
    int32_t maxForce;
    uint32_t elapsedMs;
    uint32_t waveSteps;
    uint8_t rippleActive = 0U;
    uint8_t moveBudget;
    uint8_t moves;
    uint8_t row;

    if (!s_ready || !s_referenceReady) return;
    if (periodMs < 20U) periodMs = 20U;
    if ((uint32_t)(nowMs - s_lastFrameMs) < periodMs) return;
    elapsedMs = nowMs - s_lastFrameMs;
    if (elapsedMs == 0U) elapsedMs = 1U;
    s_lastFrameMs = nowMs;
    waveSteps = (nowMs - s_lastWaveMs) / MAX7219_WAVE_STEP_MS;
    if (waveSteps != 0U)
    {
        s_wavePhase = (uint8_t)((s_wavePhase + waveSteps) & 7U);
        s_lastWaveMs += waveSteps * MAX7219_WAVE_STEP_MS;
        rippleActive = 1U;
    }

    /* La gravedad orienta el fluido; la velocidad angular del giroscopio le da impulso. */
    /* Inercia amortiguada por tiempo real, sin depender del periodo del potenciómetro. */
    s_flowX = (s_flowX * (int32_t)MAX7219_FLOW_TIME_MS) /
              (int32_t)(MAX7219_FLOW_TIME_MS + elapsedMs);
    s_flowY = (s_flowY * (int32_t)MAX7219_FLOW_TIME_MS) /
              (int32_t)(MAX7219_FLOW_TIME_MS + elapsedMs);
    s_flowX += (s_spinY * (int32_t)elapsedMs) /
                (MAX7219_GYRO_IMPULSE_DIVISOR * 100);
    s_flowY += (s_spinX * (int32_t)elapsedMs) /
                (MAX7219_GYRO_IMPULSE_DIVISOR * 100);
    if (s_flowX > MAX7219_FLOW_LIMIT) s_flowX = MAX7219_FLOW_LIMIT;
    if (s_flowX < -MAX7219_FLOW_LIMIT) s_flowX = -MAX7219_FLOW_LIMIT;
    if (s_flowY > MAX7219_FLOW_LIMIT) s_flowY = MAX7219_FLOW_LIMIT;
    if (s_flowY < -MAX7219_FLOW_LIMIT) s_flowY = -MAX7219_FLOW_LIMIT;
    forceX = (s_tiltY / MAX7219_ACCEL_DIVISOR) + s_flowX;
    forceY = (MAX7219_GRAVITY_BIAS / MAX7219_ACCEL_DIVISOR) +
             (s_tiltX / MAX7219_ACCEL_DIVISOR) + s_flowY;
    if (forceX > MAX7219_ACCEL_LIMIT) forceX = MAX7219_ACCEL_LIMIT;
    if (forceX < -MAX7219_ACCEL_LIMIT) forceX = -MAX7219_ACCEL_LIMIT;
    if (forceY > MAX7219_ACCEL_LIMIT) forceY = MAX7219_ACCEL_LIMIT;
    if (forceY < -MAX7219_ACCEL_LIMIT) forceY = -MAX7219_ACCEL_LIMIT;

    maxForce = (forceX < 0) ? -forceX : forceX;
    if (((forceY < 0) ? -forceY : forceY) > maxForce)
        maxForce = (forceY < 0) ? -forceY : forceY;
    if (maxForce == 0) maxForce = 1;

    moveBudget = (maxForce > 320) ? 2U : 1U;

    for (row = 0U; row < MAX7219_ROWS; ++row) nextRows[row] = s_fluidRows[row];

    /*
     * Actualización local: cada movimiento ocupa una celda vecina, nunca se
     * reconstruye la masa desde cero. La cohesión evita separar gotas.
     */
    for (moves = 0U; moves < moveBudget; ++moves)
    {
        int32_t bestScore = -2147483647L;
        int8_t bestSourceRow = -1;
        int8_t bestSourceColumn = -1;
        int8_t bestDestinationRow = -1;
        int8_t bestDestinationColumn = -1;
        int8_t sourceRow;

        for (sourceRow = 0; sourceRow < (int8_t)MAX7219_ROWS; ++sourceRow)
        {
            int8_t sourceColumn;
            for (sourceColumn = 0; sourceColumn < (int8_t)MAX7219_COLUMNS; ++sourceColumn)
            {
                uint8_t direction;
                uint8_t isSurface = 0U;
                int32_t localForceX = forceX;
                int32_t localForceY = forceY;
                int32_t tangent;
                int32_t waveIndex;
                int8_t outwardRow;

                if ((nextRows[(uint8_t)sourceRow] & (uint8_t)(1U << (uint8_t)sourceColumn)) == 0U) continue;
                if ((movedRows[(uint8_t)sourceRow] & (uint8_t)(1U << (uint8_t)sourceColumn)) != 0U) continue;

                for (outwardRow = 0; outwardRow < 8; ++outwardRow)
                {
                    int8_t testRow = sourceRow + directionY[(uint8_t)outwardRow];
                    int8_t testColumn = sourceColumn + directionX[(uint8_t)outwardRow];
                    int32_t outwardDot = -(forceX * directionX[(uint8_t)outwardRow] +
                                           forceY * directionY[(uint8_t)outwardRow]);
                    if ((outwardDot > 0) && (testRow >= 0) && (testRow < (int8_t)MAX7219_ROWS) &&
                        (testColumn >= 0) && (testColumn < (int8_t)MAX7219_COLUMNS) &&
                        ((nextRows[(uint8_t)testRow] & (uint8_t)(1U << (uint8_t)testColumn)) == 0U))
                    {
                        isSurface = 1U;
                        break;
                    }
                }

                if ((isSurface != 0U) && (rippleActive != 0U))
                {
                    int32_t cellX = ((int32_t)sourceColumn * 2) - (int32_t)(MAX7219_COLUMNS - 1U);
                    int32_t cellY = ((int32_t)sourceRow * 2) - (int32_t)(MAX7219_ROWS - 1U);
                    int32_t waveValue;
                    tangent = ((cellX * forceY) - (cellY * forceX)) / maxForce;
                    waveIndex = (((tangent + 8) / 2) + s_wavePhase) % 8;
                    if (waveIndex < 0) waveIndex += 8;
                    waveValue = ripple[(uint8_t)waveIndex];
                    /* Crestas y valles empujan localmente la superficie, como una onda corta. */
                    localForceX -= (forceX * waveValue);
                    localForceY -= (forceY * waveValue);
                }

                for (direction = 0U; direction < 8U; ++direction)
                {
                    int8_t destinationRow = sourceRow + directionY[direction];
                    int8_t destinationColumn = sourceColumn + directionX[direction];
                    int32_t projection;
                    uint8_t destinationNeighbors;
                    int32_t score;

                    if ((destinationRow < 0) || (destinationRow >= (int8_t)MAX7219_ROWS) ||
                        (destinationColumn < 0) || (destinationColumn >= (int8_t)MAX7219_COLUMNS)) continue;
                    if ((nextRows[(uint8_t)destinationRow] &
                         (uint8_t)(1U << (uint8_t)destinationColumn)) != 0U) continue;
                    if ((movedRows[(uint8_t)destinationRow] &
                         (uint8_t)(1U << (uint8_t)destinationColumn)) != 0U) continue;

                    projection = (localForceX * directionX[direction]) +
                                 (localForceY * directionY[direction]);
                    if (projection < MAX7219_MOVE_THRESHOLD) continue;
                    destinationNeighbors = MAX7219_CountNeighbors(nextRows, destinationRow, destinationColumn);
                    if (destinationNeighbors < 2U) continue;

                    score = projection + ((int32_t)destinationNeighbors * 24);
                    if (score > bestScore)
                    {
                        bestScore = score;
                        bestSourceRow = sourceRow;
                        bestSourceColumn = sourceColumn;
                        bestDestinationRow = destinationRow;
                        bestDestinationColumn = destinationColumn;
                    }
                }
            }
        }

        if (bestSourceRow < 0) break;
        nextRows[(uint8_t)bestSourceRow] &= (uint8_t)~(1U << (uint8_t)bestSourceColumn);
        nextRows[(uint8_t)bestDestinationRow] |= (uint8_t)(1U << (uint8_t)bestDestinationColumn);
        movedRows[(uint8_t)bestSourceRow] |= (uint8_t)(1U << (uint8_t)bestSourceColumn);
        movedRows[(uint8_t)bestDestinationRow] |= (uint8_t)(1U << (uint8_t)bestDestinationColumn);
    }

    for (row = 0U; row < MAX7219_ROWS; ++row)
    {
        uint8_t column;
        s_fluidRows[row] = nextRows[row];
        for (column = 0U; column < MAX7219_COLUMNS; ++column)
        {
            if ((s_fluidRows[row] & (uint8_t)(1U << column)) != 0U)
            {
                /* Se conserva el mapeo físico validado de la matriz. */
                physicalRows[column] |= (uint8_t)(1U << (MAX7219_ROWS - 1U - row));
            }
        }
    }

    for (row = 0U; row < MAX7219_ROWS; ++row)
    {
        if (physicalRows[row] != s_displayRows[row])
        {
            if (!MAX7219_WriteRegister((uint8_t)(MAX7219_REG_DIGIT0 + row), physicalRows[row]))
            {
                s_ready = false;
                return;
            }
            s_displayRows[row] = physicalRows[row];
        }
    }
}
bool MAX7219_IsReady(void)
{
    return s_ready;
}
