#include "imu.h"

#include "peripherals.h"
#include "fsl_lpi2c.h"

#include <stddef.h>
#include <stdint.h>

#define MPU9250_ADDRESS             0x68U
#define MPU9250_REG_ACCEL_XOUT_H    0x3BU
#define MPU9250_REG_PWR_MGMT_1      0x6BU
#define MPU9250_REG_ACCEL_CONFIG    0x1CU
#define MPU9250_WAKE_VALUE          0x01U
#define MPU9250_ACCEL_RANGE_2G      0x00U
#define IMU_SAMPLE_PERIOD_MS        100U
#define IMU_WAKE_SETTLE_MS          100U

typedef enum
{
    kImuStateWriteWake = 0,
    kImuStateWaitWake,
    kImuStateWaitWakeSettle,
    kImuStateWriteAccelConfig,
    kImuStateWaitAccelConfig,
    kImuStateReady,
    kImuStateWaitAccelRead,
    kImuStateError
} imu_state_t;

static volatile uint32_t s_milliseconds;
static volatile bool s_transferDone;
static volatile status_t s_transferStatus;
static volatile bool s_hasError;
static volatile bool s_sampleReady;
static volatile int16_t s_accelX;
static volatile int16_t s_accelY;
static volatile int16_t s_accelZ;

static imu_state_t s_state;
static uint32_t s_deadlineMs;
static uint32_t s_nextSampleMs;
static uint8_t s_writeValue;
static uint8_t s_accelBytes[6];
static lpi2c_master_handle_t s_i2cHandle;
static lpi2c_master_transfer_t s_transfer;

static void IMU_I2cCallback(LPI2C_Type *base,
                            lpi2c_master_handle_t *handle,
                            status_t completionStatus,
                            void *userData);

static bool IMU_StartTransfer(uint8_t reg, lpi2c_direction_t direction, uint8_t *data, size_t size)
{
    s_transfer.flags = kLPI2C_TransferDefaultFlag;
    s_transfer.slaveAddress = MPU9250_ADDRESS;
    s_transfer.direction = direction;
    s_transfer.subaddress = reg;
    s_transfer.subaddressSize = 1U;
    s_transfer.data = data;
    s_transfer.dataSize = size;

    s_transferDone = false;
    s_transferStatus = kStatus_Busy;

    return (LPI2C_MasterTransferNonBlocking(LPI2C0, &s_i2cHandle, &s_transfer) == kStatus_Success);
}

static bool IMU_StartRegisterWrite(uint8_t reg, uint8_t value)
{
    s_writeValue = value;
    return IMU_StartTransfer(reg, kLPI2C_Write, &s_writeValue, 1U);
}

static int16_t IMU_ReadSignedBigEndian(const uint8_t *bytes)
{
    return (int16_t)(((uint16_t)bytes[0] << 8U) | (uint16_t)bytes[1]);
}

void IMU_Init(void)
{
    s_milliseconds = 0U;
    s_transferDone = false;
    s_transferStatus = kStatus_Success;
    s_hasError = false;
    s_sampleReady = false;
    s_accelX = 0;
    s_accelY = 0;
    s_accelZ = 0;
    s_state = kImuStateWriteWake;

    NVIC_SetPriority(LPI2C0_IRQn, 2U);
    LPI2C_MasterTransferCreateHandle(LPI2C0, &s_i2cHandle, IMU_I2cCallback, NULL);
}

static void IMU_I2cCallback(LPI2C_Type *base,
                            lpi2c_master_handle_t *handle,
                            status_t completionStatus,
                            void *userData)
{
    (void)base;
    (void)handle;
    (void)userData;

    s_transferStatus = completionStatus;
    s_transferDone = true;
}

void IMU_Tick1ms(void)
{
    ++s_milliseconds;
}

void IMU_Task(void)
{
    uint32_t now = s_milliseconds;

    switch (s_state)
    {
        case kImuStateWriteWake:
            if (IMU_StartRegisterWrite(MPU9250_REG_PWR_MGMT_1, MPU9250_WAKE_VALUE))
                s_state = kImuStateWaitWake;
            else
            {
                s_hasError = true;
                s_state = kImuStateError;
            }
            break;

        case kImuStateWaitWake:
            if (s_transferDone)
            {
                s_transferDone = false;
                if (s_transferStatus == kStatus_Success)
                {
                    s_deadlineMs = now + IMU_WAKE_SETTLE_MS;
                    s_state = kImuStateWaitWakeSettle;
                }
                else
                {
                    s_hasError = true;
                    s_state = kImuStateError;
                }
            }
            break;

        case kImuStateWaitWakeSettle:
            if ((int32_t)(now - s_deadlineMs) >= 0)
                s_state = kImuStateWriteAccelConfig;
            break;

        case kImuStateWriteAccelConfig:
            if (IMU_StartRegisterWrite(MPU9250_REG_ACCEL_CONFIG, MPU9250_ACCEL_RANGE_2G))
                s_state = kImuStateWaitAccelConfig;
            else
            {
                s_hasError = true;
                s_state = kImuStateError;
            }
            break;

        case kImuStateWaitAccelConfig:
            if (s_transferDone)
            {
                s_transferDone = false;
                if (s_transferStatus == kStatus_Success)
                {
                    s_nextSampleMs = now;
                    s_state = kImuStateReady;
                }
                else
                {
                    s_hasError = true;
                    s_state = kImuStateError;
                }
            }
            break;

        case kImuStateReady:
            if ((int32_t)(now - s_nextSampleMs) >= 0)
            {
                s_nextSampleMs = now + IMU_SAMPLE_PERIOD_MS;
                if (IMU_StartTransfer(MPU9250_REG_ACCEL_XOUT_H, kLPI2C_Read,
                                     s_accelBytes, sizeof(s_accelBytes)))
                    s_state = kImuStateWaitAccelRead;
                else
                {
                    s_hasError = true;
                    s_state = kImuStateError;
                }
            }
            break;

        case kImuStateWaitAccelRead:
            if (s_transferDone)
            {
                s_transferDone = false;
                if (s_transferStatus == kStatus_Success)
                {
                    s_accelX = IMU_ReadSignedBigEndian(&s_accelBytes[0]);
                    s_accelY = IMU_ReadSignedBigEndian(&s_accelBytes[2]);
                    s_accelZ = IMU_ReadSignedBigEndian(&s_accelBytes[4]);
                    s_sampleReady = true;
                    s_state = kImuStateReady;
                }
                else
                {
                    s_hasError = true;
                    s_state = kImuStateError;
                }
            }
            break;

        case kImuStateError:
        default:
            break;
    }
}

bool IMU_GetAccelRaw(int16_t *x, int16_t *y, int16_t *z)
{
    if (!s_sampleReady || (x == NULL) || (y == NULL) || (z == NULL))
        return false;

    *x = s_accelX;
    *y = s_accelY;
    *z = s_accelZ;
    return true;
}

bool IMU_HasError(void)
{
    return s_hasError;
}

void LPI2C0_IRQHandler(void)
{
    LPI2C_MasterTransferHandleIRQ(LPI2C0, &s_i2cHandle);
    SDK_ISR_EXIT_BARRIER;
}
