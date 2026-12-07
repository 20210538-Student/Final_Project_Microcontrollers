#include "imu.h"

#include "peripherals.h"
#include "fsl_lpi2c.h"

#include <stddef.h>
#include <stdint.h>

#define MPU9250_ADDRESS_LOW          0x68U
#define MPU9250_ADDRESS_HIGH         0x69U
#define MPU9250_REG_WHO_AM_I          0x75U
#define MPU9250_REG_ACCEL_XOUT_H      0x3BU
#define MPU9250_REG_PWR_MGMT_1        0x6BU
#define MPU9250_REG_ACCEL_CONFIG      0x1CU
#define MPU9250_REG_GYRO_CONFIG       0x1BU
#define MPU9250_WAKE_VALUE            0x01U
#define MPU9250_ACCEL_RANGE_2G        0x00U
#define MPU9250_GYRO_RANGE_250DPS    0x00U
#define IMU_SAMPLE_PERIOD_MS          100U
#define IMU_WAKE_SETTLE_MS            100U
#define IMU_RETRY_PERIOD_MS           1000U

typedef enum
{
    kImuStateProbe68 = 0,
    kImuStateWaitProbe68,
    kImuStateProbe69,
    kImuStateWaitProbe69,
    kImuStateWriteWake,
    kImuStateWaitWake,
    kImuStateWaitWakeSettle,
    kImuStateWriteAccelConfig,
    kImuStateWaitAccelConfig,
    kImuStateWriteGyroConfig,
    kImuStateWaitGyroConfig,
    kImuStateReady,
    kImuStateWaitAccelRead,
    kImuStateError
} imu_state_t;

static volatile uint32_t s_milliseconds;
static volatile bool s_transferDone;
static volatile status_t s_transferStatus;
static volatile bool s_hasError;
static volatile status_t s_errorCode;
static volatile uint8_t s_errorStage;
static volatile uint8_t s_deviceAddress;
static volatile uint8_t s_whoAmI;
static volatile bool s_sampleReady;
static volatile int16_t s_accelX;
static volatile int16_t s_accelY;
static volatile int16_t s_accelZ;
static volatile int16_t s_gyroX;
static volatile int16_t s_gyroY;
static volatile int16_t s_gyroZ;

static imu_state_t s_state;
static uint32_t s_deadlineMs;
static uint32_t s_nextSampleMs;
static uint32_t s_retryAtMs;
static uint8_t s_writeValue;
static uint8_t s_whoAmIByte;
static uint8_t s_motionBytes[14];
static lpi2c_master_handle_t s_i2cHandle;
static lpi2c_master_transfer_t s_transfer;

static void IMU_I2cCallback(LPI2C_Type *base,
                            lpi2c_master_handle_t *handle,
                            status_t completionStatus,
                            void *userData);

static status_t IMU_StartTransfer(uint8_t reg, lpi2c_direction_t direction, uint8_t *data, size_t size)
{
    s_transfer.flags = kLPI2C_TransferDefaultFlag;
    s_transfer.slaveAddress = s_deviceAddress;
    s_transfer.direction = direction;
    s_transfer.subaddress = reg;
    s_transfer.subaddressSize = 1U;
    s_transfer.data = data;
    s_transfer.dataSize = size;

    s_transferDone = false;
    s_transferStatus = kStatus_Busy;

    s_transferStatus = LPI2C_MasterTransferNonBlocking(LPI2C3, &s_i2cHandle, &s_transfer);
    return s_transferStatus;
}

static status_t IMU_StartRegisterWrite(uint8_t reg, uint8_t value)
{
    s_writeValue = value;
    return IMU_StartTransfer(reg, kLPI2C_Write, &s_writeValue, 1U);
}

static void IMU_SetError(uint8_t stage, status_t status)
{
    s_errorStage = stage;
    s_errorCode = status;
    s_hasError = true;
    s_retryAtMs = s_milliseconds + IMU_RETRY_PERIOD_MS;
    s_state = kImuStateError;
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
    s_errorCode = kStatus_Success;
    s_errorStage = 0U;
    s_deviceAddress = MPU9250_ADDRESS_LOW;
    s_whoAmI = 0U;
    s_sampleReady = false;
    s_accelX = 0;
    s_accelY = 0;
    s_accelZ = 0;
    s_gyroX = 0;
    s_gyroY = 0;
    s_gyroZ = 0;
    s_state = kImuStateProbe68;

    NVIC_SetPriority(LPI2C3_IRQn, 2U);
    LPI2C_MasterTransferCreateHandle(LPI2C3, &s_i2cHandle, IMU_I2cCallback, NULL);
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
        case kImuStateProbe68:
            if ((int32_t)(now - s_deadlineMs) >= 0)
            {
                s_deviceAddress = MPU9250_ADDRESS_LOW;
                if (IMU_StartTransfer(MPU9250_REG_WHO_AM_I, kLPI2C_Read,
                                      &s_whoAmIByte, 1U) == kStatus_Success)
                {
                    s_state = kImuStateWaitProbe68;
                }
                else if (s_transferStatus == kStatus_LPI2C_Busy)
                {
                    /* Busy es transitorio; no significa que el MPU falte. */
                    s_deadlineMs = now + 2U;
                }
                else
                {
                    s_deadlineMs = now + 2U;
                    s_state = kImuStateProbe69;
                }
            }
            break;

        case kImuStateWaitProbe68:
            if (s_transferDone)
            {
                s_transferDone = false;
                if (s_transferStatus == kStatus_LPI2C_Busy)
                {
                    s_deadlineMs = now + 2U;
                    s_state = kImuStateProbe68;
                }
                else if ((s_transferStatus == kStatus_Success) &&
                         (s_whoAmIByte != 0x00U) && (s_whoAmIByte != 0xFFU))
                {
                    s_whoAmI = s_whoAmIByte;
                    s_hasError = false;
                    s_state = kImuStateWriteWake;
                }
                else
                {
                    s_deadlineMs = now + 2U;
                    s_state = kImuStateProbe69;
                }
            }
            break;

        case kImuStateProbe69:
            if ((int32_t)(now - s_deadlineMs) >= 0)
            {
                s_deviceAddress = MPU9250_ADDRESS_HIGH;
                if (IMU_StartTransfer(MPU9250_REG_WHO_AM_I, kLPI2C_Read,
                                      &s_whoAmIByte, 1U) == kStatus_Success)
                {
                    s_state = kImuStateWaitProbe69;
                }
                else if (s_transferStatus == kStatus_LPI2C_Busy)
                {
                    s_deadlineMs = now + 2U;
                }
                else
                {
                    IMU_SetError(1U, s_transferStatus);
                }
            }
            break;

        case kImuStateWaitProbe69:
            if (s_transferDone)
            {
                s_transferDone = false;
                if (s_transferStatus == kStatus_LPI2C_Busy)
                {
                    s_deadlineMs = now + 2U;
                    s_state = kImuStateProbe69;
                }
                else if ((s_transferStatus == kStatus_Success) &&
                         (s_whoAmIByte != 0x00U) && (s_whoAmIByte != 0xFFU))
                {
                    s_whoAmI = s_whoAmIByte;
                    s_hasError = false;
                    s_state = kImuStateWriteWake;
                }
                else
                {
                    IMU_SetError(1U, (s_transferStatus == kStatus_Success) ? kStatus_Fail : s_transferStatus);
                }
            }
            break;

        case kImuStateWriteWake:
            if (IMU_StartRegisterWrite(MPU9250_REG_PWR_MGMT_1, MPU9250_WAKE_VALUE) == kStatus_Success)
                s_state = kImuStateWaitWake;
            else
                IMU_SetError(2U, s_transferStatus);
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
                    IMU_SetError(2U, s_transferStatus);
            }
            break;

        case kImuStateWaitWakeSettle:
            if ((int32_t)(now - s_deadlineMs) >= 0)
                s_state = kImuStateWriteAccelConfig;
            break;

        case kImuStateWriteAccelConfig:
            if (IMU_StartRegisterWrite(MPU9250_REG_ACCEL_CONFIG, MPU9250_ACCEL_RANGE_2G) == kStatus_Success)
                s_state = kImuStateWaitAccelConfig;
            else
                IMU_SetError(3U, s_transferStatus);
            break;

        case kImuStateWaitAccelConfig:
            if (s_transferDone)
            {
                s_transferDone = false;
                if (s_transferStatus == kStatus_Success)
                {
                    s_state = kImuStateWriteGyroConfig;
                }
                else
                    IMU_SetError(3U, s_transferStatus);
            }
            break;

        case kImuStateWriteGyroConfig:
            if (IMU_StartRegisterWrite(MPU9250_REG_GYRO_CONFIG, MPU9250_GYRO_RANGE_250DPS) == kStatus_Success)
                s_state = kImuStateWaitGyroConfig;
            else
                IMU_SetError(4U, s_transferStatus);
            break;

        case kImuStateWaitGyroConfig:
            if (s_transferDone)
            {
                s_transferDone = false;
                if (s_transferStatus == kStatus_Success)
                {
                    s_nextSampleMs = now;
                    s_state = kImuStateReady;
                }
                else
                    IMU_SetError(4U, s_transferStatus);
            }
            break;

        case kImuStateReady:
            if ((int32_t)(now - s_nextSampleMs) >= 0)
            {
                s_nextSampleMs = now + IMU_SAMPLE_PERIOD_MS;
                if (IMU_StartTransfer(MPU9250_REG_ACCEL_XOUT_H, kLPI2C_Read,
                                     s_motionBytes, sizeof(s_motionBytes)) == kStatus_Success)
                    s_state = kImuStateWaitAccelRead;
                else
                    IMU_SetError(4U, s_transferStatus);
            }
            break;

        case kImuStateWaitAccelRead:
            if (s_transferDone)
            {
                s_transferDone = false;
                if (s_transferStatus == kStatus_Success)
                {
                    s_accelX = IMU_ReadSignedBigEndian(&s_motionBytes[0]);
                    s_accelY = IMU_ReadSignedBigEndian(&s_motionBytes[2]);
                    s_accelZ = IMU_ReadSignedBigEndian(&s_motionBytes[4]);
                    /* Burst desde 0x3B: accel[0..5], temperatura[6..7], gyro[8..13]. */
                    s_gyroX = IMU_ReadSignedBigEndian(&s_motionBytes[8]);
                    s_gyroY = IMU_ReadSignedBigEndian(&s_motionBytes[10]);
                    s_gyroZ = IMU_ReadSignedBigEndian(&s_motionBytes[12]);
                    s_sampleReady = true;
                    s_state = kImuStateReady;
                }
                else
                    IMU_SetError(4U, s_transferStatus);
            }
            break;

        case kImuStateError:
            if ((int32_t)(now - s_retryAtMs) >= 0)
            {
                s_hasError = false;
                s_state = kImuStateProbe68;
            }
            break;

        default:
            IMU_SetError(0xFFU, kStatus_Fail);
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

bool IMU_GetGyroRaw(int16_t *x, int16_t *y, int16_t *z)
{
    if (!s_sampleReady || (x == NULL) || (y == NULL) || (z == NULL))
        return false;

    *x = s_gyroX;
    *y = s_gyroY;
    *z = s_gyroZ;
    return true;
}
bool IMU_HasError(void)
{
    return s_hasError;
}

uint32_t IMU_GetErrorCode(void)
{
    return (uint32_t)s_errorCode;
}

uint8_t IMU_GetErrorStage(void)
{
    return s_errorStage;
}

uint8_t IMU_GetDeviceAddress(void)
{
    return s_deviceAddress;
}

uint8_t IMU_GetWhoAmI(void)
{
    return s_whoAmI;
}

void LPI2C3_IRQHandler(void)
{
    LPI2C_MasterTransferHandleIRQ(LPI2C3, &s_i2cHandle);
    SDK_ISR_EXIT_BARRIER;
}
