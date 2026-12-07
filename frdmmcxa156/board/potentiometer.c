#include "potentiometer.h"

#include "peripherals.h"

#define POTENTIOMETER_SAMPLE_PERIOD_MS 10U
#define POTENTIOMETER_AVERAGE_SAMPLES  8U
#define POTENTIOMETER_TRIGGER_MASK     (1UL << 0U)
#define POTENTIOMETER_ADC_MAX          4095U

static volatile uint32_t s_milliseconds;
static uint32_t s_lastTriggerMs;
static volatile bool s_conversionInProgress;
static uint32_t s_sampleAccumulator;
static uint8_t s_sampleCount;
static volatile uint16_t s_rawAverage;
static volatile bool s_ready;

void Potentiometer_Init(void)
{
    s_milliseconds = 0U;
    s_lastTriggerMs = 0U;
    s_conversionInProgress = false;
    s_sampleAccumulator = 0U;
    s_sampleCount = 0U;
    s_rawAverage = 0U;
    s_ready = false;
}

void Potentiometer_Tick1ms(void)
{
    ++s_milliseconds;
}

void Potentiometer_Task(void)
{
    uint32_t now = s_milliseconds;

    if ((!s_conversionInProgress) &&
        ((uint32_t)(now - s_lastTriggerMs) >= POTENTIOMETER_SAMPLE_PERIOD_MS))
    {
        s_lastTriggerMs = now;
        s_conversionInProgress = true;
        LPADC_DoSoftwareTrigger(ADC1_PERIPHERAL, POTENTIOMETER_TRIGGER_MASK);
    }
}

uint16_t Potentiometer_GetRaw(void)
{
    return s_rawAverage;
}

uint8_t Potentiometer_GetPercent(void)
{
    return (uint8_t)((((uint32_t)s_rawAverage * 100U) + (POTENTIOMETER_ADC_MAX / 2U)) /
                     POTENTIOMETER_ADC_MAX);
}

bool Potentiometer_IsReady(void)
{
    return s_ready;
}

void ADC1_IRQHandler(void)
{
    lpadc_conv_result_t result;

#if (defined(FSL_FEATURE_LPADC_FIFO_COUNT) && (FSL_FEATURE_LPADC_FIFO_COUNT == 2U))
    while (LPADC_GetConvResultCount(ADC1_PERIPHERAL, 0U) > 0U)
    {
        if (!LPADC_GetConvResult(ADC1_PERIPHERAL, &result, 0U))
        {
            break;
        }
#else
    while (LPADC_GetConvResultCount(ADC1_PERIPHERAL) > 0U)
    {
        if (!LPADC_GetConvResult(ADC1_PERIPHERAL, &result))
        {
            break;
        }
#endif
        /* En resolución estándar de 12 bits, los bits útiles comienzan en el bit 3. */
        s_sampleAccumulator += (uint16_t)(result.convValue >> 3U);
        ++s_sampleCount;

        if (s_sampleCount >= POTENTIOMETER_AVERAGE_SAMPLES)
        {
            s_rawAverage = (uint16_t)(s_sampleAccumulator / POTENTIOMETER_AVERAGE_SAMPLES);
            s_sampleAccumulator = 0U;
            s_sampleCount = 0U;
            s_ready = true;
        }
        s_conversionInProgress = false;
    }
}