#include "EFuse.h"
#include "main.h"
#include "stm32g4xx_ll_adc.h"
#include "stm32g4xx_ll_gpio.h"

namespace
{
constexpr uint32_t ADC_TIMEOUT_LOOPS = 34000U * 10U; ///< Timeout for ADC poll loops (roughly 10 ms at 170 MHz)
constexpr float ADC_VREF = 3.3f;                     ///< ADC reference voltage in volts (VDD = 3.3 V)
constexpr float ADC_FULL_SCALE = 4095.0f;            ///< 12-bit ADC full-scale count (2^12 - 1)
constexpr float EFUSE_IMON_GAIN = 511.0f * 246e-6f;  ///< TPS25982 (SLVSGT5) current monitor gain (V/A)

bool readAdcChannel(ADC_TypeDef* adc, uint32_t channel, uint16_t& rawOut)
{
    LL_ADC_REG_SetSequencerRanks(adc, LL_ADC_REG_RANK_1, channel);
    LL_ADC_ClearFlag_EOC(adc);
    LL_ADC_REG_StartConversion(adc);

    uint32_t count = ADC_TIMEOUT_LOOPS;
    while (!LL_ADC_IsActiveFlag_EOC(adc))
    {
        if (--count == 0U)
        {
            return false;
        }
    }

    rawOut = LL_ADC_REG_ReadConversionData12(adc);
    return true;
}

//conversion from input voltage to output current according to datasheet
float rawToCurrent(uint16_t raw)
{
    float vImon = (static_cast<float>(raw) / ADC_FULL_SCALE) * ADC_VREF;
    return vImon / EFUSE_IMON_GAIN;
}
} // namespace

void EFuse::begin()
{
    // Configure ADC1 CH15 (PB0 = EFUSE2_IMON) while ADC1 is still disabled (before battery.begin())
    LL_ADC_SetChannelSamplingTime(ADC1, LL_ADC_CHANNEL_15, LL_ADC_SAMPLINGTIME_24CYCLES_5);
    LL_ADC_SetChannelSingleDiff(ADC1, LL_ADC_CHANNEL_15, LL_ADC_SINGLE_ENDED);

    // Increase ADC2 CH5 (PC4 = EFUSE1_IMON) sampling time for accurate IMON measurement
    LL_ADC_SetChannelSamplingTime(ADC2, LL_ADC_CHANNEL_5, LL_ADC_SAMPLINGTIME_24CYCLES_5);

    // Run self-calibration on ADC2 (ADC1 is calibrated and enabled by Battery::begin())
    LL_ADC_StartCalibration(ADC2, LL_ADC_SINGLE_ENDED);
    uint32_t count = ADC_TIMEOUT_LOOPS;
    while (LL_ADC_IsCalibrationOnGoing(ADC2))
    {
        if (--count == 0U)
        {
            return;
        }
    }

    // ADEN must not be set during the 4 ADC clock cycles immediately after ADCAL is cleared
    volatile uint32_t delayCalib = (LL_ADC_DELAY_CALIB_ENABLE_ADC_CYCLES >> 1U);
    while (delayCalib != 0U)
    {
        delayCalib--;
    }

    LL_ADC_Enable(ADC2);
    count = ADC_TIMEOUT_LOOPS;
    while (!LL_ADC_IsActiveFlag_ADRDY(ADC2))
    {
        if (--count == 0U)
        {
            return;
        }
    }
}

void EFuse::update()
{
    // Poll active-low Power-Good pins and latch any fault until cleared over CAN
    if (LL_GPIO_IsInputPinSet(EFUSE1_PG_GPIO_Port, EFUSE1_PG_Pin) == 0U)
    {
        faultMask_ |= (1U << 0);
    }
    if (LL_GPIO_IsInputPinSet(EFUSE2_PG_GPIO_Port, EFUSE2_PG_Pin) == 0U)
    {
        faultMask_ |= (1U << 1);
    }

    // Sample EFUSE1_IMON on ADC2 IN5 (PC4)
    uint16_t raw1 = 0U;
    if (readAdcChannel(ADC2, LL_ADC_CHANNEL_5, raw1))
    {
        current1_ = rawToCurrent(raw1);
    }
    else
    {
        current1_ = 0.0f;
    }

    // Sample EFUSE2_IMON on ADC1 IN15 (PB0), then unconditionally restore CH1 for Battery
    uint16_t raw2 = 0U;
    bool ok2 = readAdcChannel(ADC1, LL_ADC_CHANNEL_15, raw2);
    LL_ADC_REG_SetSequencerRanks(ADC1, LL_ADC_REG_RANK_1, LL_ADC_CHANNEL_1);

    if (ok2)
    {
        current2_ = rawToCurrent(raw2);
    }
    else
    {
        current2_ = 0.0f;
    }
}

float EFuse::getCurrent1() const
{
    return current1_;
}

float EFuse::getCurrent2() const
{
    return current2_;
}

uint8_t EFuse::getFaultMask() const
{
    return faultMask_;
}

void EFuse::clearFaultMask()
{
    faultMask_ = 0U;
}
