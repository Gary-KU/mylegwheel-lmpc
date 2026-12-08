#include "cpu_temperature.h"
#include "main.h"
#include "FreeRTOS.h"
#include "task.h"
#include "stm32h7xx_ll_adc.h"
static ADC_HandleTypeDef temperature_adc;

static uint32_t adc_init(void) {
    RCC_PeriphCLKInitTypeDef clocks = {0};
    clocks.PeriphClockSelection = RCC_PERIPHCLK_ADC;
    clocks.AdcClockSelection = RCC_ADCCLKSOURCE_CLKP; /* HSI64, independent of 400 MHz core. */
    if (HAL_RCCEx_PeriphCLKConfig(&clocks) != HAL_OK)
        return 0;
    __HAL_RCC_ADC3_CLK_ENABLE();
    temperature_adc.Instance = ADC3;
    temperature_adc.Init.ClockPrescaler = ADC_CLOCK_ASYNC_DIV8; /* 8 MHz ADC. */
    temperature_adc.Init.Resolution = ADC_RESOLUTION_12B;
    temperature_adc.Init.DataAlign = ADC3_DATAALIGN_RIGHT;
    temperature_adc.Init.ScanConvMode = ADC_SCAN_DISABLE;
    temperature_adc.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
    temperature_adc.Init.NbrOfConversion = 1;
    temperature_adc.Init.ExternalTrigConv = ADC_SOFTWARE_START;
    temperature_adc.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
    temperature_adc.Init.ConversionDataManagement = ADC_CONVERSIONDATA_DR;
    temperature_adc.Init.SamplingMode = ADC_SAMPLING_MODE_NORMAL;
    temperature_adc.Init.Overrun = ADC_OVR_DATA_OVERWRITTEN;
    temperature_adc.Init.LeftBitShift = ADC_LEFTBITSHIFT_NONE;
    if (HAL_ADC_Init(&temperature_adc) != HAL_OK)
        return 0;
    return HAL_ADCEx_Calibration_Start(&temperature_adc, ADC_CALIB_OFFSET, ADC_SINGLE_ENDED) ==
           HAL_OK;
}
static uint32_t channel_average(uint32_t channel, float *average) {
    ADC_ChannelConfTypeDef config = {0};
    config.Channel = channel;
    config.Rank = ADC_REGULAR_RANK_1;
    config.SamplingTime = ADC3_SAMPLETIME_640CYCLES_5; /* 80 us, exceeds TS minimum 9 us. */
    config.SingleDiff = ADC_SINGLE_ENDED;
    config.OffsetNumber = ADC_OFFSET_NONE;
    if (HAL_ADC_ConfigChannel(&temperature_adc, &config) != HAL_OK)
        return 0;
    uint32_t sum = 0;
    /* Discard first sample after switching internal channels, then average 16. */
    for (unsigned i = 0; i < 17; ++i) {
        if (HAL_ADC_Start(&temperature_adc) != HAL_OK)
            return 0;
        if (HAL_ADC_PollForConversion(&temperature_adc, 20U) != HAL_OK) {
            (void)HAL_ADC_Stop(&temperature_adc);
            return 0;
        }
        uint32_t raw = HAL_ADC_GetValue(&temperature_adc);
        if (HAL_ADC_Stop(&temperature_adc) != HAL_OK || raw == 0 || raw >= 4095U)
            return 0;
        if (i)
            sum += raw;
    }
    *average = (float)sum / 16.0f;
    return 1;
}
static void CpuTemperature_Task(void *argument) {
    (void)argument;
    uint32_t initialized = adc_init();
    TickType_t last = xTaskGetTickCount();
    for (;;) {
        float raw_temp = 0, raw_vref = 0, temperature = -999, vdda = 0;
        uint32_t valid =
            initialized && channel_average(ADC_CHANNEL_TEMPSENSOR, &raw_temp) &&
            channel_average(ADC_CHANNEL_VREFINT, &raw_vref) &&
            CpuTemperature_Convert(raw_temp, raw_vref, *TEMPSENSOR_CAL1_ADDR, *TEMPSENSOR_CAL2_ADDR,
                                   *VREFINT_CAL_ADDR, &temperature, &vdda);
        g_cpu_temperature.raw_temperature = (uint32_t)raw_temp;
        g_cpu_temperature.raw_vref = (uint32_t)raw_vref;
        g_cpu_temperature.adc_error =
            initialized ? HAL_ADC_GetError(&temperature_adc) : 0x80000000U;
        CpuTemperature_Record(HAL_GetTick(), valid, temperature, vdda);
        g_cpu_temperature.stack_free_min_bytes =
            (uint32_t)uxTaskGetStackHighWaterMark(NULL) * sizeof(StackType_t);
        vTaskDelayUntil(&last, pdMS_TO_TICKS(100U));
    }
}
void CpuTemperature_Task_Create(void) {
    if (xTaskCreate(CpuTemperature_Task, "cpu_temp", 768U, NULL, 3U, NULL) != pdPASS)
        Error_Handler();
}
