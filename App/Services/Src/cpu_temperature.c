#include "cpu_temperature.h"
#include "main.h"
#include "FreeRTOS.h"
#include "task.h"
#include <math.h>
volatile CpuTemperatureDebug g_cpu_temperature = {.temperature_c = -999.0f,
                                                  .max_temperature_c = -999.0f};
static uint32_t valid_sample, last_sample, latch, cold_started, cold_since;
static uint32_t monitor_started, monitor_start;
static float last_temperature;

uint32_t CpuTemperature_Convert(float raw_temp, float raw_vref, uint16_t cal1, uint16_t cal2,
                                uint16_t cal_vref, float *temp_c, float *vdda_mv) {
    if (!temp_c || !vdda_mv || !isfinite(raw_temp) || !isfinite(raw_vref) || raw_temp <= 0 ||
        raw_temp >= 4095 || raw_vref <= 0 || raw_vref >= 4095 || !cal1 || cal2 <= cal1 ||
        cal2 >= 4095U || !cal_vref || cal_vref >= 4095U)
        return 0;
    /* H723 ADC3 factory values have 12-bit precision in uint16_t locations.
       Older generic H7 LL comments incorrectly describe these as 16-bit.
       Do not scale the 12-bit readings by 16. */
    float supply = 3300.0f * (float)cal_vref / raw_vref;
    /* H723 TS_CAL1=30 C, TS_CAL2=130 C, at VDDA=3.3 V. */
    float temperature =
        30.0f + (raw_temp * supply / 3300.0f - (float)cal1) * 100.0f / (float)(cal2 - cal1);
    if (!isfinite(supply) || supply < 1700.0f || supply > 3600.0f || !isfinite(temperature) ||
        temperature < -40.0f || temperature > 125.0f)
        return 0;
    *temp_c = temperature;
    *vdda_mv = supply;
    return 1;
}
static void trip(uint32_t reason) {
    if (!latch)
        ++g_cpu_temperature.trips;
    if (!latch || reason == CPU_TEMP_OVERTEMP)
        latch = reason;
    cold_started = 0;
}
/* Called only while critical. Detect stale data before interpreting acknowledgement. */
static void refresh(uint32_t now) {
    if (!monitor_started) {
        monitor_started = 1;
        monitor_start = now;
    }
    if (valid_sample && (uint32_t)(now - last_sample) >= CPU_TEMP_STALE_MS) {
        valid_sample = 0;
        trip(CPU_TEMP_SENSOR_FAULT);
        ++g_cpu_temperature.failures;
    } else if (!valid_sample && !latch && (uint32_t)(now - monitor_start) >= CPU_TEMP_STALE_MS)
        trip(CPU_TEMP_SENSOR_FAULT);
    if (!valid_sample || last_temperature > CPU_TEMP_REARM_C)
        cold_started = 0;
    g_cpu_temperature.valid = valid_sample;
    g_cpu_temperature.latched = latch != 0;
    g_cpu_temperature.cool_ready =
        latch && valid_sample && cold_started && (uint32_t)(now - cold_since) >= CPU_TEMP_COOL_MS;
    g_cpu_temperature.status = latch                                 ? latch
                               : !valid_sample                       ? CPU_TEMP_WAIT
                               : last_temperature >= CPU_TEMP_WARN_C ? CPU_TEMP_WARNING
                                                                     : CPU_TEMP_NORMAL;
    if (!valid_sample)
        g_cpu_temperature.temperature_c = -999.0f;
}
void CpuTemperature_Record(uint32_t now, uint32_t valid, float temperature, float vdda) {
    taskENTER_CRITICAL();
    /* A gap between samples must break the continuous cool interval even if
       this task resumes before the control task next checks the timestamp. */
    refresh(now);
    valid = valid && isfinite(temperature) && temperature >= -40 && temperature <= 125 &&
            isfinite(vdda) && vdda >= 1700 && vdda <= 3600;
    last_sample = now;
    valid_sample = valid;
    g_cpu_temperature.sample_tick_ms = now;
    if (valid) {
        last_temperature = temperature;
        g_cpu_temperature.temperature_c = temperature;
        g_cpu_temperature.vdda_mv = vdda;
        ++g_cpu_temperature.samples;
        if (temperature > g_cpu_temperature.max_temperature_c)
            g_cpu_temperature.max_temperature_c = temperature;
        if (temperature >= CPU_TEMP_STOP_C)
            trip(CPU_TEMP_OVERTEMP);
        else if (temperature <= CPU_TEMP_REARM_C && !cold_started) {
            cold_started = 1;
            cold_since = now;
        } else if (temperature > CPU_TEMP_REARM_C)
            cold_started = 0;
    } else {
        ++g_cpu_temperature.failures;
        trip(CPU_TEMP_SENSOR_FAULT);
    }
    refresh(now);
    taskEXIT_CRITICAL();
}
void CpuTemperature_Tick(uint32_t now, uint32_t manual_off) {
    taskENTER_CRITICAL();
    refresh(now);
    uint32_t acknowledge = manual_off || g_cpu_temperature.clear_request == 1U;
    g_cpu_temperature.clear_request = 0U; /* Hot requests do not stay pending until cool. */
    if (acknowledge && g_cpu_temperature.cool_ready) {
        latch = 0;
        refresh(now);
    }
    taskEXIT_CRITICAL();
}
uint32_t CpuTemperature_OutputAllowed(void) {
    taskENTER_CRITICAL();
    uint32_t now = HAL_GetTick();
    uint32_t allowed = valid_sample && !latch &&
                       (uint32_t)(now - last_sample) < CPU_TEMP_STALE_MS &&
                       last_temperature < CPU_TEMP_STOP_C;
    taskEXIT_CRITICAL();
    return allowed;
}
