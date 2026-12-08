#ifndef CPU_TEMPERATURE_H
#define CPU_TEMPERATURE_H
#include <stdint.h>
#define CPU_TEMP_WARN_C 70.0f
#define CPU_TEMP_STOP_C 80.0f
#define CPU_TEMP_REARM_C 65.0f
#define CPU_TEMP_STALE_MS 500U
#define CPU_TEMP_COOL_MS 2000U
typedef enum {
    CPU_TEMP_WAIT = 0,
    CPU_TEMP_NORMAL,
    CPU_TEMP_WARNING,
    CPU_TEMP_OVERTEMP,
    CPU_TEMP_SENSOR_FAULT
} CpuTemperatureStatus;
typedef struct {
    uint32_t status, valid, latched, cool_ready;
    uint32_t sample_tick_ms, samples, failures, trips;
    uint32_t raw_temperature, raw_vref, adc_error, stack_free_min_bytes;
    float temperature_c, max_temperature_c, vdda_mv;
    uint32_t clear_request; /* One-shot manual acknowledgement; never enables motors. */
} CpuTemperatureDebug;
extern volatile CpuTemperatureDebug g_cpu_temperature;
/* H723 ADC3 and factory calibration both have 12-bit precision (stored as uint16_t). */
uint32_t CpuTemperature_Convert(float raw_temp, float raw_vref, uint16_t cal1, uint16_t cal2,
                                uint16_t cal_vref, float *temp_c, float *vdda_mv);
/* Task-context APIs, serialized by short critical sections. Debug fields are not permission inputs.
 */
void CpuTemperature_Record(uint32_t now, uint32_t valid, float temp_c, float vdda_mv);
void CpuTemperature_Tick(uint32_t now, uint32_t manual_off);
uint32_t CpuTemperature_OutputAllowed(void);
void CpuTemperature_Task_Create(void);
#endif
