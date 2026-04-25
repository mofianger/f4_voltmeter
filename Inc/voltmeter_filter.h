#ifndef __VOLTMETER_FILTER_H__
#define __VOLTMETER_FILTER_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

#define VM_FILTER_SAMPLE_RATE_HZ        1000U
#define VM_FILTER_OVERSAMPLE_N          4U
#define VM_FILTER_MAINS_HZ              50U
#define VM_FILTER_MAINS_TAPS            (VM_FILTER_SAMPLE_RATE_HZ / (VM_FILTER_OVERSAMPLE_N * VM_FILTER_MAINS_HZ))
#define VM_FILTER_FIR_TAPS              32U
#define VM_FILTER_ADC_FULL_SCALE        4095U
#define VM_FILTER_ADC_REF_UV            3300000U
#define VM_FILTER_DEFAULT_GAIN_X1000    33000U

typedef enum
{
  VM_FILTER_MODE_FIR = 0,
  VM_FILTER_MODE_KALMAN = 1
} vm_filter_mode_t;

typedef struct
{
  uint16_t raw_avg_adc;
  uint16_t mains_adc;
  uint16_t filtered_adc;
  int32_t corrected_adc;
  int32_t voltage_uv;
  uint8_t updated;
} vm_filter_output_t;

void VM_Filter_Init(void);
void VM_Filter_Reset(void);
void VM_Filter_SetMode(vm_filter_mode_t mode);
void VM_Filter_ToggleMode(void);
vm_filter_mode_t VM_Filter_GetMode(void);

void VM_Filter_SetZeroOffset(uint16_t offset_adc);
uint16_t VM_Filter_GetZeroOffset(void);
void VM_Filter_SetGainX1000(uint32_t gain_x1000);
uint32_t VM_Filter_GetGainX1000(void);

uint8_t VM_Filter_PushSample(uint16_t raw_adc, vm_filter_output_t *out);
uint8_t VM_Filter_ProcessBlock(const uint16_t *samples, uint16_t length, vm_filter_output_t *out);
void VM_Filter_WaveformReset(void);
void VM_Filter_ProcessWaveforms(const uint16_t *samples,
                                uint16_t *fir_samples,
                                uint16_t *kalman_samples,
                                uint16_t length);

#ifdef __cplusplus
}
#endif

#endif /* __VOLTMETER_FILTER_H__ */
