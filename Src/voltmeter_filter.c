#include "voltmeter_filter.h"

#if (VM_FILTER_MAINS_TAPS < 1U)
#error "VM_FILTER_MAINS_TAPS must be at least 1"
#endif

typedef struct
{
  uint32_t oversample_sum;
  uint16_t oversample_count;

  uint16_t mains_buf[VM_FILTER_MAINS_TAPS];
  uint32_t mains_sum;
  uint16_t mains_index;
  uint16_t mains_count;

  uint16_t fir_buf[VM_FILTER_FIR_TAPS];
  uint32_t fir_sum;
  uint16_t fir_index;
  uint16_t fir_count;

  float kalman_x;
  float kalman_p;
  float kalman_q;
  float kalman_r;
  uint8_t kalman_ready;

  uint16_t zero_offset;
  uint32_t gain_x1000;
  vm_filter_mode_t mode;
} vm_filter_ctx_t;

static vm_filter_ctx_t vm_filter;
static vm_filter_ctx_t vm_wave_fir_filter;
static vm_filter_ctx_t vm_wave_kalman_filter;

static uint16_t vm_filter_mains_notch(uint16_t sample);
static uint16_t vm_filter_fir(uint16_t sample);
static uint16_t vm_filter_kalman(uint16_t sample);
static int32_t vm_filter_adc_to_uv(int32_t corrected_adc);
static void vm_filter_reset_ctx(vm_filter_ctx_t *ctx);
static uint16_t vm_filter_mains_notch_ctx(vm_filter_ctx_t *ctx, uint16_t sample);
static uint16_t vm_filter_fir_ctx(vm_filter_ctx_t *ctx, uint16_t sample);
static uint16_t vm_filter_kalman_ctx(vm_filter_ctx_t *ctx, uint16_t sample);

void VM_Filter_Init(void)
{
  VM_Filter_Reset();
  VM_Filter_WaveformReset();
  vm_filter.mode = VM_FILTER_MODE_FIR;
  vm_filter.gain_x1000 = VM_FILTER_DEFAULT_GAIN_X1000;
}

void VM_Filter_Reset(void)
{
  uint16_t i;

  vm_filter.oversample_sum = 0U;
  vm_filter.oversample_count = 0U;
  vm_filter.mains_sum = 0U;
  vm_filter.mains_index = 0U;
  vm_filter.mains_count = 0U;
  vm_filter.fir_sum = 0U;
  vm_filter.fir_index = 0U;
  vm_filter.fir_count = 0U;
  vm_filter.kalman_x = 0.0f;
  vm_filter.kalman_p = 1.0f;
  vm_filter.kalman_q = 0.005f;
  vm_filter.kalman_r = 8.0f;
  vm_filter.kalman_ready = 0U;

  for (i = 0U; i < VM_FILTER_MAINS_TAPS; i++)
  {
    vm_filter.mains_buf[i] = 0U;
  }

  for (i = 0U; i < VM_FILTER_FIR_TAPS; i++)
  {
    vm_filter.fir_buf[i] = 0U;
  }
}

void VM_Filter_SetMode(vm_filter_mode_t mode)
{
  if (mode <= VM_FILTER_MODE_KALMAN)
  {
    vm_filter.mode = mode;
  }
}

void VM_Filter_ToggleMode(void)
{
  if (vm_filter.mode == VM_FILTER_MODE_FIR)
  {
    vm_filter.mode = VM_FILTER_MODE_KALMAN;
  }
  else
  {
    vm_filter.mode = VM_FILTER_MODE_FIR;
  }
}

vm_filter_mode_t VM_Filter_GetMode(void)
{
  return vm_filter.mode;
}

void VM_Filter_SetZeroOffset(uint16_t offset_adc)
{
  vm_filter.zero_offset = offset_adc;
}

uint16_t VM_Filter_GetZeroOffset(void)
{
  return vm_filter.zero_offset;
}

void VM_Filter_SetGainX1000(uint32_t gain_x1000)
{
  if (gain_x1000 > 0U)
  {
    vm_filter.gain_x1000 = gain_x1000;
  }
}

uint32_t VM_Filter_GetGainX1000(void)
{
  return vm_filter.gain_x1000;
}

uint8_t VM_Filter_PushSample(uint16_t raw_adc, vm_filter_output_t *out)
{
  uint16_t avg_adc;
  uint16_t mains_adc;
  uint16_t filtered_adc;
  int32_t corrected_adc;

  if (out == 0)
  {
    return 0U;
  }

  out->updated = 0U;
  vm_filter.oversample_sum += raw_adc;
  vm_filter.oversample_count++;

  if (vm_filter.oversample_count < VM_FILTER_OVERSAMPLE_N)
  {
    return 0U;
  }

  avg_adc = (uint16_t)((vm_filter.oversample_sum + (VM_FILTER_OVERSAMPLE_N / 2U)) / VM_FILTER_OVERSAMPLE_N);
  vm_filter.oversample_sum = 0U;
  vm_filter.oversample_count = 0U;

  mains_adc = vm_filter_mains_notch(avg_adc);

  if (vm_filter.mode == VM_FILTER_MODE_KALMAN)
  {
    filtered_adc = vm_filter_kalman(mains_adc);
  }
  else
  {
    filtered_adc = vm_filter_fir(mains_adc);
  }

  corrected_adc = (int32_t)filtered_adc - (int32_t)vm_filter.zero_offset;
  if (corrected_adc < 0)
  {
    corrected_adc = 0;
  }

  out->raw_avg_adc = avg_adc;
  out->mains_adc = mains_adc;
  out->filtered_adc = filtered_adc;
  out->corrected_adc = corrected_adc;
  out->voltage_uv = vm_filter_adc_to_uv(corrected_adc);
  out->updated = 1U;

  return 1U;
}

uint8_t VM_Filter_ProcessBlock(const uint16_t *samples, uint16_t length, vm_filter_output_t *out)
{
  uint16_t i;
  uint8_t updated = 0U;

  if ((samples == 0) || (out == 0))
  {
    return 0U;
  }

  for (i = 0U; i < length; i++)
  {
    if (VM_Filter_PushSample(samples[i], out) != 0U)
    {
      updated = 1U;
    }
  }

  return updated;
}

void VM_Filter_WaveformReset(void)
{
  vm_filter_reset_ctx(&vm_wave_fir_filter);
  vm_filter_reset_ctx(&vm_wave_kalman_filter);
}

void VM_Filter_ProcessWaveforms(const uint16_t *samples,
                                uint16_t *fir_samples,
                                uint16_t *kalman_samples,
                                uint16_t length)
{
  uint16_t i;
  uint16_t mains_adc;

  if ((samples == 0) || (fir_samples == 0) || (kalman_samples == 0))
  {
    return;
  }

  for (i = 0U; i < length; i++)
  {
    mains_adc = vm_filter_mains_notch_ctx(&vm_wave_fir_filter, samples[i]);
    fir_samples[i] = vm_filter_fir_ctx(&vm_wave_fir_filter, mains_adc);

    mains_adc = vm_filter_mains_notch_ctx(&vm_wave_kalman_filter, samples[i]);
    kalman_samples[i] = vm_filter_kalman_ctx(&vm_wave_kalman_filter, mains_adc);
  }
}

static uint16_t vm_filter_mains_notch(uint16_t sample)
{
  return vm_filter_mains_notch_ctx(&vm_filter, sample);
}

static uint16_t vm_filter_fir(uint16_t sample)
{
  return vm_filter_fir_ctx(&vm_filter, sample);
}

static uint16_t vm_filter_kalman(uint16_t sample)
{
  return vm_filter_kalman_ctx(&vm_filter, sample);
}

static void vm_filter_reset_ctx(vm_filter_ctx_t *ctx)
{
  uint16_t i;

  if (ctx == 0)
  {
    return;
  }

  ctx->oversample_sum = 0U;
  ctx->oversample_count = 0U;
  ctx->mains_sum = 0U;
  ctx->mains_index = 0U;
  ctx->mains_count = 0U;
  ctx->fir_sum = 0U;
  ctx->fir_index = 0U;
  ctx->fir_count = 0U;
  ctx->kalman_x = 0.0f;
  ctx->kalman_p = 1.0f;
  ctx->kalman_q = 0.005f;
  ctx->kalman_r = 8.0f;
  ctx->kalman_ready = 0U;

  for (i = 0U; i < VM_FILTER_MAINS_TAPS; i++)
  {
    ctx->mains_buf[i] = 0U;
  }

  for (i = 0U; i < VM_FILTER_FIR_TAPS; i++)
  {
    ctx->fir_buf[i] = 0U;
  }
}

static uint16_t vm_filter_mains_notch_ctx(vm_filter_ctx_t *ctx, uint16_t sample)
{
  uint16_t average;

  ctx->mains_sum -= ctx->mains_buf[ctx->mains_index];
  ctx->mains_buf[ctx->mains_index] = sample;
  ctx->mains_sum += sample;

  ctx->mains_index++;
  if (ctx->mains_index >= VM_FILTER_MAINS_TAPS)
  {
    ctx->mains_index = 0U;
  }

  if (ctx->mains_count < VM_FILTER_MAINS_TAPS)
  {
    ctx->mains_count++;
  }

  average = (uint16_t)((ctx->mains_sum + (ctx->mains_count / 2U)) / ctx->mains_count);
  return average;
}

static uint16_t vm_filter_fir_ctx(vm_filter_ctx_t *ctx, uint16_t sample)
{
  uint16_t average;

  ctx->fir_sum -= ctx->fir_buf[ctx->fir_index];
  ctx->fir_buf[ctx->fir_index] = sample;
  ctx->fir_sum += sample;

  ctx->fir_index++;
  if (ctx->fir_index >= VM_FILTER_FIR_TAPS)
  {
    ctx->fir_index = 0U;
  }

  if (ctx->fir_count < VM_FILTER_FIR_TAPS)
  {
    ctx->fir_count++;
  }

  average = (uint16_t)((ctx->fir_sum + (ctx->fir_count / 2U)) / ctx->fir_count);
  return average;
}

static uint16_t vm_filter_kalman_ctx(vm_filter_ctx_t *ctx, uint16_t sample)
{
  float k;

  if (ctx->kalman_ready == 0U)
  {
    ctx->kalman_x = (float)sample;
    ctx->kalman_p = 1.0f;
    ctx->kalman_ready = 1U;
  }

  ctx->kalman_p += ctx->kalman_q;
  k = ctx->kalman_p / (ctx->kalman_p + ctx->kalman_r);
  ctx->kalman_x += k * ((float)sample - ctx->kalman_x);
  ctx->kalman_p *= 1.0f - k;

  if (ctx->kalman_x < 0.0f)
  {
    return 0U;
  }

  if (ctx->kalman_x > (float)VM_FILTER_ADC_FULL_SCALE)
  {
    return VM_FILTER_ADC_FULL_SCALE;
  }

  return (uint16_t)(ctx->kalman_x + 0.5f);
}

static int32_t vm_filter_adc_to_uv(int32_t corrected_adc)
{
  int64_t uv;

  uv = (int64_t)corrected_adc * VM_FILTER_ADC_REF_UV * 1000LL;
  uv += (int64_t)VM_FILTER_ADC_FULL_SCALE * (int64_t)vm_filter.gain_x1000 / 2LL;
  uv /= (int64_t)VM_FILTER_ADC_FULL_SCALE * (int64_t)vm_filter.gain_x1000;

  if (uv > 2147483647LL)
  {
    return 2147483647L;
  }

  return (int32_t)uv;
}
