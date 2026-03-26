/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2023 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
#include "main.h"

#include "config.h"
#include "ism330dhcx.h"

#include <math.h>
#include <stdio.h>

#if defined(__has_include)
#if __has_include("arm_math.h")
#define HAS_CMSIS_DSP 1
#include "arm_math.h"
#endif
#endif

#ifndef HAS_CMSIS_DSP
#define HAS_CMSIS_DSP 0
#endif

#define SAMPLE_HZ_TARGET      104U
#define FFT_SIZE              256U
#define PI_F                  3.14159265358979f

static volatile uint8_t g_sample_tick = 0U; // sample beat control
static float g_sample_buf[FFT_SIZE];        // double buffer
static uint32_t g_sample_idx = 0U;          // double buffer
static uint32_t g_block_start_tick = 0U;
static uint32_t g_read_fail_count = 0U;     // mass statistics var
static uint32_t g_repeated_count = 0U;      // mass statistics var
static volatile uint8_t g_half_ready = 0U;  // double buffer
static volatile uint8_t g_full_ready = 0U;  // double buffer
static int16_t g_prev_az = 0;
static int16_t g_min_az = 32767;            // mass statistics var
static int16_t g_max_az = -32768;           // mass statistics var
#if HAS_CMSIS_DSP
static arm_rfft_fast_instance_f32 g_rfft;
static uint8_t g_rfft_inited = 0U;
static float g_fft_in[FFT_SIZE];
static float g_fft_out[FFT_SIZE];
#else
static float g_fft_re[FFT_SIZE];
static float g_fft_im[FFT_SIZE];
#endif
extern TIM_HandleTypeDef htim6;

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim == &htim6) {
    if (g_sample_tick < 250U) {
      g_sample_tick++;
    }
  }
}

void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *hi2c)
{
  ISM330DHCX_I2C_MemRxCpltCallback(hi2c);
}

void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c)
{
  ISM330DHCX_I2C_ErrorCallback(hi2c);
}

static void compute_spectrum_peak(const float *x,
                                  uint32_t n,
                                  float fs,
                                  float *peak_freq,
                                  float *peak_mag)
{
#if HAS_CMSIS_DSP
  uint32_t i;
  uint32_t k;
  float best_mag = 0.0f;
  uint32_t best_bin = 0U;

  if (x == 0 || peak_freq == 0 || peak_mag == 0 || n != FFT_SIZE) {
    return;
  }

  if (!g_rfft_inited) {
    if (arm_rfft_fast_init_f32(&g_rfft, FFT_SIZE) != ARM_MATH_SUCCESS) {
      return;
    }
    g_rfft_inited = 1U;
  }

  for (i = 0U; i < n; i++) {
    g_fft_in[i] = x[i];
  }

  arm_rfft_fast_f32(&g_rfft, g_fft_in, g_fft_out, 0U);

  for (k = 1U; k < (n / 2U); k++) {
    float re = g_fft_out[2U * k];
    float im = g_fft_out[(2U * k) + 1U];
    float mag = sqrtf(re * re + im * im);
    if (mag > best_mag) {
      best_mag = mag;
      best_bin = k;
    }
  }

  *peak_freq = ((float)best_bin * fs) / (float)n;
  *peak_mag = best_mag;
#else
  uint32_t i;
  uint32_t j;
  uint32_t k;
  uint32_t len;
  float best_mag = 0.0f;
  uint32_t best_bin = 0U;

  if (x == 0 || peak_freq == 0 || peak_mag == 0) {
    return;
  }

  for (i = 0U; i < n; i++) {
    g_fft_re[i] = x[i];
    g_fft_im[i] = 0.0f;
  }

  /* Bit-reversal permutation. */
  j = 0U;
  for (i = 1U; i < n; i++) {
    uint32_t bit = n >> 1U;
    while (j & bit) {
      j ^= bit;
      bit >>= 1U;
    }
    j ^= bit;
    if (i < j) {
      float tmp_re = g_fft_re[i];
      float tmp_im = g_fft_im[i];
      g_fft_re[i] = g_fft_re[j];
      g_fft_im[i] = g_fft_im[j];
      g_fft_re[j] = tmp_re;
      g_fft_im[j] = tmp_im;
    }
  }

  /* Iterative radix-2 Cooley-Tukey FFT. */
  for (len = 2U; len <= n; len <<= 1U) {
    uint32_t half = len >> 1U;
    float w_step = -2.0f * PI_F / (float)len;

    for (i = 0U; i < n; i += len) {
      uint32_t m;
      for (m = 0U; m < half; m++) {
        float ang = w_step * (float)m;
        float wr = cosf(ang);
        float wi = sinf(ang);
        uint32_t i0 = i + m;
        uint32_t i1 = i0 + half;
        float tr = wr * g_fft_re[i1] - wi * g_fft_im[i1];
        float ti = wr * g_fft_im[i1] + wi * g_fft_re[i1];
        float ur = g_fft_re[i0];
        float ui = g_fft_im[i0];

        g_fft_re[i0] = ur + tr;
        g_fft_im[i0] = ui + ti;
        g_fft_re[i1] = ur - tr;
        g_fft_im[i1] = ui - ti;
      }
    }
  }

  for (k = 1U; k < (n / 2U); k++) {
    float re = g_fft_re[k];
    float im = g_fft_im[k];
    float mag = sqrtf(re * re + im * im);
    if (mag > best_mag) {
      best_mag = mag;
      best_bin = k;
    }
  }

  *peak_freq = ((float)best_bin * fs) / (float)n;
  *peak_mag = best_mag;
#endif
}

int main(void)
{
  /* Reset of all peripherals */
  HAL_Init();

  /* Configure the system clock */
  SystemClock_Config();

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_USART3_UART_Init();
  MX_I2C1_Init();
  MX_TIM6_Init();

  char msg[128];
  uint8_t sensor_ok = 0U;
  int16_t ax = 0;
  int16_t ay = 0;
  int16_t az = 0;
  uint32_t last_raw_print_idx = 0U;

  print_msg("Starting STEVAL-MKI210V2K sampling+FFT...\r\n");
#if HAS_CMSIS_DSP
  print_msg("FFT backend: CMSIS-DSP (arm_rfft_fast_f32).\r\n");
#else
  print_msg("FFT backend: fallback local FFT (CMSIS-DSP not enabled).\r\n");
#endif

  if (ISM330DHCX_Init()) {
    print_msg("ISM330DHCX init success (WHO_AM_I OK).\r\n");
    if (HAL_TIM_Base_Start_IT(&htim6) != HAL_OK) {
      print_msg("TIM6 start failed.\r\n");
    }
    print_msg("Timer-driven sampling enabled.\r\n");
    sensor_ok = 1U;
  } else {
    print_msg("ISM330DHCX init failed.\r\n");
  }

  while (1)
  {
    if (!sensor_ok) {
      HAL_Delay(1000);
      print_msg("Retry ISM330DHCX init...\r\n");
      if (ISM330DHCX_Init()) {
        print_msg("ISM330DHCX init success (WHO_AM_I OK).\r\n");
        if (HAL_TIM_Base_Start_IT(&htim6) != HAL_OK) {
          print_msg("TIM6 start failed.\r\n");
        }
        print_msg("Timer-driven sampling enabled.\r\n");
        sensor_ok = 1U;
        g_sample_idx = 0U;
        g_read_fail_count = 0U;
        g_repeated_count = 0U;
        g_min_az = 32767;
        g_max_az = -32768;
        g_half_ready = 0U;
        g_full_ready = 0U;
      } else {
        print_msg("ISM330DHCX init failed.\r\n");
      }
      continue;
    }

    while (g_sample_tick > 0U) {
      g_sample_tick--;

      if (!ISM330DHCX_StartAccelReadDMA()) {
        g_read_fail_count++;
      }
    }

    while (ISM330DHCX_FetchLatestAccelRaw(&ax, &ay, &az)) {
      if (g_sample_idx == 0U) {
        g_block_start_tick = HAL_GetTick();
        g_min_az = 32767;
        g_max_az = -32768;
        g_read_fail_count = 0U;
        g_repeated_count = 0U;
        g_half_ready = 0U;
        g_full_ready = 0U;
      }

      g_sample_buf[g_sample_idx] = (float)az;

      if (az < g_min_az) g_min_az = az;
      if (az > g_max_az) g_max_az = az;
      if (g_sample_idx > 0U && az == g_prev_az) {
        g_repeated_count++;
      }
      g_prev_az = az;

      g_sample_idx++;

      if (g_sample_idx == (FFT_SIZE / 2U)) {
        g_half_ready = 1U;
      }
      if (g_sample_idx >= FFT_SIZE) {
        g_sample_idx = 0U;
        g_full_ready = 1U;
      }
    }

    if (g_half_ready) {
      g_half_ready = 0U;
      print_msg("DMA half-buffer ready.\r\n");
    }

    if (g_full_ready) {
      g_full_ready = 0U;
        uint32_t now = HAL_GetTick();
        uint32_t elapsed_ms = now - g_block_start_tick;
        float fs_est = ((float)FFT_SIZE * 1000.0f) / (float)elapsed_ms;
        float peak_freq = 0.0f;
        float peak_mag = 0.0f;

        compute_spectrum_peak(g_sample_buf, FFT_SIZE, fs_est, &peak_freq, &peak_mag);

        sprintf(msg,
          "Fs=%.2fHz target=%uHz peak=%.2fHz mag=%.1f AZ[min,max]=[%d,%d] fail=%u rep=%u\r\n",
                fs_est,
                SAMPLE_HZ_TARGET,
                peak_freq,
                peak_mag,
                g_min_az,
                g_max_az,
          (unsigned int)g_read_fail_count,
          (unsigned int)g_repeated_count);
        print_msg(msg);

        if (fs_est < 95.0f || fs_est > 113.0f) {
          print_msg("WARN: sampling rate out of expected range around 104Hz.\r\n");
        }
        if (g_read_fail_count > 0U) {
          print_msg("WARN: I2C sample read failures detected in this block.\r\n");
        }
        if (g_repeated_count > (FFT_SIZE * 9U / 10U)) {
          print_msg("WARN: repeated samples too many; check sensor motion or bus.\r\n");
        }
    }

    if (g_sample_idx > 0U && (g_sample_idx % 32U) == 0U) {
      if (last_raw_print_idx != g_sample_idx) {
        last_raw_print_idx = g_sample_idx;
        sprintf(msg, "RAW AX=%d AY=%d AZ=%d\r\n", ax, ay, az);
        print_msg(msg);
      }
    } else {
      last_raw_print_idx = 0U;
    }

    HAL_Delay(0);
  }
}

