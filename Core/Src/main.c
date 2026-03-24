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

#define SAMPLE_HZ_TARGET      104U
#define FFT_SIZE              256U
#define PI_F                  3.14159265358979f

static volatile uint8_t g_sample_tick = 0U;
static float g_sample_buf[FFT_SIZE];
static uint32_t g_sample_idx = 0U;
static uint32_t g_block_start_tick = 0U;
static uint32_t g_read_fail_count = 0U;
static uint32_t g_repeated_count = 0U;
static volatile uint8_t g_half_ready = 0U;
static volatile uint8_t g_full_ready = 0U;
static int16_t g_prev_az = 0;
static int16_t g_min_az = 32767;
static int16_t g_max_az = -32768;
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
  uint32_t k;
  uint32_t i;
  float best_mag = 0.0f;
  uint32_t best_bin = 0U;

  for (k = 1U; k < (n / 2U); k++) {
    float re = 0.0f;
    float im = 0.0f;
    float ang_base = 2.0f * PI_F * (float)k / (float)n;

    for (i = 0U; i < n; i++) {
      float ang = ang_base * (float)i;
      re += x[i] * cosf(ang);
      im -= x[i] * sinf(ang);
    }

    {
      float mag = sqrtf(re * re + im * im);
      if (mag > best_mag) {
        best_mag = mag;
        best_bin = k;
      }
    }
  }

  *peak_freq = ((float)best_bin * fs) / (float)n;
  *peak_mag = best_mag;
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
                "Fs=%.2fHz target=%uHz peak=%.2fHz mag=%.1f AZ[min,max]=[%d,%d] fail=%lu rep=%lu\r\n",
                fs_est,
                SAMPLE_HZ_TARGET,
                peak_freq,
                peak_mag,
                g_min_az,
                g_max_az,
                g_read_fail_count,
                g_repeated_count);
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

