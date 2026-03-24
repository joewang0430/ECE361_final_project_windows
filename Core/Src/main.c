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

#include <stdio.h>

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
  print_msg("Starting STEVAL-MKI210V2K basic init...\r\n");

  uint8_t sensor_ok = 0;
  uint8_t data_ready = 0;
  uint32_t sample_count = 0;
  uint32_t last_rate_tick = HAL_GetTick();
  int16_t ax = 0;
  int16_t ay = 0;
  int16_t az = 0;
  int16_t prev_ax = 0;
  int16_t prev_ay = 0;
  int16_t prev_az = 0;
  uint32_t repeat_count = 0;

  if (ISM330DHCX_Init()) {
    print_msg("ISM330DHCX init success (WHO_AM_I OK).\r\n");
    print_msg("Streaming raw accel data...\r\n");
    print_msg("Target ODR: 104 Hz\r\n");
    sensor_ok = 1;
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
        print_msg("Streaming raw accel data...\r\n");
        print_msg("Target ODR: 104 Hz\r\n");
        sensor_ok = 1;
        sample_count = 0;
        repeat_count = 0;
        last_rate_tick = HAL_GetTick();
      } else {
        print_msg("ISM330DHCX init failed.\r\n");
      }
      continue;
    }

    if (ISM330DHCX_AccelDataReady(&data_ready) && data_ready) {
      if (ISM330DHCX_ReadAccelRaw(&ax, &ay, &az)) {
        sample_count++;
        sprintf(msg, "AX=%d AY=%d AZ=%d\r\n", ax, ay, az);
        print_msg(msg);

        if (ax == prev_ax && ay == prev_ay && az == prev_az) {
          repeat_count++;
          if (repeat_count == 50U) {
            print_msg("WARN: repeated samples >= 50, check vibration/input coupling.\r\n");
          }
        } else {
          repeat_count = 0;
          prev_ax = ax;
          prev_ay = ay;
          prev_az = az;
        }
      }
    }

    {
      uint32_t now = HAL_GetTick();
      uint32_t elapsed = now - last_rate_tick;
      if (elapsed >= 1000U) {
        uint32_t hz_x10 = (sample_count * 10000U) / elapsed;
        sprintf(msg,
                "RATE=%lu.%lu Hz (samples=%lu in %lums)\r\n",
                hz_x10 / 10U,
                hz_x10 % 10U,
                sample_count,
                elapsed);
        print_msg(msg);

        if (hz_x10 < 850U || hz_x10 > 1250U) {
          print_msg("WARN: sample rate out of expected range around 104Hz.\r\n");
        }

        sample_count = 0;
        last_rate_tick = now;
      }
    }

    HAL_Delay(1);
  }
}

