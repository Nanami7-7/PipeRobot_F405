/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    iwdg.c
  * @brief   This file provides code for the configuration
  *          of the independent watchdog.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
#include "iwdg.h"

IWDG_HandleTypeDef hiwdg;

/*
 * CubeMX configuration: LSI nominally 32 kHz, prescaler 64, reload 1000.
 * The resulting nominal timeout is about 2.0 s. Calling this function starts
 * the hardware watchdog; the current main path deliberately does not call it
 * until the health-gated refresh/runtime adapter is wired and verified.
 */
void MX_IWDG_Init(void)
{
  hiwdg.Instance = IWDG;
  hiwdg.Init.Prescaler = IWDG_PRESCALER_64;
  hiwdg.Init.Reload = 1000U;

  if (HAL_IWDG_Init(&hiwdg) != HAL_OK)
  {
    Error_Handler();
  }
}
