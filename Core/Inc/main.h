/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file — trimmed for frtag3_bootloader.
  *                   Only the pins the bootloader actually touches (status
  *                   LEDs, external NOR flash SPI2 bus) are kept; the rest
  *                   of frtag3's board pinout (GNSS, ACC, ADC, debug UART)
  *                   is not needed here.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32wlxx_hal.h"

void Error_Handler(void);

/* -----------------------------------------------------------------------
 * LEDs
 * ----------------------------------------------------------------------- */
/* Tagskaap V3 RevA: PB5 red, PB8 green (yellow on frtag2), PB4 the third
 * LED - blue on a secondary, yellow on a primary - all active high. These
 * are the schematic names. The code does not use LED_GREEN_Pin or
 * LED_AUX_Pin: on a secondary green is actually PB4, so Hal/hal_bsp.h maps
 * green and AUX per role. The bootloader drives red and green; LED_AUX is
 * held off. */
#define LED_RED_Pin GPIO_PIN_5
#define LED_RED_GPIO_Port GPIOB
#define LED_GREEN_Pin GPIO_PIN_8
#define LED_GREEN_GPIO_Port GPIOB
#define LED_AUX_Pin GPIO_PIN_4
#define LED_AUX_GPIO_Port GPIOB

/* -----------------------------------------------------------------------
 * External Flash SPI2 (labelled "SD_*" by the .ioc pinout, same physical
 * bus frtag3 calls its NOR flash bus)
 * ----------------------------------------------------------------------- */
#define SD_SO_Pin GPIO_PIN_5
#define SD_SO_GPIO_Port GPIOA
#define SD_SCLK_Pin GPIO_PIN_8
#define SD_SCLK_GPIO_Port GPIOA
#define SD_SI_Pin GPIO_PIN_10
#define SD_SI_GPIO_Port GPIOA
#define SD_CS_Pin GPIO_PIN_15
#define SD_CS_GPIO_Port GPIOA

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
