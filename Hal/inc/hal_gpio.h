/*
 * hal_gpio.h
 *
 * Board GPIO safe state for frtag3_bootloader. See hal_gpio.c.
 */

#ifndef HAL_GPIO_H_
#define HAL_GPIO_H_

#include <stdint.h>

#include "stm32wlxx_hal.h"
#include "hal_bsp.h"

/* Drive every board pin that has no external pull to its safe level. Called
 * from main() right after HAL_Init() and BEFORE SystemClock_Config(), at the
 * 4 MHz reset MSI clock: no delays, no debug output. */
void HAL_GPIO_vInit(void);

/* Push-pull output, no pull, low speed. Writes the level BEFORE switching
 * MODER to output, so the pin never drives the stale ODR value. The port
 * clock must already be on. Accepts a multi-pin mask. */
void HAL_GPIO_vInitOutput(GPIO_TypeDef *GPIOx, uint32_t gpio_pin, GPIO_PinState gpio_pinstate);

/* Input with the given pull. */
void HAL_GPIO_vInitInput(GPIO_TypeDef *GPIOx, uint32_t gpio_pin, uint32_t gpio_pull);

/* Analog mode with the PUPDR field explicitly cleared (the vendor
 * HAL_GPIO_Init() skips PUPDR for analog mode). */
void HAL_GPIO_vInitAnalogNoPull(GPIO_TypeDef *GPIOx, uint32_t gpio_pin);

#endif /* HAL_GPIO_H_ */
