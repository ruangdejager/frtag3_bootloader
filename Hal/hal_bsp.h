/*
 * hal_bsp.h
 *
 * Board pin map for frtag3_bootloader on the Tagskaap V3 RevA boards - the
 * secondary collar tag (Tagskaap3RevA) and the primary daughter board that
 * plugs into the fr9 (Tagskaap3RevA_DB). It holds only the subset of frtag3's
 * own Hal/hal_bsp.h the bootloader touches:
 *
 *   - the three status LEDs and the external NOR flash SPI2 bus, which it
 *     uses, and
 *   - every board pin that has no external pull and would otherwise float
 *     from reset, which HAL_GPIO_vInit() drives to a safe level before the
 *     LSE start (see hal_gpio.c for why that ordering matters).
 *
 * Values are copied from ../frtag3/Hal/hal_bsp.h, which carries the full
 * per-pin rationale. If the board pinout changes, change both files.
 */

#ifndef HAL_BSP_H_
#define HAL_BSP_H_

#include "stm32wlxx_hal.h"
#include "main.h"

/* -----------------------------------------------------------------------
 * LEDs - all on GPIOB, all active high (pin high = LED on). Which pin is
 * green depends on the role:
 *
 *             SECONDARY        PRIMARY
 *   PB5       red              red
 *   PB4       green            yellow (AUX)
 *   PB8       blue (AUX)       green
 *
 * The bootloader drives red and green and keeps AUX off.
 *
 * The secondary's schematic puts green on PB8 and blue on PB4, but on the
 * first V3 RevA secondary (2026-12-08) PB8 lit blue: the green and blue dies
 * of its RGB package are crossed against the schematic symbol. The primary's
 * discrete LEDs follow the schematic. Same map as frtag3's Hal/hal_bsp.h
 * (BSP_LED_vSetRole there); keep the two in step, and drop the per-role map
 * once a hardware revision fixes the secondary.
 *
 * HAL_GPIO_vInit() reads the role strap and sets the two role-dependent pins
 * below before it lights anything. Until it has run they hold the SECONDARY
 * map.
 * ----------------------------------------------------------------------- */
#define BSP_LED_PORT                    GPIOB
#define BSP_LED_RED_PORT                BSP_LED_PORT
#define BSP_LED_RED_PIN                 GPIO_PIN_5
#define BSP_LED_GREEN_PIN_SECONDARY     GPIO_PIN_4
#define BSP_LED_AUX_PIN_SECONDARY       GPIO_PIN_8
#define BSP_LED_GREEN_PIN_PRIMARY       GPIO_PIN_8
#define BSP_LED_AUX_PIN_PRIMARY         GPIO_PIN_4

/* Role-mapped green and AUX pins, defined and set in hal_gpio.c. */
extern uint16_t g_u16BspLedGreenPin;
extern uint16_t g_u16BspLedAuxPin;

#define BSP_LED_GREEN_PORT      BSP_LED_PORT
#define BSP_LED_GREEN_PIN       g_u16BspLedGreenPin
#define BSP_LED_AUX_PORT        BSP_LED_PORT
#define BSP_LED_AUX_PIN         g_u16BspLedAuxPin

/* -----------------------------------------------------------------------
 * External Flash SPI (SPI2) - AT25EU0041A, 512 KB NOR flash, fitted on both
 * roles. WP#/HOLD# are unconnected; CS has a 10k pull-up.
 * ----------------------------------------------------------------------- */
#define BSP_FLASH_MISO_PORT         SD_SO_GPIO_Port
#define BSP_FLASH_MISO_PIN          SD_SO_Pin
#define BSP_FLASH_SCK_PORT          SD_SCLK_GPIO_Port
#define BSP_FLASH_SCK_PIN           SD_SCLK_Pin
#define BSP_FLASH_MOSI_PORT         SD_SI_GPIO_Port
#define BSP_FLASH_MOSI_PIN          SD_SI_Pin
#define BSP_FLASH_CS_PORT           SD_CS_GPIO_Port
#define BSP_FLASH_CS_PIN            SD_CS_Pin

/* -----------------------------------------------------------------------
 * Safe-state pins (driven or parked by HAL_GPIO_vInit, otherwise unused by
 * the bootloader)
 * ----------------------------------------------------------------------- */

/* PA0: GNSS LDO enable on a secondary, fr9 wake line on a primary. Active
 * high, no external pull - held low (GNSS off / no fr9 request). */
#define BSP_GNSS_ON_PORT            GPIOA
#define BSP_GNSS_ON_PIN             GPIO_PIN_0

/* PA11: accelerometer chip select (secondary only, empty footprint on a
 * primary), no external pull - held high (deselected) on both roles. */
#define BSP_ACC_CS_PORT             GPIOA
#define BSP_ACC_CS_PIN              GPIO_PIN_11

/* PA4: battery-divider bias load switch (secondary), active high, no
 * external pull - held low. */
#define BSP_BAT_BIAS_ENABLE_PORT    GPIOA
#define BSP_BAT_BIAS_ENABLE_PIN     GPIO_PIN_4

/* PB3: solar divider ADC input. Resets as JTDO, i.e. a digital input stage
 * on the divider voltage - parked analog. */
#define BSP_VSOLAR_MEAS_PORT        GPIOB
#define BSP_VSOLAR_MEAS_PIN         GPIO_PIN_3

/* PB2, PA9: unconnected on both final boards (they drove the RF switch on
 * the pre-production board) - parked analog. */
#define BSP_UNUSED_PB2_PORT         GPIOB
#define BSP_UNUSED_PB2_PIN          GPIO_PIN_2
#define BSP_UNUSED_PA9_PORT         GPIOA
#define BSP_UNUSED_PA9_PIN          GPIO_PIN_9

/* PB12: ROLE_BIT0 strap, primary = HIGH / secondary = LOW via a 10k
 * external resistor - input with no internal pull. HAL_GPIO_vInit() reads it
 * for the LED map; the app reads it again for everything else. */
#define BSP_ROLE_BIT0_PORT          GPIOB
#define BSP_ROLE_BIT0_PIN           GPIO_PIN_12

/* PC13: ACC_INT, routed but unused - parked analog. */
#define BSP_ACC_INT_PORT            GPIOC
#define BSP_ACC_INT_PIN             GPIO_PIN_13

#endif /* HAL_BSP_H_ */
