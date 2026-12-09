/*
 * hal_gpio.c
 *
 * Board GPIO safe state for frtag3_bootloader, ported from frtag3's
 * Hal/src/hal_gpio.c (HAL_GPIO_vInit and its three pin helpers). The STOP2
 * parking and LED-permission parts of that file are not ported: the
 * bootloader never sleeps.
 *
 * Why the bootloader needs this at all: it is the first code that runs after
 * every reset, and its SystemClock_Config() starts the LSE crystal, which can
 * take seconds on a cold start (LSE_STARTUP_TIMEOUT is 5 s) - or never finish,
 * ending in Error_Handler(). The frtag2 bootloader set up nothing but its two
 * LEDs before that, so for the whole LSE start every board pin without an
 * external pull floated: the secondary's GNSS LDO enable (PA0) could drift on,
 * the accelerometer chip select (PA11) could drift low, and so on. The
 * application's own HAL_GPIO_vInit() ran far too late to help - after the LSE
 * start, the external-flash verify and, on an OTA boot, the whole
 * internal-flash reprogram. HAL_GPIO_vInit() below runs before all of that.
 *
 * The levels match frtag3's HAL_GPIO_vInit() exactly, so the board sees one
 * consistent state from reset through to the application. The one deliberate
 * gap is the jump: BL_vJumpToApp() calls HAL_DeInit(), whose AHB2 reset
 * returns every GPIO to its reset state, and the application re-drives them
 * in its own HAL_GPIO_vInit() a few microseconds later (the LSE is running by
 * then, so there is no long wait in between).
 *
 * Runs at the 4 MHz reset MSI clock with no tick configured beyond HAL_Init:
 * keep it free of delays and debug output.
 */

#include "hal_gpio.h"

/* Role-mapped LED pins (see LEDs in hal_bsp.h). SECONDARY map until
 * HAL_GPIO_vInit() has read the role strap. */
uint16_t g_u16BspLedGreenPin = BSP_LED_GREEN_PIN_SECONDARY;
uint16_t g_u16BspLedAuxPin   = BSP_LED_AUX_PIN_SECONDARY;

void HAL_GPIO_vInit(void)
{
    /* Port clocks first: the output helper writes the level through BSRR
     * before switching the mode, and a BSRR write is silently lost while its
     * port clock is off. GPIOH is not enabled - its only bonded pin is PH3
     * (BOOT0), which is never touched. */
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();

    /* Role strap: input, no internal pull (the external 10k defines it).
     * Read here, ahead of the LEDs, because which pin is green depends on the
     * role. The strap is a 10k into a few pF, settled within a microsecond;
     * the short spin covers that and the input synchroniser with margin at
     * the 4 MHz reset clock, and costs a few microseconds of the boot
     * indicator. */
    HAL_GPIO_vInitInput(BSP_ROLE_BIT0_PORT, BSP_ROLE_BIT0_PIN, GPIO_NOPULL);
    for (volatile uint32_t u32Spin = 0U; u32Spin < 16U; u32Spin++) { }
    if (HAL_GPIO_ReadPin(BSP_ROLE_BIT0_PORT, BSP_ROLE_BIT0_PIN) == GPIO_PIN_SET)
    {
        g_u16BspLedGreenPin = BSP_LED_GREEN_PIN_PRIMARY;
        g_u16BspLedAuxPin   = BSP_LED_AUX_PIN_PRIMARY;
    }

    /* LEDs: red and green on as the boot indicator - first after the role,
     * so a board that then hangs in the LSE start shows two solid LEDs rather
     * than looking dead. LED_AUX (blue on a secondary, yellow on a primary)
     * is driven off; on a primary that is PB4, which also clears its NJTRST
     * reset pull-up by leaving it a push-pull output (on a secondary PB4 is
     * green and becomes an output just the same). */
    HAL_GPIO_vInitOutput(BSP_LED_RED_PORT, BSP_LED_RED_PIN | BSP_LED_GREEN_PIN, GPIO_PIN_SET);
    HAL_GPIO_vInitOutput(BSP_LED_AUX_PORT, BSP_LED_AUX_PIN, GPIO_PIN_RESET);

    /* PA0 low: GNSS off on a secondary, no fr9 session request on a primary.
     * No external pull - this is the pin that matters most. */
    HAL_GPIO_vInitOutput(BSP_GNSS_ON_PORT, BSP_GNSS_ON_PIN, GPIO_PIN_RESET);

    /* Chip selects idle high. ACC_CS is driven on both roles because the role
     * is not read here; driving an empty primary footprint high costs
     * nothing. FLASH_CS (10k external pull-up) is driven too, so ODR already
     * holds 1 when HAL_SPI_vInit() later re-initialises the pin as an output
     * and the flash never sees a CS low pulse at boot. */
    HAL_GPIO_vInitOutput(BSP_ACC_CS_PORT,   BSP_ACC_CS_PIN,   GPIO_PIN_SET);
    HAL_GPIO_vInitOutput(BSP_FLASH_CS_PORT, BSP_FLASH_CS_PIN, GPIO_PIN_SET);

    /* Flash SCK and MOSI low (CPOL = 0 idle) until HAL_SPI_vInit() switches
     * them to SPI2; MISO stays at its reset analog state. */
    HAL_GPIO_vInitOutput(BSP_FLASH_SCK_PORT,  BSP_FLASH_SCK_PIN,  GPIO_PIN_RESET);
    HAL_GPIO_vInitOutput(BSP_FLASH_MOSI_PORT, BSP_FLASH_MOSI_PIN, GPIO_PIN_RESET);

    /* Battery divider bias off. */
    HAL_GPIO_vInitOutput(BSP_BAT_BIAS_ENABLE_PORT, BSP_BAT_BIAS_ENABLE_PIN, GPIO_PIN_RESET);

    /* Unconnected pins and the solar ADC input: analog, no pull. */
    HAL_GPIO_vInitAnalogNoPull(BSP_UNUSED_PB2_PORT, BSP_UNUSED_PB2_PIN | BSP_VSOLAR_MEAS_PIN);
    HAL_GPIO_vInitAnalogNoPull(BSP_UNUSED_PA9_PORT, BSP_UNUSED_PA9_PIN);

    /* ACC_INT, routed but unused: analog, no pull. */
    HAL_GPIO_vInitAnalogNoPull(BSP_ACC_INT_PORT, BSP_ACC_INT_PIN);

    /* Never touched: PA13/PA14 (SWD), PC14/PC15 (LSE crystal), PH3 (BOOT0),
     * PB0 (radio TCXO supply), PA2 (debug UART TX, owned by bl_dbg.c). */
}

void HAL_GPIO_vInitOutput(GPIO_TypeDef *GPIOx, uint32_t gpio_pin, GPIO_PinState gpio_pinstate)
{
    GPIO_InitTypeDef gpio = {0};
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    gpio.Mode  = GPIO_MODE_OUTPUT_PP;
    gpio.Pull  = GPIO_NOPULL;
    gpio.Pin   = gpio_pin;

    /* Level first, mode second, so the pin starts out driving the requested
     * level instead of the reset ODR value (0) for a few cycles. */
    HAL_GPIO_WritePin(GPIOx, (uint16_t)gpio_pin, gpio_pinstate);
    HAL_GPIO_Init(GPIOx, &gpio);
}

void HAL_GPIO_vInitInput(GPIO_TypeDef *GPIOx, uint32_t gpio_pin, uint32_t gpio_pull)
{
    GPIO_InitTypeDef gpio = {0};
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    gpio.Mode  = GPIO_MODE_INPUT;
    gpio.Pull  = gpio_pull;
    gpio.Pin   = gpio_pin;
    HAL_GPIO_Init(GPIOx, &gpio);
}

void HAL_GPIO_vInitAnalogNoPull(GPIO_TypeDef *GPIOx, uint32_t gpio_pin)
{
    GPIO_InitTypeDef gpio = {0};
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    gpio.Mode  = GPIO_MODE_ANALOG;
    gpio.Pull  = GPIO_NOPULL;
    gpio.Pin   = gpio_pin;
    HAL_GPIO_Init(GPIOx, &gpio);

    /* HAL_GPIO_Init() does not write PUPDR in analog mode, so clear the
     * field explicitly (see the frtag3 original for the full reasoning). */
    uint32_t u32PupdMask = 0U;
    for (uint32_t u32Pos = 0U; u32Pos < 16U; u32Pos++)
    {
        if ((gpio_pin & (1UL << u32Pos)) != 0U)
            u32PupdMask |= (GPIO_PUPDR_PUPD0 << (u32Pos * 2U));
    }
    GPIOx->PUPDR &= ~u32PupdMask;
}
