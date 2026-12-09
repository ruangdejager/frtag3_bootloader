/*
 * main.c  (fr_bootloader/src/main.c)
 *
 * frtag3 OTA bootloader for the Tagskaap V3 RevA boards. No RTOS, no
 * coroutines: runs once per reset, polling only. Sole main() for the whole
 * project - Core/Src/main.c doesn't exist.
 *
 * Boot flow:
 *   1. Drive the board pins to their safe state (HAL_GPIO_vInit), THEN start
 *      the clocks. The LSE start can take seconds; see hal_gpio.c.
 *   2. Read the OTA metadata record from external NOR flash (layout in
 *      Fota_Config.h - the contract constants there must match the
 *      application's copy).
 *   3. If the record is VALID and its version is strictly newer than the
 *      version currently installed (read directly from internal flash at
 *      OTA_FW_INFO_ADDR - a FwVersion_t compiled into the app image itself,
 *      see version_config.c on the app side), check the staged image's
 *      XOR-8 and its own embedded version, then install it (below).
 *   4. Jump to the application only if it passes BL_bAppLooksValid().
 *      Otherwise stay in the recovery loop, which resets after a few seconds
 *      so the install is retried.
 *
 * ---- Install sequence and power-cut guarantees (review B01, 2026-11-13) ----
 *
 * The frtag2 bootloader this was forked from programmed internal flash from
 * page 0 upwards. Page 0 holds the vector table AND the app's .fw_info record
 * (OTA_FW_INFO_ADDR = app base + 0x200), which is the only thing step 3
 * consults to decide "what is installed". A power cut after page 0 was
 * written therefore left a half-programmed image that already reported the
 * NEW version: the next boot saw "staged == installed", skipped the install
 * and jumped into it. It also ignored scratch read errors, carried on after
 * failed erase/program retries, always reported success and jumped without
 * looking at what it had written. On a tag that would be a brick needing a
 * debugger, from nothing more than a flat battery at the wrong moment.
 *
 * The install is now "invalidate first, commit last":
 *
 *   a. Erase page 0 FIRST. From this instant BL_u32GetInstalledVersion()
 *      reads 0 ("no app"), so any staged image is strictly newer and any
 *      reset - power cut, watchdog, failure below - makes the next boot
 *      start the install again from the untouched scratch copy. This holds
 *      at any version, including re-installing the same version.
 *   b. Program pages 1..N-1. Each page is read from scratch, erased,
 *      programmed and read back against the buffer. Any read, erase,
 *      program or compare failure stops the install immediately; nothing is
 *      ever programmed from a buffer whose scratch read failed.
 *   c. Program page 0 LAST, with the same checks. Only now does the
 *      installed version become the new one: page 0 is the commit record.
 *
 * Every state a reset can leave is therefore either "page 0 erased", which
 * reinstalls, or "fully programmed and verified". The scratch image is NEVER
 * erased here - the primary re-reads it later to distribute the same image to
 * secondaries over LoRa, and it is the recovery source for step a.
 */

#include <string.h>

#include "main.h"
#include "hal_bsp.h"
#include "hal_gpio.h"
#include "hal_spi.h"
#include "hal_wdt.h"
#include "hal_rtc.h"
#include "Flash.h"
#include "Fota_Config.h"
#include "bl_dbg.h"

/* Read by frtag3's build_scripts/create_release_hex_files.ps1 (regex
 * '_BL_VER\s+(\d+)') to name the combined release hex, and stored in
 * TAMP->BKP2R on every boot. 2 = first frtag3_bootloader: transactional
 * install and V3 RevA safe pins. 1 was the frtag2 bootloader. */
#define FRTAG_BL_VER   2U

#define INTERNAL_FLASH_PAGE_SIZE   2048UL

/* STM32WLE5CC SRAM: SRAM1 + SRAM2, contiguous, 64 KB from 0x20000000. The
 * app's linker script sets _estack = ORIGIN(RAM) + LENGTH(RAM), i.e. the
 * very end of this range, so a valid initial SP is (start, end]. */
#define BL_SRAM_START              SRAM1_BASE
#define BL_SRAM_END                (SRAM2_BASE + SRAM2_SIZE)

/* How long the recovery loop shows its LED code before resetting to retry.
 * Shorter than the IWDG period would be needed only if the watchdog were
 * not fed in the loop; it is, so this is purely "how often to retry". */
#define BL_RECOVERY_RESET_MS       5000U

typedef void (*pFunction)(void);

static uint8_t au8PageBuf[INTERNAL_FLASH_PAGE_SIZE];

/* --------------------------------------------------------------------------
 * SystemClock_Config — HSI + LSE, PLL -> 48 MHz.
 * -------------------------------------------------------------------------- */
void SystemClock_Config(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

    HAL_PWR_EnableBkUpAccess();
    __HAL_RCC_LSEDRIVE_CONFIG(RCC_LSEDRIVE_LOW);

    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

    RCC_OscInitStruct.OscillatorType      = RCC_OSCILLATORTYPE_HSI | RCC_OSCILLATORTYPE_LSE;
    RCC_OscInitStruct.LSEState            = RCC_LSE_ON;
    RCC_OscInitStruct.HSIState            = RCC_HSI_ON;
    RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
    RCC_OscInitStruct.PLL.PLLState        = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource       = RCC_PLLSOURCE_HSI;
    RCC_OscInitStruct.PLL.PLLM            = RCC_PLLM_DIV1;
    RCC_OscInitStruct.PLL.PLLN            = 12;
    RCC_OscInitStruct.PLL.PLLP            = RCC_PLLP_DIV2;
    RCC_OscInitStruct.PLL.PLLR            = RCC_PLLR_DIV4;
    RCC_OscInitStruct.PLL.PLLQ            = RCC_PLLQ_DIV2;
    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
        Error_Handler();

    RCC_ClkInitStruct.ClockType      = RCC_CLOCKTYPE_HCLK3 | RCC_CLOCKTYPE_HCLK
                                     | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1
                                     | RCC_CLOCKTYPE_PCLK2;
    RCC_ClkInitStruct.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.AHBCLKDivider  = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;
    RCC_ClkInitStruct.AHBCLK3Divider = RCC_SYSCLK_DIV1;
    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
        Error_Handler();
}

/* Red and green status LEDs (PB5, and PB4 on a secondary or PB8 on a
 * primary - see LEDs in hal_bsp.h). LED_AUX stays off throughout;
 * HAL_GPIO_vInit set it up that way. */
static void BL_vLeds(bool bRed, bool bGreen)
{
    HAL_GPIO_WritePin(BSP_LED_RED_PORT,   BSP_LED_RED_PIN,   bRed   ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(BSP_LED_GREEN_PORT, BSP_LED_GREEN_PIN, bGreen ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void LED_vFlash(GPIO_TypeDef *pPort, uint16_t u16Pin, uint32_t u32Ms)
{
    HAL_GPIO_WritePin(pPort, u16Pin, GPIO_PIN_SET);
    HAL_Delay(u32Ms);
    HAL_GPIO_WritePin(pPort, u16Pin, GPIO_PIN_RESET);
}

void Error_Handler(void)
{
    __disable_irq();
    while (1) { }
}

/* --------------------------------------------------------------------------
 * OTA metadata read — bootloader only ever reads this record; the app
 * writes VALID and the primary writes DISTRIBUTED.
 * -------------------------------------------------------------------------- */
typedef struct
{
    uint32_t u32Version;
    uint32_t u32StopAddr;
    uint32_t u32SizeBytes;
    uint8_t  u8Xor8;
    bool     bValid;
} OtaMeta_t;

static uint32_t GetU32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8)
         | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static uint16_t GetU16(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static bool OTA_bGetMeta(OtaMeta_t *pt)
{
    uint8_t au8Rec[OTA_META_RECORD_LEN];
    memset(au8Rec, 0, sizeof(au8Rec));

    if (!FLASH_vRead(OTA_META_ADDR, au8Rec, sizeof(au8Rec)))
        return false;

    if (GetU32(&au8Rec[OTA_META_OFF_MAGIC]) != OTA_META_MAGIC)
        return false;

    pt->u32Version   = GetU32(&au8Rec[OTA_META_OFF_VERSION]);
    pt->u32StopAddr  = GetU32(&au8Rec[OTA_META_OFF_STOP_ADDR]);
    pt->u32SizeBytes = GetU32(&au8Rec[OTA_META_OFF_SIZE]);
    pt->u8Xor8       = au8Rec[OTA_META_OFF_XOR8];
    pt->bValid       = (au8Rec[OTA_META_OFF_VALID] == OTA_META_MARKER);

    if (pt->u32SizeBytes == 0UL || pt->u32SizeBytes > OTA_APP_MAX_SIZE)
        return false;

    return pt->bValid;
}

/* MMmmpp packing shared by the metadata version, the installed version and
 * the staged image's own fw_info. An all-0xFFFF record (erased flash) packs
 * to 0, "nothing there", rather than to a huge version - otherwise a blank
 * chip, or an install interrupted after step a, would look infinitely up to
 * date and never be programmed. */
static uint32_t BL_u32PackVersion(uint16_t u16Major, uint16_t u16Minor, uint16_t u16Patch)
{
    if (u16Major == 0xFFFFU && u16Minor == 0xFFFFU && u16Patch == 0xFFFFU)
        return 0U;

    return (uint32_t)u16Major * 10000UL
         + (uint32_t)u16Minor * 100UL
         + (uint32_t)u16Patch;
}

/* Installed app version, read straight out of internal flash at the fixed
 * address the app's own linker script places its FwVersion_t at (see
 * version_config.c, Fota_Config.h). Internal flash is memory-mapped, so
 * this is a plain pointer read — no driver, no RTC/backup-domain
 * dependency (that dependency is exactly what made the older TAMP-backup-
 * register approach unreliable: the app wrote it before the RTC clock was
 * enabled and the write silently no-op'd).
 *
 * Because the record lives in page 0, and page 0 is erased first and
 * programmed last, this also reads 0 for an install that has not finished. */
static uint32_t BL_u32GetInstalledVersion(void)
{
    const FwVersion_t *pt = (const FwVersion_t *)OTA_FW_INFO_ADDR;
    return BL_u32PackVersion(pt->major, pt->minor, pt->patch);
}

/* XOR-8 over scratch 0..size-1. Returns false on any read failure.
 *
 * The frtag2 version returned (uint8_t)~xor on a read error "to force a
 * mismatch", but an in-band value cannot force anything: the complement of a
 * partial XOR equals the expected checksum 1 time in 256, and then an image
 * that could not even be read would have been installed. The read outcome is
 * now its own return value. */
static bool OTA_bCalcXor(uint32_t u32SizeBytes, uint8_t *pu8Xor)
{
    uint8_t  au8Buf[OTA_XOR_BUF_LEN];
    uint8_t  u8Xor     = 0U;
    uint32_t u32Addr   = OTA_SCRATCH_START_ADDR;
    uint32_t u32Remain = u32SizeBytes;

    while (u32Remain > 0U)
    {
        uint16_t u16Chunk = (u32Remain > sizeof(au8Buf))
                            ? (uint16_t)sizeof(au8Buf) : (uint16_t)u32Remain;
        if (!FLASH_vRead(u32Addr, au8Buf, u16Chunk))
            return false;
        for (uint16_t i = 0; i < u16Chunk; i++)
            u8Xor ^= au8Buf[i];
        u32Addr   += u16Chunk;
        u32Remain -= u16Chunk;
        HAL_WDT_vReset();
    }
    *pu8Xor = u8Xor;
    return true;
}

/* Does the staged image say it is the version the metadata says it is?
 *
 * The scratch is byte-mapped onto the app region, so the staged image carries
 * its own fw_info at OTA_FW_INFO_OFFSET. This is the same identity check the
 * app already makes before accepting and distributing an image, repeated at
 * the install boundary because the bootloader is the last line: on
 * 2026-09-01 every upstream layer agreed on a version number that the bytes
 * did not carry (see the OTA_FW_INFO_OFFSET comment in the app's
 * Fota_Config.h). Installing such an image would also loop - it boots
 * reporting a different version and is offered the "new" one again. */
static bool OTA_bStagedIdentityOk(const OtaMeta_t *pt, uint32_t *pu32StagedVer)
{
    uint8_t au8Info[sizeof(FwVersion_t)];

    *pu32StagedVer = 0U;
    if (pt->u32SizeBytes < OTA_FW_INFO_OFFSET + sizeof(au8Info))
        return false;
    if (!FLASH_vRead(OTA_SCRATCH_START_ADDR + OTA_FW_INFO_OFFSET, au8Info, sizeof(au8Info)))
        return false;

    *pu32StagedVer = BL_u32PackVersion(GetU16(&au8Info[0]), GetU16(&au8Info[2]), GetU16(&au8Info[4]));
    return (*pu32StagedVer != 0U) && (*pu32StagedVer == pt->u32Version);
}

/* --------------------------------------------------------------------------
 * Internal-flash programming from scratchpad.
 *
 * Per-op Unlock -> CLEAR_FLAG(ALL_ERRORS) -> op (retry once) -> Lock is
 * the same pattern frtag3's flashLog.c uses on this exact chip. Do NOT
 * hold the flash unlocked across the whole session and do NOT skip the
 * flag clear — the HAL treats any latched SR error (including OPTVERR
 * left set by the option-byte load at reset) as a prior-op failure and
 * returns HAL_ERROR without ever writing CR.
 *
 * LED heartbeat runs while erasing/programming so a bench operator can see
 * the device is actually working: red 20 ms on / 80 ms off, then green
 * 20 ms on / 80 ms off, repeating (200 ms cycle). The XOR-verify pass right
 * before this (see main()) lights both LEDs solid instead — visually
 * distinct from this blink pattern, so "verifying" and "programming" don't
 * look the same on the bench.
 * -------------------------------------------------------------------------- */
static void BL_vLedHeartbeat(uint32_t u32NowMs, uint32_t u32StartMs)
{
    uint32_t u32Phase = (u32NowMs - u32StartMs) % 200U;
    /*   0..19   -> RED on
     *  20..99   -> both off
     * 100..119  -> GREEN on
     * 120..199  -> both off
     */
    BL_vLeds(u32Phase < 20U, (u32Phase >= 100U) && (u32Phase < 120U));
}

/* Erase one internal 2 KB page, one retry. */
static bool BL_bErasePage(uint32_t u32PageAddr)
{
    FLASH_EraseInitTypeDef erase = {0};
    uint32_t u32PageError = 0U;
    erase.TypeErase = FLASH_TYPEERASE_PAGES;
    erase.Page      = (u32PageAddr - FLASH_BASE) / INTERNAL_FLASH_PAGE_SIZE;
    erase.NbPages   = 1U;

    HAL_StatusTypeDef status;
    HAL_FLASH_Unlock();
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_ALL_ERRORS);
    status = HAL_FLASHEx_Erase(&erase, &u32PageError);
    if (status != HAL_OK)
    {
        __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_ALL_ERRORS);
        status = HAL_FLASHEx_Erase(&erase, &u32PageError);
    }
    HAL_FLASH_Lock();
    return status == HAL_OK;
}

/* Install image page u32Page (0-based): read it from scratch, erase the
 * destination, program it, read it back. Returns false at the first failure
 * of any step, before touching anything further. The last page of the image
 * may be partial; the rest of the buffer is 0xFF (erased), so the whole page
 * is programmed and compared. */
static bool BL_bInstallPage(const OtaMeta_t *pt, uint32_t u32Page)
{
    uint32_t u32Offset  = u32Page * INTERNAL_FLASH_PAGE_SIZE;
    uint32_t u32DstAddr = OTA_APP_BASE_ADDR + u32Offset;
    uint32_t u32Remain  = pt->u32SizeBytes - u32Offset;
    uint16_t u16Chunk   = (u32Remain > INTERNAL_FLASH_PAGE_SIZE)
                          ? (uint16_t)INTERNAL_FLASH_PAGE_SIZE : (uint16_t)u32Remain;

    memset(au8PageBuf, 0xFF, sizeof(au8PageBuf));
    if (!FLASH_vRead(OTA_SCRATCH_START_ADDR + u32Offset, au8PageBuf, u16Chunk))
    {
        BL_DBG_vPuts("  scratch read FAILED at page ");
        BL_DBG_vPutDec32(u32Page);
        BL_DBG_vPuts("\r\n");
        return false;
    }

    if (!BL_bErasePage(u32DstAddr))
    {
        BL_DBG_vPuts("  erase FAILED at page ");
        BL_DBG_vPutDec32(u32Page);
        BL_DBG_vPuts("\r\n");
        return false;
    }

    for (uint32_t off = 0; off < INTERNAL_FLASH_PAGE_SIZE; off += 8U)
    {
        uint64_t u64Data;
        memcpy(&u64Data, &au8PageBuf[off], 8U);

        HAL_StatusTypeDef status;
        HAL_FLASH_Unlock();
        __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_ALL_ERRORS);
        status = HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD,
                                   u32DstAddr + off, u64Data);
        if (status != HAL_OK)
        {
            __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_ALL_ERRORS);
            status = HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD,
                                       u32DstAddr + off, u64Data);
        }
        HAL_FLASH_Lock();

        if (status != HAL_OK)
        {
            BL_DBG_vPuts("  program FAILED at 0x");
            BL_DBG_vPutHex32(u32DstAddr + off);
            BL_DBG_vPuts("\r\n");
            return false;
        }
    }

    /* Read back through the memory map. HAL_FLASHEx_Erase flushed the flash
     * caches for this page and nothing has read it since, so this compares
     * the array contents, not a stale cache line. */
    if (memcmp((const void *)u32DstAddr, au8PageBuf, INTERNAL_FLASH_PAGE_SIZE) != 0)
    {
        BL_DBG_vPuts("  readback MISMATCH at page ");
        BL_DBG_vPutDec32(u32Page);
        BL_DBG_vPuts("\r\n");
        return false;
    }

    HAL_WDT_vReset();
    return true;
}

/* The transactional install - see the file header for why this order. */
static bool BL_bProgramApp(const OtaMeta_t *pt)
{
    uint32_t u32Pages   = (pt->u32SizeBytes + INTERNAL_FLASH_PAGE_SIZE - 1U)
                          / INTERNAL_FLASH_PAGE_SIZE;
    uint32_t u32StartMs = HAL_GetTick();
    uint8_t  u8LastPct  = 0xFFU;

    /* a. Invalidate: from here on the installed version reads 0. */
    if (!BL_bErasePage(OTA_APP_BASE_ADDR))
    {
        BL_DBG_vPuts("  page 0 erase FAILED\r\n");
        return false;
    }

    /* b. Body: pages 1..N-1. */
    for (uint32_t u32Page = 1U; u32Page < u32Pages; u32Page++)
    {
        BL_vLedHeartbeat(HAL_GetTick(), u32StartMs);
        if (!BL_bInstallPage(pt, u32Page))
            return false;

        uint8_t u8Pct = (uint8_t)(((u32Page + 1U) * 100UL) / u32Pages);
        if (u8LastPct == 0xFFU || u8Pct >= (uint8_t)(u8LastPct + 10U))
        {
            BL_DBG_vPuts("  programmed page ");
            BL_DBG_vPutDec32(u32Page + 1U);
            BL_DBG_vPuts("/");
            BL_DBG_vPutDec32(u32Pages);
            BL_DBG_vPuts(" (");
            BL_DBG_vPutDec32(u8Pct);
            BL_DBG_vPuts("%)\r\n");
            u8LastPct = u8Pct;
        }
    }

    /* c. Commit: page 0 (vectors + fw_info) last. */
    if (!BL_bInstallPage(pt, 0U))
        return false;
    BL_DBG_vPuts("  page 0 committed\r\n");

    BL_vLeds(false, false);
    return true;
}

/* --------------------------------------------------------------------------
 * Pre-jump check and recovery.
 * -------------------------------------------------------------------------- */

/* Cheap sanity check of what sits at the app base before jumping into it:
 * an installed version (page 0 not erased), an initial stack pointer inside
 * SRAM and word-aligned, and a Thumb reset vector inside the app region. It
 * cannot prove the image is good - the per-page readback during install is
 * what does that - but it catches the cases that used to end in a HardFault
 * loop: blank flash, an interrupted install, a corrupt vector table. */
static bool BL_bAppLooksValid(void)
{
    const uint32_t *app = (const uint32_t *)OTA_APP_BASE_ADDR;
    uint32_t u32Sp    = app[0];
    uint32_t u32Reset = app[1];

    if (BL_u32GetInstalledVersion() == 0U)
        return false;
    if (u32Sp <= BL_SRAM_START || u32Sp > BL_SRAM_END || (u32Sp & 0x3U) != 0U)
        return false;
    if ((u32Reset & 0x1U) == 0U)
        return false;
    if ((u32Reset & ~0x1UL) < OTA_APP_BASE_ADDR ||
        (u32Reset & ~0x1UL) >= OTA_APP_BASE_ADDR + OTA_APP_MAX_SIZE)
        return false;
    return true;
}

/* No runnable application. Show a distinct LED code (red, fast 100 ms
 * blink - neither the solid "verifying" nor the red/green "programming"
 * pattern) for BL_RECOVERY_RESET_MS, then reset. The next boot runs the
 * whole decision again, so a tag whose scratch still holds a valid image
 * reinstalls it, and one that does not never jumps into garbage. The
 * watchdog is fed throughout, so the reset is ours, not the IWDG's. */
static void BL_vRecovery(void)
{
    BL_DBG_vPuts("no valid application - recovery, reset in 5 s\r\n");
    uint32_t u32StartMs = HAL_GetTick();
    while ((HAL_GetTick() - u32StartMs) < BL_RECOVERY_RESET_MS)
    {
        BL_vLeds(((HAL_GetTick() - u32StartMs) % 200U) < 100U, false);
        HAL_WDT_vReset();
    }
    BL_vLeds(false, false);
    NVIC_SystemReset();
}

/* --------------------------------------------------------------------------
 * Jump to the application at OTA_APP_BASE_ADDR.
 *
 * HAL_DeInit() resets every AHB/APB peripheral, GPIO ports included, so the
 * safe pin state from HAL_GPIO_vInit() is dropped here for the few
 * microseconds until the application's own HAL_GPIO_vInit() re-applies the
 * same levels (the LSE is already running, so nothing long sits between).
 * -------------------------------------------------------------------------- */
static void BL_vJumpToApp(void)
{
    uint32_t *app = (uint32_t *)OTA_APP_BASE_ADDR;
    uint32_t app_estack       = app[0];
    uint32_t app_ResetHandler = app[1];

    HAL_RCC_DeInit();
    HAL_DeInit();
    SysTick->CTRL = 0U;
    SysTick->LOAD = 0U;
    SysTick->VAL  = 0U;

    __set_MSP(app_estack);
    SCB->VTOR = OTA_APP_BASE_ADDR;

    pFunction JumpToApp = (pFunction)app_ResetHandler;
    JumpToApp();
}

int main(void)
{
    HAL_Init();

    /* Safe pin state before anything that can take time - see hal_gpio.c.
     * Also lights red + green solid as the boot indicator. */
    HAL_GPIO_vInit();

    SystemClock_Config();

    HAL_WDT_vInit();
    HAL_RTC_vInitBackupDomain();

    /* Own version — separate from BKP0R/BKP1R (app<->bootloader OTA handoff). */
    TAMP->BKP2R = FRTAG_BL_VER;

    BL_DBG_vInit();
    BL_DBG_vPuts("\r\n--- frtag3_bootloader v");
    BL_DBG_vPutHex8(FRTAG_BL_VER);
    BL_DBG_vPuts(" ---\r\n");

    HAL_SPI_vInit();
    FLASH_vInit();

    OtaMeta_t meta = {0};
    bool bMetaOk = OTA_bGetMeta(&meta);

    /* Installed app version — read directly from the app's own image in
     * internal flash (see BL_u32GetInstalledVersion). 0 means "no app
     * installed": a blank chip or an install that did not finish. */
    uint32_t u32InstalledVer = BL_u32GetInstalledVersion();

    BL_DBG_vPuts("meta: valid=");
    BL_DBG_vPuts(bMetaOk ? "YES" : "NO");
    BL_DBG_vPuts(" ver=");
    BL_DBG_vPutDec32(bMetaOk ? meta.u32Version : 0U);
    BL_DBG_vPuts(" installed=");
    BL_DBG_vPutDec32(u32InstalledVer);
    if (bMetaOk)
    {
        BL_DBG_vPuts(" size=");
        BL_DBG_vPutDec32(meta.u32SizeBytes);
        BL_DBG_vPuts(" xor=0x");
        BL_DBG_vPutHex8(meta.u8Xor8);
    }
    BL_DBG_vPuts("\r\n");

    if (bMetaOk && meta.u32Version > u32InstalledVer)
    {
        /* XOR verify streams the whole image over SPI (up to ~236 KB) —
         * real time, not instant. Both LEDs solid for the duration so it
         * reads as "busy verifying" on the bench, distinct from idle and
         * from the programming phase's blink pattern below. */
        BL_vLeds(true, true);
        uint8_t  u8XorCalc   = 0U;
        bool     bXorRead    = OTA_bCalcXor(meta.u32SizeBytes, &u8XorCalc);
        uint32_t u32StagedVer = 0U;
        BL_vLeds(false, false);

        if (!bXorRead)
        {
            BL_DBG_vPuts("scratch read failed during verify — skip\r\n");
            LED_vFlash(BSP_LED_RED_PORT, BSP_LED_RED_PIN, 50);
        }
        else if (u8XorCalc != meta.u8Xor8)
        {
            BL_DBG_vPuts("xor mismatch (calc=0x");
            BL_DBG_vPutHex8(u8XorCalc);
            BL_DBG_vPuts(" stored=0x");
            BL_DBG_vPutHex8(meta.u8Xor8);
            BL_DBG_vPuts(") — skip\r\n");
            LED_vFlash(BSP_LED_GREEN_PORT, BSP_LED_GREEN_PIN, 50);
        }
        else if (!OTA_bStagedIdentityOk(&meta, &u32StagedVer))
        {
            BL_DBG_vPuts("staged fw_info says v");
            BL_DBG_vPutDec32(u32StagedVer);
            BL_DBG_vPuts(", meta says v");
            BL_DBG_vPutDec32(meta.u32Version);
            BL_DBG_vPuts(" — skip\r\n");
            LED_vFlash(BSP_LED_GREEN_PORT, BSP_LED_GREEN_PIN, 50);
        }
        else
        {
            BL_DBG_vPuts("programming v");
            BL_DBG_vPutDec32(meta.u32Version);
            BL_DBG_vPuts(" (LEDs red/green blinking)...\r\n");
            if (BL_bProgramApp(&meta))
            {
                BL_DBG_vPuts("program done\r\n");
            }
            else
            {
                /* Page 0 stays erased, so the installed version reads 0
                 * and the next boot retries from scratch. */
                BL_DBG_vPuts("program FAILED — will retry on next boot\r\n");
                BL_vLeds(false, false);
            }
        }
    }

    /* Clear the app<->bootloader handoff flag either way. */
    TAMP->BKP0R = 0U;

    if (!BL_bAppLooksValid())
        BL_vRecovery();   /* does not return */

    BL_DBG_vPuts("jumping to app @0x");
    BL_DBG_vPutHex32(OTA_APP_BASE_ADDR);
    BL_DBG_vPuts("\r\n");
    HAL_Delay(20);   /* let the last UART bytes drain */

    BL_vJumpToApp();

    while (1) { }
}
