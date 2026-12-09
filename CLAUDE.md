# frtag3_bootloader

OTA bootloader for the Farmranger LoRa tag on the Tagskaap V3 RevA boards (STM32WLE5CC, no
RTOS, STM32CubeIDE). It pairs with the application in `../frtag3`.

Forked on 2026-11-15 from `../frtag2_bootloader` at 2743c9b. The `master` branch holds that
unmodified import. Work happens on `develop`. frtag2 is retired, so changes made here are not
ported back.

## Working rules

- **Never commit until explicitly told to.** Leave changes in the working tree.
- **Never push until explicitly told to.** There is no remote yet.
- `frtag3_bootloader.ioc` is hand-managed. Do not edit or regenerate it unless asked. Its
  `PB8` label still reads `LED_YELLOW`. The code maps green per role: PB8 on a primary, PB4 on
  a secondary, whose RGB package has its green and blue dies crossed (see LED in `Hal/hal_bsp.h`).

## What it does

The bootloader runs once per reset and executes these steps in order:

1. Puts the board pins in their safe state (`Hal/src/hal_gpio.c`), then starts the clocks.
2. Reads the OTA metadata record from the external NOR flash.
3. If a valid staged image is strictly newer than the installed one, it checks the image's
   XOR-8 and the image's own embedded `fw_info` version, then installs it transactionally.
   Page 0 is erased first and programmed last, so an interrupted install reads as version
   0 and is redone on the next boot.
4. Jumps to the application only if its vector table passes a sanity check. Otherwise it
   enters the recovery loop, which resets and retries.

The full rationale is in the file header of `fr_bootloader/src/main.c`.

## The contract with frtag3

`fr_bootloader/inc/Fota_Config.h` shares a set of contract constants with
`../frtag3/fr_app/Worker/Fota/Fota_Config.h`:

- the flash split
- the scratchpad and metadata addresses
- the metadata record layout and markers
- `OTA_BOOT_MAGIC` and backup-register use
- `OTA_FW_INFO_ADDR`, `OTA_FW_INFO_OFFSET` and `FwVersion_t`

These constants must be identical in both files. Change them in both places together. The
two files are not byte-identical, and that is expected. The linker script's
`BOOTLOADER_SIZE` must match frtag3's linker script.

`FRTAG_BL_VER` in `fr_bootloader/src/main.c` is read by frtag3's
`build_scripts/create_release_hex_files.ps1`. The script pulls the bootloader hex from
`Debug/frtag3_bootloader.hex` and names the combined image after this version. It is also
written to `TAMP->BKP2R` on every boot. Ask before changing it.

## Layout

| Path | Contents |
| --- | --- |
| `Core/` | Startup, IRQ vectors, HAL config, MSP init, trimmed from CubeMX output. |
| `Drivers/` | ST CMSIS + STM32WLxx HAL. Vendor code. |
| `Hal/` | Board pin map (`hal_bsp.h`, a subset of frtag3's) plus the GPIO safe state, SPI2, RTC backup-domain and IWDG wrappers. |
| `fr_bootloader/` | `main.c` (boot flow and install), `Flash.c` (AT25EU0041A driver subset), `bl_dbg.c` (polled USART2 TX on PA2). |

## Build

- **CubeIDE:** use the `Debug` configuration, built at `-Og`. At `-O0` the image no longer
  fits the 20 KB region.
- **CLI verification build:**

  ```bash
  make -f Makefile.cli
  ```

  Run this with the CubeIDE GNU tools and make on `PATH`. Output goes to `build/`, which is
  git-ignored.

The image must stay under 20 KB (`arm-none-eabi-size`). It was 13.7 KB on 2026-11-15.
