/*
 * hal_subghz.c
 *
 * Sub-GHz radio SPI peripheral initialisation and unique-ID helper.
 *
 * There is no RF switch to drive. The final Tagskaap V3 RevA layout (both the
 * secondary board and the primary daughter board) ties RFO_LP and RFI_P/RFI_N
 * into one matching network on a single antenna port with no switch at all;
 * PB2 and PA9, which drove a GPIO-powered switch on the pre-production board,
 * are unconnected. The RF_SW_VDD power-on/off pair that used to live here is
 * gone with it - see the RF front-end note in hal_bsp.h.
 */

#include "hal_subghz.h"
#include "hal_system.h"   /* Error_Handler */
#include "hal_bsp.h"

SUBGHZ_HandleTypeDef hsubghz;

void HAL_vSUBGHZ_Init(void)
{
    hsubghz.Init.BaudratePrescaler = SUBGHZSPI_BAUDRATEPRESCALER_4;
    if (HAL_SUBGHZ_Init(&hsubghz) != HAL_OK)
        Error_Handler();
}

/* --------------------------------------------------------------------------
 * HAL_SUBGHZ_bResetRadio
 *
 * Hardware reset of the sub-GHz radio: assert and release its RCC reset
 * (RFRST) and bring the SUBGHZ SPI back up, exactly as the very first
 * HAL_SUBGHZ_Init after power-on does. The caller must re-run the full radio
 * init (LORARADIO_DRIVER_vInit) afterwards - every radio register is lost.
 *
 * Why it exists: HAL_SUBGHZ_Init only releases the radio from reset when the
 * handle is in STATE_RESET, which is the case once, at boot. Every later
 * HAL_vSUBGHZ_Init (each radio wake) finds STATE_READY and skips it, and
 * SUBGRF_Init only sends commands. So a radio that stops obeying commands
 * could never be recovered short of a power cycle (31000001, 2026-12-17: stuck
 * in RX ignoring SetStandby for 50 min). HAL_SUBGHZ_DeInit asserts the reset
 * and leaves the handle in STATE_RESET, so the Init that follows takes the
 * full power-on path. Neither touches the MCU's own reset flags.
 *
 * Returns false if the HAL reported a reset-flag timeout on either side.
 * -------------------------------------------------------------------------- */
bool HAL_SUBGHZ_bResetRadio(void)
{
    bool bOk = (HAL_SUBGHZ_DeInit(&hsubghz) == HAL_OK);

    hsubghz.Init.BaudratePrescaler = SUBGHZSPI_BAUDRATEPRESCALER_4;
    if (HAL_SUBGHZ_Init(&hsubghz) != HAL_OK)
        bOk = false;

    return bOk;
}

/* --------------------------------------------------------------------------
 * HAL_SUBGHZ_MspInit / HAL_SUBGHZ_MspDeInit
 * Called by HAL_SUBGHZ_Init / HAL_SUBGHZ_DeInit.
 * These override the __weak defaults in stm32wlxx_hal_subghz.c.
 * stm32wlxx_hal_msp.c must NOT define these functions.
 * -------------------------------------------------------------------------- */
void HAL_SUBGHZ_MspInit(SUBGHZ_HandleTypeDef *subghzHandle)
{
    (void)subghzHandle;
    __HAL_RCC_SUBGHZSPI_CLK_ENABLE();
    HAL_NVIC_SetPriority(SUBGHZ_Radio_IRQn, 7, 0);
    HAL_NVIC_EnableIRQ(SUBGHZ_Radio_IRQn);
}

void HAL_SUBGHZ_MspDeInit(SUBGHZ_HandleTypeDef *subghzHandle)
{
    (void)subghzHandle;
    __HAL_RCC_SUBGHZSPI_CLK_DISABLE();
    HAL_NVIC_DisableIRQ(SUBGHZ_Radio_IRQn);
}

/* --------------------------------------------------------------------------
 * HAL_SUBGHZ_vGetUid96
 * Copies the three words of the 96-bit device unique ID.
 *
 * This used to be HAL_SUBGHZ_vSetUniqueId, which packed UID words 0 and 1 into
 * an 8-byte "DevEUI" buffer that LoraRadio then picked two bytes out of. The
 * radio id now also needs word 2 (the rest of the lot number), and the byte
 * picking is an identity policy that belongs with the radio id, not in Hal.
 * -------------------------------------------------------------------------- */
void HAL_SUBGHZ_vGetUid96(uint32_t pau32Uid[3])
{
    pau32Uid[0] = HAL_GetUIDw0();
    pau32Uid[1] = HAL_GetUIDw1();
    pau32Uid[2] = HAL_GetUIDw2();
}
