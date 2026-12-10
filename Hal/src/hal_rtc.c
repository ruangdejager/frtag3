/*
 * hal_rtc.c
 *
 * RTC initialisation and 1 Hz wakeup interrupt.
 *
 * The wakeup ISR increments an internal counter and notifies the platform
 * heartbeat task using CMSIS-RTOS v2 thread flags, avoiding a direct
 * dependency on native FreeRTOS task-notification primitives.
 */

#include "hal_rtc.h"
#include "stm32wlxx.h"
#include "stm32wlxx_ll_rtc.h"
#include "hal_system.h"

#include "cmsis_os2.h"

#include "platform.h"

RTC_HandleTypeDef hrtc;

static uint64_t hal_rtc_counter = 7200-5;
static rtc_tick_callback_t       one_second_callback = NULL;
static rtc_hourAlarm_callback_t  one_minute_callback = NULL;
static rtc_hourAlarm_callback_t  one_hour_callback   = NULL;

/* --------------------------------------------------------------------------
 * HAL_RTC_vInit
 * -------------------------------------------------------------------------- */
void HAL_RTC_vInit(void)
{
    hrtc.Instance            = RTC;
    hrtc.Init.HourFormat     = RTC_HOURFORMAT_24;
    hrtc.Init.AsynchPrediv   = 127;
    hrtc.Init.SynchPrediv    = 255;
    hrtc.Init.OutPut         = RTC_OUTPUT_DISABLE;
    hrtc.Init.OutPutRemap    = RTC_OUTPUT_REMAP_NONE;
    hrtc.Init.OutPutPolarity = RTC_OUTPUT_POLARITY_HIGH;
    hrtc.Init.OutPutType     = RTC_OUTPUT_TYPE_OPENDRAIN;

    if (HAL_RTC_Init(&hrtc) != HAL_OK)
        Error_Handler();

    /* 1 Hz RTC wakeup */
    HAL_RTC_vSetWakeupInterval(1);
}

/* --------------------------------------------------------------------------
 * HAL_RTCEx_WakeUpTimerEventCallback
 * Called from RTC_WKUP_IRQHandler via HAL. Increments the counter and
 * wakes the heartbeat dispatcher using CMSIS v2 thread flags.
 * -------------------------------------------------------------------------- */
void HAL_RTCEx_WakeUpTimerEventCallback(RTC_HandleTypeDef *hrtc)
{
    hal_rtc_counter++;
    HAL_SYSTEM_vOnRtcTick();   /* times the 1 Hz "awake" LED flash */

    /* Notify the heartbeat task — osThreadFlagsSet is ISR-safe in CMSIS v2 */
    osThreadId_t task = PLATFORM_tGetHeartbeatDispatchTaskHandle();
    if (task != NULL)
        osThreadFlagsSet(task, 0x0001U);

    if (one_second_callback != NULL)
        one_second_callback(hal_rtc_counter);
}

void HAL_RTC_AlarmAEventCallback(RTC_HandleTypeDef *hrtc)
{
    if (one_minute_callback != NULL)
        one_minute_callback();
}

void HAL_RTCEx_AlarmBEventCallback(RTC_HandleTypeDef *hrtc)
{
    if (one_hour_callback != NULL)
        one_hour_callback();
}

void HAL_RTC_vDeactivateAlarmA(void)
{
    HAL_RTC_DeactivateAlarm(&hrtc, RTC_ALARM_A);
}

uint64_t HAL_RTC_u64GetValue(void)
{
    return hal_rtc_counter;
}

/* --------------------------------------------------------------------------
 * HAL_RTC_u32GetMsOfDay
 * Reads the live RTC hardware calendar (hh:mm:ss) plus the sub-second
 * downcounter (SSR) and returns milliseconds since local midnight. Reading
 * SSR locks the calendar shadow registers; reading DR afterwards releases
 * the lock. Used by the tickless-idle sleep path to measure elapsed time
 * across STOP2, where SysTick is stopped and the software second counter is
 * not yet updated (its ISR is still pending).
 * -------------------------------------------------------------------------- */
uint32_t HAL_RTC_u32GetMsOfDay(void)
{
    uint32_t ssr = RTC->SSR & 0xFFFFU;
    uint32_t tr  = RTC->TR;
    (void)RTC->DR;                       /* release shadow-register lock */

    uint32_t hh = ((tr & RTC_TR_HT)  >> RTC_TR_HT_Pos)  * 10U + ((tr & RTC_TR_HU)  >> RTC_TR_HU_Pos);
    uint32_t mm = ((tr & RTC_TR_MNT) >> RTC_TR_MNT_Pos) * 10U + ((tr & RTC_TR_MNU) >> RTC_TR_MNU_Pos);
    uint32_t ss = ((tr & RTC_TR_ST)  >> RTC_TR_ST_Pos)  * 10U + ((tr & RTC_TR_SU)  >> RTC_TR_SU_Pos);

    uint32_t prediv_s = hrtc.Init.SynchPrediv;        /* 255 → 256 sub-ticks/s */
    uint32_t sub_ms   = ((prediv_s - ssr) * 1000U) / (prediv_s + 1U);

    return (((hh * 3600U) + (mm * 60U) + ss) * 1000U) + sub_ms;
}

/* --------------------------------------------------------------------------
 * HAL_RTC_vResyncShadowAfterStop
 * Makes the calendar shadow registers (SSR/TR/DR) current again after a STOP
 * mode wake. The APB clock is off in STOP2, so the shadows are not refreshed
 * while the core sleeps: until RSF is set again (it is set every two RTCCLK
 * periods, ~61 us at 32.768 kHz) they still hold the time at which the core
 * went to sleep (RM0461, RTC "Reading the calendar": after a low-power wake
 * the software must clear RSF and wait for it to be set again before reading).
 *
 * vPortSuppressTicksAndSleep reads the "after" time straight after the wake
 * and books the difference into the FreeRTOS tick, so a stale read there
 * would lose slept time. Added 2026-12-10 while chasing RTOS time running
 * slow across STOP2 on the first V3 RevA primary; that turned out to be the
 * tick-step clamp in vPortSuppressTicksAndSleep, not this - but the reference
 * manual requires the resync, and it costs ~61 us per wake.
 *
 * HAL_RTC_WaitForSynchro() is not used: its timeout runs on HAL_GetTick(),
 * and this runs with SysTick stopped and interrupts masked. The spin is
 * bounded instead; if RSF never comes back (it always does within ~61 us)
 * the read is simply as stale as it was before this fix.
 * -------------------------------------------------------------------------- */
#define HAL_RTC_RSF_SPIN_MAX    20000U   /* >> 61 us at any SYSCLK this board runs */

void HAL_RTC_vResyncShadowAfterStop(void)
{
    __HAL_RTC_WRITEPROTECTION_DISABLE(&hrtc);
    CLEAR_BIT(RTC->ICSR, RTC_ICSR_RSF);
    __HAL_RTC_WRITEPROTECTION_ENABLE(&hrtc);

    for (uint32_t i = 0U; (i < HAL_RTC_RSF_SPIN_MAX) && (READ_BIT(RTC->ICSR, RTC_ICSR_RSF) == 0U); i++)
    {
    }
}

void HAL_RTC_vRegisterWKUPCallback(rtc_tick_callback_t function)
{
    one_second_callback = function;
}

void HAL_RTC_vRegisterAlarmACallback(rtc_hourAlarm_callback_t function)
{
    one_minute_callback = function;
}

void HAL_RTC_vRegisterAlarmBCallback(rtc_hourAlarm_callback_t function)
{
    one_hour_callback = function;
}

/* --------------------------------------------------------------------------
 * RTC MSP init — clocks and NVIC
 * -------------------------------------------------------------------------- */
void HAL_RTC_MspInit(RTC_HandleTypeDef *rtcHandle)
{
    RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

    if (rtcHandle->Instance == RTC)
    {
        PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_RTC;
        PeriphClkInit.RTCClockSelection    = RCC_RTCCLKSOURCE_LSE;
        if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
            Error_Handler();

        __HAL_RCC_RTC_ENABLE();
        __HAL_RCC_RTCAPB_CLK_ENABLE();

        HAL_NVIC_SetPriority(RTC_WKUP_IRQn, 5, 0);
        HAL_NVIC_EnableIRQ(RTC_WKUP_IRQn);
    }
}

void HAL_RTC_MspDeInit(RTC_HandleTypeDef *rtcHandle)
{
    if (rtcHandle->Instance == RTC)
    {
        __HAL_RCC_RTC_DISABLE();
        HAL_NVIC_DisableIRQ(RTC_WKUP_IRQn);
        HAL_NVIC_DisableIRQ(RTC_Alarm_IRQn);
    }
}

void HAL_RTC_vDisableWKUPInterrupt(void)
{
    HAL_NVIC_DisableIRQ(RTC_WKUP_IRQn);
}

void HAL_RTC_vEnableWKUPInterrupt(void)
{
    HAL_NVIC_EnableIRQ(RTC_WKUP_IRQn);
}

void HAL_RTC_vSetWakeupInterval(uint32_t interval)
{
    if (interval == 1)
        HAL_RTCEx_SetWakeUpTimer_IT(&hrtc, 0, RTC_WAKEUPCLOCK_CK_SPRE_16BITS, 0);
    else
        HAL_RTCEx_SetWakeUpTimer_IT(&hrtc, interval * 2048,
                                    RTC_WAKEUPCLOCK_RTCCLK_DIV16, 0);
}

RTC_HandleTypeDef *HAL_RTC_pGetHandle(void)
{
    return &hrtc;
}

void HAL_RTC_vApplyCalibration(int16_t ppm_correction)
{
    if (ppm_correction < -487) ppm_correction = -487;
    if (ppm_correction >  487) ppm_correction =  487;

    uint16_t cal_value = (uint16_t)(ppm_correction * 0.95f);
    HAL_RTCEx_SetSmoothCalib(&hrtc, RTC_SMOOTHCALIB_PERIOD_32SEC,
                             RTC_SMOOTHCALIB_PLUSPULSES_RESET, cal_value);
}
