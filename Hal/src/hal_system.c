/*
 * hal_system.c
 *
 * System clock configuration and STOP2 sleep management.
 */

#include "FreeRTOS.h"
#include "task.h"
#include "hal_system.h"
#include "hal_spi.h"
#include "hal_adc.h"
#include "hal_rtc.h"
#include "stm32wlxx_ll_usart.h"   /* debug UART TX-idle test before STOP2 */
#include "tag_hal.h"
#include "dbg_log.h"
#include "init.h"

#include "cmsis_os2.h"
#include "DeviceDiscovery.h"

#define MS_PER_DAY   86400000U

/* Most slept time one STOP2 may book into the FreeRTOS tick (see
 * vPortSuppressTicksAndSleep). The 1 Hz RTC heartbeat ends every STOP2, so a
 * real sleep is <= ~1 s; this only bounds a corrupt RTC read. */
#define HAL_SYSTEM_SLEEP_BOOK_MAX_MS   5000U

static volatile uint32_t gSleepLockCount = 0;

/* Which LED indicates STOP2 residency (see HAL_SYSTEM_vSetSleepIndicatorLed
 * in hal_system.h). Red by default; DeviceDiscovery flips to green while
 * in ProductionSleep so the bench can tell "asleep in prodsleep" from
 * "asleep between normal wakes" at a glance. */
static volatile HalSystemSleepLed_e eSleepLed = HAL_SYSTEM_SLEEP_LED_RED;

/* Sleep-indicator LED duty control (power saving).
 *
 * The LED still means the same thing - off in STOP2, a flash when awake - at a
 * low duty:
 *   - Lock held (never enters STOP2, "on"): one short flash per second, lit
 *     on the 1 Hz RTC heartbeat tick (HAL_SYSTEM_vOnRtcTick) for
 *     LIGHT_PULSE_ON_MS.
 *   - STOP2 sleeping between wakes: one flash every 10 s, lit while the
 *     battery worker samples the ADC (HAL_SYSTEM_vSetMeasureIndicator), so
 *     the LED is on only while the MCU is awake for that measurement anyway
 *     (~45 ms: the divider bias settle plus two conversions). A role without
 *     a battery sampler (the primary) never calls it and falls back to a
 *     pulse on every SLEEP_PULSE_WAKE_DIVIDER-th STOP2 wake, the same 10 s.
 * Until 2026-12-09 these were a 2 Hz flash and a pulse every 3rd wake; the
 * slower patterns were asked for to cut LED current and to tie each flash to
 * something the device is doing.
 * Both patterns drive whichever LED eSleepLed currently selects, so the
 * ProductionSleep red<->green swap keeps working. */
#define SLEEP_PULSE_WAKE_DIVIDER   10U     /* fallback: STOP2 wakes per pulse (10 s @1 Hz) */
#define LIGHT_PULSE_ON_MS          20U     /* flash length after each RTC tick, ms (= ticks) */

static uint8_t u8SleepPulseWakeCount = 0U;

/* Battery-sample indication. bMeasureOwner latches on the first call: from
 * then on the STOP2 pulse comes from the measurement, not the wake divider. */
static volatile bool bMeasureOwner  = false;
static volatile bool bMeasureActive = false;

#ifdef ENABLE_STOP2_WAKE_STATS
/* STOP2 wake statistics (build_config.h ENABLE_STOP2_WAKE_STATS). Written only
 * in HAL_SYSTEM_vEnterStop2 with interrupts masked; read by
 * HAL_SYSTEM_vReportWakeStats, which tolerates a count torn by one. Index 0 is
 * a real STOP2 (C1STOP2F set on the way out), index 1 a fall-through (WFI
 * returned at once on an interrupt that was already pending). */
typedef enum
{
    WAKE_SRC_RTC_WKUP = 0,
    WAKE_SRC_TIM16,
    WAKE_SRC_TIM2,
    WAKE_SRC_RADIO,
    WAKE_SRC_SYSTICK,
    WAKE_SRC_OTHER,
    WAKE_SRC_NONE,      /* nothing pending at all - should not happen */
    WAKE_SRC_COUNT
} WakeSrc_e;

static volatile uint32_t au32WakeEntries[2];
static volatile uint32_t au32WakeSrc[2][WAKE_SRC_COUNT];
static volatile uint32_t u32WakeOtherIspr[3];   /* OR of unexpected ISPR bits */

/* For the sleep-LED cadence question (an idle primary flashing every 5 s, not
 * 10 s): fallback pulses actually lit, and 1 Hz RTC heartbeat ticks, so the
 * per-minute report can put pulses, heartbeats and STOP2 entries side by side.
 * The fallback pulse counts every return from HAL_SYSTEM_vEnterStop2 -
 * fall-throughs included - so two entries per heartbeat would halve its
 * period. */
static volatile uint32_t u32SleepPulsesLit = 0U;
static volatile uint32_t u32RtcTicksSeen   = 0U;

/* The other red-LED path. The 3.1.5 counts above, from the fr9 primary
 * (2026-12-15), held at 6-7 fallback pulses a minute while the user saw an even
 * red flash every 5 s - so something else lights it. The light (WFI) path
 * lights the indicator for LIGHT_PULSE_ON_MS after each heartbeat whenever the
 * idle hook cannot go deep. Each off->on edge there is counted, with what kept
 * it out of STOP2 at that moment: a sleep lock (and the highest count seen),
 * debug UART TX still draining, or init not ready - more than one can hold.
 * Battery-measurement lighting (a secondary) is not counted.
 *
 * And how long a fallback pulse actually stays lit: it is on only from its
 * wake to the next STOP2 entry, possibly well under a millisecond and so close
 * to invisible. Timed off the RTC (HAL_RTC_u32GetMsOfDay, 1/256 s steps), so
 * a sum of 0 ms means every pulse ended inside one ~4 ms RTC step. */
static volatile uint32_t u32LightFlashes   = 0U;
static volatile uint32_t u32LightByLock    = 0U;
static volatile uint32_t u32LightByUart    = 0U;
static volatile uint32_t u32LightByInit    = 0U;
static volatile uint32_t u32LightLockMax   = 0U;
static bool              bLightLit         = false;

static bool              bPulseLit         = false;
static uint32_t          u32PulseLitMs     = 0U;
static volatile uint32_t u32PulseOnSumMs   = 0U;
static volatile uint32_t u32PulseOnMaxMs   = 0U;

static void HAL_SYSTEM_vTallyWake(void)
{
    const uint32_t u32Kind = (PWR->EXTSCR & PWR_EXTSCR_C1STOP2F) ? 0U : 1U;
    PWR->EXTSCR = PWR_EXTSCR_C1CSSF;   /* clear the stop flags for the next entry */

    au32WakeEntries[u32Kind]++;

    bool bAny = false;
    if (NVIC_GetPendingIRQ(RTC_WKUP_IRQn))      { au32WakeSrc[u32Kind][WAKE_SRC_RTC_WKUP]++; bAny = true; }
    if (NVIC_GetPendingIRQ(TIM16_IRQn))         { au32WakeSrc[u32Kind][WAKE_SRC_TIM16]++;    bAny = true; }
    if (NVIC_GetPendingIRQ(TIM2_IRQn))          { au32WakeSrc[u32Kind][WAKE_SRC_TIM2]++;     bAny = true; }
    if (NVIC_GetPendingIRQ(SUBGHZ_Radio_IRQn))  { au32WakeSrc[u32Kind][WAKE_SRC_RADIO]++;    bAny = true; }
    if (SCB->ICSR & SCB_ICSR_PENDSTSET_Msk)     { au32WakeSrc[u32Kind][WAKE_SRC_SYSTICK]++;  bAny = true; }

    uint32_t au32Known[3] = {0U, 0U, 0U};
    au32Known[(uint32_t)RTC_WKUP_IRQn     >> 5] |= 1UL << ((uint32_t)RTC_WKUP_IRQn     & 31U);
    au32Known[(uint32_t)TIM16_IRQn        >> 5] |= 1UL << ((uint32_t)TIM16_IRQn        & 31U);
    au32Known[(uint32_t)TIM2_IRQn         >> 5] |= 1UL << ((uint32_t)TIM2_IRQn         & 31U);
    au32Known[(uint32_t)SUBGHZ_Radio_IRQn >> 5] |= 1UL << ((uint32_t)SUBGHZ_Radio_IRQn & 31U);

    bool bOther = false;
    for (uint32_t i = 0U; i < 3U; i++)
    {
        uint32_t u32Rest = NVIC->ISPR[i] & ~au32Known[i];
        if (u32Rest != 0U)
        {
            u32WakeOtherIspr[i] |= u32Rest;
            bOther = true;
        }
    }
    if (bOther) { au32WakeSrc[u32Kind][WAKE_SRC_OTHER]++; bAny = true; }
    if (!bAny)    au32WakeSrc[u32Kind][WAKE_SRC_NONE]++;
}

static uint32_t u32LastEntriesSum = 0U;   /* for the WAKESTAT led line */

void HAL_SYSTEM_vReportWakeStats(void)
{
    static uint32_t au32LastEntries[2];
    static uint32_t au32LastSrc[2][WAKE_SRC_COUNT];
    static const char * const apcKind[2] = { "stop2", "fallthru" };

    for (uint32_t k = 0U; k < 2U; k++)
    {
        uint32_t d[WAKE_SRC_COUNT];
        for (uint32_t s = 0U; s < WAKE_SRC_COUNT; s++)
        {
            uint32_t u32Now = au32WakeSrc[k][s];
            d[s] = u32Now - au32LastSrc[k][s];
            au32LastSrc[k][s] = u32Now;
        }
        uint32_t u32Now = au32WakeEntries[k];
        uint32_t u32D   = u32Now - au32LastEntries[k];
        au32LastEntries[k] = u32Now;

        DBG_LOG("WAKESTAT %s n=%lu rtc=%lu tim16=%lu tim2=%lu radio=%lu systick=%lu other=%lu none=%lu\r\n",
                apcKind[k], u32D,
                d[WAKE_SRC_RTC_WKUP], d[WAKE_SRC_TIM16], d[WAKE_SRC_TIM2], d[WAKE_SRC_RADIO],
                d[WAKE_SRC_SYSTICK], d[WAKE_SRC_OTHER], d[WAKE_SRC_NONE]);
    }
    DBG_LOG("WAKESTAT other ISPR %08lX %08lX %08lX\r\n",
            u32WakeOtherIspr[0], u32WakeOtherIspr[1], u32WakeOtherIspr[2]);

    /* Sleep-LED cadence: expected 6 pulses a minute (one per
     * SLEEP_PULSE_WAKE_DIVIDER entries at one entry per heartbeat). 12 with
     * ~120 entries for ~60 rtc ticks means two STOP2 entries per heartbeat;
     * the stop2/fallthru lines above say which kind the extra one is.
     * measOwner=1 means the battery worker drives the pulse instead (a
     * secondary), and pulses here should then be 0. */
    {
        static uint32_t u32LastPulses = 0U, u32LastRtc = 0U;
        const uint32_t u32P = u32SleepPulsesLit, u32R = u32RtcTicksSeen;
        DBG_LOG("WAKESTAT led pulses=%lu rtcTicks=%lu entries=%lu measOwner=%u divider=%u\r\n",
                (unsigned long)(u32P - u32LastPulses), (unsigned long)(u32R - u32LastRtc),
                (unsigned long)((au32WakeEntries[0] + au32WakeEntries[1]) - u32LastEntriesSum),
                (unsigned)(bMeasureOwner ? 1U : 0U), (unsigned)SLEEP_PULSE_WAKE_DIVIDER);
        u32LastPulses     = u32P;
        u32LastRtc        = u32R;
        u32LastEntriesSum = au32WakeEntries[0] + au32WakeEntries[1];
    }

    /* The light-path flashes and the fallback pulse's lit time, as deltas
     * since the previous report (lockMax and pulseMaxMs are per report). An
     * even 5 s red flash with pulses=6 above would show here as light=6 or so. */
    {
        static uint32_t u32LastL = 0U, u32LastLk = 0U, u32LastU = 0U, u32LastI = 0U, u32LastSum = 0U;
        const uint32_t u32L = u32LightFlashes, u32Lk = u32LightByLock, u32U = u32LightByUart;
        const uint32_t u32I = u32LightByInit,  u32Sum = u32PulseOnSumMs;
        DBG_LOG("WAKESTAT light flashes=%lu lock=%lu uart=%lu init=%lu lockMax=%lu pulseOnMs=%lu pulseMaxMs=%lu\r\n",
                (unsigned long)(u32L - u32LastL), (unsigned long)(u32Lk - u32LastLk),
                (unsigned long)(u32U - u32LastU), (unsigned long)(u32I - u32LastI),
                (unsigned long)u32LightLockMax, (unsigned long)(u32Sum - u32LastSum),
                (unsigned long)u32PulseOnMaxMs);
        u32LastL = u32L; u32LastLk = u32Lk; u32LastU = u32U; u32LastI = u32I; u32LastSum = u32Sum;
        u32LightLockMax = 0U;
        u32PulseOnMaxMs = 0U;
    }
}
#endif /* ENABLE_STOP2_WAKE_STATS */

/* FreeRTOS tick count (1 tick = 1 ms) at the last 1 Hz RTC wakeup, written
 * from the RTC ISR. */
static volatile uint32_t u32LastRtcTick = 0U;


/* GPS-powered indication: while the GNSS module is on, the companion LED
 * (the one that isn't the sleep indicator) flashes in step with the
 * indicator, so "GPS is up" reads as both LEDs blinking together instead of
 * just the usual single one. Pushed in by the GPS module on power-on/off
 * rather than polled, which keeps this HAL file free of any device-layer
 * dependency. See HAL_SYSTEM_vSetGpsActive(). */
static volatile bool bGpsActive = false;

/* System LED setting (fr9 code in movementAlarm.middayZoneLevels.minWindow,
 * carried to every tag in AT+SETREQ and TimeSync - see
 * HAL_SYSTEM_vSetIndicatorLedsEnabled). While false the sleep indicator, its
 * GPS companion flash and the shake confirmation flash stay dark. On at every
 * boot, until the system says otherwise. */
static volatile bool bIndicatorLedsEnabled = true;

static void HAL_SYSTEM_vSleepLedOn(void)
{
    if (!bIndicatorLedsEnabled) return;

    if (eSleepLed == HAL_SYSTEM_SLEEP_LED_RED)
    {
        BSP_LED_On(LED_RED);
        if (bGpsActive) BSP_LED_On(LED_GREEN);
    }
    else
    {
        BSP_LED_On(LED_GREEN);
        if (bGpsActive) BSP_LED_On(LED_RED);
    }
}

static void HAL_SYSTEM_vSleepLedOff(void)
{
    if (eSleepLed == HAL_SYSTEM_SLEEP_LED_RED)
    {
        BSP_LED_Off(LED_RED);
        if (bGpsActive) BSP_LED_Off(LED_GREEN);
    }
    else
    {
        BSP_LED_Off(LED_GREEN);
        if (bGpsActive) BSP_LED_Off(LED_RED);
    }
}

void HAL_SYSTEM_vSetGpsActive(bool bActive)
{
    if (bActive == bGpsActive) return;

    bGpsActive = bActive;

    /* On the falling edge the companion LED may be mid-flash — force it off
     * so it can't be stranded lit once it stops being driven. */
    if (!bActive)
    {
        if (eSleepLed == HAL_SYSTEM_SLEEP_LED_RED) BSP_LED_Off(LED_GREEN);
        else                                       BSP_LED_Off(LED_RED);
    }
}

void HAL_SYSTEM_vOnRtcTick(void)
{
    u32LastRtcTick = (uint32_t)xTaskGetTickCountFromISR();
#ifdef ENABLE_STOP2_WAKE_STATS
    u32RtcTicksSeen++;
#endif
}

void HAL_SYSTEM_vSetMeasureIndicator(bool bActive)
{
    bMeasureOwner  = true;
    bMeasureActive = bActive;
}

void HAL_SYSTEM_vSetSleepIndicatorLed(HalSystemSleepLed_e eLed)
{
    if (eLed == eSleepLed) return;

    /* Switch cleanly: the old LED gets forced off (regardless of whether
     * we're currently sleeping) and the new LED comes on because we're
     * demonstrably out of STOP2 right now — anything else would have to
     * poll from an ISR, and a task calling this is by definition awake. */
    if (eSleepLed == HAL_SYSTEM_SLEEP_LED_RED)
    {
        BSP_LED_Off(LED_RED);
        if (bIndicatorLedsEnabled) BSP_LED_On(LED_GREEN);
    }
    else
    {
        BSP_LED_Off(LED_GREEN);
        if (bIndicatorLedsEnabled) BSP_LED_On(LED_RED);
    }
    eSleepLed = eLed;
}

void HAL_SYSTEM_vSetIndicatorLedsEnabled(bool bEnabled)
{
    if (bEnabled == bIndicatorLedsEnabled) return;

    bIndicatorLedsEnabled = bEnabled;

    /* Going dark: the indicator or its companion may be mid-flash, and with
     * the setting off nothing would turn it off again. LED_AUX is left alone:
     * only the radio test modes drive it, and they own it while they run. */
    if (!bEnabled)
    {
        BSP_LED_Off(LED_RED);
        BSP_LED_Off(LED_GREEN);
    }
}

bool HAL_SYSTEM_bIndicatorLedsEnabled(void)
{
    return bIndicatorLedsEnabled;
}

HalSystemSleepLed_e HAL_SYSTEM_eGetSleepIndicatorLed(void)
{
    return eSleepLed;
}

void SystemClock_Config(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

    /* Set regulator to scale 1 for 48 MHz operation */
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

    HAL_PWR_EnableBkUpAccess();
    __HAL_RCC_LSEDRIVE_CONFIG(RCC_LSEDRIVE_LOW);

    /* HSI + LSE oscillators, PLL → 48 MHz */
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
    {
        Error_Handler();
    }

    RCC_ClkInitStruct.ClockType      = RCC_CLOCKTYPE_HCLK3 | RCC_CLOCKTYPE_HCLK
                                     | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1
                                     | RCC_CLOCKTYPE_PCLK2;
    RCC_ClkInitStruct.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.AHBCLKDivider  = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;
    RCC_ClkInitStruct.AHBCLK3Divider = RCC_SYSCLK_DIV1;
    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
    {
        Error_Handler();
    }
}

/* --------------------------------------------------------------------------
 * HAL_SYSTEM_vEnterStop2
 * Parks the pins and the core in STOP2 and restores the clocks on wake; the
 * SPI buses and the ADC are only flagged as parked and are restored lazily by
 * their owners on first use. Assumes the caller already holds a critical
 * section (interrupts masked) and has decided that deep sleep is permitted.
 * The pending wake interrupt fires once the caller re-enables interrupts. The
 * wake sources are the RTC heartbeat and the radio. No accelerometer EXTI is
 * armed (ACC_INT, PC13, is unused), and USART1/USART2 cannot wake the core
 * from STOP2 on this part - their pins are parked analog for it anyway.
 *
 * SystemClock_Config() runs here with interrupts masked; its oscillator-ready
 * polls exit on the ready flags (which set within microseconds), not on the
 * HAL tick, so the frozen SysTick during this window is not a problem.
 * -------------------------------------------------------------------------- */
void HAL_SYSTEM_vEnterStop2(void)
{
    /* The "sleep indicator" LED goes off while in STOP2 and comes back on
     * the moment we wake — a direct visual indicator of the power mode:
     * off == STOP2, on == running in any other mode. The choice of which
     * LED plays that role is state (see HAL_SYSTEM_vSetSleepIndicatorLed):
     * red normally, swapped to green during ProductionSleep so the bench
     * can tell the two "asleep" modes apart at a glance.
     *
     * The other LED is NOT touched here (its retention across STOP2 is
     * relied on for other purposes — e.g. the Movement shake-sequence
     * confirmation flash, bounded by a short osDelay with no sleep lock
     * held; STOP2 has no minimum-idle-time floor, so it can fire mid-flash,
     * and force-clearing here would extinguish that flash almost
     * immediately after it was set). */
    HAL_SYSTEM_vSleepLedOff();

#ifdef ENABLE_STOP2_WAKE_STATS
    /* The fallback pulse, if one was lit, ends here: book its lit time. A
     * light-path flash still lit also ends here. */
    if (bPulseLit)
    {
        const uint32_t u32Now = HAL_RTC_u32GetMsOfDay();
        const uint32_t u32On  = (u32Now >= u32PulseLitMs) ? (u32Now - u32PulseLitMs)
                                                          : (MS_PER_DAY - u32PulseLitMs + u32Now);
        u32PulseOnSumMs += u32On;
        if (u32On > u32PulseOnMaxMs) u32PulseOnMaxMs = u32On;
        bPulseLit = false;
    }
    bLightLit = false;
#endif

    /* Pin parking, in this order and while the GPIO port clocks are still on:
     * HAL_SPI_vOnSleep() parks each SPI bus that has been started (SCK, then
     * MOSI, driven low; MISO analog) and flags it parked, then
     * HAL_GPIO_vOnSleep() parks the UART pins and gates the port clocks. The
     * SPI park writes MODER and BSRR, which would be lost if it ran after the
     * clocks were gated. */
    HAL_SPI_vOnSleep();
    HAL_GPIO_vOnSleep();

    HAL_PWREx_EnterSTOP2Mode(PWR_STOPENTRY_WFI);

#ifdef ENABLE_STOP2_WAKE_STATS
    /* Before SystemClock_Config: its HAL_InitTick restarts TIM16 and could
     * pend a TIM16 update that had nothing to do with this wake. */
    HAL_SYSTEM_vTallyWake();
#endif

    SystemClock_Config();

    /* The calendar shadows still hold the time we went to sleep at; refresh
     * them before anyone reads the RTC - the caller's elapsed-time read in
     * vPortSuppressTicksAndSleep first of all. See HAL_RTC_vResyncShadowAfterStop. */
    HAL_RTC_vResyncShadowAfterStop();

    /* Restore after STOP2.  Called with interrupts still masked (cpsid i in
     * vPortSuppressTicksAndSleep) so there is no race with any task.
     *
     * Only the clocks come back on this path; no peripheral pin is re-armed
     * here. HAL_GPIO_OnWake() re-enables the GPIO port clocks and nothing else.
     * It must run before anything touches a pin - including a later lazy SPI
     * re-init calling HAL_GPIO_Init() for the SPI pins - because pin register
     * writes are lost with the port clock off. Everything parked at entry is
     * restored by its owner on first use:
     *   - SPI: HAL_SPI_vOnSleep() parked every bus that had been started and
     *     flagged it parked at that point. The next chip-select on that bus
     *     re-runs its init (HAL_SPI_*_vEnsureAwake), which puts the pins back
     *     on their alternate function. A bus that was never started (SPI1 on
     *     a primary) is never parked and never restored.
     *   - UART: HAL_GPIO_vOnSleep() parked the debug UART (PA2/PA3) and USART1
     *     (PB6/PB7) pins analog with their pulls cleared. They are re-armed by
     *     HAL_UART_vEnable() when their owner next opens the UART (DEBUG_vInit
     *     for the debug UART, GPS.c or Farmranger.c for USART1).
     *   - ADC: flagged parked below; HAL_ADC_vLock() re-initialises and
     *     recalibrates it on first use. Its input pins are analog throughout.
     * All other pins (driven outputs such as the chip selects, enables, RF
     * switch and LEDs) keep their retained MODER and level across STOP2.
     *
     * The USARTs are NOT re-initialised here either, but not because STOP2
     * keeps them: it does not. On the first V3 RevA secondary (2026-12-08)
     * USART1 read back CR1 = 0 and BRR = 0 after a STOP2, having held its
     * configuration before it. Each UART's owner restores it instead: the wake
     * paths re-run HAL_UART_vInit() + DEBUG_vInit() for the debug UART before
     * logging, and HAL_UART_vEnable() reconfigures USART1 at the start of every
     * GNSS / fr9 session. Calling HAL_UART_vInit() here would also be wrong for
     * a second reason - it ends with __HAL_RCC_USART2_CLK_DISABLE() (clock off
     * until vSetup/vEnable), which would silence the TX path.
     *
     * SPI and ADC are NOT re-initialised here. Re-running their full init (the
     * ADC's includes a calibration) on every 1 Hz heartbeat wake was pure waste:
     * the ADC is sampled only every ~10 s and the flash bus only when something
     * logs. Instead both are only flagged as parked - the SPI buses already at
     * entry by HAL_SPI_vOnSleep(), the ADC here - and each is restored lazily on
     * its first use after the wake (HAL_ADC_vLock / the SPI chip-select
     * chokepoints), so an idle wake that touches neither pays nothing. The GPIO
     * clocks are re-enabled by HAL_GPIO_OnWake() below, so a later lazy re-init
     * can restore the parked SPI pins. */
    HAL_GPIO_OnWake();
    HAL_ADC_vMarkParked();   /* ADC: restore + recalibrate on first HAL_ADC_vLock  */

    /* Fallback sleep pulse, only for a role whose battery worker never drives
     * the measurement indicator: lit for this wake (the next STOP2 entry
     * above turns it off again) on every Nth wake, ~every 10 s. */
    if (!bMeasureOwner && (++u8SleepPulseWakeCount >= SLEEP_PULSE_WAKE_DIVIDER))
    {
        u8SleepPulseWakeCount = 0U;
        HAL_SYSTEM_vSleepLedOn();
#ifdef ENABLE_STOP2_WAKE_STATS
        u32SleepPulsesLit++;
        bPulseLit     = true;
        u32PulseLitMs = HAL_RTC_u32GetMsOfDay();   /* shadows resynced above */
#endif
    }
}

/* --------------------------------------------------------------------------
 * HAL_SYSTEM_bDebugUartTxBusy
 * True while the debug UART still has bytes to send: its TX interrupt is
 * armed (the driver's ring is not empty - the ISR disarms it once the ring
 * runs dry) or the last byte is still in the shift register (TC clear).
 * Read straight from the USART, so Hal needs nothing from the Debug service.
 * A USART that is unclocked or disabled (wiped by an earlier STOP2) has
 * nothing in flight.
 *
 * STOP2 entry waits for it. STOP2 parks PA2 analog and clears USART2, so a
 * line the DbgLog consumer had only half sent lost its tail (and a junk byte
 * where the pin was cut), and the next wake's DEBUG_vInit() reset the ring.
 * Seen on the first V3 RevA primary (2026-12-10): the last line before a
 * sleep-lock release ended "...radio test active - ski" + 0xFE. The wait is
 * the drain time of what is queued - ~90 ms for a full 1 KB DbgLog ring at
 * 115200 baud - spent on the light (WFI) path, and only when something was
 * logged.
 * -------------------------------------------------------------------------- */
static bool HAL_SYSTEM_bDebugUartTxBusy(void)
{
    if (!__HAL_RCC_USART2_IS_CLK_ENABLED() || !LL_USART_IsEnabled(BSP_DEBUG_USART_INSTANCE))
        return false;
    return LL_USART_IsEnabledIT_TXE(BSP_DEBUG_USART_INSTANCE) ||
           !LL_USART_IsActiveFlag_TC(BSP_DEBUG_USART_INSTANCE);
}

/* --------------------------------------------------------------------------
 * vPortSuppressTicksAndSleep
 * Custom tickless-idle hook overriding the weak ARM_CM3 port implementation.
 *
 * The stock implementation reprograms SysTick as the wake timer, but SysTick
 * is stopped in STOP2, so it cannot be used here. Instead:
 *
 *   DEEP path  (deep-sleep active, no sleep-lock held, init complete):
 *     stop SysTick → snapshot RTC → STOP2 → snapshot RTC on wake →
 *     advance the FreeRTOS tick by the elapsed RTC time → restart SysTick.
 *     The 1 Hz RTC heartbeat (or any peripheral IRQ) ends the sleep, so the
 *     effective sleep ceiling is one heartbeat (≤ 1 s).
 *
 *   LIGHT path (anything else — active radio/GPS/ADC windows):
 *     a plain WFI with SysTick left running, so all sub-second FreeRTOS
 *     timing (osDelay, software timers) stays exact.
 *
 * The tick rate is 1000 Hz, so 1 RTC millisecond == 1 FreeRTOS tick.
 * -------------------------------------------------------------------------- */
void vPortSuppressTicksAndSleep(TickType_t xExpectedIdleTime)
{
    /* Enter a critical section without masking the interrupts that must still
     * be able to wake the core (cpsid i, not basepri). */
    __asm volatile("cpsid i" ::: "memory");
    __asm volatile("dsb");
    __asm volatile("isb");

    /* A task may have become ready between the idle check and here. */
    if (eTaskConfirmSleepModeStatus() == eAbortSleep)
    {
        __asm volatile("cpsie i" ::: "memory");
        return;
    }

    bool bDeep = INIT_bIsSleepReady()
              && (gSleepLockCount == 0U)
              && !HAL_SYSTEM_bDebugUartTxBusy();

    if (bDeep)
    {
        /* ---- DEEP path: STOP2, reconcile tick from the RTC ---- */
        SysTick->CTRL &= ~SysTick_CTRL_ENABLE_Msk;     /* stop the kernel tick */

        uint32_t u32T0 = HAL_RTC_u32GetMsOfDay();

        HAL_SYSTEM_vEnterStop2();

        uint32_t u32T1      = HAL_RTC_u32GetMsOfDay();
        uint32_t u32Elapsed = (u32T1 >= u32T0)
                            ? (u32T1 - u32T0)
                            : (MS_PER_DAY - u32T0 + u32T1);   /* midnight wrap */

        /* Book ALL of the slept time. Nothing wakes STOP2 at
         * xExpectedIdleTime (SysTick is off and no RTOS wake timer is
         * programmed), so the core sleeps on to the next heartbeat or IRQ and
         * u32Elapsed is routinely past the next unblock time. vTaskStepTick()
         * may only go up to that time (it asserts); the rest goes in as
         * ordinary tick increments. The idle task calls this hook with the
         * scheduler suspended, so xTaskIncrementTick() only counts them as
         * pended ticks, and xTaskResumeAll() unwinds them one by one on the
         * way out - unblocking every task whose timeout passed, as SysTick
         * would have.
         *
         * This used to clamp u32Elapsed to xExpectedIdleTime and drop the
         * remainder. With some task blocked on a ~50 ms timeout, every 1 s
         * heartbeat sleep booked ~50 ticks: RTOS time ran ~20x slow whenever
         * the device slept. Measured on the first V3 RevA primary
         * (2026-12-10): 510 ticks per 10 s of RTC time asleep. Every RTOS
         * timeout that spanned a sleep stretched the same way - the kernel
         * presence beacon, then due every 10-20 s, went out every few minutes at
         * best, so a console could not reach a sleeping tag. RTC-driven work
         * (heartbeat, scheduled wakes, the clock) was unaffected, which is
         * why it hid. The cap only guards against a corrupt RTC read; a
         * sleep never legitimately exceeds one heartbeat. */
        if (u32Elapsed > HAL_SYSTEM_SLEEP_BOOK_MAX_MS)
            u32Elapsed = HAL_SYSTEM_SLEEP_BOOK_MAX_MS;

        const uint32_t u32StepMax = (xExpectedIdleTime > 0U) ? ((uint32_t)xExpectedIdleTime - 1U) : 0U;
        const uint32_t u32Step    = (u32Elapsed > u32StepMax) ? u32StepMax : u32Elapsed;

        /* Restart the kernel tick cleanly, then book the slept time. */
        SysTick->VAL   = 0U;
        SysTick->CTRL |= SysTick_CTRL_ENABLE_Msk;

        vTaskStepTick((TickType_t)u32Step);
        for (uint32_t u32Rest = u32Elapsed - u32Step; u32Rest > 0U; u32Rest--)
            (void)xTaskIncrementTick();

        __asm volatile("cpsie i" ::: "memory");
    }
    else
    {
        /* ---- LIGHT path: core-gated WFI, SysTick keeps running ---- */

        /* Not sleeping: a sleep lock is held (or init isn't ready).
         *
         * The battery worker's sample is the one lock that belongs to a
         * sleeping device: with only that lock held (count 1), the LED stays
         * lit for the whole measurement - the 10 s sleep flash. Under any
         * other lock the device is "on", and the LED flashes for
         * LIGHT_PULSE_ON_MS after each 1 Hz RTC tick, so a sample taken
         * while on does not show.
         *
         * With SysTick live this hook re-runs ~every ms while idle-but-locked,
         * which renders the flash edges cleanly. Register-only work, safe
         * inside the cpsid-i critical section. */
        bool bOn;
        if (bMeasureActive && (gSleepLockCount <= 1U))
            bOn = true;
        else
            bOn = ((uint32_t)xTaskGetTickCount() - u32LastRtcTick) < LIGHT_PULSE_ON_MS;

        if (bOn)
            HAL_SYSTEM_vSleepLedOn();
        else
            HAL_SYSTEM_vSleepLedOff();

#ifdef ENABLE_STOP2_WAKE_STATS
        /* Count each off->on edge of the heartbeat flash and why the hook is
         * on this path (see u32LightFlashes). Not the battery-measurement
         * lighting, which a primary never does. */
        if (bOn && !bLightLit && !(bMeasureActive && (gSleepLockCount <= 1U)))
        {
            u32LightFlashes++;
            if (gSleepLockCount != 0U)
            {
                u32LightByLock++;
                if (gSleepLockCount > u32LightLockMax) u32LightLockMax = gSleepLockCount;
            }
            if (HAL_SYSTEM_bDebugUartTxBusy()) u32LightByUart++;
            if (!INIT_bIsSleepReady())         u32LightByInit++;
        }
        bLightLit = bOn;
#endif

        __asm volatile("dsb" ::: "memory");
        __asm volatile("wfi");
        __asm volatile("isb");
        __asm volatile("cpsie i" ::: "memory");
    }
}

bool SYSTEM_bCheckSleepModeStatus(void)
{
    return (gSleepLockCount == 0);
}

void SYSTEM_vSleepLockAcquire(void)
{
    taskENTER_CRITICAL();
    gSleepLockCount++;
    taskEXIT_CRITICAL();
}

void SYSTEM_vSleepLockRelease(void)
{
    taskENTER_CRITICAL();
    if (gSleepLockCount > 0)
        gSleepLockCount--;
    taskEXIT_CRITICAL();
}

/* --------------------------------------------------------------------------
 * HAL_SYSTEM_vBusyWaitUs — spin for roughly u32Us microseconds.
 *
 * Same approach as LED_vBlockingDelayMs in app_freertos.c: a __NOP loop
 * calibrated off SystemCoreClock, depending on neither SysTick, nor the HAL
 * tick, nor the scheduler. The HAL delays are not an option here —
 * HAL_vDelayUs reads SysTick, which FreeRTOS owns and stops in tickless idle,
 * and it wraps incorrectly past one tick period; osDelay yields and cannot
 * resolve below 1 ms.
 *
 * The loop body is one __NOP plus the loop overhead on a volatile counter,
 * which is at least 4 cycles on this core. Sizing the count as if it were
 * exactly 4 therefore errs LONG — for a hardware settle that is the safe
 * direction, and the callers here spend tens of microseconds, not thousands.
 * -------------------------------------------------------------------------- */
void HAL_SYSTEM_vBusyWaitUs(uint32_t u32Us)
{
    uint32_t u32Loops = u32Us * (SystemCoreClock / 4000000U);

    for (volatile uint32_t i = 0; i < u32Loops; i++)
        __NOP();
}

void Error_Handler(void)
{

  __disable_irq();
  while (1)
  {
  }

}
