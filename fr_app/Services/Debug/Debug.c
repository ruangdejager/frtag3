/*
 * Debug.c
 *
 * Raw byte debug output/input service.
 * DEBUG_OUTPUT_UART must be explicitly defined to activate UART output.
 * All other cases (undefined or DEBUG_OUTPUT_USB) compile to stubs.
 */

#include "Debug.h"

#ifdef DEBUG_OUTPUT_UART

#include "hal_uart.h"

static hal_uart_t sDriverData;

void DEBUG_vInit(void)
{
    /* The wake paths call this on every wake, slept or not. A UART that is
     * still running keeps its TX ring: HAL_UART_vSetup() zeroes the ring
     * pointers, and doing that under the TX interrupt mid-line dropped the
     * rest of the line being sent. Only the pins are re-armed
     * (harmless when they already are). */
    if (HAL_UART_bIsRunning(&sDriverData))
    {
        HAL_UART_vEnable(&sDriverData);
        return;
    }
    HAL_UART_vSetup(&sDriverData, DEBUG_UART, FLOWCONTROL_NONE);
    HAL_UART_vEnable(&sDriverData);
}

void DEBUG_vDeInit(void)
{
    HAL_UART_vDisable(&sDriverData);
}

void DEBUG_vStart(void)
{
    HAL_UART_vEnable(&sDriverData);
}

void DEBUG_vStop(void)
{
    HAL_UART_vDisable(&sDriverData);
}

void DEBUG_vPutByte(uint8_t byte)
{
    while (!HAL_UART_vTxPutByte(&sDriverData, byte));
}

void DEBUG_vPutBuffer(const uint8_t *buf, uint16_t len)
{
    HAL_UART_vTxPutBuffer(&sDriverData, buf, len);
}

void DEBUG_vPutBufferBlocking(const uint8_t *buf, uint16_t len)
{
    HAL_UART_vTxPutBufferBlocking(&sDriverData, buf, len);
}

bool DEBUG_bRxDataAvailable(void)
{
    return HAL_UART_bRxDataAvailable(&sDriverData);
}

bool DEBUG_bReadByte(uint8_t *pByte)
{
    return UART_bReadByte(&sDriverData, pByte);
}

#else /* DEBUG_OUTPUT_UART not defined — stubs (covers USB and undefined cases) */

void DEBUG_vInit(void)                                  {}
void DEBUG_vDeInit(void)                                {}
void DEBUG_vStart(void)                                 {}
void DEBUG_vStop(void)                                  {}
void DEBUG_vPutByte(uint8_t byte)                       { (void)byte; }
void DEBUG_vPutBuffer(const uint8_t *buf, uint16_t len) { (void)buf; (void)len; }
void DEBUG_vPutBufferBlocking(const uint8_t *buf, uint16_t len) { (void)buf; (void)len; }

#endif /* DEBUG_OUTPUT_UART */

/* Transport-independent: applies (and is checked) the same way regardless of
 * which output path above is active. */
static volatile bool bQuiet = false;

void DEBUG_vSetQuiet(bool quiet) { bQuiet = quiet; }
bool DEBUG_bIsQuiet(void)        { return bQuiet;  }
