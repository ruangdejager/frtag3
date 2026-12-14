/*
 * DiscoveryStore_Driver.h
 *
 * Maps the discovery store's flash and id calls onto the modules that own
 * them, so DiscoveryStore.c names no bus or radio API directly.
 */

#ifndef WORKER_MESHNETWORK_DISCOVERYSTORE_DRIVER_H_
#define WORKER_MESHNETWORK_DISCOVERYSTORE_DRIVER_H_

#include "Flash.h"
#include "LoraRadio.h"

#define DISCSTORE_DRIVER_bRead(addr, buf, len)      FLASH_vRead((addr), (buf), (len))
#define DISCSTORE_DRIVER_bWrite(addr, buf, len)     FLASH_vPageWrite((addr), (buf), (len))
#define DISCSTORE_DRIVER_bEraseSector(addr)         FLASH_vSectorErase(addr)
#define DISCSTORE_DRIVER_bSameDevice(a, b)          LORARADIO_bSameDevice((a), (b))

#endif /* WORKER_MESHNETWORK_DISCOVERYSTORE_DRIVER_H_ */
