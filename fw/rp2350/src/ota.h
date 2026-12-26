/*
 * RP2350 self-update over the ESP32 link: A/B partitions (bootrom partition table) with
 * try-before-you-buy. The running image writes the other slot, reboots into it with
 * rom_reboot(REBOOT_TYPE_FLASH_UPDATE); the new image calls ota_confirm() after its self-test
 * (links up, audio running 10 s) which does rom_explicit_buy(). If it never confirms the
 * watchdog/bootrom falls back to the old slot on the next reset.
 */
#ifndef OTA_H
#define OTA_H
#include <stdbool.h>
#include <stdint.h>
#include "beam_proto.h"

void ota_init(void);
/* Handle MSG_FW_BEGIN/CHUNK/END bodies addressed to FW_T_RP2350; fills *st for the reply. */
void ota_begin(const beam_fw_begin_t *b, beam_fw_status_t *st);
void ota_chunk(const uint8_t *body, uint32_t len, beam_fw_status_t *st);
void ota_end(beam_fw_status_t *st);   /* verifies; state 3 = ok, call ota_reboot_if_pending() after replying */
void ota_reboot_if_pending(void);
bool ota_pending_confirm(void);       /* booted as a TBYB image that is not yet bought */
void ota_confirm(void);
uint8_t ota_running_slot(void);
#endif
