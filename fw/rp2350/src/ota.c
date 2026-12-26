#include "ota.h"

#include <string.h>

#include "pico.h"
#include "boot/picobin.h"
#include "boot/picoboot_constants.h"
#include "hardware/flash.h"
#include "hardware/sync.h"
#include "pico/bootrom.h"
#include "pico/sha256.h"
#include "pico/stdlib.h"

/* Flash layout (partition table built from fw/rp2350/partitions.json, 16 MB W25Q128):
 *   0: slot A  (1 MB, image)      1: slot B (1 MB, image, link to A)
 *   2: config  (64 KB, data)      rest: free
 * Both cores run from SRAM (copy_to_ram build), so erasing/programming flash on core 0 never
 * stalls the audio on core 1; only core 0 interrupts are masked during each 4 KB erase. */

#define OTA_SECTOR FLASH_SECTOR_SIZE
#define OTA_PAGE FLASH_PAGE_SIZE

static uint8_t s_work[3264] __attribute__((aligned(4)));   /* bootrom workarea */
static struct {
    bool active;
    uint32_t base;          /* storage offset of the target slot */
    uint32_t size_max;
    uint32_t size;
    uint32_t next;          /* next expected offset */
    uint32_t erased_to;
    uint8_t sha[32];
    uint8_t page[OTA_PAGE];
    uint32_t page_fill;
    bool reboot_pending;
} s;

static int partition_info(int pnum, uint32_t *start, uint32_t *size)
{
    uint32_t buf[4];
    const int n = rom_get_partition_table_info(buf, 4, PT_INFO_PARTITION_LOCATION_AND_FLAGS |
                                                           PT_INFO_SINGLE_PARTITION | ((uint32_t)pnum << 24));
    if (n < 3) return -1;
    const uint32_t loc = buf[1];
    const uint32_t first = (loc & PICOBIN_PARTITION_LOCATION_FIRST_SECTOR_BITS) >> PICOBIN_PARTITION_LOCATION_FIRST_SECTOR_LSB;
    const uint32_t last = (loc & PICOBIN_PARTITION_LOCATION_LAST_SECTOR_BITS) >> PICOBIN_PARTITION_LOCATION_LAST_SECTOR_LSB;
    *start = first * OTA_SECTOR;
    *size = (last - first + 1) * OTA_SECTOR;
    return 0;
}

uint8_t ota_running_slot(void)
{
    boot_info_t bi;
    if (rom_get_boot_info(&bi) && bi.partition >= 0) return (uint8_t)bi.partition;
    return 0;
}

bool ota_pending_confirm(void)
{
    boot_info_t bi;
    return rom_get_boot_info(&bi) && (bi.tbyb_and_update_info & BOOT_TBYB_AND_UPDATE_FLAG_BUY_PENDING);
}

void ota_confirm(void)
{
    if (ota_pending_confirm()) rom_explicit_buy(s_work, sizeof s_work);
}

void ota_init(void)
{
    rom_load_partition_table(s_work, sizeof s_work, false);
    memset(&s, 0, sizeof s);
}

static void st_fill(beam_fw_status_t *st, uint8_t state, uint8_t err)
{
    st->target = FW_T_RP2350;
    st->state = state;
    st->next_offset = s.next;
    st->err = err;
}

void ota_begin(const beam_fw_begin_t *b, beam_fw_status_t *st)
{
    memset(&s, 0, sizeof s);
    const int other = ota_running_slot() == 0 ? 1 : 0;
    if (partition_info(other, &s.base, &s.size_max) != 0 || b->size > s.size_max) {
        st_fill(st, 4, 1);
        return;
    }
    s.size = b->size;
    memcpy(s.sha, b->sha256, 32);
    s.active = true;
    st_fill(st, 1, 0);
}

static void flush_page(void)
{
    const uint32_t off = s.next - s.page_fill;   /* page start: the page buffer always begins on a page boundary */
    if (off + OTA_PAGE > s.erased_to) {
        const uint32_t irq = save_and_disable_interrupts();
        flash_range_erase(s.base + s.erased_to, OTA_SECTOR);
        restore_interrupts(irq);
        s.erased_to += OTA_SECTOR;
    }
    if (s.page_fill < OTA_PAGE) memset(s.page + s.page_fill, 0xFF, OTA_PAGE - s.page_fill);
    const uint32_t irq = save_and_disable_interrupts();
    flash_range_program(s.base + off, s.page, OTA_PAGE);
    restore_interrupts(irq);
    s.page_fill = 0;
}

void ota_chunk(const uint8_t *body, uint32_t len, beam_fw_status_t *st)
{
    if (!s.active || len < 4) { st_fill(st, 4, 2); return; }
    uint32_t off;
    memcpy(&off, body, 4);
    const uint8_t *d = body + 4;
    uint32_t n = len - 4;
    if (off != s.next || off + n > s.size) { st_fill(st, 1, 0); return; }   /* resend from next */
    while (n) {
        const uint32_t k = (OTA_PAGE - s.page_fill) < n ? (OTA_PAGE - s.page_fill) : n;
        memcpy(s.page + s.page_fill, d, k);
        s.page_fill += k;
        s.next += k;
        d += k;
        n -= k;
        if (s.page_fill == OTA_PAGE || s.next == s.size) flush_page();
    }
    st_fill(st, 1, 0);
}

void ota_end(beam_fw_status_t *st)
{
    if (!s.active || s.next != s.size) { st_fill(st, 4, 3); return; }
    st_fill(st, 2, 0);
    /* SHA-256 over the written slot, read back through XIP (core 0 only, nothing else touches flash) */
    pico_sha256_state_t h;
    if (pico_sha256_try_start(&h, SHA256_BIG_ENDIAN, true) != PICO_OK) { st_fill(st, 4, 4); return; }
    pico_sha256_update_blocking(&h, (const uint8_t *)(XIP_BASE + s.base), s.size);
    sha256_result_t r;
    pico_sha256_finish(&h, &r);
    if (memcmp(r.bytes, s.sha, 32) != 0) { st_fill(st, 4, 5); return; }
    s.active = false;
    s.reboot_pending = true;
    st_fill(st, 3, 0);
}

void ota_reboot_if_pending(void)
{
    if (!s.reboot_pending) return;
    /* The bootrom checks the image (and its signature if secure boot is enabled), marks it
     * TBYB and boots it; if the new image does not call ota_confirm() before the watchdog
     * expires, the next boot goes back to the old slot. */
    rom_reboot(REBOOT2_FLAG_REBOOT_TYPE_FLASH_UPDATE, 100, XIP_BASE + s.base, 0);
}
