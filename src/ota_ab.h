#pragma once
#include <Arduino.h>

// Layout v2 (since bootloader v4.2.0 / firmware v1.1.0): OTA_SLOT1_START and
// OTA_FLASH_END moved from the original 50/50 split (0x20000/0x3E000) to make
// OTA_SLOT0 (the effective max image size, see OTA_MAX_IMAGE_SIZE) as large as
// possible while keeping OTA_SLOT1 >= OTA_SLOT0 and every region 256B
// (FLASH_ROW_SIZE)-aligned. The freed-up space comes from shrinking the
// CONFIG tail from 8KiB (mostly unused padding) down to its real minimum of
// 1280B (OTA_SETTINGS+OTA_VERSIONS+OTA_FLAG).
#define OTA_SLOT0_START      0x00004000UL
#define OTA_SLOT1_START      0x00021D00UL
#define OTA_FLASH_END        0x0003FB00UL
#define OTA_SETTINGS_ADDRESS 0x0003FB00UL
#define OTA_SETTINGS_SIZE    0x00000300UL
#define OTA_VERSIONS_ADDRESS 0x0003FE00UL
#define OTA_VERSIONS_SIZE    0x00000100UL
#define OTA_FLAG_ADDRESS     0x0003FF00UL
#define OTA_SLOT0_SIZE       (OTA_SLOT1_START - OTA_SLOT0_START)
#define OTA_SLOT1_SIZE       (OTA_FLASH_END - OTA_SLOT1_START)

// Effective maximum OTA image size, regardless of which slot is staged into.
// The bootloader can only copy a staged image from OTA_SLOT1 into OTA_SLOT0,
// so OTA_SLOT0_SIZE (the smaller of the two) is the real upper bound.
#define OTA_MAX_IMAGE_SIZE   OTA_SLOT0_SIZE
#define OTA_FLASH_PAGE_SIZE 64U
#define OTA_FLASH_ROW_SIZE  256U

#define OTA_AB_MAGIC   0x42544455UL
#define OTA_AB_VERSION 1UL
#define OTA_AB_NUM_SLOTS 2U

#ifndef OTA_BOOT_DIAG_LOGS
#define OTA_BOOT_DIAG_LOGS 0
#endif

typedef struct {
  uint32_t magic;
  uint32_t version;
  uint32_t active_slot;
  uint32_t pending_slot;
  uint32_t checksum;
  // Size in bytes of the staged image in OTA_SLOT1. Appended after
  // `checksum` so the checksum formula and OTA_AB_VERSION stay unchanged;
  // must match the bootloader's OTA_AB_Flags layout (inc/uf2.h).
  uint32_t staged_size;
} ota_ab_flags_t;

// --- Update by swap (bootloader 4.2.2 and later, see inc/ota_swap.h there) ---
//
// That bootloader exchanges the two slots instead of copying slot 1 over the
// running firmware, runs the new one on trial and swaps back when it is reset
// three times without confirming itself. For it the image is staged one row
// higher than for the copy scheme, the last row of slot 1 is its journal, and
// the request is the record below, right behind ota_ab_flags_t in the flag
// row - with nothing pending in ota_ab_flags_t itself, so a bootloader that
// does not know the swap sees no request at all and starts the old firmware.
#define OTA_SWAP_STAGE_ADDRESS   (OTA_SLOT1_START + OTA_FLASH_ROW_SIZE)
#define OTA_SWAP_MAX_ROWS        ((OTA_SLOT1_SIZE / OTA_FLASH_ROW_SIZE) - 2U)
#define OTA_SWAP_MAX_IMAGE_SIZE  (OTA_SWAP_MAX_ROWS * OTA_FLASH_ROW_SIZE)
#define OTA_SWAP_MAGIC           0x50415753UL
// get_bootloader_version_code() of 4.2.2
#define OTA_SWAP_MIN_BOOTLOADER  ((4U << 12) | (2U << 6) | 2U)

enum : uint8_t {
  OTA_SWAP_NONE     = 0,
  OTA_SWAP_REQUEST  = 1,  // written here: swap the staged image in
  OTA_SWAP_TRIAL    = 2,  // bootloader: this firmware runs unconfirmed
  OTA_SWAP_REVERT   = 3,  // bootloader: on the way back
  OTA_SWAP_REVERTED = 4,  // bootloader: the update was undone; tag names its version
};

typedef struct {
  uint32_t magic;
  uint32_t state;
  uint32_t rows;
  uint32_t tag;    // version (BCD) of the image the request was for
  uint32_t check;
} ota_swap_ext_t;

// True when the bootloader on this board swaps.
bool ota_ab_swap_supported();
// Asks the bootloader to swap in the image staged at OTA_SWAP_STAGE_ADDRESS.
bool ota_ab_request_swap(uint32_t image_size, uint16_t version_bcd);
// OTA_SWAP_* as the flag row says, OTA_SWAP_NONE without a valid record.
uint8_t ota_ab_swap_state(uint16_t *version_bcd = nullptr);
// At boot: says what the bootloader made of the last request.
void ota_ab_boot_check();

typedef struct {
  uint32_t sequence;
  uint8_t requested_slot;
  uint8_t requester_current_slot;
  uint8_t reset_vector_in_slot;
  uint8_t reserved;
  uint32_t slot_base;
  uint32_t slot_size;
  uint32_t stack_ptr;
  uint32_t reset_vec;
  uint32_t rcause_before_reset;
} ota_trace_snapshot_t;

uint32_t ota_ab_checksum_words(uint32_t active_slot, uint32_t pending_slot);
bool ota_ab_read(ota_ab_flags_t &cfg);
uint8_t ota_ab_current_slot();
uint8_t ota_ab_inactive_slot();
uint32_t ota_ab_slot_address(uint8_t slot);
uint32_t ota_ab_slot_size(uint8_t slot);
bool ota_ab_request_slot(uint8_t slot, uint32_t staged_size);
bool ota_ab_confirm_current();
void log_ota_boot_diagnostics();
void log_ota_reboot_trace();
void ota_ab_log_state(const char *tag);
void ota_trace_mark_pending_reboot(uint8_t requested_slot, uint32_t slot_base, uint32_t slot_size,
                                   uint32_t stack_ptr, uint32_t reset_vec, bool reset_vector_in_slot);
bool ota_trace_consume(ota_trace_snapshot_t &snapshot);
bool ota_storage_read_text(uint32_t address, char *dst, size_t dst_len);
bool ota_storage_write_text(uint32_t address, size_t capacity, const char *text);
