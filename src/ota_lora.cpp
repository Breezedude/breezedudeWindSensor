#include "ota_lora.h"
#include "ota_ab.h"
#include "ota_sha256.h"
#include "fmt.h"
#include "config_update.h"
#include "radio.h"
#include "logging.h"
#include "sensors.h"
#include "tools.h"
#include "sleep.h"
#include "power.h"
#include "hw.h"
#include "fanet_sched.h"
#include <ArduinoUniqueID.h>
#include <uECC.h>

#if BREEZEDUDE_ENABLE_LORA_OTA

static constexpr uint8_t FANET_ACK_TYPE = 0x00u;
static constexpr uint8_t OTA_MAGIC0 = 'O';
static constexpr uint8_t OTA_MAGIC1 = 'T';

enum : uint8_t {
  OTA_OP_START  = 0x01u,
  OTA_OP_CHUNK  = 0x02u,
  OTA_OP_FINISH = 0x03u,
  OTA_OP_ACK    = 0x04u,
  OTA_OP_ABORT  = 0x05u,
  OTA_OP_CONFIG = 0x06u,  // Config update packet (higher priority than OTA)
};

enum : uint8_t {
  OTA_STATE_IDLE      = 0x00u,
  OTA_STATE_WAIT      = 0x01u,
  OTA_STATE_RX        = 0x02u,
  OTA_STATE_READY     = 0x03u,
  OTA_ERR_SIZE        = 0x82u,
  OTA_ERR_FLASH       = 0x83u,
  OTA_ERR_SEQ         = 0x84u,
  OTA_ERR_CRC         = 0x85u,
  OTA_ERR_IMAGE       = 0x86u,
  OTA_ERR_TIMEOUT     = 0x87u,
  OTA_ERR_RADIO       = 0x88u,
  OTA_ERR_SIGNATURE   = 0x89u,
  OTA_ERR_POWER       = 0x8Au,  // battery too low to erase and write flash
};

typedef struct {
  uint8_t magic0;
  uint8_t magic1;
  uint8_t proto;
  uint8_t op;
} __attribute__((packed)) ota_pkt_prefix_t;

typedef struct {
  ota_pkt_prefix_t prefix;
  uint32_t nonce;
  uint16_t target_version_bcd;
  uint16_t chunk_size;
  uint32_t image_size;
  uint32_t image_crc32;
  uint32_t expires;
  uint8_t image_sha256[32];
  uint8_t signature_raw[64];
} __attribute__((packed)) ota_offer_pkt_t;

typedef struct {
  ota_pkt_prefix_t prefix;
  uint16_t seq;
  uint16_t data_len;
  uint8_t payload[OTA_LORA_MAX_CHUNK];
} __attribute__((packed)) ota_chunk_pkt_t;

typedef struct {
  ota_pkt_prefix_t prefix;
  uint32_t nonce;
  uint32_t image_size;
  uint32_t image_crc32;
} __attribute__((packed)) ota_finish_pkt_t;

typedef struct {
  ota_pkt_prefix_t prefix;
  uint32_t nonce;
  uint8_t status;
  uint8_t reserved[3];
} __attribute__((packed)) ota_abort_pkt_t;

typedef struct {
  ota_pkt_prefix_t prefix;
  uint32_t nonce;
  uint16_t next_seq;
  uint8_t status;
  uint8_t accepted_chunk;
  uint8_t ack_resend_count; // how many times this ack has been (re)sent for the current next_seq, saturates at 255
  int8_t chunk_snr; // SNR (dB) of the most recently received chunk packet
  int8_t chunk_rssi; // RSSI (dBm) of the most recently received chunk packet
  uint8_t proactive_ack_resend_count; // subset of ack_resend_count sent proactively (no dup chunk seen yet)
} __attribute__((packed)) ota_ack_pkt_t;

struct ota_session_t {
  bool offer_pending = false;
  bool active = false;
  bool fast_mode = false;
  uint8_t status = OTA_STATE_IDLE;
  uint8_t inactive_slot = 0;
  uint32_t nonce = 0;
  uint16_t current_version_bcd = 0;
  uint16_t target_version_bcd = 0;
  uint16_t chunk_size = 0;
  uint16_t next_seq = 0;
  uint32_t image_size = 0;
  uint32_t image_crc32 = 0;
  uint32_t expires = 0;
  uint32_t slot_base = 0;
  uint32_t slot_size = 0;
  uint32_t write_addr = 0;
  uint32_t bytes_written = 0;
  uint32_t deadline = 0;
  uint32_t crc32 = 0xFFFFFFFFu;
  uint8_t expected_sha256[32] = {0};
  ota_sha256_ctx_t sha256 = {};
  uint8_t page_buf[OTA_FLASH_ROW_SIZE * 2u] = {0xFF};
  uint16_t page_fill = 0;
  uint32_t session_start_ms = 0;
  uint32_t last_chunk_ms = 0;
  uint32_t last_wait_log_ms = 0;
  uint32_t last_summary_ms = 0;
  uint8_t last_progress_pct = 0;
  uint8_t ack_resend_count = 0; // # of times the ack for next_seq was (re)sent due to duplicate chunks
  uint8_t proactive_ack_resends = 0; // # of proactive ack resends already sent while waiting for next_seq
  float last_rx_snr = 0.0f; // SNR (dB) of the most recently received radio packet
  float last_rx_rssi = 0.0f; // RSSI (dBm) of the most recently received radio packet
};

static ota_session_t s_ota = {};

// Where an interrupted transfer stopped, so the next session for the same
// image continues there instead of erasing the slot and starting over. Kept in
// RAM only: after a reset the transfer starts at chunk 0 again.
struct ota_resume_t {
  bool valid = false;
  uint8_t slot = 0;
  uint16_t chunk_size = 0;
  uint16_t next_seq = 0;
  uint16_t page_fill = 0;
  uint32_t image_size = 0;
  uint32_t image_crc32 = 0;
  uint32_t write_addr = 0;
  uint32_t bytes_written = 0;
  uint32_t crc32 = 0;
  uint8_t expected_sha256[32] = {0};
  ota_sha256_ctx_t sha256 = {};
  uint8_t page_buf[OTA_FLASH_ROW_SIZE * 2u] = {0};
};
static ota_resume_t s_resume = {};

static bool s_ota_wdt_paused = false;
static bool s_ota_swap = false;            // this session stages for the bootloader's swap
static bool s_tx_seen = false;             // a transmission was completed since boot
static uint8_t s_tx_failed = 0;            // transmissions that failed before the first one completed
static bool s_trial_settled = false;       // the trial was looked at, see ota_trial_poll()
static bool s_hold_window = false;         // the open window is the short one after a HWInfo
static bool s_announce_now = false;        // a ground station asked for the announcement
static uint32_t s_offer_rx_from = 0;       // time() from which the answer to an announcement is listened for
static uint8_t s_hold_count = 0;           // holds answered since s_hold_day_start
static uint32_t s_hold_day_start = 0;
static uint8_t s_last_hwinfo_type = 0;     // debug type of the HWInfo packet prepared last
static uint32_t s_ota_last_rx_ms = 0;      // millis() when the last packet was read from the radio
static uint8_t s_err_blink_edges = 0;      // LED changes still to come in the error signal
static uint32_t s_err_blink_next = 0;      // time() of the next one
static uint32_t s_ota_chunk_led_until_ms = 0;
static uint32_t s_ota_loss_led_until_ms = 0;
static uint32_t s_ota_no_update_cooldown_until = 0;
static bool s_last_hwinfo_was_ota = false;
static uint32_t s_hwinfo_last_dynamic_ts = 0;
static uint32_t s_hwinfo_last_ota_ts = 0;
static uint32_t s_hwinfo_last_static_ts = 0;
static uint32_t s_hwinfo_last_repeater_ts = 0;
static uint16_t s_forwarded_at_last_report = 0;  // fanet_forward_counter when the last repeater report went out
static uint8_t  s_repeater_rotation = 0;         // first table entry of the next report, when not all fit
static uint32_t s_hwinfo_retry_not_before_ms = 0;

static constexpr uint32_t OTA_HWINFO_DYNAMIC_INTERVAL_S = 10u * 60u;
static constexpr uint32_t OTA_HWINFO_DYNAMIC_LOW_BATT_INTERVAL_S = 30u * 60u;
static constexpr uint32_t OTA_HWINFO_OTA_INTERVAL_S = 60u * 60u; // 1h
static constexpr uint32_t OTA_HWINFO_STATIC_INTERVAL_S = 60u * 60u;
static constexpr uint32_t OTA_HWINFO_REPEATER_INTERVAL_S = 15u * 60u;

// Boot delays: first hwinfo sends are staggered after reset
static constexpr uint32_t OTA_HWINFO_BOOT_DELAY_DYNAMIC_MS = 1u * 60u * 1000u;   // 1 min
static constexpr uint32_t OTA_HWINFO_BOOT_DELAY_OTA_MS     = 10u * 60u * 1000u;  // 10 min
static constexpr uint32_t OTA_HWINFO_BOOT_DELAY_OTA_FAST_MS = 20u * 1000u;       // 20 sec (OTA_FAST)
static constexpr uint32_t OTA_HWINFO_BOOT_DELAY_STATIC_MS  = 10u * 60u * 1000u;  // 10 min
static constexpr uint32_t OTA_HWINFO_BOOT_DELAY_REPEATER_MS = 5u * 60u * 1000u;  // 5 min, between two dynamic reports

static uint16_t ota_version_bcd() {
  uint8_t digits[3] = {0, 0, 0};
  uint8_t idx = 0;
  for(const char *p = VERSION; *p && idx < 3; ++p) {
    if(*p >= '0' && *p <= '9') {
      digits[idx++] = (uint8_t)(*p - '0');
    }
  }
  return (uint16_t)(((digits[0] & 0x0Fu) << 8) | ((digits[1] & 0x0Fu) << 4) | (digits[2] & 0x0Fu));
}

static bool ota_no_update_cooldown_active() {
  return s_ota_no_update_cooldown_until && ((int32_t)(time() - s_ota_no_update_cooldown_until) < 0);
}

static bool ota_hwinfo_due(uint32_t now_ms, uint32_t last_ms, uint32_t interval_ms) {
  if(last_ms == 0u) {
    return true;
  }
  return (uint32_t)(now_ms - last_ms) >= interval_ms;
}

static uint32_t ota_hwinfo_due_in_ms(uint32_t now_ms, uint32_t last_ms, uint32_t interval_ms) {
  if(last_ms == 0u) {
    return 0u;
  }
  const uint32_t elapsed = (uint32_t)(now_ms - last_ms);
  if(elapsed >= interval_ms) {
    return 0u;
  }
  return interval_ms - elapsed;
}

static bool ota_hwinfo_low_battery() {
  return settings.reduce_interval_voltage > 0.1f &&
         sensor.batt_volt > 0.5f &&
         sensor.batt_volt <= settings.reduce_interval_voltage;
}

static void ota_start_no_update_cooldown() {
  s_ota_no_update_cooldown_until = time() + OTA_LORA_NO_UPDATE_COOLDOWN_MS;
  log_write("OTA no update cooldown started for ms=");
  log_write((uint32_t)OTA_LORA_NO_UPDATE_COOLDOWN_MS);
  log_write("\r\n");
}

static uint32_t ota_next_nonce() {
  uint32_t x = s_ota.nonce ^ (uint32_t)millis() ^ (uint32_t)time() ^ (uint32_t)LAST_BUILD_TIME;
  for(size_t i = 0; i < UniqueIDsize; ++i) {
    x ^= ((uint32_t)UniqueID[i]) << ((i & 3u) * 8u);
    x = (x << 5) | (x >> 27);
    x ^= 0x9E3779B9u;
  }
  if(x == 0u) {
    x = 0x13572468u;
  }
  s_ota.nonce = x;
  return x;
}

// Backend public key for OTA and config update signature verification
// ECDSA P-256 public key (64 bytes: 32-byte X coordinate + 32-byte Y coordinate)
extern const uint8_t kBackendPublicKey[64] = {
  0xF7, 0x58, 0x05, 0x9F, 0xB9, 0x17, 0x36, 0xBE,
  0x49, 0xD8, 0xF8, 0xAE, 0x3E, 0xD1, 0x62, 0xEA,
  0xD1, 0xAA, 0x54, 0xC7, 0x4D, 0x41, 0x09, 0x53,
  0xFC, 0x51, 0xEC, 0x36, 0x3A, 0x18, 0x3E, 0x2B,
  0x80, 0xE4, 0xE8, 0x73, 0x50, 0x06, 0x8A, 0x56,
  0xC4, 0x2D, 0xC2, 0x6A, 0xD2, 0x0B, 0x9C, 0x4F,
  0x07, 0x1A, 0x0D, 0x19, 0xAA, 0x43, 0xB2, 0x6D,
  0x74, 0x8C, 0x8F, 0xF6, 0x0B, 0x1E, 0x54, 0xC1,
};

static uint32_t ota_crc32_update(uint32_t crc, const uint8_t *data, size_t len) {
  for(size_t i = 0; i < len; ++i) {
    crc ^= data[i];
    for(uint8_t bit = 0; bit < 8; ++bit) {
      crc = (crc & 1u) ? ((crc >> 1) ^ 0xEDB88320u) : (crc >> 1);
    }
  }
  return crc;
}

// The text the backend signed (buildSignedPayload() in routes_ota.js):
// "vendor|address|nonce|version|target|size|crc32|sha256 in hex|expires",
// numbers in decimal. Returns its length; at or above cap it did not fit.
static size_t ota_make_signed_payload(const ota_offer_pkt_t &pkt, char *out, size_t cap) {
  size_t n = (size_t)bd_snprintf(out, cap, "%u|%u|%lu|%u|%u|%lu|%lu|",
                                 (unsigned)FANET_VENDOR_ID, (unsigned)get_fanet_id(),
                                 (unsigned long)pkt.nonce, (unsigned)s_ota.current_version_bcd,
                                 (unsigned)pkt.target_version_bcd, (unsigned long)pkt.image_size,
                                 (unsigned long)pkt.image_crc32);
  for(size_t i = 0; i < sizeof(pkt.image_sha256) && n < cap; ++i) {
    n += (size_t)bd_snprintf(out + n, cap - n, "%02x", pkt.image_sha256[i]);
  }
  if(n < cap) {
    n += (size_t)bd_snprintf(out + n, cap - n, "|%lu", (unsigned long)pkt.expires);
  }
  return n;
}

// The offer carries an expiry time, signed with the rest, but the station has no
// clock to hold it against. Compared with time(), the uptime in milliseconds, every
// offer counted as expired once the station had been up for more than about 20.7
// days, until the counter wrapped at 49.7 days: OTA_ERR_SIGNATURE on every attempt.
// A replayed offer is useless anyway, the signature covers the nonce of this
// session, so the field is only carried along.
static bool ota_verify_manifest_signature(const ota_offer_pkt_t &pkt) {
  ota_sha256_ctx_t ctx = {};
  uint8_t digest[32] = {0};
  char payload[192];
  const size_t len = ota_make_signed_payload(pkt, payload, sizeof(payload));
  if(len >= sizeof(payload)) {
    return false;
  }
  ota_sha256_init(&ctx);
  ota_sha256_update(&ctx, (const uint8_t *)payload, len);
  ota_sha256_final(&ctx, digest);

  return uECC_verify(kBackendPublicKey, digest, sizeof(digest), pkt.signature_raw, uECC_secp256r1()) == 1;
}

static void ota_flash_wait_ready() {
  while(!NVMCTRL->INTFLAG.bit.READY) {
  }
}

// Feeds the watchdog whenever it actually runs, not by s_ota_wdt_paused: in
// 1.2.1 sleep() switched it back on after every wake, also while OTA had paused
// it for the START wait, and with the flag still set nothing fed it - the
// signature check and the slot erase after START outlasted its 2 s and reset
// the station before it could acknowledge START (GitHub issue #30). sleep() now
// leaves a paused watchdog alone; this keeps the feeds right regardless.
static inline void ota_feed_watchdog() {
  if(WDT->CTRL.bit.ENABLE) {
    wdt_reset();
  }
}

bool ota_lora_wdt_paused() {
  return s_ota_wdt_paused;
}

// Blue/status LED: pulses for each chunk that was useful, i.e. accepted in
// sequence and advanced the transfer.
static void ota_chunk_led_pulse() {
  s_ota_chunk_led_until_ms = millis() + 12u;
  led_status(1);
}

// Red/error LED: pulses for anything that is not the normal happy path -
// duplicate chunks (lost ack resends), unexpected seq, and idle/timeout waits.
static void ota_loss_led_pulse() {
  s_ota_loss_led_until_ms = millis() + 18u;
  led_error(1);
}

static void ota_chunk_led_update() {
  if(s_ota_chunk_led_until_ms && (int32_t)(millis() - s_ota_chunk_led_until_ms) >= 0) {
    s_ota_chunk_led_until_ms = 0;
    led_status(0);
  }
  if(s_err_blink_edges) {
    // The error signal owns the red LED until it is through. It counts in
    // time(), which goes on while the station sleeps between two changes.
    if((int32_t)((uint32_t)time() - s_err_blink_next) >= 0) {
      s_err_blink_edges--;
      led_error((s_err_blink_edges & 1u) ? 1 : 0); // odd number left: a flash begins, even: a pause
      if(!s_err_blink_edges) {
        led_error(0);
      }
      s_err_blink_next = (uint32_t)time() + OTA_LORA_ERROR_BLINK_MS;
    }
    return;
  }
  if(s_ota_loss_led_until_ms && (int32_t)(millis() - s_ota_loss_led_until_ms) >= 0) {
    s_ota_loss_led_until_ms = 0;
    led_error(0);
  }
}

// Starts the error signal: OTA_LORA_ERROR_BLINK_COUNT short flashes of the red
// LED. Nothing waits for it; ota_chunk_led_update() switches the LED from the
// main loop, which sleeps between the changes (see ota_lora_led_wait_ms()).
// It replaced 1.5 s of steady light with the station held awake - after every
// OTA window nobody answered, once an hour.
static void ota_signal_error_blink() {
  s_ota_chunk_led_until_ms = 0;
  s_ota_loss_led_until_ms = 0;
  led_status(0);
  led_error(1);
  s_err_blink_edges = (uint8_t)(OTA_LORA_ERROR_BLINK_COUNT * 2u - 1u);
  s_err_blink_next = (uint32_t)time() + OTA_LORA_ERROR_BLINK_MS;
}

uint32_t ota_lora_led_wait_ms() {
  if(!s_err_blink_edges) {
    return 0;
  }
  const int32_t left = (int32_t)(s_err_blink_next - (uint32_t)time());
  return left > 0 ? (uint32_t)left : 1u;
}

static void ota_signal_success_sequence() {
  s_ota_chunk_led_until_ms = 0;
  s_ota_loss_led_until_ms = 0;
  led_error(0);
  led_status(0);
  for(uint8_t i = 0; i < 3u; ++i) {
    led_error(1);
    ota_feed_watchdog();
    delay(600);
    led_error(0);
    led_status(1);
    ota_feed_watchdog();
    delay(600);
    led_status(0);
  }
}

static void ota_pause_watchdog() {
  if(settings.use_wdt && !s_ota_wdt_paused) {
    wdt_disable();
    s_ota_wdt_paused = true;
    log_d("OTA WDT paused\r\n");
  }
}

static void ota_resume_watchdog() {
  if(settings.use_wdt && s_ota_wdt_paused) {
    wdt_enable(2500, false);
    s_ota_wdt_paused = false;
    log_d("OTA WDT resumed\r\n");
  }
}

static bool __attribute__((unused)) ota_flash_erase_range(uint32_t start, uint32_t len) {
  if(!len) {
    return false;
  }

  uint32_t erase_start = start & ~(OTA_FLASH_ROW_SIZE - 1u);
  uint32_t erase_end = (start + len + OTA_FLASH_ROW_SIZE - 1u) & ~(OTA_FLASH_ROW_SIZE - 1u);

  NVMCTRL->CTRLB.bit.MANW = 1;
  NVMCTRL->STATUS.reg = NVMCTRL_STATUS_MASK;

  for(uint32_t addr = erase_start; addr < erase_end; addr += OTA_FLASH_ROW_SIZE) {
    ota_feed_watchdog();
    noInterrupts();
    NVMCTRL->ADDR.reg = addr / 2u;
    NVMCTRL->CTRLA.reg = NVMCTRL_CTRLA_CMDEX_KEY | NVMCTRL_CTRLA_CMD_ER;
    ota_flash_wait_ready();
    const bool failed = (NVMCTRL->STATUS.reg & NVMCTRL_STATUS_MASK) != 0;
    interrupts();
    if(failed) {
      return false;
    }
  }
  ota_feed_watchdog();
  return true;
}

static bool ota_flash_write_page(uint32_t address, const uint8_t *data, size_t len) {
  if(len > OTA_FLASH_PAGE_SIZE) {
    return false;
  }

  uint8_t page[OTA_FLASH_PAGE_SIZE];
  uint32_t words[OTA_FLASH_PAGE_SIZE / 4u];
  memset(page, 0xFF, sizeof(page));
  memcpy(page, data, len);
  memcpy(words, page, sizeof(words));

  ota_feed_watchdog();

  // Phase 1: clear page buffer and fill it (mirrors ota_program_row in ota_ab.cpp)
  noInterrupts();
  NVMCTRL->CTRLB.bit.MANW = 1;
  NVMCTRL->STATUS.reg = NVMCTRL_STATUS_MASK;
  NVMCTRL->CTRLA.reg = NVMCTRL_CTRLA_CMDEX_KEY | NVMCTRL_CTRLA_CMD_PBC;
  ota_flash_wait_ready();
  volatile uint32_t *dst = (volatile uint32_t *)address;
  for(size_t i = 0; i < (OTA_FLASH_PAGE_SIZE / 4u); ++i) {
    *dst++ = words[i];
  }
  interrupts();

  // Phase 2: commit page to flash. Set ADDR explicitly (SAMD21 datasheet §22.8.7.2).
  // Use a bounded wait so a stalled WP doesn't lock up the device permanently.
  noInterrupts();
  NVMCTRL->ADDR.reg = address / 2u;
  NVMCTRL->CTRLA.reg = NVMCTRL_CTRLA_CMDEX_KEY | NVMCTRL_CTRLA_CMD_WP;
  bool wp_ready = false;
  for(uint32_t n = 0; n < 5000000u; ++n) {
    if(NVMCTRL->INTFLAG.bit.READY) { wp_ready = true; break; }
  }
  const uint16_t nvm_status  = NVMCTRL->STATUS.reg;
  const uint8_t  nvm_intflag = NVMCTRL->INTFLAG.reg;
  const uint16_t nvm_lock    = NVMCTRL->LOCK.reg;
  interrupts();

  ota_feed_watchdog();

  if(!wp_ready) {
    log_write("OTA NVM WP timeout addr=0x");
    log_write_hex(address, 8);
    log_write(" st=0x");
    log_write_hex(nvm_status, 4);
    log_write(" if=0x");
    log_write_hex(nvm_intflag, 2);
    log_write(" lk=0x");
    log_write_hex(nvm_lock, 4);
    log_write("\r\n");
    log_flush();
    return false;
  }

  return (nvm_status & NVMCTRL_STATUS_MASK) == 0;
}

static bool ota_flash_write_row(uint32_t address, const uint8_t *data, size_t len) {
  if(len > OTA_FLASH_ROW_SIZE) {
    return false;
  }

  uint8_t row[OTA_FLASH_ROW_SIZE];
  memset(row, 0xFF, sizeof(row));
  memcpy(row, data, len);

  for(size_t off = 0; off < OTA_FLASH_ROW_SIZE; off += OTA_FLASH_PAGE_SIZE) {
    if(!ota_flash_write_page(address + off, &row[off], OTA_FLASH_PAGE_SIZE)) {
      return false;
    }
  }
  return true;
}

static bool __attribute__((unused)) ota_flush_full_rows() {
  while(s_ota.page_fill >= OTA_FLASH_ROW_SIZE) {
    if(!ota_flash_write_row(s_ota.write_addr, s_ota.page_buf, OTA_FLASH_ROW_SIZE)) {
      return false;
    }

    s_ota.write_addr += OTA_FLASH_ROW_SIZE;
    s_ota.page_fill -= OTA_FLASH_ROW_SIZE;

    if(s_ota.page_fill) {
      memmove(s_ota.page_buf, &s_ota.page_buf[OTA_FLASH_ROW_SIZE], s_ota.page_fill);
    }
    memset(&s_ota.page_buf[s_ota.page_fill], 0xFF, sizeof(s_ota.page_buf) - s_ota.page_fill);
  }
  return true;
}

static bool __attribute__((unused)) ota_flush_page() {
  if(!s_ota.page_fill) {
    return true;
  }

  bool ok = ota_flash_write_row(s_ota.write_addr, s_ota.page_buf, s_ota.page_fill);
  if(ok) {
    s_ota.write_addr += OTA_FLASH_ROW_SIZE;
    s_ota.page_fill = 0;
    memset(s_ota.page_buf, 0xFF, sizeof(s_ota.page_buf));
  }
  return ok;
}

static bool __attribute__((unused)) ota_append_image_data(const uint8_t *data, size_t len) {
  if(((size_t)s_ota.page_fill + len) > sizeof(s_ota.page_buf)) {
    return false;
  }

  memcpy(&s_ota.page_buf[s_ota.page_fill], data, len);
  s_ota.page_fill += (uint16_t)len;
  return true;
}

// SHA-256 over the image as it stands in flash, row by row so the watchdog is
// fed in between.
static bool __attribute__((unused)) ota_slot_matches_sha256(uint32_t base, uint32_t size, const uint8_t *expected) {
  ota_sha256_ctx_t ctx = {};
  uint8_t digest[32] = {0};
  ota_sha256_init(&ctx);
  for(uint32_t off = 0; off < size; off += OTA_FLASH_ROW_SIZE) {
    const uint32_t n = min((uint32_t)OTA_FLASH_ROW_SIZE, size - off);
    ota_sha256_update(&ctx, (const uint8_t *)(base + off), n);
    ota_feed_watchdog();
  }
  ota_sha256_final(&ctx, digest);
  return memcmp(digest, expected, sizeof(digest)) == 0;
}

static bool __attribute__((unused)) ota_candidate_valid(uint32_t app_base) {
  uint32_t stack_ptr = *(uint32_t *)app_base;
  uint32_t reset_vec = *(uint32_t *)(app_base + 4u);
  bool stack_ok = (stack_ptr >= 0x20000000u) && (stack_ptr <= 0x20008000u) && ((stack_ptr & 0x3u) == 0u);
  bool reset_ok_direct = (reset_vec & 1u) && (reset_vec >= app_base) && (reset_vec < OTA_FLASH_END);
  bool reset_ok_generic = (app_base >= OTA_SLOT1_START) && (reset_vec & 1u) &&
                          (reset_vec >= OTA_SLOT0_START) && (reset_vec < (OTA_SLOT0_START + OTA_SLOT0_SIZE));
  return stack_ok && (reset_ok_direct || reset_ok_generic);
}

static void ota_make_prefix(ota_pkt_prefix_t &prefix, uint8_t op) {
  prefix.magic0 = OTA_MAGIC0;
  prefix.magic1 = OTA_MAGIC1;
  prefix.proto = OTA_LORA_PROTOCOL_VERSION;
  prefix.op = op;
}

static bool ota_check_prefix(const uint8_t *data, size_t len, uint8_t op) {
  if(len < sizeof(ota_pkt_prefix_t)) {
    return false;
  }

  const ota_pkt_prefix_t *prefix = (const ota_pkt_prefix_t *)data;
  return prefix->magic0 == OTA_MAGIC0 &&
         prefix->magic1 == OTA_MAGIC1 &&
         prefix->proto == OTA_LORA_PROTOCOL_VERSION &&
         prefix->op == op;
}


static void ota_reset_state(uint8_t status) {
  s_ota.offer_pending = false;
  s_ota.active = false;
  s_ota.fast_mode = false;
  s_ota.status = status;
  s_ota.target_version_bcd = 0;
  s_ota.chunk_size = 0;
  s_ota.next_seq = 0;
  s_ota.image_size = 0;
  s_ota.image_crc32 = 0;
  s_ota.expires = 0;
  s_ota.slot_base = 0;
  s_ota.slot_size = 0;
  s_ota.write_addr = 0;
  s_ota.bytes_written = 0;
  s_ota.deadline = 0;
  s_ota.crc32 = 0xFFFFFFFFu;
  memset(s_ota.expected_sha256, 0, sizeof(s_ota.expected_sha256));
  ota_sha256_init(&s_ota.sha256);
  s_ota.page_fill = 0;
  s_ota.session_start_ms = 0;
  s_ota.last_chunk_ms = 0;
  s_ota.last_wait_log_ms = 0;
  s_ota.last_summary_ms = 0;
  s_ota.last_progress_pct = 0;
  s_ota_chunk_led_until_ms = 0;
  s_ota_loss_led_until_ms = 0;
  s_err_blink_edges = 0;
  s_hold_window = false;
  s_offer_rx_from = 0;
  led_error(0);
  led_status(0);
  memset(s_ota.page_buf, 0xFF, sizeof(s_ota.page_buf));
}

// Called when a session ends without the image being complete. A transfer that
// merely stopped - the updater gave up on a chunk, or went silent - is kept for
// the next session; one that ended on an error of its own is not, its slot
// content cannot be trusted.
static void ota_resume_note_abort(uint8_t status) {
  if(!s_ota.active || s_ota.status != OTA_STATE_RX) {
    return; // no transfer was running: an earlier one stays as it is
  }
  if(status != OTA_ERR_TIMEOUT || s_ota.next_seq == 0u) {
    s_resume.valid = false;
    return;
  }
  s_resume.slot = s_ota.inactive_slot;
  s_resume.chunk_size = s_ota.chunk_size;
  s_resume.next_seq = s_ota.next_seq;
  s_resume.page_fill = s_ota.page_fill;
  s_resume.image_size = s_ota.image_size;
  s_resume.image_crc32 = s_ota.image_crc32;
  s_resume.write_addr = s_ota.write_addr;
  s_resume.bytes_written = s_ota.bytes_written;
  s_resume.crc32 = s_ota.crc32;
  memcpy(s_resume.expected_sha256, s_ota.expected_sha256, sizeof(s_resume.expected_sha256));
  s_resume.sha256 = s_ota.sha256;
  memcpy(s_resume.page_buf, s_ota.page_buf, sizeof(s_resume.page_buf));
  s_resume.valid = true;
  log_write("OTA transfer kept for resume at seq=");
  log_write((uint32_t)s_resume.next_seq);
  log_write("\r\n");
}

static bool ota_apply_radio_mode(bool fast_mode) {
  const uint32_t freq = radio_freq_hz();
  const uint32_t bw = (fast_mode ? (uint32_t)OTA_LORA_FAST_BW_KHZ : (uint32_t)settings.lora_bw) * 1000u;
  uint8_t sf = fast_mode ? (uint8_t)OTA_LORA_FAST_SF : (uint8_t)settings.lora_sf;
  uint8_t cr = fast_mode ? (uint8_t)OTA_LORA_FAST_CR : (uint8_t)settings.lora_cr;
  uint8_t syncword = fast_mode ? (uint8_t)OTA_LORA_FAST_SYNCWORD : (uint8_t)LORA_SYNCWORD;
  size_t preamble = fast_mode ? (size_t)OTA_LORA_FAST_PREAMBLE : 12u;

  dis_rx_sleep();
  if(radio_phy->standby() != RADIOLIB_ERR_NONE) {
    en_rx_sleep();
    return false;
  }
  if(radio_phy->setFrequency(freq) != RADIOLIB_ERR_NONE) {
    en_rx_sleep();
    return false;
  }

  int16_t state = RADIOLIB_ERR_UNKNOWN;
  if(lora_module == LORA_SX1276) {
    SX1276 *phy = static_cast<SX1276 *>(radio_phy);
    state = phy->setBandwidth(bw);
    if(state == RADIOLIB_ERR_NONE) { state = phy->setSpreadingFactor(sf); }
    if(state == RADIOLIB_ERR_NONE) { state = phy->setCodingRate(cr); }
    if(state == RADIOLIB_ERR_NONE) { state = phy->setSyncWord(syncword); }
    if(state == RADIOLIB_ERR_NONE) { state = phy->setPreambleLength(preamble); }
  } else if(lora_module == LORA_SX1262) {
    SX1262 *phy = static_cast<SX1262 *>(radio_phy);
    state = phy->setBandwidth(bw);
    if(state == RADIOLIB_ERR_NONE) { state = phy->setSpreadingFactor(sf); }
    if(state == RADIOLIB_ERR_NONE) { state = phy->setCodingRate(cr); }
    if(state == RADIOLIB_ERR_NONE) { state = phy->setSyncWord(syncword); }
    if(state == RADIOLIB_ERR_NONE) { state = phy->setPreambleLength(preamble); }
  } else if(lora_module == LORA_LLCC68) {
    LLCC68 *phy = static_cast<LLCC68 *>(radio_phy);
    state = phy->setBandwidth(bw);
    if(state == RADIOLIB_ERR_NONE) { state = phy->setSpreadingFactor(sf); }
    if(state == RADIOLIB_ERR_NONE) { state = phy->setCodingRate(cr); }
    if(state == RADIOLIB_ERR_NONE) { state = phy->setSyncWord(syncword); }
    if(state == RADIOLIB_ERR_NONE) { state = phy->setPreambleLength(preamble); }
  }

  if(state != RADIOLIB_ERR_NONE) {
    en_rx_sleep();
    return false;
  }

  s_ota.fast_mode = fast_mode;
  en_rx_sleep();
  return true;
}

static uint32_t ota_elapsed_ms() {
  return s_ota.session_start_ms ? (millis() - s_ota.session_start_ms) : 0u;
}

static void ota_log_progress(const char *prefix, uint32_t idle_ms = 0u) {
  const uint32_t progress = s_ota.image_size ? ((s_ota.bytes_written * 100u) / s_ota.image_size) : 100u;
  log_write_v(prefix);
  log_write_v(" seq=");
  log_write_v((uint32_t)(s_ota.next_seq ? (s_ota.next_seq - 1u) : 0u));
  log_write_v(" bytes=");
  log_write_v((uint32_t)s_ota.bytes_written);
  log_write_v("/");
  log_write_v((uint32_t)s_ota.image_size);
  log_write_v(" ");
  log_write_v(progress);
  log_write_v("% t=");
  log_write_v(ota_elapsed_ms());
  log_write_v("ms");
  if(idle_ms) {
    log_write_v(" idle=");
    log_write_v(idle_ms);
    log_write_v("ms");
  }
  log_write_v("\r\n");
}

static void ota_abort_session(uint8_t status) {
  bool restore = s_ota.fast_mode;
  log_write("OTA abort status=0x");
  log_write_hex(status, 2);
  log_write(" seq=");
  log_write((uint32_t)s_ota.next_seq);
  log_write(" bytes=");
  log_write((uint32_t)s_ota.bytes_written);
  log_write(" t=");
  log_write(ota_elapsed_ms());
  log_write("ms\r\n");
  ota_resume_note_abort(status);
  ota_reset_state(status);
  ota_signal_error_blink();
  if(restore) {
    ota_apply_radio_mode(false);
  }
  ota_resume_watchdog();
}

static bool ota_send_ack(uint8_t status) {
  ota_ack_pkt_t ack = {};
  ota_make_prefix(ack.prefix, OTA_OP_ACK);
  ack.nonce = s_ota.nonce;
  ack.next_seq = s_ota.next_seq;
  ack.status = status;
  ack.accepted_chunk = (uint8_t)s_ota.chunk_size;
  ack.ack_resend_count = s_ota.ack_resend_count;
  ack.chunk_snr = (int8_t)constrain((long)lroundf(s_ota.last_rx_snr), -128L, 127L);
  ack.chunk_rssi = (int8_t)constrain((long)lroundf(s_ota.last_rx_rssi), -128L, 127L);
  ack.proactive_ack_resend_count = s_ota.proactive_ack_resends;

  if(status != OTA_STATE_RX || s_ota.next_seq < 3u || s_ota.ack_resend_count > 0u) {
    log_write_v("OTA ACK tx status=0x");
    log_write_hex_v(status, 2);
    log_write_v(" next_seq=");
    log_write_v((uint32_t)ack.next_seq);
    log_write_v(" bytes=");
    log_write_v((uint32_t)s_ota.bytes_written);
    log_write_v(" ack_resend_count=");
    log_write_v((uint32_t)ack.ack_resend_count);
    log_write_v("\r\n");
  }

  ota_feed_watchdog();
  // Not before the updater listens, see OTA_LORA_ACK_TURNAROUND_MS. A proactive
  // resend comes long after the last packet and is not held back.
  const uint32_t since_rx_ms = millis() - s_ota_last_rx_ms;
  if(since_rx_ms < OTA_LORA_ACK_TURNAROUND_MS) {
    delay(OTA_LORA_ACK_TURNAROUND_MS - since_rx_ms);
  }
  dis_rx_sleep();
  int state = radio_phy->transmit((uint8_t *)&ack, sizeof(ack));
  if(state != RADIOLIB_ERR_NONE) {
    log_w("OTA ack failed\r\n");
    en_rx_sleep();
    return false;
  }

  if(s_ota.offer_pending || s_ota.active) {
    en_rx_sleep();
  }
  return true;
}

static bool ota_enter_update_mode() {
  s_ota.offer_pending = false;
  s_ota.active = true;
  s_ota.status = OTA_STATE_WAIT;
  // Use a short deadline while waiting for the first START packet.
  // ota_begin_session() will extend this to OTA_LORA_SESSION_TIMEOUT_MS once
  // the offer is accepted and the session is actually running.
  s_ota.deadline = time() + OTA_LORA_START_WAIT_MS;
  s_ota.next_seq = 0;
  s_ota.ack_resend_count = 0;
  s_ota.bytes_written = 0;
  s_ota.page_fill = 0;
  memset(s_ota.page_buf, 0xFF, sizeof(s_ota.page_buf));
  ota_pause_watchdog();

  if(!ota_apply_radio_mode(true)) {
    ota_reset_state(OTA_ERR_RADIO);
    ota_resume_watchdog();
    log_w("OTA radio switch failed\r\n");
    return false;
  }

  log_d("OTA fast RX mode enabled\r\n");
  return true;
}

static bool ota_begin_session(const ota_offer_pkt_t &pkt) {
  s_ota.inactive_slot = ota_ab_inactive_slot();
  s_ota.slot_base = ota_ab_slot_address(s_ota.inactive_slot);
  s_ota.slot_size = ota_ab_slot_size(s_ota.inactive_slot);

  // The bootloader can only copy a staged SLOT1 image into SLOT0, and SLOT0
  // is smaller than SLOT1 (OTA_SLOT0_SIZE < OTA_SLOT1_SIZE). Without this,
  // images between OTA_SLOT0_SIZE and OTA_SLOT1_SIZE would be accepted and
  // staged here but the bootloader could never copy them, silently leaving
  // the device on its old firmware. Cap the effective slot size to what the
  // bootloader can actually apply.
  if(s_ota.inactive_slot == 1u && s_ota.slot_size > OTA_MAX_IMAGE_SIZE) {
    s_ota.slot_size = OTA_MAX_IMAGE_SIZE;
  }
  // A bootloader that swaps wants the image one row higher and keeps the last
  // row of the slot for itself, see ota_ab.h.
  s_ota_swap = s_ota.inactive_slot == 1u && ota_ab_swap_supported();
  if(s_ota_swap) {
    s_ota.slot_base = OTA_SWAP_STAGE_ADDRESS;
    s_ota.slot_size = OTA_SWAP_MAX_IMAGE_SIZE;
  }
  const bool updater_resumes = (pkt.chunk_size & OTA_LORA_START_FLAG_RESUME) != 0u;
  const uint16_t offered_chunk = (uint16_t)(pkt.chunk_size & (uint16_t)~OTA_LORA_START_FLAG_RESUME);
  s_ota.chunk_size = offered_chunk ? min((uint16_t)OTA_LORA_MAX_CHUNK, offered_chunk) : (uint16_t)OTA_LORA_MAX_CHUNK;
  s_ota.target_version_bcd = pkt.target_version_bcd;
  s_ota.image_size = pkt.image_size;
  s_ota.image_crc32 = pkt.image_crc32;
  s_ota.expires = pkt.expires;
  memcpy(s_ota.expected_sha256, pkt.image_sha256, sizeof(s_ota.expected_sha256));
  s_ota.write_addr = s_ota.slot_base;
  s_ota.bytes_written = 0;
  s_ota.next_seq = 0;
  s_ota.crc32 = 0xFFFFFFFFu;
  ota_sha256_init(&s_ota.sha256);
  s_ota.page_fill = 0;
  memset(s_ota.page_buf, 0xFF, sizeof(s_ota.page_buf));

  if(!s_ota.image_size || s_ota.image_size > s_ota.slot_size) {
    ota_send_ack(OTA_ERR_SIZE);
    ota_abort_session(OTA_ERR_SIZE);
    return false;
  }

  if(pkt.target_version_bcd <= s_ota.current_version_bcd) {
    ota_send_ack(OTA_STATE_IDLE);
    ota_abort_session(OTA_STATE_IDLE);
    return false;
  }

  // The version the bootloader took back after it would not run: not again.
  uint16_t undone = 0;
  if(ota_ab_swap_state(&undone) == OTA_SWAP_REVERTED && undone == pkt.target_version_bcd) {
    ota_send_ack(OTA_ERR_IMAGE);
    ota_abort_session(OTA_ERR_IMAGE);
    return false;
  }

  if(!ota_verify_manifest_signature(pkt)) {
    log_w("OTA signature invalid on device\r\n");
    ota_send_ack(OTA_ERR_SIGNATURE);
    ota_abort_session(OTA_ERR_SIGNATURE);
    return false;
  }

  // No erasing and writing flash on a battery that already switched the sensor
  // off: the transfer keeps the station awake for minutes, and the bootloader
  // rewrites the whole application afterwards.
  if(undervoltage) {
    log_w("OTA refused, battery too low\r\n");
    ota_send_ack(OTA_ERR_POWER);
    ota_abort_session(OTA_ERR_POWER);
    return false;
  }

  // The same image as the transfer that was interrupted, and an updater that
  // can continue it: take up where it stopped. The slot keeps what was written,
  // the checksums and the unwritten rest of the last row come from the record.
  const bool resume = updater_resumes && s_resume.valid &&
                      s_resume.slot == s_ota.inactive_slot &&
                      s_resume.chunk_size == s_ota.chunk_size &&
                      s_resume.image_size == s_ota.image_size &&
                      s_resume.image_crc32 == s_ota.image_crc32 &&
                      memcmp(s_resume.expected_sha256, s_ota.expected_sha256, sizeof(s_resume.expected_sha256)) == 0;
  s_resume.valid = false; // either taken over now or overwritten by the erase
  if(resume) {
    s_ota.next_seq = s_resume.next_seq;
    s_ota.page_fill = s_resume.page_fill;
    s_ota.write_addr = s_resume.write_addr;
    s_ota.bytes_written = s_resume.bytes_written;
    s_ota.crc32 = s_resume.crc32;
    s_ota.sha256 = s_resume.sha256;
    memcpy(s_ota.page_buf, s_resume.page_buf, sizeof(s_ota.page_buf));
    log_write("OTA resuming at seq=");
    log_write((uint32_t)s_ota.next_seq);
    log_write(" bytes=");
    log_write((uint32_t)s_ota.bytes_written);
    log_write("\r\n");
  } else if(!ota_flash_erase_range(s_ota.slot_base, s_ota.image_size)) {
    ota_send_ack(OTA_ERR_FLASH);
    ota_abort_session(OTA_ERR_FLASH);
    return false;
  }

  s_ota.status = OTA_STATE_RX;
  s_ota.deadline = time() + OTA_LORA_SESSION_TIMEOUT_MS;

  log_write("OTA session params: slot=");
  log_write((uint32_t)s_ota.inactive_slot);
  log_write(" size=");
  log_write((uint32_t)s_ota.image_size);
  log_write(" chunk=");
  log_write((uint32_t)s_ota.chunk_size);
  log_write(" crc=0x");
  log_write_hex(s_ota.image_crc32, 8);
  log_write("\r\n");

  ota_send_ack(OTA_STATE_RX);

  log_i("OTA session started\r\n");
  return true;
}

static bool ota_process_fanet_ack(const uint8_t *data, size_t len) {
  if(!s_ota.offer_pending || len < sizeof(fanet_header)) {
    return false;
  }

  const fanet_header *header = (const fanet_header *)data;
  if(header->type != FANET_ACK_TYPE) {
    return false;
  }

  if(header->vendor != FANET_VENDOR_ID || header->address != get_fanet_id()) {
    return false;
  }

  if(s_hold_window) {
    // Answer to an ordinary HWInfo: a ground station has an update ready and
    // wants the announcement now. The usual exchange starts from there.
    s_hold_count++;
    ota_reset_state(OTA_STATE_IDLE);
    s_announce_now = true;
    log_d("OTA hold\r\n");
    if(settings.lora_smart_rcv) {
      en_rx_sleep();
    } else {
      radio_sleep();
    }
    return true;
  }

  log_d("OTA nonce RX mode end (FANET ACK received)\r\n");
  return ota_enter_update_mode();
}

// Whether another hold may be answered today.
static bool ota_hold_allowed() {
  const uint32_t now = (uint32_t)time();
  if(!s_hold_day_start || (uint32_t)(now - s_hold_day_start) >= 86400000UL) {
    s_hold_day_start = now | 1u;
    s_hold_count = 0;
  }
  return s_hold_count < OTA_LORA_HOLD_MAX_PER_DAY;
}

// A firmware the bootloader runs on trial confirms itself here: the radio has
// completed a transmission and the station has been up for a minute without a
// reset. Nothing a ground station has to take part in. Without this the
// bootloader swaps the previous firmware back after three starts.
//
// The other way round it is careful not to fail a firmware that works: a
// station can stay quiet for a long time for good reasons (low battery, a
// busy channel, its send schedule), and with a reset for that the bootloader
// would take back a good update. So it restarts only on evidence that the
// radio is broken: none was found, or OTA_LORA_TRIAL_FAILED_TX transmissions
// were started and none completed. Not before OTA_LORA_TRIAL_GIVE_UP_MS, and
// never below the undervoltage threshold. One completed transmission ends the
// question for good. A firmware that hangs is reset by the watchdog anyway.
static void ota_trial_poll() {
  if(s_trial_settled || ota_lora_busy()) {
    return;
  }
  const uint32_t up = (uint32_t)time();
  if(s_tx_seen) {
    if(up < OTA_LORA_CONFIRM_AFTER_MS) {
      return;
    }
    s_trial_settled = true;
    if(ota_ab_swap_state() == OTA_SWAP_TRIAL) {
      ota_ab_confirm_current();
      log_i("Firmware confirmed\r\n");
    }
    return;
  }
  const bool radio_broken = !radio_phy || s_tx_failed >= OTA_LORA_TRIAL_FAILED_TX;
  if(up < OTA_LORA_TRIAL_GIVE_UP_MS || undervoltage || !radio_broken) {
    return;
  }
  s_trial_settled = true;
  if(ota_ab_swap_state() == OTA_SWAP_TRIAL) {
    log_w("Firmware on trial, radio not working: restart\r\n");
    log_flush();
    NVIC_SystemReset();
  }
}

void ota_lora_note_tx_failed() {
  if(!s_tx_seen && s_tx_failed < 255u) {
    s_tx_failed++;
  }
}

// Process config update packet (higher priority than OTA firmware updates)
// Config updates have priority and will be processed first during RX window
static bool ota_process_config_update(const uint8_t *data, size_t len) {
  // Check if we're in the offer_pending state (waiting after HWInfo)
  // Config updates can only arrive during this window
  if (!s_ota.offer_pending) {
    return false;
  }

  // Check if this is a config update packet
  if (!ota_check_prefix(data, len, OTA_OP_CONFIG)) {
    return false;
  }

  // Minimum config packet: prefix(4) + payload + signature(64)
  if (len < (sizeof(ota_pkt_prefix_t) + 70)) {
    log_w("Config update packet too small\r\n");
    ota_send_ack(OTA_ERR_SIZE);
    return true; // Consumed the packet even if invalid
  }

  log_i("Config update packet received (");
  log_write((int)len);
  log_write(" bytes)\r\n");

  // Extract the actual config payload (skip the OTA prefix)
  const uint8_t *config_payload = data + sizeof(ota_pkt_prefix_t);
  size_t config_len = len - sizeof(ota_pkt_prefix_t);

  // Verify and apply config update
  // config_update_apply_packet() handles signature verification and UUID check
  int applied = config_update_apply_packet(config_payload, config_len);

  if (applied > 0) {
    log_i("Config update success: ");
    log_write(applied);
    log_write(" settings applied\r\n");
    ota_send_ack(OTA_STATE_IDLE); // ACK with "idle" = config applied successfully

    // Exit OTA mode, flush log, then reboot so new settings take effect.
    ota_reset_state(OTA_STATE_IDLE);
    log_i("Rebooting to apply new settings...\r\n");
    log_flush();
    delay(200); // let the LoRa TX finish before reset
    NVIC_SystemReset();
  } else {
    log_w("Config update failed\r\n");
    ota_send_ack(OTA_ERR_SIGNATURE); // Use signature error for config failures
    ota_abort_session(OTA_ERR_SIGNATURE);
  }

  return true; // Packet consumed
}

static bool ota_process_offer(const uint8_t *data, size_t len) {
  if(!s_ota.active || !ota_check_prefix(data, len, OTA_OP_START) || len < sizeof(ota_offer_pkt_t)) {
    return false;
  }

  const ota_offer_pkt_t *pkt = (const ota_offer_pkt_t *)data;
  if(pkt->nonce != s_ota.nonce) {
    return true;
  }

  if(s_ota.status == OTA_STATE_RX && pkt->image_size == s_ota.image_size && pkt->image_crc32 == s_ota.image_crc32) {
    ota_send_ack(OTA_STATE_RX);
    return true;
  }

  return ota_begin_session(*pkt);
}

static bool ota_process_chunk(const uint8_t *data, size_t len) {
  if(!s_ota.active || s_ota.status != OTA_STATE_RX || len < (sizeof(ota_pkt_prefix_t) + 4u) || !ota_check_prefix(data, len, OTA_OP_CHUNK)) {
    return false;
  }

  const ota_chunk_pkt_t *pkt = (const ota_chunk_pkt_t *)data;
  uint16_t data_len = pkt->data_len;
  if(data_len > OTA_LORA_MAX_CHUNK || (sizeof(ota_pkt_prefix_t) + 4u + data_len) > len) {
    ota_send_ack(OTA_ERR_SIZE);
    return true;
  }

  if(pkt->seq != s_ota.next_seq) {
    ota_loss_led_pulse();
    if(s_ota.next_seq > 0u && pkt->seq == (uint16_t)(s_ota.next_seq - 1u)) {
      if(s_ota.ack_resend_count < 255u) {
        s_ota.ack_resend_count++;
      }
      s_ota.proactive_ack_resends = 0;
      s_ota.last_chunk_ms = millis();
      log_write_v("OTA dup chunk seq=");
      log_write_v((uint32_t)pkt->seq);
      log_write_v(" expected=");
      log_write_v((uint32_t)s_ota.next_seq);
      log_write_v(" ack_resend_count=");
      log_write_v((uint32_t)s_ota.ack_resend_count);
      log_write_v("\r\n");
      ota_send_ack(OTA_STATE_RX);
      return true;
    }
    log_write_v("OTA unexpected chunk seq=");
    log_write_v((uint32_t)pkt->seq);
    log_write_v(" expected=");
    log_write_v((uint32_t)s_ota.next_seq);
    log_write_v("\r\n");
    ota_send_ack(OTA_ERR_SEQ);
    return true;
  }

  if((s_ota.bytes_written + data_len) > s_ota.image_size) {
    ota_send_ack(OTA_ERR_SIZE);
    ota_abort_session(OTA_ERR_SIZE);
    return true;
  }

  if(pkt->seq < 3u) {
    log_write_v("OTA chunk rx seq=");
    log_write_v((uint32_t)pkt->seq);
    log_write_v(" len=");
    log_write_v((uint32_t)data_len);
    log_write_v(" bytes_before=");
    log_write_v((uint32_t)s_ota.bytes_written);
    log_write_v("\r\n");
  }

  if(!ota_append_image_data(pkt->payload, data_len)) {
    ota_send_ack(OTA_ERR_FLASH);
    ota_abort_session(OTA_ERR_FLASH);
    return true;
  }

  ota_chunk_led_pulse();

  ota_feed_watchdog();
  s_ota.crc32 = ota_crc32_update(s_ota.crc32, pkt->payload, data_len);
  ota_sha256_update(&s_ota.sha256, pkt->payload, data_len);
  s_ota.bytes_written += data_len;
  s_ota.next_seq++;
  s_ota.ack_resend_count = 0;
  s_ota.proactive_ack_resends = 0;
  s_ota.deadline = time() + OTA_LORA_SESSION_TIMEOUT_MS;
  if(s_ota.session_start_ms == 0u) {
    s_ota.session_start_ms = millis();
  }
  s_ota.last_chunk_ms = millis();

  const uint32_t progress = s_ota.image_size ? ((s_ota.bytes_written * 100u) / s_ota.image_size) : 100u;
  if(pkt->seq < 3u || progress >= (uint32_t)(s_ota.last_progress_pct + 5u) || s_ota.bytes_written == s_ota.image_size) {
    ota_log_progress("OTA progress");
    s_ota.last_progress_pct = (uint8_t)progress;
    s_ota.last_wait_log_ms = s_ota.last_chunk_ms;
  }

  dis_rx_sleep();
  const uint32_t flushStartMs = millis();
  if(!ota_flush_full_rows()) {
    ota_send_ack(OTA_ERR_FLASH);
    ota_abort_session(OTA_ERR_FLASH);
    return true;
  }
  const uint32_t flushMs = millis() - flushStartMs;
  if(flushMs >= 4u) {
    log_write_v("OTA flash flush ms=");
    log_write_v(flushMs);
    log_write_v(" after_seq=");
    log_write_v((uint32_t)pkt->seq);
    log_write_v("\r\n");
  }

  ota_send_ack(OTA_STATE_RX);
  return true;
}

static bool ota_process_abort(const uint8_t *data, size_t len) {
  if((!s_ota.active && !s_ota.offer_pending) || len < sizeof(ota_abort_pkt_t) || !ota_check_prefix(data, len, OTA_OP_ABORT)) {
    return false;
  }

  const ota_abort_pkt_t *pkt = (const ota_abort_pkt_t *)data;
  if(pkt->nonce != s_ota.nonce) {
    return true;
  }

  // In multi-GS deployments a station that does not serve the update may still
  // emit an "idle/no-update" abort for the same nonce. Ignore this only while we
  // have already entered active update mode (after FANET ACK) and are still
  // waiting for the first START packet. During offer_pending (before FANET ACK)
  // an IDLE abort means "no update available" and must be honoured.
  if(s_ota.active && pkt->status == OTA_STATE_IDLE && s_ota.status == OTA_STATE_WAIT && s_ota.next_seq == 0u && s_ota.bytes_written == 0u) {
    log_d("OTA abort idle ignored while waiting for start\r\n");
    return true;
  }

  log_write("OTA abort packet received status=0x");
  log_write_hex(pkt->status, 2);
  log_write("\r\n");
  if(pkt->status == OTA_STATE_IDLE) {
    ota_start_no_update_cooldown();
  }
  ota_abort_session(pkt->status ? pkt->status : OTA_STATE_IDLE);
  return true;
}

static bool ota_process_finish(const uint8_t *data, size_t len) {
  if(!s_ota.active || s_ota.status != OTA_STATE_RX || len < sizeof(ota_finish_pkt_t) || !ota_check_prefix(data, len, OTA_OP_FINISH)) {
    return false;
  }

  const ota_finish_pkt_t *pkt = (const ota_finish_pkt_t *)data;
  if(pkt->nonce != s_ota.nonce || pkt->image_size != s_ota.image_size || pkt->image_crc32 != s_ota.image_crc32) {
    ota_send_ack(OTA_ERR_CRC);
    ota_abort_session(OTA_ERR_CRC);
    return true;
  }

  if(!ota_flush_page()) {
    ota_send_ack(OTA_ERR_FLASH);
    ota_abort_session(OTA_ERR_FLASH);
    return true;
  }

  if(s_ota.bytes_written != s_ota.image_size) {
    ota_send_ack(OTA_ERR_SIZE);
    ota_abort_session(OTA_ERR_SIZE);
    return true;
  }

  uint32_t crc = s_ota.crc32 ^ 0xFFFFFFFFu;
  if(crc != s_ota.image_crc32) {
    ota_send_ack(OTA_ERR_CRC);
    ota_abort_session(OTA_ERR_CRC);
    return true;
  }

  uint8_t image_hash[32] = {0};
  ota_sha256_final(&s_ota.sha256, image_hash);
  if(memcmp(image_hash, s_ota.expected_sha256, sizeof(image_hash)) != 0) {
    log_w("OTA SHA256 mismatch on device\r\n");
    ota_send_ack(OTA_ERR_SIGNATURE);
    ota_abort_session(OTA_ERR_SIGNATURE);
    return true;
  }

  // The checksums above cover what was received. What the bootloader will copy
  // is what the flash holds, so that is read back and hashed once more: a row
  // that did not take its data would otherwise only show after the reboot.
  if(!ota_slot_matches_sha256(s_ota.slot_base, s_ota.image_size, s_ota.expected_sha256)) {
    log_w("OTA flash content does not match the image\r\n");
    ota_send_ack(OTA_ERR_FLASH);
    ota_abort_session(OTA_ERR_FLASH);
    return true;
  }

  if(!ota_candidate_valid(s_ota.slot_base)) {
    const uint32_t stack_ptr = *(uint32_t *)s_ota.slot_base;
    const uint32_t reset_vec = *(uint32_t *)(s_ota.slot_base + 4u);
#if OTA_BOOT_DIAG_LOGS
    log_write("OTA image invalid base=0x");
    log_write_hex(s_ota.slot_base, 8);
    log_write(" sp=0x");
    log_write_hex(stack_ptr, 8);
    log_write(" rv=0x");
    log_write_hex(reset_vec, 8);
    log_write("\r\n");
#endif
    ota_send_ack(OTA_ERR_IMAGE);
    ota_abort_session(OTA_ERR_IMAGE);
    return true;
  }

  const uint32_t stack_ptr = *(uint32_t *)s_ota.slot_base;
  const uint32_t reset_vec = *(uint32_t *)(s_ota.slot_base + 4u);
  const bool reset_in_slot = (reset_vec & 1u) && (reset_vec >= s_ota.slot_base) && (reset_vec < (s_ota.slot_base + s_ota.slot_size));
#if OTA_BOOT_DIAG_LOGS
  log_write("OTA candidate OK slot=");
  log_write((uint32_t)s_ota.inactive_slot);
  log_write(" base=0x");
  log_write_hex(s_ota.slot_base, 8);
  log_write(" sp=0x");
  log_write_hex(stack_ptr, 8);
  log_write(" rv=0x");
  log_write_hex(reset_vec, 8);
  log_write(" rv_in_slot=");
  log_write(reset_in_slot ? "1" : "0");
  log_write(" slot_end=0x");
  log_write_hex(s_ota.slot_base + s_ota.slot_size, 8);
  log_write("\r\n");

  if(!reset_in_slot) {
    log_w("OTA warning: reset vector is outside target slot; bootloader may reject pending slot\r\n");
  }
#endif

  ota_ab_log_state("finish-pre-request");

  if(!(s_ota_swap ? ota_ab_request_swap(s_ota.image_size, s_ota.target_version_bcd)
                  : ota_ab_request_slot(s_ota.inactive_slot, s_ota.image_size))) {
    log_write("OTA request slot failed target=");
    log_write((uint32_t)s_ota.inactive_slot);
    log_write("\r\n");
    ota_ab_log_state("finish-request-failed");
    ota_send_ack(OTA_ERR_FLASH);
    ota_abort_session(OTA_ERR_FLASH);
    return true;
  }

  ota_ab_log_state("finish-post-request");

  ota_trace_mark_pending_reboot(s_ota.inactive_slot, s_ota.slot_base, s_ota.slot_size,
                                stack_ptr, reset_vec, reset_in_slot);

  ota_send_ack(OTA_STATE_READY);
  log_i("OTA ready, rebooting\r\n");
  ota_signal_success_sequence();
  log_flush();
  delay(40);
  NVIC_SystemReset();
  return true;
}

void ota_lora_begin() {
  s_ota.current_version_bcd = ota_version_bcd();
  s_ota_wdt_paused = false;

  // Stagger first hwinfo packets after boot using fake past timestamps.
  // Setting last = now - interval + delay makes the first TX fire after 'delay' ms.
  const uint32_t now = (uint32_t)time();
  const uint32_t ota_boot_delay = settings.ota_fast ? OTA_HWINFO_BOOT_DELAY_OTA_FAST_MS : OTA_HWINFO_BOOT_DELAY_OTA_MS;
  s_hwinfo_last_dynamic_ts = now - (OTA_HWINFO_DYNAMIC_INTERVAL_S * 1000u) + OTA_HWINFO_BOOT_DELAY_DYNAMIC_MS;
  if(!s_hwinfo_last_dynamic_ts) s_hwinfo_last_dynamic_ts = 1u;
  s_hwinfo_last_ota_ts     = now - (OTA_HWINFO_OTA_INTERVAL_S     * 1000u) + ota_boot_delay;
  if(!s_hwinfo_last_ota_ts) s_hwinfo_last_ota_ts = 1u;
  s_hwinfo_last_static_ts  = now - (OTA_HWINFO_STATIC_INTERVAL_S  * 1000u) + OTA_HWINFO_BOOT_DELAY_STATIC_MS;
  if(!s_hwinfo_last_static_ts) s_hwinfo_last_static_ts = 1u;
  s_hwinfo_last_repeater_ts = now - (OTA_HWINFO_REPEATER_INTERVAL_S * 1000u) + OTA_HWINFO_BOOT_DELAY_REPEATER_MS;
  if(!s_hwinfo_last_repeater_ts) s_hwinfo_last_repeater_ts = 1u;

  s_hwinfo_retry_not_before_ms = 0;
  ota_reset_state(OTA_STATE_IDLE);
}

// Awake duty since the previous dynamic report as the two bit class of
// hwinfo_debug_t1::flags.
static uint8_t awake_duty_class() {
  uint32_t awake_ms = 0, total_ms = 0;
  power_duty_get(&awake_ms, &total_ms);
  power_duty_reset();
  if(!total_ms) return HWINFO_AWAKE_BELOW_1_PCT;
  const uint32_t permille = (uint32_t)(((uint64_t)awake_ms * 1000u) / total_ms);
  if(permille < 10u)  return HWINFO_AWAKE_BELOW_1_PCT;
  if(permille < 50u)  return HWINFO_AWAKE_BELOW_5_PCT;
  if(permille < 200u) return HWINFO_AWAKE_BELOW_20_PCT;
  return HWINFO_AWAKE_20_PCT_UP;
}

// The repeater report: how the receiver is run and what the schedule knows
// about each station it follows. Up to HWINFO_REPEATER_MAX_STATIONS entries
// per packet; when the table holds more, each report continues where the
// previous one stopped.
static void fill_repeater_report(hwInfoData &info) {
  hwinfo_debug_t4 &r = info.debug_repeater;
  uint8_t mode = HWINFO_REPEATER_CLASSIC;
  if(settings.repeater_sched) {
    mode = repeater_sched_active() ? HWINFO_REPEATER_SCHED : HWINFO_REPEATER_SCHED_FULL;
  }
  SchedInfo table[SCHED_MAX_STATIONS];
  const uint8_t n = sched_snapshot(table, SCHED_MAX_STATIONS);
  r.flags = (uint8_t)((mode & 0x03u) |
                      (sched_scanning() ? 0x04u : 0u) |
                      ((n & 0x07u) << 3) |
                      (sched_dropped_take() ? 0x40u : 0u) |
                      (undervoltage ? 0x80u : 0u));

  uint32_t rx_ms = 0, total_ms = 0;
  radio_rx_duty_get(&rx_ms, &total_ms);
  radio_rx_duty_reset();
  r.rx_duty = total_ms ? (uint8_t)min((uint64_t)100u, ((uint64_t)rx_ms * 100u) / total_ms) : 0u;

  const uint16_t forwarded = (uint16_t)(fanet_forward_counter - s_forwarded_at_last_report);
  s_forwarded_at_last_report = fanet_forward_counter;
  r.forwarded = forwarded > 255u ? 255u : (uint8_t)forwarded;

  const uint8_t count = n < HWINFO_REPEATER_MAX_STATIONS ? n : HWINFO_REPEATER_MAX_STATIONS;
  for(uint8_t i = 0; i < count; i++) {
    const SchedInfo &s = table[(s_repeater_rotation + i) % n];
    hwinfo_repeater_station_t &e = info.repeater_stations[i];
    e.vendor   = (uint8_t)(s.id >> 16);
    e.address  = (uint16_t)(s.id & 0xFFFFu);
    const uint32_t period_s = (s.period + 500u) / 1000u;
    e.period_s = period_s > 255u ? 255u : (uint8_t)period_s;
    const uint8_t misses = s.misses > 3u ? 3u : s.misses;
    e.status   = (uint8_t)((s.state & 0x07u) | (misses << 3) | ((s.hw_state & 0x03u) << 5));
  }
  info.repeater_station_count = count;
  s_repeater_rotation = (n > HWINFO_REPEATER_MAX_STATIONS) ? (uint8_t)((s_repeater_rotation + count) % n) : 0u;
}

void ota_lora_prepare_hwinfo(hwInfoData &info) {
  s_ota.current_version_bcd = ota_version_bcd();
  memset(&info.debug_dynamic, 0, sizeof(info.debug_dynamic));
  memset(&info.debug_ota, 0, sizeof(info.debug_ota));
  memset(&info.debug_static, 0, sizeof(info.debug_static));
  memset(&info.debug_repeater, 0, sizeof(info.debug_repeater));
  memset(info.repeater_stations, 0, sizeof(info.repeater_stations));
  info.repeater_station_count = 0;
  s_last_hwinfo_was_ota = false;
  info.debug_type = 0u;

  const uint32_t now_ms = (uint32_t)time();
  const uint32_t dynamic_interval_ms = (ota_hwinfo_low_battery() ? OTA_HWINFO_DYNAMIC_LOW_BATT_INTERVAL_S
                                                                  : OTA_HWINFO_DYNAMIC_INTERVAL_S) * 1000u;
  const bool dynamic_due = ota_hwinfo_due(now_ms, s_hwinfo_last_dynamic_ts, dynamic_interval_ms);
  const bool ota_due = settings.ota_enable &&
                       !undervoltage && // an update would be refused anyway, see ota_begin_session()
                       !ota_no_update_cooldown_active() &&
                       ota_hwinfo_due(now_ms, s_hwinfo_last_ota_ts, OTA_HWINFO_OTA_INTERVAL_S * 1000u);
  const bool static_due = ota_hwinfo_due(now_ms, s_hwinfo_last_static_ts, OTA_HWINFO_STATIC_INTERVAL_S * 1000u);
  const bool repeater_due = settings.repeater &&
                            ota_hwinfo_due(now_ms, s_hwinfo_last_repeater_ts, OTA_HWINFO_REPEATER_INTERVAL_S * 1000u);

  // An announcement a ground station asked for goes out before anything else.
  const bool announce_now = s_announce_now && settings.ota_enable && !undervoltage;
  s_announce_now = false;

  if(dynamic_due && !announce_now) {
    info.debug_type = HWINFO_DEBUG_DYNAMIC;
    info.debug_dynamic.vbatt_mv = (uint16_t)constrain(lroundf(sensor.batt_volt * 1000.0f), 0L, 65535L);
    info.debug_dynamic.batt_perc = (uint8_t)constrain(sensor.batt_perc, 0, 100);
    info.debug_dynamic.flags = (uint8_t)((sensor.pv_charging ? 0x01u : 0x00u) | (sensor.pv_done ? 0x02u : 0x00u) |
                                         (awake_duty_class() << 2));
    info.debug_dynamic.rx_count = fanet_rx_counter;
    info.debug_dynamic.forward_count = fanet_forward_counter;
    info.debug_dynamic.lbt_counter = state.lbt_counter;
    info.debug_dynamic.resets = reset_history_code();
    s_hwinfo_last_dynamic_ts = now_ms;
  } else if(ota_due || announce_now) {
    info.debug_type = HWINFO_DEBUG_OTA;
    info.debug_ota.version_bcd = s_ota.current_version_bcd;
    info.debug_ota.nonce = ota_next_nonce();
    // Report the same effective cap that ota_begin_session() enforces
    // (OTA_MAX_IMAGE_SIZE), not the raw inactive-slot size, so a device
    // currently staging into the larger OTA_SLOT1 doesn't advertise more
    // capacity than an OTA image will actually be accepted with.
    info.debug_ota.slot_capacity_kb = (uint16_t)(OTA_MAX_IMAGE_SIZE / 1024u);
    info.debug_ota.ota_proto = OTA_LORA_PROTOCOL_VERSION;
    info.debug_ota.ota_state = ota_ab_current_slot() & 0x01u;
    s_last_hwinfo_was_ota = true;
    s_hwinfo_last_ota_ts = now_ms;
  } else if(static_due) {
    info.debug_type = HWINFO_DEBUG_STATIC;
    info.debug_static.sensor_type = settings.sensor_type;
    info.debug_static.use_baro = settings.use_baro ? 1u : 0u;
    info.debug_static.uv_triggered = state.uv_triggered ? 1u : 0u;
    info.debug_static.lbt = settings.lora_lbt ? 1u : 0u;
    info.debug_static.lora_rssi_threshold = (uint8_t)constrain(-settings.lora_rssi_threshold, 0, 255);
    info.debug_static.sensor_integ_s = (uint8_t)constrain((int)(settings.sensor_integration_time / 1000u), 0, 255);
    info.debug_static.reduce_interval_voltage = (uint8_t)constrain((int)lroundf((settings.reduce_interval_voltage * 100.0f) - 200.0f), 0, 255);
    info.debug_static.hw_rev = hw_rev_code();
    info.debug_static.bl_version = get_bootloader_version_code();
    s_hwinfo_last_static_ts = now_ms;
  } else if(repeater_due) {
    info.debug_type = HWINFO_DEBUG_REPEATER;
    fill_repeater_report(info);
    s_hwinfo_last_repeater_ts = now_ms;
  }
  s_last_hwinfo_type = info.debug_type;
}

uint32_t ota_lora_next_hwinfo_due_ms() {
  const uint32_t now_ms = (uint32_t)time();

  const uint32_t dynamic_interval_ms = (ota_hwinfo_low_battery() ? OTA_HWINFO_DYNAMIC_LOW_BATT_INTERVAL_S
                                                                  : OTA_HWINFO_DYNAMIC_INTERVAL_S) * 1000u;
  uint32_t due_ms = ota_hwinfo_due_in_ms(now_ms, s_hwinfo_last_dynamic_ts, dynamic_interval_ms);

  if(settings.ota_enable && !ota_no_update_cooldown_active()) {
    due_ms = min(due_ms, ota_hwinfo_due_in_ms(now_ms, s_hwinfo_last_ota_ts, OTA_HWINFO_OTA_INTERVAL_S * 1000u));
  }

  due_ms = min(due_ms, ota_hwinfo_due_in_ms(now_ms, s_hwinfo_last_static_ts, OTA_HWINFO_STATIC_INTERVAL_S * 1000u));
  if(settings.repeater) {
    due_ms = min(due_ms, ota_hwinfo_due_in_ms(now_ms, s_hwinfo_last_repeater_ts, OTA_HWINFO_REPEATER_INTERVAL_S * 1000u));
  }

  if(s_announce_now) {
    due_ms = 0;
  }

  if(s_hwinfo_retry_not_before_ms && (int32_t)(now_ms - s_hwinfo_retry_not_before_ms) < 0) {
    const uint32_t retry_wait_ms = (uint32_t)(s_hwinfo_retry_not_before_ms - now_ms);
    due_ms = max(due_ms, retry_wait_ms);
  }

  return due_ms;
}

void ota_lora_defer_hwinfo_retry(uint32_t delay_ms) {
  s_hwinfo_retry_not_before_ms = (uint32_t)time() + delay_ms;
}

void ota_lora_note_hwinfo_tx_started() {
  s_hwinfo_retry_not_before_ms = 0;
  if(!radio_phy || s_ota.active || ota_no_update_cooldown_active() || !settings.ota_enable || undervoltage) {
    return;
  }
  if(s_last_hwinfo_was_ota) {
    s_last_hwinfo_was_ota = false;
    s_hold_window = false;
  } else if(s_last_hwinfo_type != 0u && ota_hold_allowed()) {
    s_hold_window = true; // the short window, see OTA_LORA_HOLD_WINDOW_MS
  } else {
    return;
  }
  s_ota.offer_pending = true;
  s_ota.status = OTA_STATE_WAIT;
}

bool ota_lora_on_tx_complete() {
  s_tx_seen = true;
  if(!s_ota.offer_pending) {
    return false;
  }
  if(s_hold_window) {
    s_ota.deadline = time() + OTA_LORA_HOLD_WINDOW_MS;
    en_rx_sleep();
    return true;
  }
  // After an announcement nothing can come for a while: leave the radio to
  // the caller (off, or receiving as a repeater does anyway) and switch to
  // listening in ota_lora_poll() when the delay is over.
  s_ota.deadline = time() + OTA_LORA_RX_WINDOW_MS;
  s_offer_rx_from = ((uint32_t)time() + OTA_LORA_RX_DELAY_MS) | 1u;
  return false;
}

bool ota_lora_busy() {
  return s_ota.offer_pending || s_ota.active;
}

bool ota_lora_offer_waiting() {
  return s_ota.offer_pending && !s_ota.active;
}

uint32_t ota_lora_offer_ms_left() {
  if(!ota_lora_offer_waiting() || time_reached(s_ota.deadline)) {
    return 0;
  }
  return s_ota.deadline - (uint32_t)time();
}

// Waiting for a packet with nothing else to do: the nonce after an offer, or
// the START of a session the updater has just acknowledged. loop() spends
// both asleep with the radio listening instead of spinning - the START wait
// used to cost 15 s at 17 mA after every acknowledged offer.
bool ota_lora_rx_waiting() {
  return ota_lora_offer_waiting() || (s_ota.active && s_ota.status == OTA_STATE_WAIT);
}

uint32_t ota_lora_rx_wait_ms_left() {
  if(!ota_lora_rx_waiting() || time_reached(s_ota.deadline)) {
    return 0;
  }
  if(s_offer_rx_from) {
    // sleep only up to the moment the receiver has to be switched on
    const int32_t until_rx = (int32_t)(s_offer_rx_from - (uint32_t)time());
    return until_rx > 0 ? (uint32_t)until_rx : 0u;
  }
  return s_ota.deadline - (uint32_t)time();
}

bool ota_lora_poll() {
  ota_chunk_led_update();
  ota_trial_poll();
  if(!ota_lora_busy()) {
    return false;
  }

  if(s_offer_rx_from && (int32_t)((uint32_t)time() - s_offer_rx_from) >= 0) {
    s_offer_rx_from = 0;
    log_d("OTA nonce RX mode start\r\n");
    en_rx_sleep();
  }

  // Simplified non-verbose USB progress summary: print the currently
  // completed percentage every OTA_LORA_SUMMARY_INTERVAL_MS, regardless of
  // chunk activity, so a stalled transfer still gives periodic feedback.
  if(s_ota.active && s_ota.status == OTA_STATE_RX && s_ota.session_start_ms != 0u) {
    const uint32_t nowMs = millis();
    if(s_ota.last_summary_ms == 0u || (nowMs - s_ota.last_summary_ms) >= OTA_LORA_SUMMARY_INTERVAL_MS) {
      s_ota.last_summary_ms = nowMs;
      const uint32_t progress = s_ota.image_size ? ((s_ota.bytes_written * 100u) / s_ota.image_size) : 100u;
      log_s("OTA: ", progress, "%");
    }
  }

  // A packet that arrived just before the window closed is still handled: the
  // MCU may have slept right up to the deadline and only now gets to it.
  if(time_reached(s_ota.deadline) && !loraReceivedFlag) {
    if(s_hold_window && !s_ota.active) {
      // The usual end of a hold window: nobody wanted anything. No signal, no log.
      ota_reset_state(OTA_STATE_IDLE);
      if(settings.lora_smart_rcv) {
        en_rx_sleep();
      } else {
        radio_sleep();
      }
      return false;
    }
    const bool nonce_wait_timeout = s_ota.offer_pending && !s_ota.active;
    uint8_t status = s_ota.active ? OTA_ERR_TIMEOUT : OTA_STATE_IDLE;
    if(nonce_wait_timeout) {
      log_d("OTA nonce RX mode end (timeout)\r\n");
    }
    ota_abort_session(status);
    if(settings.lora_smart_rcv) {
      en_rx_sleep();
    } else {
      radio_sleep();
    }
    return false;
  }

  if(!loraReceivedFlag) {
    if(s_ota.active && s_ota.status == OTA_STATE_RX && s_ota.bytes_written > 0u && s_ota.last_chunk_ms > 0u) {
      const uint32_t nowMs = millis();
      const uint32_t idleMs = nowMs - s_ota.last_chunk_ms;
      if(idleMs >= OTA_LORA_IDLE_DEBUG_MS && (nowMs - s_ota.last_wait_log_ms) >= OTA_LORA_IDLE_DEBUG_MS) {
        s_ota.last_wait_log_ms = nowMs;
        ota_loss_led_pulse();
        ota_log_progress("OTA wait", idleMs);
      }
      // The expected next chunk hasn't arrived yet - our ack for next_seq may
      // have been lost. Proactively re-send it (up to a few times) so the GS
      // can pick it up within its own ack-timeout window instead of having to
      // re-transmit the whole chunk.
      if(s_ota.proactive_ack_resends < OTA_LORA_PROACTIVE_ACK_MAX &&
         idleMs >= (uint32_t)(s_ota.proactive_ack_resends + 1u) * OTA_LORA_PROACTIVE_ACK_INTERVAL_MS) {
        s_ota.proactive_ack_resends++;
        if(s_ota.ack_resend_count < 255u) {
          s_ota.ack_resend_count++;
        }
        log_write_v("OTA proactive ack resend ack_resend_count=");
        log_write_v((uint32_t)s_ota.ack_resend_count);
        log_write_v("\r\n");
        ota_loss_led_pulse();
        ota_send_ack(OTA_STATE_RX);
      }
    }
    return false;
  }

  loraReceivedFlag = false;
  int numBytes = radio_phy->getPacketLength();
  if(numBytes <= 0 || numBytes > 255) {
    en_rx_sleep();
    return true;
  }

  uint8_t packet[255] = {0};
  int state = radio_phy->readData(packet, numBytes);
  radio_rx_stopped(); // readData() leaves the radio in standby
  if(state != RADIOLIB_ERR_NONE) {
    en_rx_sleep();
    return true;
  }

  s_ota_last_rx_ms = millis();
  s_ota.last_rx_snr = radio_phy->getSNR();
  s_ota.last_rx_rssi = radio_phy->getRSSI();

  if(ota_process_fanet_ack(packet, (size_t)numBytes)) {
    return true;
  }
  // Config updates have higher priority than OTA firmware updates
  if(ota_process_config_update(packet, (size_t)numBytes)) {
    return true;
  }
  if(ota_process_offer(packet, (size_t)numBytes)) {
    return true;
  }
  if(ota_process_chunk(packet, (size_t)numBytes)) {
    return true;
  }
  if(ota_process_abort(packet, (size_t)numBytes)) {
    return true;
  }
  if(ota_process_finish(packet, (size_t)numBytes)) {
    return true;
  }

  if(s_ota.offer_pending || s_ota.active) {
    en_rx_sleep();
    return true;
  }
  return false;
}

#else

void ota_lora_begin() {}
void ota_lora_prepare_hwinfo(hwInfoData &info) { (void)info; }
void ota_lora_note_hwinfo_tx_started() {}
bool ota_lora_on_tx_complete() { return false; }
bool ota_lora_poll() { return false; }
bool ota_lora_busy() { return false; }
bool ota_lora_offer_waiting() { return false; }
uint32_t ota_lora_offer_ms_left() { return 0; }
bool ota_lora_rx_waiting() { return false; }
uint32_t ota_lora_rx_wait_ms_left() { return 0; }
uint32_t ota_lora_led_wait_ms() { return 0; }

#endif
