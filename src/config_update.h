#pragma once

#include <Arduino.h>

// Config update packet structure (received from GS after OTA nonce window)
// Packet format:
//   [Type: 0x0C = Config Update] (1 byte)
//   [UUID_Suffix: 4 bytes - last 4 bytes of MCU UUID]
//   [Num_Settings: 1 byte]
//   For each setting:
//     [Key_Len: 1 byte]
//     [Key: N bytes]
//     [Value_Len: 1 byte]
//     [Value: M bytes]
//   [Signature: 64 bytes - ECDSA P-256 raw signature over all preceding bytes]

#define CONFIG_UPDATE_PKT_TYPE 0x0C
#define CONFIG_UPDATE_MAX_SETTINGS 8
#define CONFIG_UPDATE_MAX_KEY_LEN 50
#define CONFIG_UPDATE_MAX_VALUE_LEN 100
#define CONFIG_UPDATE_UUID_SUFFIX_LEN 4
#define CONFIG_UPDATE_SIGNATURE_LEN 64

// Get the last 4 bytes of the SAMD21 unique ID (for signature verification)
void config_update_get_uuid_suffix(uint8_t suffix[CONFIG_UPDATE_UUID_SUFFIX_LEN]);

// Full 16-byte UUID as upper-case hex text (for backend registration).
#define CONFIG_UPDATE_UUID_HEX_LEN 32
void config_update_get_full_uuid_hex(char out[CONFIG_UPDATE_UUID_HEX_LEN + 1]);

// Verify config update packet signature
// Returns true if signature is valid and UUID suffix matches this device
bool config_update_verify_packet(const uint8_t *packet, size_t packet_len);

// Parse and apply config update packet
// Returns number of settings successfully applied, or -1 on error
int config_update_apply_packet(const uint8_t *packet, size_t packet_len);

// One setting of a packet; both point into the text buffer given to the parser.
struct ConfigSetting {
  const char *key;
  const char *value;
};

// Text space the parser needs at most: every byte of a packet once, plus a
// terminating zero per key and value.
#define CONFIG_UPDATE_TEXT_LEN (255 + 2 * CONFIG_UPDATE_MAX_SETTINGS)

// Parse config update packet into settings array; keys and values are copied
// into `text` (CONFIG_UPDATE_TEXT_LEN bytes).
// Returns number of settings parsed, or -1 on error
int config_update_parse_packet(const uint8_t *packet, size_t packet_len,
                                 ConfigSetting *settings, size_t max_settings, char *text);
