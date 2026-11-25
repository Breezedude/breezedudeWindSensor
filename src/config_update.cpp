#include "config_update.h"
#include "tools.h"
#include "ota_sha256.h"
#include "ota_lora.h"
#include "logging.h"
#include <ArduinoUniqueID.h>
#include <uECC.h>

#if BREEZEDUDE_ENABLE_LORA_OTA

// Backend public key for signature verification (same as OTA)
// This is the ECDSA P-256 public key corresponding to the backend's private key
extern const uint8_t kBackendPublicKey[64];

void config_update_get_uuid_suffix(uint8_t suffix[CONFIG_UPDATE_UUID_SUFFIX_LEN]) {
  // SAMD21 has 16-byte unique ID, we take the last 4 bytes
  if (UniqueIDsize >= CONFIG_UPDATE_UUID_SUFFIX_LEN) {
    for (size_t i = 0; i < CONFIG_UPDATE_UUID_SUFFIX_LEN; ++i) {
      suffix[i] = UniqueID[UniqueIDsize - CONFIG_UPDATE_UUID_SUFFIX_LEN + i];
    }
  } else {
    // Fallback if ID is shorter than expected
    memset(suffix, 0, CONFIG_UPDATE_UUID_SUFFIX_LEN);
    for (size_t i = 0; i < UniqueIDsize; ++i) {
      suffix[i] = UniqueID[i];
    }
  }
}

void config_update_get_full_uuid_hex(char out[CONFIG_UPDATE_UUID_HEX_LEN + 1]) {
  static const char hexmap[] = "0123456789ABCDEF";
  size_t n = 0;
  for (size_t i = 0; i < UniqueIDsize && n + 2 <= CONFIG_UPDATE_UUID_HEX_LEN; ++i) {
    out[n++] = hexmap[UniqueID[i] >> 4];
    out[n++] = hexmap[UniqueID[i] & 0x0F];
  }
  out[n] = '\0';
}

bool config_update_verify_packet(const uint8_t *packet, size_t packet_len) {
  // Minimum packet: Type(1) + UUID(4) + NumSettings(1) + Signature(64) = 70 bytes
  if (!packet || packet_len < 70) {
    log_w("Config update packet too small\r\n");
    return false;
  }

  // Check packet type
  if (packet[0] != CONFIG_UPDATE_PKT_TYPE) {
    log_w("Config update invalid type\r\n");
    return false;
  }

  // The UUID suffix must be this device's. An all-zero suffix used to count as
  // "any device": such a packet, once sent to one station, was valid for every
  // station for good, for anyone who recorded it. It is refused now; the
  // backend sends settings only to stations whose UUID it knows.
  const uint8_t *packet_uuid_suffix = &packet[1];
  uint8_t expected_suffix[CONFIG_UPDATE_UUID_SUFFIX_LEN];
  config_update_get_uuid_suffix(expected_suffix);
  if (memcmp(packet_uuid_suffix, expected_suffix, CONFIG_UPDATE_UUID_SUFFIX_LEN) != 0) {
    log_w("Config update UUID mismatch\r\n");
    return false;
  }

  // Signature is last 64 bytes
  const size_t payload_len = packet_len - CONFIG_UPDATE_SIGNATURE_LEN;
  const uint8_t *signature = &packet[payload_len];

  // Compute SHA256 digest of payload (everything except signature)
  ota_sha256_ctx_t ctx = {};
  uint8_t digest[32] = {0};
  ota_sha256_init(&ctx);
  ota_sha256_update(&ctx, packet, payload_len);
  ota_sha256_final(&ctx, digest);

  // Verify signature using backend public key
  int verify_result = uECC_verify(kBackendPublicKey, digest, sizeof(digest), 
                                   signature, uECC_secp256r1());
  
  if (verify_result != 1) {
    log_w("Config update signature verification failed\r\n");
    return false;
  }

  log_i("Config update signature verified\r\n");
  return true;
}

int config_update_parse_packet(const uint8_t *packet, size_t packet_len,
                                 ConfigSetting *settings, size_t max_settings, char *text) {
  if (!packet || !settings || !text || packet_len < 70) {
    return -1;
  }
  size_t tpos = 0; // next free byte in text; cannot overrun, see CONFIG_UPDATE_TEXT_LEN

  size_t pos = 1; // Skip type byte

  // Skip UUID suffix (already verified)
  pos += CONFIG_UPDATE_UUID_SUFFIX_LEN;

  // Read number of settings
  uint8_t num_settings = packet[pos++];
  if (num_settings == 0 || num_settings > max_settings) {
    log_w("Config update: invalid num_settings=");
    log_write(num_settings);
    log_write("\r\n");
    return -1;
  }

  // Parse each setting
  for (uint8_t i = 0; i < num_settings; ++i) {
    if (pos >= packet_len - CONFIG_UPDATE_SIGNATURE_LEN) {
      log_w("Config update: packet truncated at setting ");
      log_write((uint32_t)i);
      log_write("\r\n");
      return -1;
    }

    // Read key length and key
    uint8_t key_len = packet[pos++];
    if (key_len == 0 || key_len > CONFIG_UPDATE_MAX_KEY_LEN) {
      log_w("Config update: invalid key_len=");
      log_write((uint32_t)key_len);
      log_write("\r\n");
      return -1;
    }

    if (pos + key_len >= packet_len - CONFIG_UPDATE_SIGNATURE_LEN) {
      log_w("Config update: key extends beyond packet\r\n");
      return -1;
    }

    char *key = &text[tpos];
    for (uint8_t j = 0; j < key_len; ++j) {
      text[tpos++] = (char)packet[pos++];
    }
    text[tpos++] = '\0';

    // Read value length and value
    if (pos >= packet_len - CONFIG_UPDATE_SIGNATURE_LEN) {
      log_w("Config update: no value_len for key ");
      log_write(key);
      log_write("\r\n");
      return -1;
    }

    uint8_t value_len = packet[pos++];
    if (value_len > CONFIG_UPDATE_MAX_VALUE_LEN) {
      log_w("Config update: invalid value_len=");
      log_write((uint32_t)value_len);
      log_write("\r\n");
      return -1;
    }

    if (pos + value_len > packet_len - CONFIG_UPDATE_SIGNATURE_LEN) {
      log_w("Config update: value extends beyond packet\r\n");
      return -1;
    }

    char *value = &text[tpos];
    for (uint8_t j = 0; j < value_len; ++j) {
      text[tpos++] = (char)packet[pos++];
    }
    text[tpos++] = '\0';

    settings[i].key = key;
    settings[i].value = value;

    if (debug_enabled()) {
      log_d("Config update parsed: ");
      log_d(key);
      log_d(" = ");
      log_d(value);
      log_d("\r\n");
    }
  }

  return num_settings;
}

int config_update_apply_packet(const uint8_t *packet, size_t packet_len) {
  // First verify signature
  if (!config_update_verify_packet(packet, packet_len)) {
    log_w("Config update verify failed\r\n");
    return -1;
  }

  // Static to keep it off the stack: the call chain here is already deep.
  static ConfigSetting settings[CONFIG_UPDATE_MAX_SETTINGS];
  static char text[CONFIG_UPDATE_TEXT_LEN];

  int num_settings = config_update_parse_packet(packet, packet_len, settings,
                                                  CONFIG_UPDATE_MAX_SETTINGS, text);
  if (num_settings <= 0) {
    log_w("Config update parse failed\r\n");
    return -1;
  }

  // Write all parsed settings directly to settings.txt in flash.
  // apply_setting() is intentionally NOT called: unknown keys would be rejected there,
  // and config updates may legitimately add new keys. Settings take effect on next boot.
  static const char* keys[CONFIG_UPDATE_MAX_SETTINGS];
  static const char* values[CONFIG_UPDATE_MAX_SETTINGS];

  for (int i = 0; i < num_settings; ++i) {
    log_d("Config update parsed: ");
    log_write(settings[i].key);
    log_write(" = ");
    log_write(settings[i].value);
    log_write("\r\n");
    keys[i]   = settings[i].key;
    values[i] = settings[i].value;
  }

  if (!update_multiple_settings_in_flash(keys, values, (size_t)num_settings)) {
    log_e("Config update: failed to save settings to flash\r\n");
    return -1;
  }

  log_i("Config update: settings saved to flash (");
  log_write(num_settings);
  log_write(" changes)\r\n");

  return num_settings;
}

#endif // BREEZEDUDE_ENABLE_LORA_OTA
