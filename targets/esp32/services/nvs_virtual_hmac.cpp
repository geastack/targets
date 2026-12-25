// NVS encryption keys for development builds with virtual eFuses.
//
// ESP-IDF's HMAC scheme (nvs_sec_provider) writes a random key to an eFuse key
// block and has the HMAC peripheral derive the NVS keys from it. With
// CONFIG_EFUSE_VIRTUAL the block is virtual, but the peripheral reads only real
// eFuses, so the derivation fails and NVS doesn't mount. This scheme computes
// the same HMAC-SHA256 in software. The key can be read from the virtual block,
// so this protects nothing on a device that goes to users.
#include "nvs_virtual_hmac.h"

#include "sdkconfig.h"

#if CONFIG_NVS_ENCRYPTION && CONFIG_NVS_SEC_KEY_PROTECT_USING_HMAC && CONFIG_EFUSE_VIRTUAL

#include <cstdint>
#include <cstring>

#include "esp_efuse.h"
#include "esp_log.h"
#include "esp_random.h"
#include "nvs_flash.h"
#include "psa/crypto.h"

namespace {

constexpr const char *kTag = "gea_nvs_keys";
// The seeds nvs_sec_provider uses (nvs_sec_provider_private.h).
constexpr std::uint32_t kEncryptionSeed = 0xAEBE5A5A;
constexpr std::uint32_t kTweakSeed = 0xCEDEA5A5;

esp_efuse_block_t keyBlock() {
  return static_cast<esp_efuse_block_t>(EFUSE_BLK_KEY0 + CONFIG_NVS_SEC_HMAC_EFUSE_KEY_ID);
}

bool hmacSha256(const std::uint8_t *key, std::uint32_t seed, std::uint8_t *out) {
  std::uint32_t message[8];
  for (auto &word : message) word = seed;
  if (psa_crypto_init() != PSA_SUCCESS) return false;
  psa_key_attributes_t attributes = PSA_KEY_ATTRIBUTES_INIT;
  psa_set_key_type(&attributes, PSA_KEY_TYPE_HMAC);
  psa_set_key_bits(&attributes, 256);
  psa_set_key_usage_flags(&attributes, PSA_KEY_USAGE_SIGN_MESSAGE);
  psa_set_key_algorithm(&attributes, PSA_ALG_HMAC(PSA_ALG_SHA_256));
  psa_key_id_t id = 0;
  if (psa_import_key(&attributes, key, 32, &id) != PSA_SUCCESS) return false;
  std::size_t length = 0;
  const psa_status_t status = psa_mac_compute(id, PSA_ALG_HMAC(PSA_ALG_SHA_256),
                                              reinterpret_cast<const std::uint8_t *>(message), sizeof(message), out,
                                              NVS_KEY_SIZE, &length);
  psa_destroy_key(id);
  return status == PSA_SUCCESS && length == NVS_KEY_SIZE;
}

esp_err_t derive(nvs_sec_cfg_t *cfg) {
  std::uint8_t key[32] = {};
  // A virtual block can be read even when it is read-protected.
  esp_err_t err = esp_efuse_read_block(keyBlock(), key, 0, 256);
  if (err == ESP_OK && !(hmacSha256(key, kEncryptionSeed, cfg->eky) && hmacSha256(key, kTweakSeed, cfg->tky)))
    err = ESP_FAIL;
  std::memset(key, 0, sizeof(key));
  return err;
}

esp_err_t readKeys(const void *, nvs_sec_cfg_t *cfg) {
  if (esp_efuse_get_key_purpose(keyBlock()) != ESP_EFUSE_KEY_PURPOSE_HMAC_UP) return ESP_ERR_NOT_FOUND;
  return derive(cfg);
}

esp_err_t generateKeys(const void *, nvs_sec_cfg_t *cfg) {
  if (esp_efuse_get_key_purpose(keyBlock()) != ESP_EFUSE_KEY_PURPOSE_HMAC_UP) {
    if (!esp_efuse_key_block_unused(keyBlock())) return ESP_ERR_INVALID_STATE;
    std::uint8_t key[32];
    esp_fill_random(key, sizeof(key));
    const esp_err_t err = esp_efuse_write_key(keyBlock(), ESP_EFUSE_KEY_PURPOSE_HMAC_UP, key, sizeof(key));
    std::memset(key, 0, sizeof(key));
    if (err != ESP_OK) return ESP_FAIL;
    ESP_LOGW(kTag, "development NVS key written to virtual eFuse block KEY%d", CONFIG_NVS_SEC_HMAC_EFUSE_KEY_ID);
  }
  return derive(cfg);
}

} // namespace

bool gea_nvs_register_virtual_hmac_scheme() {
  static nvs_sec_scheme_t scheme = {};
  scheme.scheme_id = 1; // NVS_SEC_SCHEME_HMAC
  scheme.scheme_data = nullptr;
  scheme.nvs_flash_key_gen = &generateKeys;
  scheme.nvs_flash_read_cfg = &readKeys;
  // Replaces the scheme nvs_sec_provider registered at startup.
  return nvs_flash_register_security_scheme(&scheme) == ESP_OK;
}

#endif
