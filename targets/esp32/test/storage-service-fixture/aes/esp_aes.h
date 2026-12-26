#pragma once
#include <cstddef>
#include <cstdint>
#include <cstring>

// A stand-in for AES-XTS: a key stream that depends on the key and the data
// unit. NVS only needs that data reads back under the same key, and under no
// other.
struct esp_aes_xts_context {
  std::uint8_t key[64];
};
#define ESP_AES_ENCRYPT 1
#define ESP_AES_DECRYPT 0

inline void esp_aes_xts_init(esp_aes_xts_context *) {}
inline int esp_aes_xts_setkey_enc(esp_aes_xts_context *context, const std::uint8_t *key, unsigned) {
  std::memcpy(context->key, key, sizeof(context->key));
  return 0;
}
inline int esp_aes_xts_setkey_dec(esp_aes_xts_context *context, const std::uint8_t *key, unsigned) {
  return esp_aes_xts_setkey_enc(context, key, 0);
}
inline int esp_aes_crypt_xts(esp_aes_xts_context *context, int, std::size_t length,
                             const std::uint8_t unit[16], const std::uint8_t *in, std::uint8_t *out) {
  std::uint64_t state = 1469598103934665603ull;
  for (std::uint8_t byte : context->key)
    state = (state ^ byte) * 1099511628211ull;
  for (int i = 0; i < 16; ++i)
    state = (state ^ unit[i]) * 1099511628211ull;
  for (std::size_t i = 0; i < length; ++i) {
    state ^= state << 13;
    state ^= state >> 7;
    state ^= state << 17;
    out[i] = static_cast<std::uint8_t>(in[i] ^ (state >> 32));
  }
  return 0;
}
