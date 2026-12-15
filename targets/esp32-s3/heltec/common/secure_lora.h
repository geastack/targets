#pragma once

#include <cstdint>
#include <cstring>
#include <cstdio>
#include "esp_mac.h"
#include "nvs_flash.h"
#include "psa/crypto.h"

namespace gea::platform::heltec {

// Version | source[16] | destination[16] | factory MAC[6] | sequence[6]
// | ciphertext | GCM tag[16]. All 45 header bytes are authenticated.
class SecureLoRa {
	static constexpr size_t header = 45, tag = 16;
	static constexpr const char *partition = "p2p_state";
	psa_key_id_t key = 0;
	nvs_handle_t tx = 0, rx = 0;
	uint8_t mac[6]{};
	char local[17]{};

	static bool advance(nvs_handle_t store, const char *name, uint64_t &seq, bool sending)
	{
		uint64_t last = 0;
		const auto rc = nvs_get_u64(store, name, &last);
		if (rc != ESP_OK && rc != ESP_ERR_NVS_NOT_FOUND) return false;
		if (last >= 0xffffffffffffULL) return false;
		if (sending) seq = last + 1;
		if (seq <= last) return false;
		// Commit before encryption or delivery, even if a later step fails.
		return nvs_set_u64(store, name, seq) == ESP_OK && nvs_commit(store) == ESP_OK;
	}

public:
	static void wipe(void *ptr, size_t count)
	{
		auto *p = static_cast<volatile uint8_t *>(ptr);
		while (count--) *p++ = 0;
	}

	void close()
	{
		if (key) psa_destroy_key(key);
		if (tx) nvs_close(tx);
		if (rx) nvs_close(rx);
		tx = rx = key = 0;
	}

	bool open(const char *name, const uint8_t *secret)
	{
		if (psa_crypto_init() != PSA_SUCCESS || esp_efuse_mac_get_default(mac) != ESP_OK ||
		    nvs_flash_init_partition(partition) != ESP_OK) return false;
		uint8_t digest[32];
		size_t length = 0;
		if (psa_hash_compute(PSA_ALG_SHA_256, secret, 32, digest, sizeof(digest), &length) != PSA_SUCCESS)
			return false;
		char space[16];
		std::snprintf(space, sizeof(space), "r%02x%02x%02x%02x%02x%02x%02x",
		              digest[0], digest[1], digest[2], digest[3], digest[4], digest[5], digest[6]);
		// Transmit counters span all keys. Receive counters are scoped to a key.
		if (nvs_open_from_partition(partition, "transmit", NVS_READWRITE, &tx) != ESP_OK ||
		    nvs_open_from_partition(partition, space, NVS_READWRITE, &rx) != ESP_OK) {
			close();
			return false;
		}
		psa_key_attributes_t attrs = PSA_KEY_ATTRIBUTES_INIT;
		psa_set_key_type(&attrs, PSA_KEY_TYPE_AES);
		psa_set_key_bits(&attrs, 256);
		psa_set_key_usage_flags(&attrs, PSA_KEY_USAGE_ENCRYPT | PSA_KEY_USAGE_DECRYPT);
		psa_set_key_algorithm(&attrs, PSA_ALG_GCM);
		const auto rc = psa_import_key(&attrs, secret, 32, &key);
		psa_reset_key_attributes(&attrs);
		if (rc != PSA_SUCCESS) {
			close();
			return false;
		}
		std::memset(local, 0, sizeof(local));
		std::strcpy(local, name);
		return true;
	}

	size_t seal(const char *to, const uint8_t *data, size_t count, uint8_t *frame)
	{
		uint64_t seq = 0;
		if (!key || !count || count > 255 - header - tag || !advance(tx, "seq", seq, true)) return 0;
		frame[0] = 1;
		std::memcpy(frame + 1, local, 16);
		std::memset(frame + 17, 0, 16);
		std::memcpy(frame + 17, to, std::strlen(to));
		std::memcpy(frame + 33, mac, 6);
		for (int i = 0; i < 6; ++i) frame[44 - i] = seq >> (8 * i);
		size_t length = 0;
		if (psa_aead_encrypt(key, PSA_ALG_GCM, frame + 33, 12, frame, header, data, count,
		                     frame + header, 255 - header, &length) != PSA_SUCCESS) return 0;
		return header + length;
	}

	size_t unseal(const uint8_t *frame, size_t count, uint8_t *data, char *from)
	{
		if (!key || count <= header + tag || count > 255 || frame[0] != 1 ||
		    std::memcmp(frame + 17, local, 16)) return 0;
		size_t length = 0;
		if (psa_aead_decrypt(key, PSA_ALG_GCM, frame + 33, 12, frame, header, frame + header,
		                     count - header, data, 194, &length) != PSA_SUCCESS) return 0;
		char source[17]{};
		std::memcpy(source, frame + 1, 16);
		if (!source[0]) return 0;
		for (int i = 0; i < 16; ++i) {
			if (!source[i]) {
				if (frame[1 + i]) return 0;
				continue;
			}
			if ((i && !source[i - 1]) || !std::strchr("ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789_-", source[i]))
				return 0;
		}
		const auto *id = frame + 33;
		char peer[13];
		std::snprintf(peer, sizeof(peer), "%02x%02x%02x%02x%02x%02x", id[0], id[1], id[2], id[3], id[4], id[5]);
		uint64_t seq = 0;
		for (int i = 39; i < 45; ++i) seq = (seq << 8) | frame[i];
		if (!advance(rx, peer, seq, false)) return 0;
		std::memcpy(from, source, sizeof(source));
		return length;
	}
};
}
