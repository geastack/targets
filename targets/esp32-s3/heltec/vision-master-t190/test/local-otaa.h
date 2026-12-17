#pragma once
// Test-only, one registered 1.0.4 node and one confirmed uplink per join.
// Included inside the shared driver's anonymous namespace on the T190.
namespace local {
#include "local-otaa-key.h"
// Commit before replying. JoinNonce = DevNonce + 1 is monotonic for this
// single provisioned peer. An erased peer must be paired with a fresh key.
bool reserve(uint16_t nonce)
{
	nvs_handle_t handle;
	if (nvs_open("local_otaa", NVS_READWRITE, &handle) != ESP_OK) return false;
	uint16_t last = 0;
	const auto rc = nvs_get_u16(handle, "devnonce", &last);
	const bool ok = (rc == ESP_ERR_NVS_NOT_FOUND || (rc == ESP_OK && nonce > last)) &&
	                nvs_set_u16(handle, "devnonce", nonce) == ESP_OK && nvs_commit(handle) == ESP_OK;
	nvs_close(handle);
	return ok;
}

#include "local-otaa-frames.h"

int respond(VisionRadio &chip, uint8_t *packet, size_t &length, int64_t endUs)
{
	const size_t n = length;
	length = 0;
	const bool join = n == 23 && packet[0] == 0;
	const auto deadline = endUs + (join ? 5000000 : 1000000);
	if (deadline < available) return 0;
	uint8_t reply[17]{}, humidity = 0;
	if (join) {
		if (!accept(packet, reply)) return 0;
		active = false;
	} else if (!n || packet[0] != 0x80 || !uplink(packet, n, reply, humidity)) return 0;

	int status = chip.standby();
	if (!status) status = chip.invertIQ(true);
	if (!status) status = chip.setCRC(0);
	RadioModeConfig_t cfg{};
	cfg.transmit.data = reply;
	cfg.transmit.len = join ? 17 : 12;
	if (!status) status = chip.stageMode(RADIOLIB_RADIO_MODE_TX, &cfg);
	if (!status) {
		// Prepare before RX1. Allow for the SX1262 TCXO startup.
		const auto launch = deadline - 5000;
		while (esp_timer_get_time() + 20000 < launch) vTaskDelay(pdMS_TO_TICKS(10) + 1);
		while (esp_timer_get_time() < launch) taskYIELD();
		status = chip.launchMode();
		available = deadline + int64_t(chip.getTimeOnAir(cfg.transmit.len)) * 100;
		const auto start = esp_timer_get_time();
		while (!status && !gpio_get_level(GPIO_NUM_14) && esp_timer_get_time() - start < 600000)
			ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(20) + 1);
		const unsigned irq = chip.getIrqFlags();
		if (!status && !(irq & RADIOLIB_SX126X_IRQ_TX_DONE)) status = RADIOLIB_ERR_TX_TIMEOUT;
		{
			std::lock_guard guard(lock);
			txIrq = irq;
			txMs = (esp_timer_get_time() - start) / 1000;
			if (!status) ++transmitted;
		}
		const int done = chip.finishTransmit();
		if (!status) status = done;
	}
	if (join) active = !status;
	packet[0] = join ? 1 : 2;
	packet[1] = humidity;
	packet[2] = status != 0;
	length = 3;
	const int iq = chip.invertIQ(false);
	return iq ? iq : chip.setCRC(2);
}
}
