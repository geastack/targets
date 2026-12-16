// Compile with C++20 and the checkout's @geastack/host include directory.
#include "host/lora.h"
#include <array>
#include <cassert>
#include <limits>

using namespace gea::host;

struct Buffer {
	std::array<uint8_t, 260> values{};
	uint8_t *data() { return values.data(); }
};

struct View {
	Buffer storage;
	Buffer *buffer() { return &storage; }
	double byteOffset() const { return 5; }
	uint8_t *data() { return storage.data() + 5; }
	size_t size() const { return 255; }
};

int main()
{
	std::array<uint8_t, 8> id{};
	std::array<uint8_t, 16> key{};
	std::array<uint8_t, 0> empty{};
	std::array<uint8_t, 256> large{};
	View view{};
	assert(!LoRa.available() && !LoRa.open(868500000));
	assert(!LoRaWAN.joined());
	assert(!LoRaWAN.join(id, id, key, empty));

	LoRaDriver raw{
	    [](const LoRaConfig &c) { return c.frequency == 868500000 && c.spreadingFactor == 7 &&
	        c.bandwidth == 125000 && c.codingRate == 5 && c.power == 10 &&
	        c.preambleLength == 8 && c.syncWord == 0x12 && c.crc; },
	    [](const uint8_t *, size_t n) { return n == 8; },
	    [](uint8_t *p) { p[0] = 42; return 1; }, [] { return true; },
	    [](int &status) { status = -7; return true; }, [] { return true; },
	    [] { return -95.f; }, [] { return 7.f; }};
	LoRa.driver = &raw;
	assert(LoRa.available() && LoRa.open(868500000));
	std::array<uint8_t, 32> secret{};
	std::array<uint8_t, 194> payload{};
	raw.openSecure = [](const LoRaConfig &, const char *, const uint8_t *) { return true; };
	raw.sendTo = [](const char *, const uint8_t *, size_t) { return true; };
	assert(LoRa.openSecure(868500000, "garden-1", secret));
	assert(!LoRa.openSecure(868500000, "garden", key));
	assert(!LoRa.openSecure(868500000, "", secret));
	assert(!LoRa.openSecure(868500000, "invalid address", secret));
	assert(!LoRa.openSecure(868500000, "12345678901234567", secret));
	assert(LoRa.sendTo("dashboard", payload));
	raw.open = [](const LoRaConfig &c) { return c.power == 0 && !c.crc && c.syncWord == 0; };
	assert(LoRa.open(868500000, 8, 250000, 6, 0, 12, 0, false));
	raw.openSecure = [](const LoRaConfig &c, const char *, const uint8_t *) {
		return c.frequency == 868500000 && c.bandwidth == 62500 && c.spreadingFactor == 9 &&
		       c.codingRate == 8 && c.power == -9 && c.preambleLength == 16 && c.syncWord == 52 && !c.crc;
	};
	assert(LoRa.openSecure(868500000, "garden", secret, 9, 62500, 8, -9, 16, 52, false));
	raw.open = [](const LoRaConfig &) { return true; };
	raw.openSecure = [](const LoRaConfig &, const char *, const uint8_t *) { return true; };
	assert(!LoRa.open(868500000, 13));
	assert(!LoRa.open(868500000, 7.5));
	assert(!LoRa.open(868500000, 6, 125000, 5, 10, 8));
	assert(!LoRa.open(868500000, 7, 125));
	assert(!LoRa.open(868500000, 7, 125000, 4));
	assert(!LoRa.open(868500000, 7, 125000, 5, 23));
	assert(!LoRa.open(868500000, 7, 125000, 5, 10, 65536));
	assert(!LoRa.openSecure(868500000, "garden", secret, 7, 125000, 5, 10, 8, 256));
	assert(!LoRa.sendTo("dashboard", large) && !LoRa.sendTo("garden", empty));
	assert(!LoRa.sendTo(std::string("abc\0d", 5), id));
	assert(!LoRa.open(868500000.5) && !LoRa.open(std::numeric_limits<double>::infinity()));
	assert(!LoRa.send(empty) && !LoRa.send(large) && LoRa.send(id));
	assert(LoRa.receive(id) == -1 && LoRa.receive(view) == 1);
	assert(view.storage.values[5] == 42 && view.storage.values[0] == 0);

	int calls = 0;
	LoRa.complete([&](double status) { assert(status == -7); ++calls; });
	auto old = LoRa.listen([] { assert(false); });
	auto current = LoRa.listen([&] { ++calls; });
	LoRa.unsubscribe(old);
	assert(calls == 0);
	LoRa.pump(&raw);
	assert(calls == 2);
	LoRa.pump(&raw);
	assert(calls == 3);
	LoRa.unsubscribe(current);
	assert(!LoRa.listener);
	LoRa.listen([] { assert(false); });
	assert(LoRa.close() && !LoRa.listener);
	LoRaWANDriver wan{};
	wan.join = [](const uint8_t *, const uint8_t *, const uint8_t *, const uint8_t *nwk) {
		return !nwk || nwk[0] == 7;
	};
	wan.send = [](uint8_t, const uint8_t *, size_t, bool confirmed) { return confirmed; };
	wan.receive = [](uint8_t *p) { p[0] = 11; return 1; };
	LoRaWAN.driver = &wan;
	assert(!LoRaWAN.join(key, id, key, empty));
	assert(!LoRaWAN.join(id, id, id, empty));
	assert(!LoRaWAN.join(id, id, key, id));
	assert(LoRaWAN.join(id, id, key, empty));
	assert(!LoRaWAN.join(id, id, key, empty, "US915", 2)); // old EU-only backend
	wan.joinRegion = [](const uint8_t *, const uint8_t *, const uint8_t *, const uint8_t *,
	                    const std::string &region, uint8_t bank) {
		return region == "EU868" || (region == "US915" && bank == 2);
	};
	assert(LoRaWAN.join(id, id, key, empty, "US915", 2));
	assert(!LoRaWAN.join(id, id, key, empty, "EU868", 1));
	assert(!LoRaWAN.join(id, id, key, empty, "US915", 2.5));
	assert(!LoRaWAN.join(id, id, key, empty, "US915", 258));
	key[0] = 7;
	assert(LoRaWAN.join(id, id, key, key));
	for (double port : {-1., 0., 0.5, 1.5, 224., 257.}) assert(!LoRaWAN.send(port, id, true));
	assert(!LoRaWAN.send(1, empty, true) && !LoRaWAN.send(1, large, true));
	assert(LoRaWAN.send(1, id, true) && LoRaWAN.send(223, id, true));
	assert(LoRaWAN.receive(key) == -1 && LoRaWAN.receive(view) == 1);
	assert(view.storage.values[5] == 11 && view.storage.values[0] == 0);

	// Mixed completions drain in submission order in one frame, including wraparound.
	static int resultIndex = 0;
	raw.pending = wan.pending = [] { return false; };
	raw.takeResult = [](int &status) {
		if (resultIndex % 3 == 1) return false;
		status = resultIndex++;
		return true;
	};
	wan.takeResult = [](int &status) {
		if (resultIndex % 3 != 1) return false;
		status = resultIndex++;
		return true;
	};
	int delivered = 0;
	for (int round = 0; round < 4; ++round) {
		for (int i = 0; i < 9; ++i) {
			auto cb = [&, expected = round * 9 + i](double status) {
				assert(delivered == expected && status == expected);
				++delivered;
			};
			if (i % 3 == 1) LoRaWAN.complete(cb);
			else LoRa.complete(cb);
		}
		pumpRadioEvents();
		assert(delivered == (round + 1) * 9);
	}
}
