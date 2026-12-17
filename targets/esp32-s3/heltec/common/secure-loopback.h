#pragma once
namespace gea::platform::heltec {
// Run only in the receive-only fixture. No packet reaches the transceiver.
inline bool secureLoopback()
{
	SecureLoRa a, b;
	uint8_t secret[32]{1}, wrong[32]{2}, frame[255], data[194]{42}, out[194];
	char from[17];
	const auto test = [&]() {
		if (!a.open("garden", secret) || !b.open("dashboard", wrong)) return false;
		const auto n = a.seal("dashboard", data, sizeof(data), frame);
		if (n != 255 || b.unseal(frame, n, out, from)) return false;
		b.close();
		if (!b.open("other", secret) || b.unseal(frame, n, out, from)) return false;
		b.close();
		if (!b.open("dashboard", secret)) return false;
		for (int offset : {1, 17, 33, 44, 45, 254}) {
			frame[offset] ^= 1;
			if (b.unseal(frame, n, out, from)) return false;
			frame[offset] ^= 1;
		}
		if (b.unseal(frame, n, out, from) != sizeof(data) || std::memcmp(data, out, sizeof(data)) ||
		    std::strcmp(from, "garden") || b.unseal(frame, n, out, from)) return false;
		a.close();
		b.close();
		if (!a.open("garden", secret) || !b.open("dashboard", secret) || b.unseal(frame, n, out, from)) return false;
		const auto next = a.seal("dashboard", data, 1, frame);
		return next == 62 && b.unseal(frame, next, out, from) == 1 && out[0] == 42;
	};
	const bool ok = test();
	a.close();
	b.close();
	return ok;
}
}
