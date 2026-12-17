#pragma once
// Included inside local after the fixture supplies the identity and reserve().
constexpr uint8_t addr[] = {0x90, 0x02, 0x00, 0x02};
uint8_t nwk[16], app[16];
bool active;
int64_t available;

bool mic(RadioLibSoftwareAES128 &aes, const uint8_t *bytes, size_t n, const uint8_t *expected)
{
	uint8_t tag[16];
	aes.generateCMAC(bytes, n, tag);
	unsigned diff = 0;
	for (int i = 0; i < 4; ++i) diff |= tag[i] ^ expected[i];
	return diff == 0;
}

bool accept(const uint8_t *p, uint8_t *reply)
{
	if (memcmp(p + 1, joinEui, 8) || memcmp(p + 9, devEui, 8)) return false;
	RadioLibSoftwareAES128 aes;
	aes.init(appKey);
	uint16_t nonce = p[17] | (p[18] << 8);
	if (!mic(aes, p, 19, p + 19) || !reserve(nonce)) return false;
	uint32_t join = uint32_t(nonce) + 1;
	uint8_t plain[17] = {0x20, uint8_t(join), uint8_t(join >> 8), uint8_t(join >> 16), 1, 0, 0};
	memcpy(plain + 7, addr, 4);
	plain[12] = 1; // RX1 delay in seconds, RX2 DR0, no CFList
	uint8_t tag[16];
	aes.generateCMAC(plain, 13, tag);
	memcpy(plain + 13, tag, 4);
	reply[0] = plain[0];
	// The network uses the inverse AES operation for join accepts.
	aes.decryptECB(plain + 1, 16, reply + 1);
	uint8_t block[16] = {1};
	memcpy(block + 1, plain + 1, 6);
	memcpy(block + 7, p + 17, 2);
	aes.encryptECB(block, 16, nwk);
	block[0] = 2;
	aes.encryptECB(block, 16, app);
	return true;
}

bool uplink(const uint8_t *p, size_t n, uint8_t *reply, uint8_t &humidity)
{
	// Only FCntUp=0, FPort=1, one application byte. Allow MAC options.
	if (!active || n < 14 || n != 14U + (p[5] & 15) ||
	    memcmp(p + 1, addr, 4) || p[6] || p[7] || p[n - 6] != 1) return false;
	uint8_t buf[48] = {0x49};
	memcpy(buf + 6, addr, 4);
	buf[15] = n - 4;
	memcpy(buf + 16, p, n - 4);
	RadioLibSoftwareAES128 aes;
	aes.init(nwk);
	if (!mic(aes, buf, 16 + n - 4, p + n - 4)) return false;
	// Unconfirmed downlink, ACK set, FCntDown=0, no payload.
	reply[0] = 0x60;
	memcpy(reply + 1, addr, 4);
	reply[5] = 0x20;
	buf[5] = 1;
	buf[15] = 8;
	memcpy(buf + 16, reply, 8);
	uint8_t tag[16];
	aes.generateCMAC(buf, 24, tag);
	memcpy(reply + 8, tag, 4);
	buf[0] = 1;
	buf[5] = 0;
	buf[15] = 1;
	aes.init(app);
	aes.encryptECB(buf, 16, tag);
	humidity = p[n - 5] ^ tag[0];
	active = false;
	return humidity <= 100;
}
