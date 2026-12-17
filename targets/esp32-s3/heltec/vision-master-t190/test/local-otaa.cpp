// Fixed vectors computed independently with Python cryptography AES and CMAC.
// No radio or private pairing files are needed.
#include "utils/Cryptography.h"
#include <cassert>
#include <cstring>
namespace local {
uint8_t appKey[] = {0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15};
uint8_t devEui[] = {8, 9, 10, 11, 12, 13, 14, 15},
        joinEui[] = {0, 1, 2, 3, 4, 5, 6, 7};
bool reserve(uint16_t n) {
  static int last = -1;
  if (n <= last)
    return false;
  last = n;
  return true;
}
#include "local-otaa-frames.h"
} // namespace local
int main() {
  using namespace local;
  uint8_t req[] = {0,  0,  1,  2,  3,  4, 5, 6,   7,   8,  9,  10,
                   11, 12, 13, 14, 15, 0, 0, 227, 212, 39, 187};
  uint8_t expected[] = {32,  225, 101, 239, 232, 51,  119, 81, 73,
                        199, 158, 104, 233, 21,  224, 249, 131};
  uint8_t frame[] = {128, 144, 2, 0, 2, 0, 0, 0, 1, 147, 78, 234, 73, 127};
  uint8_t ack[] = {96, 144, 2, 0, 2, 32, 0, 0, 144, 123, 30, 40};
  uint8_t resp[17]{}, h = 0;
  req[22] ^= 1;
  assert(!accept(req, resp));
  req[22] ^= 1;
  assert(accept(req, resp));
  assert(!memcmp(expected, resp, 17));
  assert(!accept(req, resp));
  active = true;
  memset(resp, 0, 17);
  frame[9] ^= 1;
  assert(!uplink(frame, 14, resp, h));
  frame[9] ^= 1;
  assert(uplink(frame, 14, resp, h));
  assert(h == 64);
  assert(!memcmp(ack, resp, 12));
  assert(!uplink(frame, 14, resp, h));
}
