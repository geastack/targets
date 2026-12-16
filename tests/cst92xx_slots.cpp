#include "../targets/esp32/chip_bindings/touch/cst92xx_slots.h"
#include <cassert>
using gea::platform::esp32::chip_bindings::cst9217::ContactSlots;
int main() {
	ContactSlots slots;
	const int pair[] = {7, 2}, reversed[] = {2, 7}, next[] = {2, 12};
	slots.update(pair, 1);
	assert(slots.point[0] == 0 && slots.point[1] == -1);
	slots.update(pair, 2);
	slots.update(reversed, 2);
	assert(slots.point[0] == 1 && slots.point[1] == 0);
	slots.update(reversed, 1);
	assert(slots.point[0] == -1 && slots.point[1] == 0);
	slots.update(next, 2);
	assert(slots.id[0] == 12 && slots.id[1] == 2);
	slots.update(pair, 2);
	assert(slots.id[0] == 7 && slots.id[1] == 2);
	slots.update(pair, 0);
	assert(slots.id[0] == -1 && slots.id[1] == -1);
}
