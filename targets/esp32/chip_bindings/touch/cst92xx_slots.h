#pragma once

namespace gea::platform::esp32::chip_bindings::cst9217 {

// Reports are dense arrays. A surviving contact keeps its logical pointer
// even when the controller moves it to the front of the next report.
struct ContactSlots {
	int id[2] = {-1, -1};
	int point[2] = {-1, -1};

	void update(const int *tracks, int count) {
		point[0] = point[1] = -1;
		for (int i = 0; i < count; ++i) {
			for (int s = 0; s < 2; ++s) {
				if (tracks[i] == id[s]) point[s] = i;
			}
		}
		for (int i = 0; i < count; ++i) {
			if (point[0] == i || point[1] == i) continue;
			point[point[0] < 0 ? 0 : 1] = i;
		}
		for (int s = 0; s < 2; ++s)
			id[s] = point[s] < 0 ? -1 : tracks[point[s]];
	}
};

}  // namespace gea::platform::esp32::chip_bindings::cst9217
