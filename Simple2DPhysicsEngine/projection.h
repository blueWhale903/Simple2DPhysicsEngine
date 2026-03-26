#pragma once

#include "raylib.h"

struct Projection {
	float start;
	float end;

	Projection() {
		start = 0;
		end = 0;
	}

	Projection(float start, float end) : start(start), end(end) {}

	float overlap(const Projection& other) {
		if ((start <= other.end) && (other.start <= end)) {
			return std::min(end, other.end) - std::max(start, other.start);
		}

		return 0;
	}
};
