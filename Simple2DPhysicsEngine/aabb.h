#pragma once

#include "raylib.h"

class AABB {

public:
	AABB() = default;

	AABB(Vector2 lower, Vector2 upper) : lower_bound(lower), upper_bound(upper) {

	}

	bool intersects(const AABB& other) {
		if (upper_bound.x < other.lower_bound.x or lower_bound.x > other.upper_bound.x) return false;
		if (upper_bound.y < other.lower_bound.y or lower_bound.y > other.upper_bound.y) return false;

		return true;
	}

	bool contains(Vector2 point) {
		if (point.x < lower_bound.x || point.x > upper_bound.x) return false;
		if (point.y < lower_bound.y || point.y > upper_bound.y) return false;

		return true;
	}

	inline Vector2 get_lower() const {
		return lower_bound;
	}

	inline Vector2 get_upper() const {
		return upper_bound;
	}

	inline AABB expand(float value) const {
		Vector2 shink_value = { value, value };
		return { lower_bound - shink_value, upper_bound + shink_value };
	}
private:
	Vector2 lower_bound;
	Vector2 upper_bound;;
};