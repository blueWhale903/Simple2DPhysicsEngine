#pragma once

#include "raylib.h"
#include "raymath.h"

inline Vector2 closest_point_on_segment(Vector2 p, Vector2 a, Vector2 b) {
	Vector2 ab = b - a;
	Vector2 ap = p - a;

	float t = Vector2DotProduct(ab, ap) / Vector2DotProduct(ab, ab);
	t = Clamp(t, 0.f, 1.f);

	return a + ab * t;
}

inline float cross_product(Vector2 v1, Vector2 v2) {
	return (v1.x * v2.y) - (v1.y * v2.x);
}