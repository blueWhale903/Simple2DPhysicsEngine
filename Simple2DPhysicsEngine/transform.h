#pragma once

#include "raylib.h"

typedef struct MyTransform {
	Vector2 position;
	float angle;

	float c;
	float s;

	MyTransform() = default;

	MyTransform(Vector2 position, float angle) : position(position), angle(angle) {
		c = cos(angle);
		s = sin(angle);
	}

	MyTransform(float x, float y, float angle) : position(Vector2{ x, y }), angle(angle) {
		c = cos(angle);
		s = sin(angle);
	}

	Vector2 transform_point(Vector2 v)
	{
		c = cos(angle);
		s = sin(angle);

		Vector2 rotated =
		{
			v.x * c - v.y * s,
			v.x * s + v.y * c
		};

		return Vector2Add(rotated, position);
	}
} MyTransform;
