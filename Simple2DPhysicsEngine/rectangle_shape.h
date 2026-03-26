#pragma once

#include "polygon_shape.h"
#include "raylib.h"
#include "projection.h"
#include <vector>

class RectangleShape : public PolygonShape {
	//std::vector<Vector2> local_vertices;

	float width;
	float height;

public:
	RectangleShape(float width, float height) : width(width), height(height) {
		local_vertices.resize(4);

		float half_width = width * 0.5f;
		float half_height = height * 0.5f;

		local_vertices[0] = Vector2{ -half_width, -half_height };
		local_vertices[1] = Vector2{ -half_width, half_height};
		local_vertices[2] = Vector2{ half_width, half_height};
		local_vertices[3] = Vector2{ half_width, -half_height };
	}

	ShapeType get_type() const {
		return ShapeType::Polygon;
	}

	Vector2 get_size() const {
		return Vector2{ width, height };
	}

	std::vector<Vector2> get_vertices() override {
		return local_vertices;
	}
};
