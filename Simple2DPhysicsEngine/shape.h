#pragma once

enum class ShapeType {
	Circle = 0,
	Polygon = 1,
};

class Shape {
public:
	Color color = {
		(unsigned char)GetRandomValue(0, 255), // Random red value (0-255)
		(unsigned char)GetRandomValue(0, 255), // Random green value (0-255)
		(unsigned char)GetRandomValue(0, 255), // Random blue value (0-255)
		255                      // Full alpha (opacity)
	};;

	virtual ShapeType get_type() const = 0;

	virtual Vector2 get_size() const = 0;
};
