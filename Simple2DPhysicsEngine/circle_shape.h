#pragma once

#include "raylib.h"
#include "raymath.h"
#include <math.h>

#include "shape.h"

class CircleShape : public Shape {
private:
    float radius;

public:
    CircleShape(float radius) : radius(radius) {}

    ShapeType get_type() const {
        return ShapeType::Circle;
    }

    Vector2 get_size() const {
        return Vector2{ radius, radius };
    }
};
