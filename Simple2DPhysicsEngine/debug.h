#pragma once

#include "raylib.h"
#include "aabb.h"

inline void DrawAABB(const AABB& aabb, Color color = GREEN) {
    Vector2 lower = aabb.get_lower();
    Vector2 upper = aabb.get_upper();

    float width = upper.x - lower.x;
    float height = upper.y - lower.y;

    DrawRectangleLines(
        (int)lower.x,
        (int)lower.y,
        (int)width,
        (int)height,
        color
    );
}
