#pragma once

#include "shape.h"
#include "raylib.h"
#include <vector>

class PolygonShape : public Shape {
protected:
    std::vector<Vector2> local_vertices;

public:
    PolygonShape() = default;
    // Construct from vertices
    PolygonShape(const std::vector<Vector2>& vertices)
        : local_vertices(vertices) {
    }

    ShapeType get_type() const override {
        return ShapeType::Polygon;
    }

    Vector2 get_size() const override {
        return { 0, 0 }; // polygon doesn't have a simple size
    }

    virtual std::vector<Vector2> get_vertices() {
        return local_vertices;
    }

    size_t get_vertex_count() const {
        return local_vertices.size();
    }
};
