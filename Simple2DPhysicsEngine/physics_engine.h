#pragma once

#include "raylib.h"
#include "raymath.h"
#include "rigid_body.h"
#include "collision.h"
#include "myrandom.h"
#include <vector>
#include "manifold.h"
#include "quadtree.h"

class PhysicsEngine {
public:
    PhysicsEngine();
    ~PhysicsEngine();

    void update(float dt, size_t iterations, bool qt = true);
    void draw(bool show_box = false, bool show_contact_point = false, bool show_transform = false) const;

    void add_circle(Vector2 position, float radius, bool is_static);
    void add_rectangle(Vector2 position, Vector2 size, float rotation, bool is_static);
    void add_polygon(Vector2 position, const std::vector<Vector2>& vertices, float rotation, bool is_static);

    size_t body_count() const { return bodies.size();  }

    inline RigidBody* get_body(size_t index) const {
        if (index >= 0 && index < bodies.size()) {
            return bodies.at(index);
        }
        
        return nullptr;
    }

    inline std::vector<RigidBody*> get_bodies() const { return bodies; }

private:
    std::vector<RigidBody*> bodies;
    std::shared_ptr<QuadTree> quadtree;
    std::vector<Manifold> manifolds;
    std::vector<Vector2> contact_points;
    void resolve_body_pair(RigidBody* a, RigidBody* b);
    void resolve_polygon_polygon(RigidBody* a, RigidBody* b);
    void resolve_circle_circle(RigidBody* a, RigidBody* b);
    void resolve_polygon_circle(RigidBody* polygon, RigidBody* circle);
    bool detect_collision(RigidBody* body_a, RigidBody* body_b, Manifold& out);
    void resolve_manifold(const Manifold& manifold);

    std::vector<Vector2> world_vertices(RigidBody* body) const;
};