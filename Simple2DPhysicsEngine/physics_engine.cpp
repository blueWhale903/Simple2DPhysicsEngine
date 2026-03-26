#include "physics_engine.h"
#include "debug.h"
#include "iostream"
#include <string>

PhysicsEngine::PhysicsEngine() {}

PhysicsEngine::~PhysicsEngine() {
    for (RigidBody* body : bodies)
        delete body;
}

void PhysicsEngine::update(float dt, size_t iterations, bool qt) {

    if (qt) {
		for (size_t iter = 0; iter < iterations; iter++) {
			contact_points.clear();
			quadtree = std::make_shared<QuadTree>(Vector2{ 0,0 }, Vector2{ WINDOW_WIDTH, WINDOW_HEIGHT });
			for (const auto& body : bodies) {
				body->step(dt/(float)iterations);
				quadtree->insert(body);
			}

			manifolds.clear();
			
			for (size_t i = 0; i < bodies.size(); i++) {
				RigidBody* body = bodies[i];

				AABB range = body->get_aabb().expand(5.f);
				std::vector<RigidBody*> found;
				quadtree->query(range, found);
                std::sort(found.begin(), found.end());
				for (size_t j = 0; j < found.size(); j++) {
					RigidBody* other = found[j];
					if (body->get_is_static() && other->get_is_static())
						continue;

					AABB bbox_a = body->get_aabb();
					AABB bbox_b = other->get_aabb();
					if (!bbox_a.intersects(bbox_b)) continue;

					Manifold manifold;
					if (detect_collision(body, other, manifold)) {
						if ((uintptr_t)manifold.body_a > (uintptr_t)manifold.body_b)
							manifold.flip(); 
						manifolds.push_back(manifold);
					}
				}

			}

			for (const auto& m : manifolds) {
				if (m.contact_count == 1) {
					contact_points.push_back(m.contact1);
				}
				else if (m.contact_count == 2) {

					contact_points.push_back(m.contact1);
					contact_points.push_back(m.contact2);
				}
				resolve_manifold(m);
			}
		}
    }
    else {

		for (size_t iter = 0; iter < iterations; iter++) {
			contact_points.clear();
			
			for (const auto& body : bodies) {
				body->step(dt / (float)iterations);
			}

			manifolds.clear();

			for (size_t i = 0; i < bodies.size(); i++) {
				RigidBody* body = bodies[i];

				for (size_t j = i+1; j < bodies.size(); j++) {
					RigidBody* other = bodies[j];
					if (body->get_is_static() && other->get_is_static())
						continue;

					AABB bbox_a = body->get_aabb();
					AABB bbox_b = other->get_aabb();
					if (!bbox_a.intersects(bbox_b)) continue;

					Manifold manifold;
					if (detect_collision(body, other, manifold)) {
						manifolds.push_back(manifold);
					}
				}

			}

			for (const auto& m : manifolds) {
				if (m.contact_count == 1) {
					contact_points.push_back(m.contact1);
				}
				else if (m.contact_count == 2) {

					contact_points.push_back(m.contact1);
					contact_points.push_back(m.contact2);
				}
				resolve_manifold(m);
			}
		}
    }
}

void PhysicsEngine::draw(bool show_aabb, bool show_contact_point, bool show_transform) const {
#if QUADTREE
    quadtree->show();
#endif
    for (RigidBody* body : bodies) {
        switch (body->get_type()) {
        case ShapeType::Circle: {
            float radius = body->get_shape()->get_size().x;
            Vector2 position = body->get_position();
            DrawCircle((int)position.x, (int)position.y, radius, body->get_shape()->color);
            break;
        }
        case ShapeType::Polygon: {
            auto verts = world_vertices(const_cast<RigidBody*>(body));
            DrawTriangleFan(verts.data(), (int)verts.size(), body->get_shape()->color);
            break;
        }
        default: break;
        }

        if (show_aabb) {
			AABB bbox = body->get_aabb();
			DrawAABB(bbox);
        }
        
        if (show_transform) {
            Vector2 pos = body->get_position();
            float angle = body->get_transform().angle;

            float angle_deg = angle * RAD2DEG;

            DrawCircleV(pos, 4, RED);

            Vector2 dir = {
                cosf(angle),
                sinf(angle)
            };

            float lineLength = 25.0f;
            Vector2 end = Vector2Add(pos, Vector2Scale(dir, lineLength));

            DrawLineV(pos, end, BLUE);

            DrawLine(pos.x - 5, pos.y, pos.x + 5, pos.y, DARKGREEN);
            DrawLine(pos.x, pos.y - 5, pos.x, pos.y + 5, DARKGREEN);

            std::string text =
                "P(" + std::to_string((int)pos.x) + ", " + std::to_string((int)pos.y) + ") " +
                "A:" + std::to_string((int)angle_deg);

            DrawText(text.c_str(), pos.x + 10, pos.y - 10, 10, BLACK);
        }
    }


    if (show_contact_point) {
		for (const auto& point : contact_points) {
			DrawCircle((int)point.x, (int)point.y, 5, GREEN);
		}
    }
}

void PhysicsEngine::add_circle(Vector2 position, float radius, bool is_static) {
    if (RigidBody* body = RigidBody::create_circle_body(radius, position, 0.001f, is_static, 0.4f))
        bodies.emplace_back(body);
}

void PhysicsEngine::add_rectangle(Vector2 position, Vector2 size, float rotation, bool is_static) {
    if (RigidBody* body = RigidBody::create_rectange_body(size.x, size.y, position, rotation, 0.001f, is_static, 0.2f))
        bodies.emplace_back(body);
}

void PhysicsEngine::add_polygon(Vector2 position, const std::vector<Vector2>& vertices, float rotation, bool is_static) {
    if (RigidBody* body = RigidBody::create_polygon_body(vertices, position, rotation,0.001f, is_static, 0.2f))
        bodies.emplace_back(body);
}

bool PhysicsEngine::detect_collision(RigidBody* a, RigidBody* b, Manifold& out) {
    ShapeType ta = a->get_shape()->get_type();
    ShapeType tb = b->get_shape()->get_type();

	Vector2 normal{};
	float   depth = 0.0f;
	Vector2 contact1{}, contact2{};
	size_t  contact_count = 0;

	bool hit = false;
    if (ta == ShapeType::Polygon && tb == ShapeType::Polygon) {
        auto verts_a = world_vertices(a);
        auto verts_b = world_vertices(b);

        hit = Collision::intersect_polygon(verts_a, verts_b, normal, depth);

        if (hit) {
            Collision::find_contact_point(verts_a, verts_b, contact1, contact2, contact_count);
        }
    }
    else if (ta == ShapeType::Circle && tb == ShapeType::Circle) {
        hit = Collision::interesect_circle(a, b, normal, depth);
        if (hit) {
		    Collision::find_contact_point(a->get_position(), b->get_position(), a->get_shape()->get_size().x, contact1);
            contact_count = 1;
        }
    }
    else if (ta == ShapeType::Circle && tb == ShapeType::Polygon) {
        auto  verts = world_vertices(b);
        float radius = a->get_shape()->get_size().x;
        Vector2 center = a->get_transform().position;

        hit = Collision::intersect_circle_polygon(center, radius, verts, normal, depth);

        if (hit) {
            normal = Vector2Negate(normal);
            Collision::find_contact_point(verts, center, contact1);
            contact_count = 1;
        }
    }
    else if (ta == ShapeType::Polygon && tb == ShapeType::Circle) {
        auto  verts = world_vertices(a);
        float radius = b->get_shape()->get_size().x;
        Vector2 center = b->get_transform().position;

        hit = Collision::intersect_circle_polygon(center, radius, verts, normal, depth);

        if (hit) {
            Collision::find_contact_point(verts, center, contact1);
            contact_count = 1;
        }
    }
    
    if (hit) {
        out = Manifold(a, b, normal, depth, contact1, contact2, contact_count);
    }

    return hit;
}

void PhysicsEngine::resolve_manifold(const Manifold& manifold) {
    auto* body_a = manifold.body_a;
    auto* body_b = manifold.body_b;
    float depth = manifold.depth;
    Vector2 contact_points[2] = { manifold.contact1, manifold.contact2 };
    size_t contact_count = manifold.contact_count;
    Vector2 normal = Vector2Normalize(manifold.normal);
    Vector2 impulses[2] = {};
    Vector2 friction_impulses[2] = {};
    Vector2 ra_list[2] = {};
    Vector2 rb_list[2] = {};

    if (body_a->get_is_static()) {
        body_b->move(Vector2Scale(normal, depth));
    }
    else if (body_b->get_is_static()) {
        body_a->move(Vector2Scale(normal, -depth));
    }
    else {
        body_a->move(Vector2Scale(normal, -depth / 2));
        body_b->move(Vector2Scale(normal, depth / 2));
    }

    for (int i = 0; i < contact_count; i++) {
        Vector2 contact_point = contact_points[i];

        Vector2 ra = contact_point - body_a->get_position();
        Vector2 rb = contact_point - body_b->get_position();

        ra_list[i] = ra;
        rb_list[i] = rb;

        Vector2 ra_perp = { -ra.y, ra.x };
        Vector2 rb_perp = { -rb.y, rb.x };

        Vector2 torque_a = ra_perp * body_a->get_rotational_velocity();
        Vector2 torque_b = rb_perp * body_b->get_rotational_velocity();

        Vector2 relative_velocity = (body_b->get_linear_velocity() + torque_b) -
            (body_a->get_linear_velocity() + torque_a);

        if (Vector2DotProduct(normal, relative_velocity) > 0) {
            continue;
        }

        float ra_perp_dot_normal = Vector2DotProduct(ra_perp, normal);
        float rb_perp_dot_normal = Vector2DotProduct(rb_perp, normal);

        float e = std::min(body_a->get_restitution(), body_b->get_restitution());

        float j = -(1.f + e) * Vector2DotProduct(relative_velocity, normal);
        float denom = (body_a->get_inverse_mass() + body_b->get_inverse_mass()) +
            (ra_perp_dot_normal * ra_perp_dot_normal) * body_a->inv_inertia +
            (rb_perp_dot_normal * rb_perp_dot_normal) * body_b->inv_inertia;

        if (denom > 0) {
            j /= denom;
            j /= contact_count;
        }

        Vector2 impulse = normal * j;
        impulses[i] = impulse;


        Vector2 tangent = relative_velocity - normal * Vector2DotProduct(relative_velocity, normal);
        tangent = Vector2Normalize(tangent);
        float jt = -Vector2DotProduct(relative_velocity, tangent);
        float ra_perp_dot_tangent = Vector2DotProduct(ra_perp, tangent);
        float rb_perp_dot_tangent = Vector2DotProduct(rb_perp, tangent);

        float denom_t = (body_a->get_inverse_mass() + body_b->get_inverse_mass()) +
            (ra_perp_dot_tangent * ra_perp_dot_tangent) * body_a->inv_inertia +
            (rb_perp_dot_tangent * rb_perp_dot_tangent) * body_b->inv_inertia;
        jt /= denom_t;
        float mu = (body_a->static_friction + body_b->static_friction) / 2;

        Vector2 friction_impulse;
        if (abs(jt) < j * mu) {
            friction_impulse = tangent * jt;
        }
        else {
            float dynamic_friction = (body_a->dynamic_friction + body_b->dynamic_friction) / 2.f;
            friction_impulse = tangent * -j * dynamic_friction;
        }
        friction_impulses[i] = friction_impulse;
    }

    Vector2 linear_velocity_a = body_a->get_linear_velocity();
    Vector2 linear_velocity_b = body_b->get_linear_velocity();
    float rotational_velocity_a = body_a->get_rotational_velocity();
    float rotational_velocity_b = body_b->get_rotational_velocity();

    for (size_t i = 0; i < contact_count; i++) {
        Vector2 friction_impulse = friction_impulses[i];
        Vector2 impulse = impulses[i];
        Vector2 ra = ra_list[i];
        Vector2 rb = rb_list[i];

        Vector2 total_impulse = impulse + friction_impulse;

        linear_velocity_a -= total_impulse * body_a->get_inverse_mass();
        rotational_velocity_a -= cross_product(ra, impulse) * body_a->inv_inertia;
        linear_velocity_b += total_impulse * body_b->get_inverse_mass();
        rotational_velocity_b += cross_product(rb, impulse) * body_b->inv_inertia;

    }

    body_a->set_linear_velocity(linear_velocity_a);
    body_b->set_linear_velocity(linear_velocity_b);
    body_a->set_rotational_velocity(rotational_velocity_a);
    body_b->set_rotational_velocity(rotational_velocity_b);
}

void PhysicsEngine::resolve_polygon_polygon(RigidBody* a, RigidBody* b) {
    auto verts_a = world_vertices(a);
    auto verts_b = world_vertices(b);

    Vector2 normal{};
    float   depth = 0.0f;

    if (Collision::intersect_polygon(verts_a, verts_b, normal, depth)) {
        Collision::resolve_intersection(a, b, normal, depth);
    }
}    

void PhysicsEngine::resolve_circle_circle(RigidBody* a, RigidBody* b) {
    Vector2 normal{};
    float   depth = 0.0f;

    if (Collision::interesect_circle(a, b, normal, depth))
        Collision::resolve_intersection(a, b, normal, depth);
}

void PhysicsEngine::resolve_polygon_circle(RigidBody* polygon, RigidBody* circle) {
    auto* rect = static_cast<RectangleShape*>(polygon->get_shape());
    auto* circ = static_cast<CircleShape*>(circle->get_shape());
    auto  verts = world_vertices(polygon);
    float radius = circ->get_size().x;
    Vector2 center = circle->get_transform().position;

    Vector2 normal{};
    float   depth = 0.0f;

    if (Collision::intersect_circle_polygon(center, radius, verts, normal, depth))
        Collision::resolve_intersection(polygon, circle, normal, depth);
}

std::vector<Vector2> PhysicsEngine::world_vertices(RigidBody* body) const {
    auto* rect = static_cast<RectangleShape*>(body->get_shape());
    auto  local = rect->get_vertices();
    auto  xform = body->get_transform();

    std::vector<Vector2> result;
    result.reserve(local.size());

    for (const Vector2& v : local)
        result.push_back(xform.transform_point(v));

    return result;
}