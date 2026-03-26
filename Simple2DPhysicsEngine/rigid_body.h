#pragma once

#include "raylib.h"
#include "raymath.h"
#include "math.h"
#include <stdexcept>
#include <vector>

#include "myrandom.h"
#include "constants.h"
#include "transform.h"
#include "shape.h"
#include "circle_shape.h"
#include "rectangle_shape.h"
#include "polygon_shape.h"
#include "aabb.h"

#include "iostream"

class RigidBody {
private:
	Vector2 linear_velocity = Vector2Zero();
	float rotation = 0;
	float rotation_velocity = 0;
	float torque = 0;
	float inertia = 0;

	float density = 0;
	float mass = 0;
	float inv_mass = 0;
	float restitution = 0;
	float area = 0;

	bool is_static = false;

	Vector2 force = Vector2Zero();
	Vector2 gravity = { 0.f, 98.1f };

	MyTransform transform;

	Shape* shape;

public:
	float static_friction = 0.5;
	float dynamic_friction = 0.3f;
	float inv_inertia;

	RigidBody(Vector2 position, float rotation, float density, float mass, float restitution, float area,
		bool is_static, Shape* shape)
		: density(density), mass(mass), restitution(restitution), area(area),
		is_static(is_static), shape(shape) {
		transform = MyTransform(position, rotation);

		if (is_static) {
			inv_mass = 0;
			inv_inertia = 0;
			shape->color = RED;
		}
		else {
			inertia = get_inertia(shape);
			inv_inertia = 1 / inertia;
			inv_mass = 1 / mass;
		}
	}

	~RigidBody() {
		delete shape;
	}

	AABB get_aabb() {
		ShapeType type = shape->get_type();
		AABB bbox = AABB();

		switch (type) {
			case ShapeType::Circle: {
				float radius = static_cast<CircleShape*>(shape)->get_size().x;
				Vector2 lower = transform.position - Vector2{ radius, radius };
				Vector2 upper = transform.position + Vector2{ radius, radius };
				bbox = AABB(lower, upper);
				break;
			}
			case ShapeType::Polygon: {
				std::vector<Vector2> verts = static_cast<PolygonShape*>(shape)->get_vertices();
				float min_x = std::numeric_limits<float>::max();
				float min_y = std::numeric_limits<float>::max();;
				float max_x = std::numeric_limits<float>::min();;
				float max_y = std::numeric_limits<float>::min(); ;

				for (const auto& v : verts) {
					Vector2 transformed_v = transform.transform_point(v);
					min_x = std::min(min_x, transformed_v.x);
					min_y = std::min(min_y, transformed_v.y);
					max_x = std::max(max_x, transformed_v.x);
					max_y = std::max(max_y, transformed_v.y);
				}

				bbox = AABB(Vector2{ min_x, min_y }, Vector2{ max_x, max_y });
				break;
			}
			default: break;
		}

		return bbox;
	}

	inline ShapeType get_type() const {
		return shape->get_type();
	}

	inline Vector2 get_position() const {
		return transform.position;
	}

	Shape* get_shape() {
		return shape;
	}

	MyTransform get_transform() {
		return transform;
	}

	inline float get_restitution()const {
		return restitution;
	}

	inline Vector2 get_linear_velocity() const {
		return linear_velocity;
	}

	inline float get_mass() const {
		return mass;
	}

	inline float get_inverse_mass() const {
		return inv_mass;
	}

	inline bool get_is_static() const {
		return is_static;
	}

	inline float get_rotational_velocity() const {
		return rotation_velocity;
	}

	void set_linear_velocity(Vector2 v) {
		linear_velocity = v;
	}

	void set_rotational_velocity(float r) {
		rotation_velocity = r;
	}

	void rotate(float amount) {
		transform.angle += amount;
		transform.c = cos(transform.angle);
		transform.s = sin(transform.angle);
	}

	void move(Vector2 amount) {
		this->transform.position = Vector2Add(transform.position, amount);
	}

	void move_to(Vector2 position) {
		transform.position = position;
	}

	void step(float dt) {
		if (this->is_static) return;

		this->linear_velocity += gravity * dt;
		//std::cout << linear_velocity.x << " " << linear_velocity.y << std::endl;
		this->transform.position += this->linear_velocity * dt;

		this->transform.angle += rotation_velocity * dt;

		this->force = Vector2Zero();
		torque = 0.f;
	}

	void add_force(Vector2 force_amount) {
		this->force = force_amount;
	}

	static RigidBody* create_circle_body(float radius, Vector2 position, float density, bool is_static, float restituion) {

		float area = PI * radius * radius;

		if (area < MIN_BODY_SIZE) {
			throw std::runtime_error("Invalid size (too small)");
		}
		else if (area > MAX_BODY_SIZE) {
			throw std::runtime_error("Invalid size (too large)");
		}

		if (density < MIN_DENSITY) {
			throw std::runtime_error("Invalid density (too small)");
		}
		else if (density> MAX_DENSITY) {
			throw std::runtime_error("Invalid density (too large)");
		}

		restituion = Clamp(restituion, 0, 1);

		float mass = area * 1.0f * density;

		Shape* circle = new CircleShape(radius);
		RigidBody* body = new RigidBody(position,
										0,
										density,
										mass, 
										restituion,
										area, 
										is_static,
										circle);

		return body;
	}

	static RigidBody* create_rectange_body(float width, float height, Vector2 position, float rotation, float density, bool is_static, float restituion) {

		float area = width * height;

		if (area < MIN_BODY_SIZE) {
			throw std::runtime_error("Invalid size (too small)");
		}
		else if (area > MAX_BODY_SIZE) {
			throw std::runtime_error("Invalid size (too large)");
		}

		if (density < MIN_DENSITY) {
			throw std::runtime_error("Invalid density (too small)");
		}
		else if (density > MAX_DENSITY) {
			throw std::runtime_error("Invalid density (too large)");
		}

		restituion = Clamp(restituion, 0, 1);

		float mass = area * 1.0f * density;

		Shape* rectangle = new RectangleShape(width, height);
		RigidBody* body = new RigidBody(position,
			rotation,
			density,
			mass,
			restituion,
			area,
			is_static,
			rectangle);

		return body;
	}

	static RigidBody* create_polygon_body(const std::vector<Vector2>& vertices, Vector2 position, float rotation, float density, bool is_static, float restituion) {

		float area = compute_polygon_area(vertices); 

		if (area < MIN_BODY_SIZE) {
			throw std::runtime_error("Invalid size (too small)");
		}
		else if (area > MAX_BODY_SIZE) {
			throw std::runtime_error("Invalid size (too large)");
		}

		if (density < MIN_DENSITY) {
			throw std::runtime_error("Invalid density (too small)");
		}
		else if (density > MAX_DENSITY) {
			throw std::runtime_error("Invalid density (too large)");
		}

		restituion = Clamp(restituion, 0, 1);

		float mass = area * 1.0f * density;

		Shape* polygon = new PolygonShape(vertices);
		RigidBody* body = new RigidBody(position,
			rotation,
			density,
			mass,
			restituion,
			area,
			is_static,
			polygon);

		return body;
	}

private:
	float get_inertia(Shape* shape) {
		if (shape->get_type() == ShapeType::Circle) {
			float r = shape->get_size().x;
			return 1.f / 2.f * (mass * r * r);
		}
		else if (shape->get_type() == ShapeType::Polygon) {
			PolygonShape* polygon = static_cast<PolygonShape*>(shape);
			std::vector<Vector2> verts = polygon->get_vertices();

			return ComputePolygonInertia(verts, mass);
		}
		else {
			throw;
		}
	}

	float ComputePolygonInertia(const std::vector<Vector2>& vertices, float mass) {
		if (vertices.size() < 3) return 0.0f;

		float area = 0.0f;
		float inertia = 0.0f;

		for (size_t i = 0; i < vertices.size(); i++) {
			Vector2 p1 = vertices[i];
			Vector2 p2 = vertices[(i + 1) % vertices.size()];

			float cross = fabs(p1.x * p2.y - p2.x * p1.y);
			float triangleArea = 0.5f * cross;
			area += triangleArea;

			float intx2 = (p1.x * p1.x + p1.x * p2.x + p2.x * p2.x);
			float inty2 = (p1.y * p1.y + p1.y * p2.y + p2.y * p2.y);

			inertia += (cross * (intx2 + inty2));
		}

		float density = mass / area;
		inertia = (density / 12.0f) * inertia;

		return inertia;
	}

	static float compute_polygon_area(const std::vector<Vector2>& verts) {
		float area = 0.0f;
		for (size_t i = 0; i < verts.size(); i++) {
			Vector2 p1 = verts[i];
			Vector2 p2 = verts[(i + 1) % verts.size()];
			area += (p1.x * p2.y - p2.x * p1.y);
		}
		return fabs(area) * 0.5f;
	}
};
