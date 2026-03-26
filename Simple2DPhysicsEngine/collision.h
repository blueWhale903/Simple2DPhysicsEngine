#pragma once

#include "rigid_body.h"
#include "helper.h"
#include <limits>

class Collision {
public:

	Collision() {}

	static void find_contact_point(Vector2 center_a, Vector2 center_b, float radius_a, Vector2& contact_point) {
		Vector2 dir = Vector2Normalize(center_b - center_a);
		contact_point = center_a + dir * radius_a;
	}

	static void find_contact_point(const std::vector<Vector2>& vertices, Vector2 circle_center, Vector2& contact_point) {
		float min_dist = std::numeric_limits<float>::max();
		for (size_t i = 0; i < vertices.size(); i++) {
			Vector2 a = vertices[i];
			Vector2 b = vertices[(i + 1) % vertices.size()];
			Vector2 closest_point = closest_point_on_segment(circle_center, a, b);
			
			float d = Vector2Distance(closest_point, circle_center);
			if (d < min_dist) {
				min_dist = d;
				contact_point = closest_point;
			}
		}
	}

	static void find_contact_point(const std::vector<Vector2>& v_a, const std::vector<Vector2>& v_b,
								   Vector2& contact_point1, Vector2& contact_point2, size_t& contact_count) {
		float min_dist = std::numeric_limits<float>::max();

		for (size_t i = 0; i < v_a.size(); i++) {
			Vector2 point = v_a[i];
			for (size_t j = 0; j < v_b.size(); j++) {
				Vector2 a = v_b[j];
				Vector2 b = v_b[(j + 1) % v_b.size()];
				Vector2 closest_point = closest_point_on_segment(point, a, b);

				float d = Vector2Distance(closest_point, point);
				if (d < min_dist) {
					min_dist = d;
					contact_point1 = closest_point;
					contact_count = 1;
				}
				else if (fabs(d - min_dist) <= 1e-5) {
					if (Vector2Distance(closest_point, contact_point1) > EPSILON) {
						contact_point2 = closest_point;
						contact_count = 2;
					}
				}
			}
		}

		for (size_t i = 0; i < v_b.size(); i++) {
			Vector2 point = v_b[i];
			for (size_t j = 0; j < v_a.size(); j++) {
				Vector2 a = v_a[j];
				Vector2 b = v_a[(j + 1) % v_a.size()];
				Vector2 closest_point = closest_point_on_segment(point, a, b);

				float d = Vector2Distance(closest_point, point);
				if (d < min_dist) {
					min_dist = d;
					contact_point1 = closest_point;
					contact_count = 1;
				}
				else if (fabs(d - min_dist) <= EPSILON) {
					if (Vector2Distance(closest_point, contact_point1) > EPSILON) {
						contact_point2 = closest_point;
						contact_count = 2;
					}
				}
			}
		}
	}

	static void resolve_intersection(RigidBody* body_a, RigidBody* body_b, const Vector2& normal, float depth) {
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
		Vector2 relative_velocity = body_b->get_linear_velocity() - body_a->get_linear_velocity();

		if (Vector2DotProduct(normal, relative_velocity) > 0) {
			return;
		}

		float rest_threshold = Vector2Length(Vector2{0, 98.1}) * GetFrameTime() * 2.0f;
		float e = std::min(body_a->get_restitution(), body_b->get_restitution());
		if (Vector2DotProduct(normal, relative_velocity) > rest_threshold) {
			e = 0;
		}

		float j = -(1.f + e) * Vector2DotProduct(relative_velocity, normal);
		float total_inv_mass = body_a->get_inverse_mass() + body_b->get_inverse_mass();
		if (total_inv_mass > 0) {
			j /= total_inv_mass;
		}
		else {
			return; 
		}

		Vector2 velocity_a = body_a->get_linear_velocity() - normal * j * body_a->get_inverse_mass();
		Vector2 velocity_b = body_b->get_linear_velocity() + normal * j * body_b->get_inverse_mass();

		body_a->set_linear_velocity(velocity_a);
		body_b->set_linear_velocity(velocity_b);
	}

	static bool interesect_circle(RigidBody* body_a, RigidBody* body_b, Vector2& normal, float& depth) {
		float total_radius = body_a->get_shape()->get_size().x + body_b->get_shape()->get_size().x;

		float distance = Vector2Distance(body_a->get_position(), body_b->get_position());

		normal = Vector2Normalize(Vector2Subtract(body_b->get_position(), body_a->get_position()));
		depth = total_radius - distance;

		return total_radius > distance;
	}

	static std::vector<Vector2> get_edge_normals(const std::vector<Vector2>& world_vertices) {
		std::vector<Vector2> normals;
		normals.resize(world_vertices.size());

		for (int i = 0; i < world_vertices.size(); i++) {
			Vector2 v0 = world_vertices[i];
			Vector2 v1 = world_vertices[(i + 1) % world_vertices.size()];

			Vector2 edge = Vector2Normalize(Vector2Subtract(v1, v0));
			normals[i] = Vector2{ -edge.y, edge.x };
		}

		return normals;
	}

	static Projection project_vertices(const Vector2& axis, const std::vector<Vector2>& vertices) {
		float min = Vector2DotProduct(axis, vertices[0]);
		float max = min;

		for (int i = 0; i < vertices.size(); i++) {
			float p = Vector2DotProduct(axis, vertices[i]);
			if (p < min) min = p;
			else if (p > max) max = p;
		}

		Projection projection = Projection(min, max);

		return projection;
	}

	static Projection project_circle(const Vector2& axis, const Vector2& center, float radius) {
		Vector2 normalized_axis = Vector2Normalize(axis);
		float p = Vector2DotProduct(axis, center);

		float min = p - radius;
		float max = p + radius;

		Projection projection = Projection(min, max);

		return projection;
	}

	static bool intersect_polygon(const std::vector<Vector2>& vertices_a, const std::vector<Vector2>& vertices_b,
								  Vector2& normal, float& amount) {
		std::vector<Vector2> axes_a = get_edge_normals(vertices_a);
		std::vector<Vector2> axes_b = get_edge_normals(vertices_b);
		size_t nVertices_a = vertices_a.size();
		size_t nVertices_b = vertices_b.size();

		float min_overlap = std::numeric_limits<float>::max();
		Vector2 overlap_axis = axes_a[0];

		for (int i = 0; i < nVertices_a; i++) {
			Projection p1 = project_vertices(axes_a[i], vertices_a);
			Projection p2 = project_vertices(axes_a[i], vertices_b);

			float overlap = p1.overlap(p2);
			if (overlap == 0) {
				return false;
			}
			else {
				if (overlap < min_overlap) {
					min_overlap = overlap;
					overlap_axis = axes_a[i];
				}
			}
		}

		for (int i = 0; i < nVertices_b; i++) {
			Projection p1 = project_vertices(axes_b[i], vertices_a);
			Projection p2 = project_vertices(axes_b[i], vertices_b);
			
			float overlap = p1.overlap(p2);
			if (overlap == 0) {
				return false;
			}
			else {
				if (overlap < min_overlap) {
					min_overlap = overlap;
					overlap_axis = axes_b[i];
				}
			}
		}

		amount = min_overlap;
		normal = Vector2Normalize(overlap_axis);

		Vector2 center_a = get_mean_center(vertices_a, nVertices_a);
		Vector2 center_b = get_mean_center(vertices_b, nVertices_b);

		Vector2 direction = Vector2Subtract(center_b, center_a);

		if (Vector2DotProduct(direction, normal) < 0) {
			normal = Vector2Scale(normal, -1);
		}

		return true;
	}

	static bool intersect_circle_polygon(const Vector2& circle_center, float circle_radius,
		const std::vector<Vector2>& vertices,
		Vector2& normal, float& amount)
	{
		size_t nVertices = vertices.size();
		std::vector<Vector2> axes_a = get_edge_normals(vertices);
		Vector2 axis_b = Vector2Normalize(Vector2Subtract(vertices[0], circle_center));
		float min_distance = Vector2Distance(circle_center, vertices[0]);
		for (int i = 1; i < nVertices; i++) {
			float d = Vector2Distance(circle_center, vertices[i]);
			if (d < min_distance) {
				min_distance = d;
				axis_b = Vector2Subtract(vertices[i], circle_center);
			}
		}
		axis_b = Vector2Normalize(axis_b);


		float min_overlap = std::numeric_limits<float>::max();
		Vector2 overlap_axis = axes_a[0];

		for (int i = 0; i < nVertices; i++) {
			Projection p1 = project_vertices(axes_a[i], vertices);
			Projection p2 = project_circle(axes_a[i], circle_center, circle_radius);

			float overlap = p1.overlap(p2);
			if (overlap == 0) {
				return false;
			}
			else {
				if (overlap < min_overlap) {
					min_overlap = overlap;
					overlap_axis = axes_a[i];
				}
			}
		}

		Projection p1 = project_vertices(axis_b, vertices);
		Projection p2 = project_circle(axis_b, circle_center, circle_radius);

		float overlap = p1.overlap(p2);
		if (overlap == 0) {
			return false;
		}
		else {
			if (overlap < min_overlap) {
				min_overlap = overlap;
				overlap_axis = axis_b;
			}
		}

		amount = min_overlap;
		normal = Vector2Normalize(overlap_axis);
		Vector2 polygon_center = get_mean_center(vertices, nVertices);
		Vector2 direction = Vector2Subtract(circle_center, polygon_center);

		if (Vector2DotProduct(direction, normal) < 0) {
			normal = Vector2Scale(normal, -1);
		}

		return true;
	}

	static Vector2 get_mean_center(const std::vector<Vector2>& vertices, size_t n) {
		float sum_x = 0;
		float sum_y = 0;

		for (int i = 0; i < n; i++) {
			sum_x += vertices[i].x;
			sum_y += vertices[i].y;
		}

		return Vector2{ sum_x / n, sum_y / n };
	}

};