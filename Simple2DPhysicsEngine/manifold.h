#pragma once

#include "raylib.h"
#include "rigid_body.h"

struct Manifold {
	RigidBody* body_a;
	RigidBody* body_b;
	Vector2 normal;
	float depth;
	Vector2 contact1;
	Vector2 contact2;
	size_t contact_count;

	Manifold() = default;

	Manifold(
		RigidBody* body_a, RigidBody* body_b,
		Vector2 normal, float depth,
		Vector2 contact1, Vector2 contact2,
		size_t contact_count
	) : body_a(body_a), body_b(body_b), normal(normal), depth(depth),
		contact1(contact1), contact2(contact2), contact_count(contact_count)
	{

	}

	void flip() {
		RigidBody* t = body_a;
		body_a = body_b;
		body_b = t;

		normal = Vector2Negate(normal);
	}
};