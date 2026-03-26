#pragma once

#include <memory>
#include <vector>
#include <stack>

#include "raylib.h"
#include "rigid_body.h"
#include "AABB.h"
#include "debug.h"

class QuadTree : public std::enable_shared_from_this<QuadTree> {
private:
    std::shared_ptr<QuadTree> topleft;
    std::shared_ptr<QuadTree> topright;
    std::shared_ptr<QuadTree> bottomleft;
    std::shared_ptr<QuadTree> bottomright;

    int threshold = 4;

    bool is_divided = false;

public:
    AABB box;
    std::vector<RigidBody*> list;

    QuadTree(Vector2 p, Vector2 s) {
        list.reserve(threshold);
        box = AABB(p, p+s);
        topleft = nullptr;
        topright = nullptr;
        bottomleft = nullptr;
        bottomright = nullptr;
    }

    void insert(RigidBody* body) {
        if (list.size() < threshold) {
            list.push_back(body);
            return;
        }

        if (!is_divided) {
            divide();
            is_divided = true;
        }

        Vector2 position = body->get_position();
        if (topleft->box.contains(position)) {
            topleft->insert(body);
        }
        else if (topright->box.contains(position)) {
            topright->insert(body);
        }
        else if (bottomleft->box.contains(position)) {
            bottomleft->insert(body);
        }
        else {
            bottomright->insert(body);
        }
    }

    void divide() {
        Vector2 lower = box.get_lower();
        Vector2 upper = box.get_upper();

        Vector2 size = {
            upper.x - lower.x,
            upper.y - lower.y
        };

        Vector2 half = Vector2Scale(size, 0.5f);

        Vector2 mid = Vector2Add(lower, half);

        topleft = std::make_shared<QuadTree>(lower, half);

        topright = std::make_shared<QuadTree>(
            Vector2{ mid.x, lower.y }, half
        );

        bottomleft = std::make_shared<QuadTree>(
            Vector2{ lower.x, mid.y }, half
        );

        bottomright = std::make_shared<QuadTree>(mid, half);
    }

    void show(bool box_draw = false) {
        DrawAABB(box);

        //for (int i = 0; i < list.size(); i++) {
        //    list[i]->show();
        //}

        if (is_divided) {
            topleft->show(box_draw);
            topright->show(box_draw);
            bottomleft->show(box_draw);
            bottomright->show(box_draw);
        }
    }

    void query(AABB range, std::vector<RigidBody*>& found) {
        std::stack<std::shared_ptr<QuadTree>> stack;
        stack.push(shared_from_this());

        while (!stack.empty()) {
            std::shared_ptr<QuadTree> current = stack.top();
            stack.pop();

            if (current->box.intersects(range)) {
                for (int i = 0; i < current->list.size(); i++) {
                    if (range.intersects(current->list[i]->get_aabb())) {
                        found.push_back(current->list[i]);
                    }
                }

                if (current->is_divided) {
                    stack.push(current->topleft);
                    stack.push(current->topright);
                    stack.push(current->bottomleft);
                    stack.push(current->bottomright);
                }
            }
        }
    }
};