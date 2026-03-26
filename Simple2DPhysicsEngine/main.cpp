#include "raylib.h"
#include "physics_engine.h"
#include "myrandom.h"
#include <chrono>
#include <iostream>

#include <vector>
#include <string>
#include "rlImgui.h"
#include "imgui.h"

void draw_body_transform(const std::vector<RigidBody*>& bodies) {
    for (size_t i = 0; i < bodies.size(); i++) {
        RigidBody* body = bodies[i];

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

        DrawLine(pos.x - 5.f, pos.y, pos.x + 5.f, pos.y, GREEN);
        DrawLine(pos.x, pos.y - 5.f, pos.x, pos.y + 5.f, GREEN);

        std::string text =
            "P(" + std::to_string((int)pos.x) + ", " + std::to_string((int)pos.y) + ") " +
            "A:" + std::to_string((int)angle_deg);

        DrawText(text.c_str(), pos.x + 10.f, pos.y - 10.f, 10, BLACK);
    }
}

static void spawn_random_object(PhysicsEngine& engine, Vector2 position) {
    Vector2 mouse = position;
    int choice = Random::range(0, 2);

    switch (choice) {
    case 0:
        engine.add_circle(mouse, Random::range(10.f, 40.f),false);
        break;
    case 1:
        engine.add_rectangle(mouse, { Random::range(20.f, 80.f), Random::range(20.f, 80.f)}, 0, false);
        break;
    case 2:
        engine.add_polygon(mouse, {
            {-20.0f, -30.0f},
            {-60.0f,  20.0f},
            {-20.0f,  40.0f},
            { 40.0f,  20.0f},
            { 20.0f, -40.0f},
            }, 0, false);
        break;
    }
}

static void draw_hud(const PhysicsEngine& engine) {
    DrawText(TextFormat("FPS: %i", GetFPS()), 10, 10, 20, DARKGRAY);
    DrawText(TextFormat("Frame time: %.2f ms", GetFrameTime() * 1000), 10, 30, 20, DARKGRAY);
    DrawText(TextFormat("Bodies: %d", engine.body_count()), 10, 50, 20, DARKGRAY);
}

int main() {
    InitWindow(WINDOW_WIDTH, WINDOW_HEIGHT, "Simple 2D Physics Engine");
    SetTargetFPS(60);
    rlImGuiSetup(true);

    float spawn_delay = 0.1f;
    auto t0 = std::chrono::high_resolution_clock::now();
    PhysicsEngine engine;

    engine.add_rectangle({ 500, 800 }, { 1000, 20 }, 0, true);
    engine.add_rectangle({ 200, 400 }, { 400, 20 }, PI/6, true);
    engine.add_rectangle({ 800, 200 }, { 400, 20 }, -PI / 6, true);

    auto t1 = std::chrono::high_resolution_clock::now();
    std::cout << "Init: "
        << std::chrono::duration<double, std::milli>(t1 - t0).count()
        << " ms\n";

    bool show_contact_point = false;
    bool show_aabb = false;
    bool show_transform = false;
    bool use_quad_tree = true;

    while (!WindowShouldClose()) {

        spawn_delay -= GetFrameTime();
        if (IsMouseButtonDown(MOUSE_BUTTON_LEFT) && !ImGui::GetIO().WantCaptureMouse && spawn_delay <= 0) {
            spawn_random_object(engine, GetMousePosition());
            spawn_delay = 0.1f;
        }

        engine.update(GetFrameTime(), 12, use_quad_tree);

        BeginDrawing();                   
        ClearBackground(RAYWHITE);
        engine.draw(show_aabb, show_contact_point, show_transform);
        draw_hud(engine);

        rlImGuiBegin();
        ImGui::Begin("Simulation Control");
        ImGui::Text("2D Physics Simulation");
        ImGui::Text("Click on screen to add more objects");
        ImGui::Checkbox("Show AABB", &show_aabb);
        ImGui::Checkbox("Show Contact Points", &show_contact_point);
        ImGui::Checkbox("Show Transform Info", &show_transform);
        ImGui::Checkbox("Use Quad Tree", &use_quad_tree);
        
        ImGui::End();
        rlImGuiEnd();
        EndDrawing();
    }

    CloseWindow();
    return 0;
}