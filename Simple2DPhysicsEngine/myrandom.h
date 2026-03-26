#pragma once

#include <random>

struct Random {
    static std::mt19937& engine() {
        static std::mt19937 rng(std::random_device{}());
        return rng;
    }

    static float range(float min, float max) {
        return std::uniform_real_distribution<float>(min, max)(engine());
    }

    static int range(int min, int max) {
        return std::uniform_int_distribution<int>(min, max)(engine());
    }

    static float value() { return range(0.0f, 1.0f); }  // [0, 1]
};
