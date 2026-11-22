#pragma once
#include <vector>

struct Grid
{
    unsigned int w, h;
    std::vector<float> dye;

    Grid(unsigned int p_w, unsigned int p_h) : w(p_w), h(p_h), dye(w * h) {};

    float& at(unsigned int x, unsigned int y) { return dye[y * w + x]; };
};