#pragma once
#include <vector>

// Jos Stam, "Stable Fluids" / "Real-Time Fluid Dynamics for Games".
// Units: one grid cell = 1 length unit, velocity in cells per second.
//
// Every field is (w+2) x (h+2): interior cells are 1..w, 1..h, plus a one-cell border.
// fillBorder() is the only code that writes the border. Today it applies solid walls;
// in the networked version it becomes the halo exchange with neighbouring tiles.
struct Fluid
{
    // Which field a border fill is for: walls reflect the velocity component
    // that points into them and copy everything else.
    enum class Field { Scalar, U, V };
    enum class Solver { Jacobi, RedBlack, GaussSeidel };

    unsigned int w, h;

    float viscosity = 0.0f;   // velocity diffusion, cells^2 / s
    float diffusion = 0.0f;   // dye diffusion, cells^2 / s
    float dyeFade   = 0.0f;   // fraction of dye lost per second
    unsigned int iterations = 40;   // sweeps per linear solve

    std::vector<float> dye, dyePrev;
    std::vector<float> u, v, uPrev, vPrev;
    std::vector<float> p, div;   // projection scratch: pressure and divergence

    // Jacobi's second buffer. mutable: it's workspace, not part of the fluid's state,
    // so the const linearSolve() may write it.
    mutable std::vector<float> scratch;

    Solver solver;

    Fluid(unsigned int p_w, unsigned int p_h, Solver p_solver = Solver::Jacobi);

    unsigned int IX(unsigned int x, unsigned int y) const { return y * (w+2) + x; }

    float& at(unsigned int x, unsigned int y) { return dye[IX(x, y)]; };

    // Advance the simulation by dt seconds. Write forces and dye into u, v, dye first.
    void step(float dt);

    // Maximum |divergence| over the interior, for testing. Projection reduces it but doesn't
    // reach 0: the central-difference divergence used here doesn't exactly match the 5-point
    // Laplacian the pressure solve inverts, so a small residual is expected.
    float maxDivergence() const;

private:
    void fillBorder(Field f, std::vector<float>& x) const;
    void linearSolve(Field f, std::vector<float>& x, const std::vector<float>& x0, float a, float c) const;
    void diffuse(Field f, std::vector<float>& x, const std::vector<float>& x0, float k, float dt) const;
    void advect(Field f, std::vector<float>& dst, const std::vector<float>& src,
                const std::vector<float>& velU, const std::vector<float>& velV, float dt) const;
    float sample(const std::vector<float>& src, unsigned int i0, unsigned int j0,
                 float s0, float s1, float t0, float t1) const;
    void advectVel(Field fU, Field fV, std::vector<float>& dstU, std::vector<float>& dstV,
                   const std::vector<float>& srcU, const std::vector<float>& srcV, float dt) const;
    void project();
};
