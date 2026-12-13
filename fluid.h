#pragma once
#include <functional>
#include <vector>
#include "threadpool.h"

// Jos Stam, "Stable Fluids" / "Real-Time Fluid Dynamics for Games".
// Units: one grid cell = 1 length unit, velocity in cells per second.
//
// Two grids covering the same area:
//   velocity grid: u, v, p, div are (w+2) x (h+2), interior 1..w, 1..h, indexed with IX().
//   dye grid:      dye is (dw+2) x (dh+2) with dw = dyeScale*w, dh = dyeScale*h, indexed with IXd().
// dyeScale = 1 is a single grid. dyeScale = 2 runs the expensive velocity/pressure work on a
// quarter of the cells while the dye (what you see) stays at full resolution.
// Each grid has a one-cell border. fillBorder() is the only code that writes it. Today it applies
// solid walls; in the networked version it becomes the halo exchange with neighbouring tiles.
struct Fluid
{
    // Which field a border fill is for: walls reflect the velocity component
    // that points into them and copy everything else.
    enum class Field { Scalar, U, V };
    enum class Solver { Jacobi, RedBlack, GaussSeidel };

    unsigned int w, h;          // velocity grid
    unsigned int dyeScale;      // dye cells per velocity cell, in each direction
    unsigned int dw, dh;        // dye grid

    float viscosity = 0.0f;   // velocity diffusion, cells^2 / s
    float diffusion = 0.0f;   // dye diffusion, cells^2 / s
    float dyeFade   = 0.0f;   // fraction of dye lost per second
    unsigned int iterations = 40;   // sweeps per linear solve

    std::vector<float> dye, dyePrev;   // dye grid
    std::vector<float> u, v, uPrev, vPrev;
    std::vector<float> p, div;   // projection scratch: pressure and divergence

    // Jacobi's second buffer. mutable: it's workspace, not part of the fluid's state,
    // so the const linearSolve() may write it.
    mutable std::vector<float> scratch;

    Solver solver;

    // p_w x p_h is the velocity grid; the dye grid is dyeScale times finer.
    Fluid(unsigned int p_w, unsigned int p_h, unsigned int p_dyeScale = 1,
          Solver p_solver = Solver::Jacobi);

    unsigned int IX(unsigned int x, unsigned int y) const { return y * (w+2) + x; }    // velocity grid
    unsigned int IXd(unsigned int x, unsigned int y) const { return y * (dw+2) + x; }  // dye grid

    float& at(unsigned int x, unsigned int y) { return dye[IXd(x, y)]; };   // dye grid coordinates

    void step(float dt);

    // Mouse/brush input: soft splats (exp(-d^2/r^2), cut off at 2r). pushVelocity steers velocity toward
    // (vx, vy), so overlapping splats can't stack; strength (0..1] scales how hard it steers.
    // addDye adds dye, approaching 1 smoothly. Positions in grid cells.
    void pushVelocity(float x, float y, float vx, float vy, float radius, float strength = 1.0f);
    void addDye(float x, float y, float amount, float radius);

    // Velocity at any point of the velocity grid (bilinear), clamped to the interior. For tracking things
    // that ride the flow, like a grabbed blob.
    void velocityAt(float x, float y, float& vx, float& vy) const;

    // Runs job(first, last) over velocity-grid rows 1..h on the fluid's thread pool, for passes
    // outside the solver (e.g. ambient forces). The job must only write its own rows.
    void forVelocityRows(const std::function<void(unsigned int, unsigned int)>& job) const;

    // Maximum |divergence| over the interior, for testing. Projection reduces it but doesn't
    // reach 0: the central-difference divergence used here doesn't exactly match the 5-point
    // Laplacian the pressure solve inverts, so a small residual is expected.
    float maxDivergence() const;

private:
    // Created once with the Fluid; workers sleep between jobs. mutable: like scratch, it's machinery,
    // not fluid state, so const solver passes may use it. Makes Fluid non-copyable.
    mutable ThreadPool threadpool;
    void fillBorder(Field f, std::vector<float>& x) const { fillBorder(f, x, w, h); }
    void fillBorder(Field f, std::vector<float>& x, unsigned int gw, unsigned int gh) const;
    void linearSolve(Field f, std::vector<float>& x, const std::vector<float>& x0, float a, float c) const;
    void diffuse(Field f, std::vector<float>& x, const std::vector<float>& x0, float k, float dt) const;
    static float sample(const std::vector<float>& src, unsigned int stride, unsigned int i0, unsigned int j0,
                        float s0, float s1, float t0, float t1);
    void advectDye(float dt);
    void advectVel(Field fU, Field fV, std::vector<float>& dstU, std::vector<float>& dstV,
                   const std::vector<float>& srcU, const std::vector<float>& srcV, float dt) const;
    void project();
};
