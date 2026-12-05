#include <algorithm>
#include <cmath>
#include <utility>

#include "fluid.h"

Fluid::Fluid(unsigned int p_w, unsigned int p_h, Solver p_solver)
: w(p_w), h(p_h)
, dye((w+2)*(h+2)), dyePrev((w+2)*(h+2))
, u((w+2)*(h+2)), v((w+2)*(h+2)), uPrev((w+2)*(h+2)), vPrev((w+2)*(h+2))
, p((w+2)*(h+2)), div((w+2)*(h+2))
, scratch((w+2)*(h+2))
, solver(p_solver)
{
}

void Fluid::step(float dt)
{
    // Velocity: diffuse, project, advect along itself, project again.
    // The first project gives advection a divergence-free field to trace through;
    // the second removes the divergence that advection itself introduces.
    if (viscosity > 0)
    {
        std::swap(u, uPrev);
        std::swap(v, vPrev);
        diffuse(Field::U, u, uPrev, viscosity, dt);
        diffuse(Field::V, v, vPrev, viscosity, dt);
    }
    project();

    std::swap(u, uPrev);
    std::swap(v, vPrev);
    advectVel(Field::U, Field::V, u, v, uPrev, vPrev, dt);
    project();

    // Dye: diffuse, then carry it along the final velocity.
    if (diffusion > 0)
    {
        std::swap(dye, dyePrev);
        diffuse(Field::Scalar, dye, dyePrev, diffusion, dt);
    }
    std::swap(dye, dyePrev);
    advect(Field::Scalar, dye, dyePrev, u, v, dt);

    if (dyeFade > 0)
    {
        const float keep = 1.0f / (1.0f + dyeFade * dt);
        for (float& d : dye) d *= keep;
    }
}

// Solid walls. Each border cell copies its interior neighbour, except that the velocity
// component pointing into a wall is negated, so the wall sees zero flow through it.
void Fluid::fillBorder(Field f, std::vector<float>& x) const
{
    const float sx = (f == Field::U) ? -1.0f : 1.0f;   // left and right walls
    const float sy = (f == Field::V) ? -1.0f : 1.0f;   // top and bottom walls

    for (unsigned int i = 1; i <= w; i++)
    {
        x[IX(i, 0)]     = sy * x[IX(i, 1)];
        x[IX(i, h + 1)] = sy * x[IX(i, h)];
    }
    for (unsigned int j = 1; j <= h; j++)
    {
        x[IX(0, j)]     = sx * x[IX(1, j)];
        x[IX(w + 1, j)] = sx * x[IX(w, j)];
    }

    x[IX(0, 0)]         = 0.5f * (x[IX(1, 0)]     + x[IX(0, 1)]);
    x[IX(0, h + 1)]     = 0.5f * (x[IX(1, h + 1)] + x[IX(0, h)]);
    x[IX(w + 1, 0)]     = 0.5f * (x[IX(w, 0)]     + x[IX(w + 1, 1)]);
    x[IX(w + 1, h + 1)] = 0.5f * (x[IX(w, h + 1)] + x[IX(w + 1, h)]);
}

// Solves  c * x[i,j] - a * (sum of 4 neighbours of x) = x0[i,j]  by Gauss-Seidel:
// sweep the grid repeatedly, updating each cell from its neighbours' latest values.
// In-place updates converge faster than Jacobi but make each cell depend on cells
// updated earlier in the same sweep; that ordering matters once this runs on
// threads or across tiles (red-black ordering or Jacobi remove it).
void Fluid::linearSolve(Field f, std::vector<float>& x, const std::vector<float>& x0, float a, float c) const
{
    const float invC = 1.0f / c;
    for (unsigned int k = 0; k < iterations; k++)
    {
        if (solver == Solver::RedBlack)
        {
            // Checkerboard: a cell's 4 neighbours are all the other colour, so every cell
            // in one colour pass is independent of the others in that pass (no chain).
            // The second colour then reads the first colour's fresh values.
            for (unsigned int colour = 0; colour < 2; colour++)
                for (unsigned int j = 1; j <= h; j++)
                    for (unsigned int i = 1 + ((j + colour) & 1); i <= w; i += 2)
                        x[IX(i, j)] = invC * x0[IX(i, j)] + a * invC * (
                                        x[IX(i - 1, j)] + x[IX(i + 1, j)]
                                      + x[IX(i, j - 1)] + x[IX(i, j + 1)]);
        }
        else if (solver == Solver::GaussSeidel)
        {
            for (unsigned int j = 1; j <= h; j++)
                for (unsigned int i = 1; i <= w; i++)
                    x[IX(i, j)] = (invC*x0[IX(i, j)] + a * invC * (
                                    x[IX(i + 1, j)] + x[IX(i, j - 1)] + x[IX(i, j + 1)])
                                    + a * invC * x[IX(i - 1, j)]);
        }
        else
        {
            // Jacobi: read only the previous sweep (x), write the new one (scratch). No cell reads a
            // value written in this sweep, so every cell is independent and the loop can vectorize.
            for (unsigned int j = 1; j <= h; j++)
                for (unsigned int i = 1; i <= w; i++)
                    scratch[IX(i,j)] = invC * x0[IX(i, j)] + a * invC * (
                                        x[IX(i - 1, j)] + x[IX(i + 1, j)]
                                      + x[IX(i, j - 1)] + x[IX(i, j + 1)]);
            std::swap(x, scratch); 
        }
        fillBorder(f, x);
    }
}

// Implicit diffusion: find the field that, diffused backwards by dt, gives x0.
// Solving backwards is what keeps it stable for any k * dt.
void Fluid::diffuse(Field f, std::vector<float>& x, const std::vector<float>& x0, float k, float dt) const
{
    const float a = dt * k;
    linearSolve(f, x, x0, a, 1 + 4 * a);
}

// Bilinear blend of the 4 cells around a back-traced point: (i0, j0) is the cell below-left,
// s0/s1 and t0/t1 are the x and y weights. Shared by advect() and advectVel().
float Fluid::sample(const std::vector<float>& src, unsigned int i0, unsigned int j0,
                    float s0, float s1, float t0, float t1) const
{
    const unsigned int i1 = i0 + 1, j1 = j0 + 1;
    return s0 * (t0 * src[IX(i0, j0)] + t1 * src[IX(i0, j1)])
         + s1 * (t0 * src[IX(i1, j0)] + t1 * src[IX(i1, j1)]);
}

// Semi-Lagrangian advection: each interior cell traces back along (velU, velV)
// to where its fluid was dt seconds ago, and bilinearly samples src there.
void Fluid::advect(Field f, std::vector<float>& dst, const std::vector<float>& src,
                   const std::vector<float>& velU, const std::vector<float>& velV, float dt) const
{
    // Keeps i0..i1 inside 0..w+1 (and j0..j1 inside 0..h+1), border included.
    const float maxX = w + 0.5f;
    const float maxY = h + 0.5f;

    for (unsigned int y = 1; y <= h; y++)
        for (unsigned int x = 1; x <= w; x++)
        {
            const float px = std::clamp(x - dt * velU[IX(x, y)], 0.5f, maxX);
            const float py = std::clamp(y - dt * velV[IX(x, y)], 0.5f, maxY);

            // px, py >= 0.5, so truncating to unsigned is floor.
            const unsigned int i0 = static_cast<unsigned int>(px);
            const unsigned int j0 = static_cast<unsigned int>(py);

            const float s1 = px - i0, s0 = 1 - s1;
            const float t1 = py - j0, t0 = 1 - t1;

            dst[IX(x, y)] = sample(src, i0, j0, s0, s1, t0, t1);
        }
    fillBorder(f, dst);
}

// Velocity advects itself, so u and v trace back through the same field: do the back-trace
// once per cell and sample both components with the same weights, instead of two advect() calls.
void Fluid::advectVel(Field fU, Field fV, std::vector<float>& dstU, std::vector<float>& dstV,
                    const std::vector<float>& srcU, const std::vector<float>& srcV, float dt) const
{
    // Keeps i0..i1 inside 0..w+1 (and j0..j1 inside 0..h+1), border included.
    const float maxX = w + 0.5f;
    const float maxY = h + 0.5f;

    for (unsigned int y = 1; y <= h; y++)
        for (unsigned int x = 1; x <= w; x++)
        {
            const float px = std::clamp(x - dt * srcU[IX(x, y)], 0.5f, maxX);
            const float py = std::clamp(y - dt * srcV[IX(x, y)], 0.5f, maxY);

            // px, py >= 0.5, so truncating to unsigned is floor.
            const unsigned int i0 = static_cast<unsigned int>(px);
            const unsigned int j0 = static_cast<unsigned int>(py);

            const float s1 = px - i0, s0 = 1 - s1;
            const float t1 = py - j0, t0 = 1 - t1;

            dstU[IX(x, y)] = sample(srcU, i0, j0, s0, s1, t0, t1);
            dstV[IX(x, y)] = sample(srcV, i0, j0, s0, s1, t0, t1);
        }
    fillBorder(fU, dstU);
    fillBorder(fV, dstV);
}

// Make (u, v) divergence-free (incompressible), in three steps:
//   1. measure divergence: how much more flows out of each cell than in
//   2. solve for a pressure p whose Laplacian equals that divergence (Poisson equation)
//   3. subtract the pressure gradient from the velocity
// What's left has no sources or sinks, so the fluid swirls instead of compressing.
void Fluid::project()
{
    for (unsigned int y = 1; y <= h; y++)
        for (unsigned int x = 1; x <= w; x++)
        {
            div[IX(x, y)] = -0.5f * (u[IX(x + 1, y)] - u[IX(x - 1, y)]
                                   + v[IX(x, y + 1)] - v[IX(x, y - 1)]);
            p[IX(x, y)] = 0;
        }
    fillBorder(Field::Scalar, div);
    fillBorder(Field::Scalar, p);

    linearSolve(Field::Scalar, p, div, 1, 4);

    for (unsigned int y = 1; y <= h; y++)
        for (unsigned int x = 1; x <= w; x++)
        {
            u[IX(x, y)] -= 0.5f * (p[IX(x + 1, y)] - p[IX(x - 1, y)]);
            v[IX(x, y)] -= 0.5f * (p[IX(x, y + 1)] - p[IX(x, y - 1)]);
        }
    fillBorder(Field::U, u);
    fillBorder(Field::V, v);
}

float Fluid::maxDivergence() const
{
    float m = 0;
    for (unsigned int y = 1; y <= h; y++)
        for (unsigned int x = 1; x <= w; x++)
            m = std::max(m, std::abs(0.5f * (u[IX(x + 1, y)] - u[IX(x - 1, y)]
                                           + v[IX(x, y + 1)] - v[IX(x, y - 1)])));
    return m;
}
