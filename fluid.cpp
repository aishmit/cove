#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <thread>
#include <utility>
#include <vector>

#include "fluid.h"

namespace
{
unsigned int threadCount()
{
    static const unsigned int n = []
    {
        if (const char* env = std::getenv("COVE_THREADS"))
            if (const int v = std::atoi(env); v > 0)
                return static_cast<unsigned int>(v);
        return std::max(1u, std::thread::hardware_concurrency());
    }();
    return n;
}

unsigned int batchRows(unsigned int rows)
{
    static const int env = []
    {
        const char* e = std::getenv("COVE_BATCH");
        return e ? std::atoi(e) : 0;
    }();
    if (env > 0)
        return static_cast<unsigned int>(env);
    return std::max(1u, rows / (threadCount() * 6));
}
}

Fluid::Fluid(unsigned int p_w, unsigned int p_h, unsigned int p_dyeScale, Solver p_solver)
: w(p_w), h(p_h)
, dyeScale(p_dyeScale), dw(p_w * p_dyeScale), dh(p_h * p_dyeScale)
, dye((dw+2)*(dh+2)), dyePrev((dw+2)*(dh+2))
, u((w+2)*(h+2)), v((w+2)*(h+2)), uPrev((w+2)*(h+2)), vPrev((w+2)*(h+2))
, p((w+2)*(h+2)), div((w+2)*(h+2))
, scratch((w+2)*(h+2))
, solver(p_solver)
, threadpool(threadCount())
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
    // diffuse() runs on the velocity grid, so dye diffusion only works when both grids match.
    if (diffusion > 0 && dyeScale == 1)
    {
        std::swap(dye, dyePrev);
        diffuse(Field::Scalar, dye, dyePrev, diffusion, dt);
    }
    std::swap(dye, dyePrev);
    advectDye(dt);

    if (dyeFade > 0)
    {
        const float keep = 1.0f / (1.0f + dyeFade * dt);
        for (float& d : dye) d *= keep;
    }
}

// Solid walls. Each border cell copies its interior neighbour, except that the velocity
// component pointing into a wall is negated, so the wall sees zero flow through it.
// gw x gh is the interior size of the grid x belongs to (velocity grid or dye grid).
void Fluid::fillBorder(Field f, std::vector<float>& x, unsigned int gw, unsigned int gh) const
{
    const float sx = (f == Field::U) ? -1.0f : 1.0f;   // left and right walls
    const float sy = (f == Field::V) ? -1.0f : 1.0f;   // top and bottom walls
    const unsigned int w = gw, h = gh;                 // shadow the members: this grid's size
    const auto IX = [gw](unsigned int i, unsigned int j) { return j * (gw + 2) + i; };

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
            // value written in this sweep, so every cell is independent: the loop vectorizes and
            // rows can be split across threads.
            threadpool.parallelize(h, batchRows(h), [&](unsigned int jFirst, unsigned int jLast)
            {
                for (unsigned int j = jFirst; j <= jLast; j++)
                    for (unsigned int i = 1; i <= w; i++)
                        scratch[IX(i, j)] = invC * x0[IX(i, j)] + a * invC * (
                                              x[IX(i - 1, j)] + x[IX(i + 1, j)]
                                            + x[IX(i, j - 1)] + x[IX(i, j + 1)]);
            });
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
// s0/s1 and t0/t1 are the x and y weights, stride is the grid's row length (width + 2).
// Works on either grid.
float Fluid::sample(const std::vector<float>& src, unsigned int stride, unsigned int i0, unsigned int j0,
                    float s0, float s1, float t0, float t1)
{
    const auto at = [&](unsigned int i, unsigned int j) { return src[j * stride + i]; };
    const unsigned int i1 = i0 + 1, j1 = j0 + 1;
    return s0 * (t0 * at(i0, j0) + t1 * at(i0, j1))
         + s1 * (t0 * at(i1, j0) + t1 * at(i1, j1));
}

// Velocity advects itself, so u and v trace back through the same field: do the back-trace
// once per cell and sample both components with the same weights, instead of two advect() calls.
void Fluid::advectVel(Field fU, Field fV, std::vector<float>& dstU, std::vector<float>& dstV,
                    const std::vector<float>& srcU, const std::vector<float>& srcV, float dt) const
{
    // Keeps i0..i1 inside 0..w+1 (and j0..j1 inside 0..h+1), border included.
    const float maxX = w + 0.5f;
    const float maxY = h + 0.5f;

    threadpool.parallelize(h, batchRows(h), [&](unsigned int yFirst, unsigned int yLast)
    {
        for (unsigned int y = yFirst; y <= yLast; y++)
            for (unsigned int x = 1; x <= w; x++)
            {
                const float px = std::clamp(x - dt * srcU[IX(x, y)], 0.5f, maxX);
                const float py = std::clamp(y - dt * srcV[IX(x, y)], 0.5f, maxY);

                // px, py >= 0.5, so truncating to unsigned is floor.
                const unsigned int i0 = static_cast<unsigned int>(px);
                const unsigned int j0 = static_cast<unsigned int>(py);

                const float s1 = px - i0, s0 = 1 - s1;
                const float t1 = py - j0, t0 = 1 - t1;

                dstU[IX(x, y)] = sample(srcU, w + 2, i0, j0, s0, s1, t0, t1);
                dstV[IX(x, y)] = sample(srcV, w + 2, i0, j0, s0, s1, t0, t1);
            }
    });
    fillBorder(fU, dstU);
    fillBorder(fV, dstV);
}

// Semi-Lagrangian advection of the dye, which may live on a finer grid than the velocity.
// For each dye cell: find where its centre sits on the velocity grid, bilinearly sample (u, v)
// there, convert to dye cells per second, trace back, and bilinearly sample dyePrev.
// With dyeScale = 1 this is exactly the plain single-grid advection.
void Fluid::advectDye(float dt)
{
    const float k = static_cast<float>(dyeScale);
    const float invK = 1.0f / k;
    const bool sameGrid = dyeScale == 1;

    // Keeps sample indices inside each grid, border included.
    const float maxX = dw + 0.5f, maxY = dh + 0.5f;     // dye grid
    const float maxVX = w + 0.5f, maxVY = h + 0.5f;     // velocity grid

    threadpool.parallelize(dh, batchRows(dh), [&](unsigned int yFirst, unsigned int yLast)
    {
        for (unsigned int y = yFirst; y <= yLast; y++)
            for (unsigned int x = 1; x <= dw; x++)
            {
                float velU, velV;
                if (sameGrid)
                {
                    // Dye cell (x, y) is velocity cell (x, y): read it directly. Gives exactly what
                    // the bilinear sample below would (weights 1 and 0), without 8 extra loads.
                    velU = u[IX(x, y)];
                    velV = v[IX(x, y)];
                }
                else
                {
                    // Dye cell centre in velocity-grid coordinates. Dye cells subdivide the velocity
                    // interior [0.5, w+0.5], so dye cell x has its centre at 0.5 + (x - 0.5) / k.
                    const float cx = std::clamp(0.5f + (x - 0.5f) * invK, 0.5f, maxVX);
                    const float cy = std::clamp(0.5f + (y - 0.5f) * invK, 0.5f, maxVY);
                    const unsigned int vi = static_cast<unsigned int>(cx);
                    const unsigned int vj = static_cast<unsigned int>(cy);
                    const float vs1 = cx - vi, vs0 = 1 - vs1;
                    const float vt1 = cy - vj, vt0 = 1 - vt1;
                    velU = sample(u, w + 2, vi, vj, vs0, vs1, vt0, vt1);
                    velV = sample(v, w + 2, vi, vj, vs0, vs1, vt0, vt1);
                }

                // Velocity is in velocity cells per second; the dye grid's cells are k times smaller.
                const float px = std::clamp(x - dt * k * velU, 0.5f, maxX);
                const float py = std::clamp(y - dt * k * velV, 0.5f, maxY);

                // px, py >= 0.5, so truncating to unsigned is floor.
                const unsigned int i0 = static_cast<unsigned int>(px);
                const unsigned int j0 = static_cast<unsigned int>(py);
                const float s1 = px - i0, s0 = 1 - s1;
                const float t1 = py - j0, t0 = 1 - t1;

                dye[IXd(x, y)] = sample(dyePrev, dw + 2, i0, j0, s0, s1, t0, t1);
            }
    });
    fillBorder(Field::Scalar, dye, dw, dh);
}

// Make (u, v) divergence-free (incompressible), in three steps:
//   1. measure divergence: how much more flows out of each cell than in
//   2. solve for a pressure p whose Laplacian equals that divergence (Poisson equation)
//   3. subtract the pressure gradient from the velocity
// What's left has no sources or sinks, so the fluid swirls instead of compressing.
void Fluid::project()
{
    threadpool.parallelize(h, batchRows(h), [&](unsigned int yFirst, unsigned int yLast)
    {
        for (unsigned int y = yFirst; y <= yLast; y++)
            for (unsigned int x = 1; x <= w; x++)
                div[IX(x, y)] = -0.5f * (u[IX(x + 1, y)] - u[IX(x - 1, y)]
                                       + v[IX(x, y + 1)] - v[IX(x, y - 1)]);
    });
    fillBorder(Field::Scalar, div);
    fillBorder(Field::Scalar, p);

    linearSolve(Field::Scalar, p, div, 1, 4);

    threadpool.parallelize(h, batchRows(h), [&](unsigned int yFirst, unsigned int yLast)
    {
        for (unsigned int y = yFirst; y <= yLast; y++)
            for (unsigned int x = 1; x <= w; x++)
            {
                u[IX(x, y)] -= 0.5f * (p[IX(x + 1, y)] - p[IX(x - 1, y)]);
                v[IX(x, y)] -= 0.5f * (p[IX(x, y + 1)] - p[IX(x, y - 1)]);
            }
    });
    fillBorder(Field::U, u);
    fillBorder(Field::V, v);
}

namespace
{
template <typename Apply>
// Rows of the splat are split across the thread pool: each row only writes its own cells, and big
// splats (huge ambient stirrers) touch hundreds of thousands of cells.
void splat(ThreadPool& pool, unsigned int gw, unsigned int gh, float x, float y, float r, const Apply& apply)
{
    const float reach = 2.0f * r;
    const int i0 = std::max(1, static_cast<int>(std::floor(x - reach)));
    const int i1 = std::min(static_cast<int>(gw), static_cast<int>(std::ceil(x + reach)));
    const int j0 = std::max(1, static_cast<int>(std::floor(y - reach)));
    const int j1 = std::min(static_cast<int>(gh), static_cast<int>(std::ceil(y + reach)));
    if (i0 > i1 || j0 > j1)
        return;                                        // entirely off the grid
    const float invR2 = 1.0f / (r * r);
    const unsigned int rows = static_cast<unsigned int>(j1 - j0 + 1);

    // parallelize hands out rows 1..rows; row n of the splat is grid row j0 + n - 1.
    pool.parallelize(rows, batchRows(rows), [&](unsigned int first, unsigned int last)
    {
        for (int j = j0 + static_cast<int>(first) - 1; j <= j0 + static_cast<int>(last) - 1; j++)
            for (int i = i0; i <= i1; i++)
            {
                const float dx = i - x, dy = j - y;
                const float d2 = dx * dx + dy * dy;
                if (d2 <= reach * reach)
                    apply(static_cast<unsigned int>(i), static_cast<unsigned int>(j), std::exp(-d2 * invR2));
            }
    });
}
}

void Fluid::pushVelocity(float x, float y, float vx, float vy, float radius, float strength)
{
    splat(threadpool, w, h, x, y, radius, [&](unsigned int i, unsigned int j, float weight)
    {
        const float k = weight * strength;
        u[IX(i, j)] += (vx - u[IX(i, j)]) * k;
        v[IX(i, j)] += (vy - v[IX(i, j)]) * k;
    });
}

void Fluid::velocityAt(float x, float y, float& vx, float& vy) const
{
    x = std::clamp(x, 0.5f, w + 0.5f);
    y = std::clamp(y, 0.5f, h + 0.5f);
    const unsigned int i0 = std::min(w, static_cast<unsigned int>(x));
    const unsigned int j0 = std::min(h, static_cast<unsigned int>(y));
    const float tx = x - i0, ty = y - j0;
    const auto lerp2 = [&](const std::vector<float>& f)
    {
        return (1 - ty) * ((1 - tx) * f[IX(i0, j0)]     + tx * f[IX(i0 + 1, j0)])
             +      ty  * ((1 - tx) * f[IX(i0, j0 + 1)] + tx * f[IX(i0 + 1, j0 + 1)]);
    };
    vx = lerp2(u);
    vy = lerp2(v);
}

void Fluid::forVelocityRows(const std::function<void(unsigned int, unsigned int)>& job) const
{
    threadpool.parallelize(h, batchRows(h), job);
}

void Fluid::addDye(float x, float y, float amount, float radius)
{
    splat(threadpool, dw, dh, x, y, radius, [&](unsigned int i, unsigned int j, float weight)
    {
        // Fill the remaining headroom: never passes 1, and repeated splats ease toward it instead of
        // clamping into a flat plateau.
        float& d = dye[IXd(i, j)];
        d += std::min(1.0f, amount * weight) * (1.0f - d);
    });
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
