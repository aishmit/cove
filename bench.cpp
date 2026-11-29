// Headless benchmark for Fluid::step(): no window, no rendering, just the sim.
// Usage: ./bench [width height steps sweeps solver]   (defaults: 2560 1440 10 20 jacobi)
//        solver: jacobi | redblack | gs
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

#include "fluid.h"

int main(int argc, char** argv)
{
    const unsigned int W = argc > 2 ? std::atoi(argv[1]) : 2560;
    const unsigned int H = argc > 2 ? std::atoi(argv[2]) : 1440;
    const int steps      = argc > 3 ? std::atoi(argv[3]) : 10;
    constexpr float dt = 1.0f / 30;

    Fluid f(W, H);
    if (argc > 4) f.iterations = std::atoi(argv[4]);
    const char* solverName = argc > 5 ? argv[5] : "jacobi";
    if      (std::strcmp(solverName, "jacobi") == 0)   f.solver = Fluid::Solver::Jacobi;
    else if (std::strcmp(solverName, "redblack") == 0) f.solver = Fluid::Solver::RedBlack;
    else if (std::strcmp(solverName, "gs") == 0)       f.solver = Fluid::Solver::GaussSeidel;
    else { std::fprintf(stderr, "unknown solver '%s' (jacobi | redblack | gs)\n", solverName); return 1; }

    // Same jet as main.cpp, so the solver works on realistic data rather than all zeros.
    const unsigned int jetX = W / 25, jetRadius = H / 25;
    const auto inject = [&](float t)
    {
        const float wobble = 0.25f * H * std::sin(2.0f * t);
        for (unsigned int y = H / 2 - jetRadius; y <= H / 2 + jetRadius; y++)
            for (unsigned int x = jetX - jetRadius; x <= jetX + jetRadius; x++)
            {
                f.at(x, y) = 1.0f;
                f.u[f.IX(x, y)] = 0.3f * W;
                f.v[f.IX(x, y)] = wobble;
            }
    };

    // Warm-up: the first step touches every page of the fields for the first time
    // (page faults, cold caches). Don't let that pollute the numbers.
    float t = 0;
    for (int i = 0; i < 2; i++, t += dt) { inject(t); f.step(dt); }

    std::vector<double> ms;
    for (int i = 0; i < steps; i++, t += dt)
    {
        inject(t);   // not timed
        const auto start = std::chrono::steady_clock::now();
        f.step(dt);
        const auto end = std::chrono::steady_clock::now();
        ms.push_back(std::chrono::duration<double, std::milli>(end - start).count());
    }

    // RMS divergence over the interior: how incompressible the whole field is after the last step.
    // Unlike maxDivergence (dominated by the jet), this moves when the pressure solve gets better or
    // worse, so it's the number to hold equal when comparing solvers.
    double sumSq = 0;
    for (unsigned int y = 1; y <= H; y++)
        for (unsigned int x = 1; x <= W; x++)
        {
            const double d = 0.5 * (f.u[f.IX(x + 1, y)] - f.u[f.IX(x - 1, y)]
                                  + f.v[f.IX(x, y + 1)] - f.v[f.IX(x, y - 1)]);
            sumSq += d * d;
        }
    const double rmsDivergence = std::sqrt(sumSq / (double(W) * H));

    std::sort(ms.begin(), ms.end());
    std::printf("%s, %ux%u, %d steps, %u sweeps: min %.1f ms  median %.1f ms  max %.1f ms  | rmsDiv %.4f  maxDiv %.2f\n",
                solverName, W, H, steps, f.iterations, ms.front(), ms[ms.size() / 2], ms.back(),
                rmsDivergence, f.maxDivergence());
}
