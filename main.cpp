#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

#include <SFML/Graphics.hpp>

#include "ambient.h"
#include "fluid.h"
#include "renderer.h"

constexpr unsigned int S = 1; // screen pixels per dye cell
constexpr unsigned int K = 1; // dye cells per velocity cell, in each direction (1 = single grid)
constexpr unsigned int FPS = 60;

// Usage: ./main-release [--arrows]
//   --arrows   overlay arrows showing the velocity field's direction
// Drag with the left mouse button to stir the fluid and add dye.
int main(int argc, char** argv)
{
    bool showArrows = false;
    for (int i = 1; i < argc; i++)
    {
        if (std::strcmp(argv[i], "--arrows") == 0)
            showArrows = true;
        else
        {
            std::fprintf(stderr, "unknown option '%s'\nusage: %s [--arrows]\n", argv[i], argv[0]);
            return 1;
        }
    }

    const sf::VideoMode desktop = sf::VideoMode::getDesktopMode();

    sf::RenderWindow window(desktop, "cove", sf::State::Fullscreen);
    window.setFramerateLimit(FPS);   // matches the fixed dt below

    // Velocity grid W x H; the dye grid (what's drawn) is K times finer and fills the screen.
    const unsigned int W = desktop.size.x / S / K;
    const unsigned int H = desktop.size.y / S / K;

    Fluid f(W, H, K);
    Renderer r(f.dw, f.dh, S);
    r.showVelocity = showArrows;
    std::printf("Screen %u x %u, dye grid %u x %u, velocity grid %u x %u\n",
                desktop.size.x, desktop.size.y, f.dw, f.dh, W, H);

    f.dyeFade = 0.03f;   // old dye fades (~3%/s); Ambient tops the level back up with fresh ink drops

    // Self-running motion: slow drift plus wandering stirrers. Fixed seed = same motion every run.
    Ambient ambient(f, 1);
    ambient.prime(f);   // start already full of dye and moving

    const float dt = 1.0f / FPS;
    float t = 0;

    // Mouse input: drag with the left button to push the fluid and paint dye. Sizes are relative to
    // the screen so it feels the same at any resolution.
    const float pixelsPerCell = float(S * K);              // screen pixels per velocity cell
    // Tuned to blend with the ambient drift: a wide, gentle nudge capped at a few times the drift speed
    // makes a strong current rather than a thin, fast stripe (whose shear rolls up into vortices).
    const float brush = 0.04f * H;                         // brush radius, velocity cells
    const float maxSpeed = 6.0f * ambient.driftSpeed;      // cells/s: caps flicks
    const float mouseStrength = 0.25f;                     // how hard the mouse steers the flow (0..1)
    const float dyeAmount = 0.6f;                          // dye added at the brush centre, per splat
    sf::Vector2f lastMouse;                                // screen pixels
    bool dragging = false;

    // every frame:
    while (window.isOpen())
    {
        while (const std::optional ev = window.pollEvent())
            if (ev->is<sf::Event::Closed>()) window.close();

        ambient.apply(f, t, dt);   // first, so the mouse wins where it's pushing

        if (window.hasFocus() && sf::Mouse::isButtonPressed(sf::Mouse::Button::Left))
        {
            const sf::Vector2f now(sf::Mouse::getPosition(window));
            const sf::Vector2f from = dragging ? lastMouse : now;   // first frame of a drag: no motion
            const sf::Vector2f delta = now - from;                  // pixels moved this frame

            // Mouse velocity in velocity cells per second, capped.
            sf::Vector2f vel = delta / (dt * pixelsPerCell);
            if (const float speed = vel.length(); speed > maxSpeed)
                vel *= maxSpeed / speed;

            // A fast drag moves many cells per frame: splat every half brush radius along the path,
            // so it leaves a continuous stroke instead of dots.
            const float pathCells = delta.length() / pixelsPerCell;
            const int splats = std::max(1, static_cast<int>(std::ceil(pathCells / (0.5f * brush))));
            for (int k = 1; k <= splats; k++)
            {
                const sf::Vector2f p = from + delta * (float(k) / float(splats));
                // Pixel -> grid position: cell i covers pixels [(i-1)c, ic), so its centre (= i) is at
                // pixel (i - 0.5)c, i.e. grid position = pixel / c + 0.5.
                f.pushVelocity(p.x / pixelsPerCell + 0.5f, p.y / pixelsPerCell + 0.5f, vel.x, vel.y, brush, mouseStrength);
                f.addDye(p.x / float(S) + 0.5f, p.y / float(S) + 0.5f, dyeAmount, brush * K);
            }
            lastMouse = now;
            dragging = true;
        }
        else
            dragging = false;

        f.step(dt);
        t += dt;

        window.clear();
        r.draw(f, window);
        window.display();
    }

    return 0;
}