#include <cmath>
#include <cstdio>
#include <cstring>

#include <SFML/Graphics.hpp>

#include "fluid.h"
#include "renderer.h"

constexpr unsigned int S = 1; // screen pixels per dye cell
constexpr unsigned int K = 1; // dye cells per velocity cell, in each direction (1 = single grid)
constexpr unsigned int FPS = 60;

// Usage: ./main-release [--arrows]
//   --arrows   overlay arrows showing the velocity field's direction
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

    f.dyeFade = 0.3f;

    // Demo source: a jet of dye blowing right from the left wall, wobbling up and down
    // so it sheds swirls. Sized relative to the velocity grid so it looks the same at any
    // resolution; dye is set on every dye cell inside the same area.
    const unsigned int jetX = W / 25, jetRadius = H / 25;
    const float jetSpeed = 0.3f * W;     // cells per second: crosses the grid in ~3 s
    const float wobbleSpeed = 0.25f * H; // cells per second
    const float dt = 1.0f / FPS;
    float t = 0;

    // every frame:
    while (window.isOpen())
    {
        while (const std::optional ev = window.pollEvent())
            if (ev->is<sf::Event::Closed>()) window.close();

        const float wobble = wobbleSpeed * std::sin(2.0f * t);
        for (unsigned int y = H / 2 - jetRadius; y <= H / 2 + jetRadius; y++)
            for (unsigned int x = jetX - jetRadius; x <= jetX + jetRadius; x++)
            {
                f.u[f.IX(x, y)] = jetSpeed;
                f.v[f.IX(x, y)] = wobble;
                for (unsigned int sy = 0; sy < K; sy++)          // the K x K dye cells
                    for (unsigned int sx = 0; sx < K; sx++)      // inside velocity cell (x, y)
                        f.at((x - 1) * K + 1 + sx, (y - 1) * K + 1 + sy) = 1.0f;
            }

        f.step(dt);
        t += dt;

        window.clear();
        r.draw(f, window);
        window.display();
    }

    return 0;
}