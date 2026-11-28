#include <cmath>

#include <SFML/Graphics.hpp>

#include "fluid.h"
#include "renderer.h"

constexpr unsigned int W = 2560;
constexpr unsigned int H = 1440;
constexpr unsigned int S = 1; // pixels per cell
constexpr unsigned int FPS = 60;

int main()
{
    sf::RenderWindow window(sf::VideoMode({W * S, H * S}), "cove", sf::State::Fullscreen);
    window.setFramerateLimit(FPS);   // matches the fixed dt below

    Fluid f(W, H);
    Renderer r(W, H, S);

    f.dyeFade = 0.3f;

    // Demo source: a jet of dye blowing right from the left wall, wobbling up and down
    // so it sheds swirls. Sized relative to the grid so it looks the same at any resolution.
    constexpr unsigned int jetX = W / 25, jetRadius = H / 25;
    constexpr float jetSpeed = 0.3f * W;     // cells per second: crosses the grid in ~3 s
    constexpr float wobbleSpeed = 0.25f * H; // cells per second
    constexpr float dt = 1.0f / FPS;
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
                f.at(x, y) = 1.0f;
                f.u[f.IX(x, y)] = jetSpeed;
                f.v[f.IX(x, y)] = wobble;
            }

        f.step(dt);
        t += dt;

        window.clear();
        r.draw(f, window);
        window.display();
    }

    return 0;
}