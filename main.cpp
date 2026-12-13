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

    f.dyeFade = 0.003f;   // old dye fades (~3%/s)
    f.viscosity = 8.0f;  // cells^2/s: smooths velocity, damps swirls (0 = none)

    // Self-running motion: random velocity gusts. Fixed seed = same motion every run.
    Ambient ambient(f, 1);
    ambient.prime(f);   // start already moving

    const float dt = 1.0f / FPS;
    float t = 0;

    // Mouse input: pressing the left button drops a blob of dye under the cursor and grabs it. Releasing
    // lets go: the blob keeps the velocity it had and the flow takes over. Sizes are relative to the
    // screen so it feels the same at any resolution.
    //
    // The grip holds the blob, not the cursor. Projection takes back part of any push (the fluid ahead has
    // to be moved aside), so a blob steered to the mouse's velocity moves slower than the mouse and gets
    // left behind. Instead the blob's position is tracked (it rides the flow, like the dye), and the fluid
    // there is steered to mouseVel + (cursor - blob) / catchUp: follow the mouse, plus close any gap.
    const float pixelsPerCell = float(S * K);              // screen pixels per velocity cell
    const float gripRadius = 0.05f * H;                    // region carried with the mouse, velocity cells
    const float blobRadius = 0.7f * gripRadius;            // dye blob: inside the grip, so it all moves
    const float blobAmount = 0.9f;                         // dye at the blob's centre
    const float grip = 0.8f;                               // how firmly the grip holds the flow (0..1)
    const float maxSpeed = 0.18f * std::max(W, H);         // cells/s: caps flicks
    const float mouseSmoothing = 0.06f;                    // seconds: evens out jittery mouse samples
    const float catchUp = 0.08f;                           // seconds to close the blob-to-cursor gap
    sf::Vector2f blob;                                     // grabbed blob's centre, velocity-grid cells
    sf::Vector2f lastMouse;                                // screen pixels
    sf::Vector2f mouseVel;                                 // smoothed, velocity cells per second
    bool holding = false;

    // every frame:
    while (window.isOpen())
    {
        while (const std::optional ev = window.pollEvent())
            if (ev->is<sf::Event::Closed>()) window.close();

        ambient.apply(f, t, dt);   // first, so the mouse grip wins where it's holding

        if (window.hasFocus() && sf::Mouse::isButtonPressed(sf::Mouse::Button::Left))
        {
            const sf::Vector2f now(sf::Mouse::getPosition(window));
            // Pixel -> grid position: cell i covers pixels [(i-1)c, ic), so its centre (= i) is at
            // pixel (i - 0.5)c, i.e. grid position = pixel / c + 0.5.
            const float gx = now.x / pixelsPerCell + 0.5f, gy = now.y / pixelsPerCell + 0.5f;

            if (!holding)
            {
                // New grab: one blob of dye under the cursor.
                f.addDye(now.x / float(S) + 0.5f, now.y / float(S) + 0.5f, blobAmount, blobRadius * K);
                blob = {gx, gy};
                mouseVel = {0, 0};
            }
            else
            {
                // Mouse velocity in velocity cells per second, smoothed and capped.
                const sf::Vector2f raw = (now - lastMouse) / (dt * pixelsPerCell);
                mouseVel += (raw - mouseVel) * (1.0f - std::exp(-dt / mouseSmoothing));
                if (const float speed = mouseVel.length(); speed > maxSpeed)
                    mouseVel *= maxSpeed / speed;
            }

            sf::Vector2f target = mouseVel + (sf::Vector2f(gx, gy) - blob) / catchUp;
            if (const float speed = target.length(); speed > maxSpeed)
                target *= maxSpeed / speed;
            f.pushVelocity(blob.x, blob.y, target.x, target.y, gripRadius, grip);
            lastMouse = now;
            holding = true;
        }
        else
            holding = false;

        f.step(dt);
        t += dt;

        if (holding)
        {
            // The blob rides the flow: move its tracked centre by the velocity there.
            float bu, bv;
            f.velocityAt(blob.x, blob.y, bu, bv);
            blob += sf::Vector2f(bu, bv) * dt;
        }

        window.clear();
        r.draw(f, window);
        window.display();
    }

    return 0;
}