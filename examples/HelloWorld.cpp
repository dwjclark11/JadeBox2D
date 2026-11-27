#include <jade/b2d/JadeBox2D.hpp>

#include <cmath>
#include <cstdio>
#include <utility>

using namespace jade::b2d;

int main()
{
    // The world owns nothing but handles, bodies and shapes die with their owners
    auto createdWorld = World::Create(WorldDef{ .gravity = Vec2{ 0.0f, -10.0f } });
    if (!createdWorld)
    {
        std::printf("world creation failed\n");
        return 1;
    }

    World world = std::move(*createdWorld);

    auto ground = world.CreateOwnedBody(BodyDef{ .type = BodyType::Static });
    auto box = world.CreateOwnedBody(BodyDef{ .type = BodyType::Dynamic, .position = Vec2{ 0.0f, 4.0f } });
    if (!ground || !box)
    {
        std::printf("body creation failed\n");
        return 1;
    }

    // Results are std::expected, a bad definition returns an error instead of asserting inside Box2D
    if (!ground->CreateShape(ShapeDef{}, Polygon::MakeOffsetBox(20.0f, 1.0f, Vec2{ 0.0f, -1.0f })) ||
        !box->CreateShape(ShapeDef{}, Polygon::MakeBox(0.5f, 0.5f)))
    {
        std::printf("shape creation failed\n");
        return 1;
    }

    for (int frame = 0; frame < 180; ++frame)
    {
        world.Step(1.0f / 60.0f);
        if (frame % 30 == 0)
        {
            const Vec2 position = box->GetPosition();
            std::printf("frame %3d  box at (%.3f, %.3f)\n", frame, position.x, position.y);
        }
    }

    const Vec2 rest = box->GetPosition();
    std::printf("resting at y = %.3f\n", rest.y);
    return std::abs(rest.y - 0.5f) < 0.05f ? 0 : 1;
}
