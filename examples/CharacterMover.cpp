#include <jade/b2d/JadeBox2D.hpp>

#include <cmath>
#include <cstdio>
#include <utility>
#include <vector>

using namespace jade::b2d;

namespace
{
    // The mover is a capsule whose bottom sits on position
    Capsule MakeMover(Vec2 position)
    {
        return Capsule{ Vec2{ position.x, position.y + 0.3f }, Vec2{ position.x, position.y + 0.9f }, 0.3f };
    }
} // namespace

int main()
{
    auto createdWorld = World::Create();
    if (!createdWorld)
    {
        return 1;
    }

    World world = std::move(*createdWorld);
    auto level = world.CreateOwnedBody(BodyDef{ .type = BodyType::Static });
    if (!level || !level->CreateShape(ShapeDef{}, Polygon::MakeOffsetBox(20.0f, 1.0f, Vec2{ 0.0f, -1.0f })) ||
        !level->CreateShape(ShapeDef{}, Polygon::MakeOffsetBox(0.5f, 3.0f, Vec2{ 6.0f, 3.0f })))
    {
        return 1;
    }

    Vec2 position{ 0.0f, 1.0f };
    Vec2 velocity{ 4.0f, 0.0f };
    const float dt = 1.0f / 60.0f;
    std::vector<CollisionPlane> planes;

    for (int frame = 0; frame < 240; ++frame)
    {
        // Gravity is applied by hand, the mover is not a rigid body
        velocity.y -= 10.0f * dt;

        planes.clear();
        world.CollideMover(MakeMover(position), QueryFilter{},
                           [&](ShapeId, const PlaneResult& result)
                           {
                               if (result.hit)
                               {
                                   planes.push_back(CollisionPlane{ .plane = result.plane });
                               }

                               return true;
                           });

        const PlaneSolverResult solved = SolvePlanes(Vec2{ velocity.x * dt, velocity.y * dt }, planes);
        position += solved.delta;
        velocity = ClipVector(velocity, planes);

        if (frame % 40 == 0)
        {
            std::printf("frame %3d  at (%.3f, %.3f)  planes %zu\n", frame, position.x, position.y, planes.size());
        }
    }

    std::printf("final position (%.3f, %.3f)\n", position.x, position.y);

    // The character stands on the floor and is stopped by the wall face at x = 5.5, minus the radius
    const bool onFloor = std::abs(position.y) < 0.05f;
    const bool atWall = std::abs(position.x - 5.2f) < 0.05f;
    return onFloor && atWall ? 0 : 1;
}
