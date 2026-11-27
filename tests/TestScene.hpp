#pragma once

#include <jade/b2d/JadeBox2D.hpp>

#include <doctest/doctest.h>

#include <cstdint>
#include <optional>
#include <utility>
#include <vector>

namespace jade::b2d::test
{
    inline constexpr float TimeStep{ 1.0f / 60.0f };

    struct DropOptions
    {
        WorldDef worldDef{};
        ShapeDef groundDef{};
        ShapeDef ballDef{};
        float ballHeight{ 5.0f };
    };

    // Static ground with its top at y = 0 and a ball that falls onto it, the world is declared first so it dies last
    struct DropScene
    {
        World world;
        Body groundBody;
        Body ballBody;
        ShapeRef groundShape;
        ShapeRef ballShape;
    };

    inline DropScene MakeDropScene(const DropOptions& options = {})
    {
        DropScene scene;

        auto world = World::Create(options.worldDef);
        REQUIRE(world.has_value());
        scene.world = std::move(*world);

        auto ground = scene.world.CreateOwnedBody(BodyDef{ .type = BodyType::Static, .position = Vec2{ 0.0f, -1.0f } });
        REQUIRE(ground.has_value());
        scene.groundBody = std::move(*ground);

        auto groundShape = scene.groundBody.CreateShape(options.groundDef, Polygon::MakeBox(50.0f, 1.0f));
        REQUIRE(groundShape.has_value());
        scene.groundShape = *groundShape;

        auto ball = scene.world.CreateOwnedBody(
            BodyDef{ .type = BodyType::Dynamic, .position = Vec2{ 0.0f, options.ballHeight } });
        REQUIRE(ball.has_value());
        scene.ballBody = std::move(*ball);

        auto ballShape = scene.ballBody.CreateShape(options.ballDef, Circle{ Vec2{}, 0.5f });
        REQUIRE(ballShape.has_value());
        scene.ballShape = *ballShape;

        return scene;
    }

    inline bool IsPair(ShapeId a, ShapeId b, ShapeId x, ShapeId y)
    {
        return (a == x && b == y) || (a == y && b == x);
    }

    // Pile of boxes and circles on a ground, returns the state hash after the steps
    // No doctest macros here so it can run on worker threads, empty means a creation failed
    inline std::optional<std::uint64_t> RunPileScene(const WorldDef& def, int bodyCount, int stepCount)
    {
        auto world = World::Create(def);
        if (!world)
        {
            return std::nullopt;
        }

        auto ground = world->CreateOwnedBody(BodyDef{ .type = BodyType::Static, .position = Vec2{ 0.0f, -1.0f } });
        if (!ground || !ground->CreateShape(ShapeDef{}, Polygon::MakeBox(100.0f, 1.0f)))
        {
            return std::nullopt;
        }

        std::vector<Body> bodies;
        for (int i = 0; i < bodyCount; ++i)
        {
            const float x = static_cast<float>(i % 16) * 1.2f - 9.0f;
            const float y = 0.6f + static_cast<float>(i / 16) * 1.1f;

            auto body = world->CreateOwnedBody(BodyDef{ .type = BodyType::Dynamic, .position = Vec2{ x, y } });
            if (!body)
            {
                return std::nullopt;
            }

            const bool created = (i % 2 == 0) ? body->CreateShape(ShapeDef{}, Polygon::MakeBox(0.5f, 0.5f)).has_value()
                                              : body->CreateShape(ShapeDef{}, Circle{ Vec2{}, 0.5f }).has_value();
            if (!created)
            {
                return std::nullopt;
            }

            bodies.push_back(std::move(*body));
        }

        for (int step = 0; step < stepCount; ++step)
        {
            world->Step(TimeStep);
        }

        return world->GetStateHash();
    }
} // namespace jade::b2d::test
