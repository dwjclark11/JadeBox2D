#include <jade/b2d/JadeBox2D.hpp>

#include "Convert.hpp"

#include <doctest/doctest.h>

#include <cstring>
#include <vector>

using namespace jade::b2d;

namespace
{
    struct SimResult
    {
        std::vector<Vec2> positions;
        std::vector<Rot> rotations;
        std::uint64_t stateHash{ 0 };
    };

    SimResult RunRaw()
    {
        b2WorldDef worldDef = b2DefaultWorldDef();
        worldDef.gravity = b2Vec2{ 0.0f, -10.0f };
        const b2WorldId world = b2CreateWorld(&worldDef);

        b2BodyDef groundDef = b2DefaultBodyDef();
        groundDef.position = b2Vec2{ 0.0f, -1.0f };
        const b2BodyId ground = b2CreateBody(world, &groundDef);
        const b2Polygon groundBox = b2MakeBox(50.0f, 1.0f);
        const b2ShapeDef groundShapeDef = b2DefaultShapeDef();
        b2CreatePolygonShape(ground, &groundShapeDef, &groundBox);

        std::vector<b2BodyId> bodies;
        for (int i = 0; i < 8; ++i)
        {
            b2BodyDef def = b2DefaultBodyDef();
            def.type = b2_dynamicBody;
            def.position = b2Vec2{ 0.1f * static_cast<float>(i), 1.0f + 1.2f * static_cast<float>(i) };
            const b2BodyId body = b2CreateBody(world, &def);

            b2ShapeDef shapeDef = b2DefaultShapeDef();
            shapeDef.density = 1.5f;
            shapeDef.material.friction = 0.4f;
            if (i % 2 == 0)
            {
                const b2Polygon box = b2MakeBox(0.5f, 0.5f);
                b2CreatePolygonShape(body, &shapeDef, &box);
            }
            else
            {
                const b2Circle circle{ b2Vec2{ 0.0f, 0.0f }, 0.5f };
                b2CreateCircleShape(body, &shapeDef, &circle);
            }

            bodies.push_back(body);
        }

        for (int step = 0; step < 180; ++step)
        {
            b2World_Step(world, 1.0f / 60.0f, 4);
        }

        SimResult result;
        for (const b2BodyId body : bodies)
        {
            result.positions.push_back(detail::FromC(b2Body_GetPosition(body)));
            result.rotations.push_back(detail::FromC(b2Body_GetRotation(body)));
        }

        result.stateHash = b2World_GetStateHash(world);
        b2DestroyWorld(world);
        return result;
    }

    SimResult RunWrapped()
    {
        auto world = World::Create(WorldDef{ .gravity = Vec2{ 0.0f, -10.0f } });
        REQUIRE(world.has_value());

        auto ground = world->CreateOwnedBody(BodyDef{ .type = BodyType::Static, .position = Vec2{ 0.0f, -1.0f } });
        REQUIRE(ground.has_value());
        REQUIRE(ground->CreateShape(ShapeDef{}, Polygon::MakeBox(50.0f, 1.0f)).has_value());

        std::vector<Body> bodies;
        std::vector<Shape> shapes;
        for (int i = 0; i < 8; ++i)
        {
            auto body = world->CreateOwnedBody(
                BodyDef{ .type = BodyType::Dynamic,
                         .position = Vec2{ 0.1f * static_cast<float>(i), 1.0f + 1.2f * static_cast<float>(i) } });
            REQUIRE(body.has_value());

            ShapeDef shapeDef;
            shapeDef.density = 1.5f;
            shapeDef.material.friction = 0.4f;

            if (i % 2 == 0)
            {
                auto shape = body->CreateOwnedShape(shapeDef, Polygon::MakeBox(0.5f, 0.5f));
                REQUIRE(shape.has_value());
                shapes.push_back(std::move(*shape));
            }
            else
            {
                auto shape = body->CreateOwnedShape(shapeDef, Circle{ Vec2{}, 0.5f });
                REQUIRE(shape.has_value());
                shapes.push_back(std::move(*shape));
            }

            bodies.push_back(std::move(*body));
        }

        for (int step = 0; step < 180; ++step)
        {
            world->Step(1.0f / 60.0f, 4);
        }

        SimResult result;
        for (const Body& body : bodies)
        {
            result.positions.push_back(body.GetPosition());
            result.rotations.push_back(body.GetRotation());
        }

        result.stateHash = world->GetStateHash();
        return result;
    }
} // namespace

TEST_CASE("Wrapper simulation is bit identical to raw Box2D calls")
{
    const SimResult raw = RunRaw();
    const SimResult wrapped = RunWrapped();

    REQUIRE(raw.positions.size() == wrapped.positions.size());
    for (std::size_t i = 0; i < raw.positions.size(); ++i)
    {
        CHECK(raw.positions[i] == wrapped.positions[i]);
        CHECK(raw.rotations[i] == wrapped.rotations[i]);
    }

    CHECK(raw.stateHash == wrapped.stateHash);
}

TEST_CASE("Wrapper Rot matches Box2D trig")
{
    for (const float angle : { -3.0f, -1.0f, 0.0f, 0.7f, 2.9f })
    {
        const b2Rot raw = b2MakeRot(angle);
        const Rot wrapped = Rot::FromAngle(angle);
        CHECK(wrapped.c == raw.c);
        CHECK(wrapped.s == raw.s);
        CHECK(wrapped.GetAngle() == b2Rot_GetAngle(raw));
    }
}
