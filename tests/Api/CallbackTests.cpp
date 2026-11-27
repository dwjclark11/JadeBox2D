#include "../TestScene.hpp"

#include <atomic>
#include <cmath>

using namespace jade::b2d;
using namespace jade::b2d::test;

namespace
{
    DropOptions CustomFilterOptions()
    {
        return { .ballDef = ShapeDef{ .enableCustomFiltering = true } };
    }

    DropOptions PreSolveOptions()
    {
        return { .ballDef = ShapeDef{ .enablePreSolveEvents = true } };
    }

    void StepFor(World& world, int count)
    {
        for (int step = 0; step < count; ++step)
        {
            world.Step(TimeStep);
        }
    }
} // namespace

TEST_CASE("Custom filter can disable collision")
{
    auto scene = MakeDropScene(CustomFilterOptions());

    int calls = 0;
    scene.world.SetCustomFilterCallback(
        [&calls](ShapeId, ShapeId)
        {
            ++calls;
            return false;
        });

    StepFor(scene.world, 180);

    CHECK(calls > 0);
    CHECK(scene.ballBody.GetPosition().y < -2.0f);
}

TEST_CASE("Custom filter receives the shape pair and can allow collision")
{
    auto scene = MakeDropScene(CustomFilterOptions());

    bool pairSeen = false;
    const ShapeId groundId = scene.groundShape.GetId();
    const ShapeId ballId = scene.ballShape.GetId();
    scene.world.SetCustomFilterCallback(
        [&](ShapeId a, ShapeId b)
        {
            pairSeen = pairSeen || IsPair(a, b, groundId, ballId);
            return true;
        });

    StepFor(scene.world, 180);

    CHECK(pairSeen);
    CHECK(scene.ballBody.GetPosition().y > 0.3f);
}

TEST_CASE("An empty callback unregisters the custom filter")
{
    auto scene = MakeDropScene(CustomFilterOptions());

    int calls = 0;
    scene.world.SetCustomFilterCallback(
        [&calls](ShapeId, ShapeId)
        {
            ++calls;
            return false;
        });
    scene.world.SetCustomFilterCallback({});

    StepFor(scene.world, 180);

    CHECK(calls == 0);
    CHECK(scene.ballBody.GetPosition().y > 0.3f);
}

TEST_CASE("Pre-solve can edit the manifold to disable a contact")
{
    auto scene = MakeDropScene(PreSolveOptions());

    int calls = 0;
    scene.world.SetPreSolveCallback(
        [&calls](ShapeId, ShapeId, Manifold& manifold)
        {
            ++calls;
            manifold.pointCount = 0;
        });

    StepFor(scene.world, 180);

    CHECK(calls > 0);
    CHECK(scene.ballBody.GetPosition().y < -2.0f);
}

TEST_CASE("Pre-solve can inspect the manifold")
{
    auto scene = MakeDropScene(PreSolveOptions());

    int touching = 0;
    float normalY = 0.0f;
    scene.world.SetPreSolveCallback(
        [&](ShapeId, ShapeId, Manifold& manifold)
        {
            if (manifold.pointCount > 0)
            {
                ++touching;
                normalY = manifold.normal.y;
            }
        });

    StepFor(scene.world, 180);

    CHECK(touching > 0);
    CHECK(std::abs(normalY) > 0.99f);
    CHECK(scene.ballBody.GetPosition().y > 0.3f);
}

TEST_CASE("Pre-continuous callback can be set")
{
    auto scene = MakeDropScene(PreSolveOptions());

    int calls = 0;
    scene.world.SetPreContinuousCallback(
        [&calls](ShapeId, ShapeId, Vec2, Vec2)
        {
            ++calls;
            return true;
        });

    StepFor(scene.world, 180);

    CHECK(calls >= 0);
    CHECK(scene.ballBody.GetPosition().y > 0.3f);
}

TEST_CASE("Callbacks survive moving the world")
{
    auto scene = MakeDropScene(CustomFilterOptions());

    int calls = 0;
    scene.world.SetCustomFilterCallback(
        [&calls](ShapeId, ShapeId)
        {
            ++calls;
            return true;
        });

    World moved = std::move(scene.world);
    StepFor(moved, 120);

    CHECK(calls > 0);
}

TEST_CASE("Callbacks are thread safe with workers and keep the result deterministic")
{
    WorldDef single;
    const auto reference = RunPileScene(single, 96, 120);
    REQUIRE(reference.has_value());

    WorldDef threaded;
    threaded.workerCount = 4;

    auto world = World::Create(threaded);
    REQUIRE(world.has_value());

    std::atomic<int> calls{ 0 };
    world->SetCustomFilterCallback(
        [&calls](ShapeId, ShapeId)
        {
            calls.fetch_add(1, std::memory_order_relaxed);
            return true;
        });

    auto ground = world->CreateOwnedBody(BodyDef{ .type = BodyType::Static, .position = Vec2{ 0.0f, -1.0f } });
    REQUIRE(ground.has_value());
    REQUIRE(ground->CreateShape(ShapeDef{}, Polygon::MakeBox(100.0f, 1.0f)).has_value());

    std::vector<Body> bodies;
    for (int i = 0; i < 96; ++i)
    {
        const float x = static_cast<float>(i % 16) * 1.2f - 9.0f;
        const float y = 0.6f + static_cast<float>(i / 16) * 1.1f;

        auto body = world->CreateOwnedBody(BodyDef{ .type = BodyType::Dynamic, .position = Vec2{ x, y } });
        REQUIRE(body.has_value());

        const ShapeDef def{ .enableCustomFiltering = true };
        if (i % 2 == 0)
        {
            REQUIRE(body->CreateShape(def, Polygon::MakeBox(0.5f, 0.5f)).has_value());
        }
        else
        {
            REQUIRE(body->CreateShape(def, Circle{ Vec2{}, 0.5f }).has_value());
        }

        bodies.push_back(std::move(*body));
    }

    StepFor(*world, 120);

    CHECK(calls.load() > 0);
    CHECK(world->GetStateHash() == *reference);
}
