#include <jade/b2d/JadeBox2D.hpp>

#include <doctest/doctest.h>

#include <cmath>
#include <utility>

using namespace jade::b2d;


TEST_CASE("World create and destroy")
{
    WorldRef ref;
    {
        auto world = World::Create();
        REQUIRE(world.has_value());
        CHECK(world->IsValid());
        CHECK_FALSE(world->GetId().IsNull());

        ref = *world;
        CHECK(ref.IsValid());
    }

    CHECK_FALSE(ref.IsValid());
}

TEST_CASE("World move semantics")
{
    auto created = World::Create();
    REQUIRE(created.has_value());

    World a = std::move(*created);
    const WorldId id = a.GetId();
    CHECK(a.IsValid());
    CHECK(created->GetId().IsNull());

    World b;
    CHECK_FALSE(b.IsValid());
    b = std::move(a);
    CHECK(a.GetId().IsNull());
    CHECK(b.GetId() == id);
    CHECK(b.IsValid());

    b.Destroy();
    CHECK_FALSE(b.IsValid());
}

TEST_CASE("World release hands ownership to the caller")
{
    auto world = World::Create();
    REQUIRE(world.has_value());

    const WorldRef ref = world->Release();
    CHECK(world->GetId().IsNull());
    CHECK(ref.IsValid());

    CHECK(ref.IsValid());
}

TEST_CASE("World rejects invalid definitions")
{
    WorldDef def;
    def.gravity = Vec2{ NAN, 0.0f };
    auto world = World::Create(def);
    REQUIRE_FALSE(world.has_value());
    CHECK(world.error() == Error::InvalidDefinition);

    WorldDef badSpeed;
    badSpeed.maximumLinearSpeed = 0.0f;
    CHECK(World::Create(badSpeed).error() == Error::InvalidDefinition);

    WorldDef badIterations;
    badIterations.restitutionIterations = -1;
    CHECK(World::Create(badIterations).error() == Error::InvalidDefinition);
}

TEST_CASE("World settings round trip")
{
    WorldDef def;
    def.gravity = Vec2{ 1.0f, -3.0f };
    def.enableSleep = false;
    def.enableContinuous = false;

    auto world = World::Create(def);
    REQUIRE(world.has_value());

    CHECK(world->GetGravity() == Vec2{ 1.0f, -3.0f });
    CHECK_FALSE(world->IsSleepingEnabled());
    CHECK_FALSE(world->IsContinuousEnabled());

    world->SetGravity(Vec2{ 0.0f, -20.0f });
    CHECK(world->GetGravity() == Vec2{ 0.0f, -20.0f });

    world->EnableSleeping(true);
    CHECK(world->IsSleepingEnabled());

    world->SetRestitutionThreshold(2.0f);
    CHECK(world->GetRestitutionThreshold() == 2.0f);
    world->SetHitEventThreshold(3.0f);
    CHECK(world->GetHitEventThreshold() == 3.0f);
    world->SetMaxLinearSpeed(100.0f);
    CHECK(world->GetMaxLinearSpeed() == 100.0f);
}

TEST_CASE("World user data")
{
    int value = 42;
    WorldDef def;
    def.userData = &value;

    auto world = World::Create(def);
    REQUIRE(world.has_value());
    CHECK(world->GetUserData<int>() == &value);

    int other = 7;
    world->SetUserData(&other);
    CHECK(*world->GetUserData<int>() == 7);
}

TEST_CASE("World counters track bodies and shapes")
{
    auto world = World::Create();
    REQUIRE(world.has_value());
    CHECK(world->GetCounters().bodyCount == 0);

    auto body = world->CreateOwnedBody(BodyDef{ .type = BodyType::Dynamic });
    REQUIRE(body.has_value());
    auto shape = body->CreateOwnedShape(ShapeDef{}, Circle{ Vec2{}, 0.5f });
    REQUIRE(shape.has_value());

    const WorldCounters counters = world->GetCounters();
    CHECK(counters.bodyCount == 1);
    CHECK(counters.shapeCount == 1);
}

TEST_CASE("World step moves a dynamic body under gravity")
{
    auto world = World::Create();
    REQUIRE(world.has_value());

    auto body = world->CreateOwnedBody(BodyDef{ .type = BodyType::Dynamic, .position = Vec2{ 0.0f, 10.0f } });
    REQUIRE(body.has_value());
    REQUIRE(body->CreateShape(ShapeDef{}, Circle{ Vec2{}, 0.5f }).has_value());

    for (int i = 0; i < 30; ++i)
    {
        world->Step(1.0f / 60.0f);
    }

    CHECK(body->GetPosition().y < 10.0f);
    CHECK(body->GetLinearVelocity().y < 0.0f);
}

TEST_CASE("Destroying the world first leaves owned bodies and shapes safe")
{
    Body body;
    Shape shape;
    {
        auto world = World::Create();
        REQUIRE(world.has_value());

        auto createdBody = world->CreateOwnedBody(BodyDef{ .type = BodyType::Dynamic });
        REQUIRE(createdBody.has_value());
        body = std::move(*createdBody);

        auto createdShape = body.CreateOwnedShape(ShapeDef{}, Circle{ Vec2{}, 0.5f });
        REQUIRE(createdShape.has_value());
        shape = std::move(*createdShape);
    }

    CHECK_FALSE(body.IsValid());
    CHECK_FALSE(shape.IsValid());
}
