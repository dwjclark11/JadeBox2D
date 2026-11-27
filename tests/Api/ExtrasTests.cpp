#include <jade/b2d/JadeBox2D.hpp>

#include "../TestScene.hpp"

#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#if defined(_MSC_VER)
#include <malloc.h>
#endif
#include <filesystem>
#include <utility>

using namespace jade::b2d;

namespace
{
    bool Near(float a, float b, float tolerance = 1.0e-3f)
    {
        return std::abs(a - b) <= tolerance;
    }

    float ZeroMix(float, std::uint64_t, float, std::uint64_t) noexcept
    {
        return 0.0f;
    }

    float BouncyMix(float, std::uint64_t, float, std::uint64_t) noexcept
    {
        return 0.9f;
    }

    struct BoxScene
    {
        World world;
        Body ground;
        Body box;
        ShapeRef groundShape;
        ShapeRef boxShape;
    };

    // Box of half size 0.5 that starts resting on the ground
    BoxScene MakeBoxScene(float boxY = 0.5f, BodyType type = BodyType::Dynamic)
    {
        BoxScene scene;
        auto world = World::Create();
        REQUIRE(world.has_value());
        scene.world = std::move(*world);

        auto ground = scene.world.CreateOwnedBody(BodyDef{ .type = BodyType::Static });
        REQUIRE(ground.has_value());
        scene.ground = std::move(*ground);
        auto groundShape =
            scene.ground.CreateShape(ShapeDef{}, Polygon::MakeOffsetBox(50.0f, 1.0f, Vec2{ 0.0f, -1.0f }));
        REQUIRE(groundShape.has_value());
        scene.groundShape = *groundShape;

        auto box = scene.world.CreateOwnedBody(BodyDef{ .type = type, .position = Vec2{ 0.0f, boxY } });
        REQUIRE(box.has_value());
        scene.box = std::move(*box);
        auto boxShape = scene.box.CreateShape(ShapeDef{}, Polygon::MakeBox(0.5f, 0.5f));
        REQUIRE(boxShape.has_value());
        scene.boxShape = *boxShape;
        return scene;
    }

    void StepFor(const WorldRef& world, int frames)
    {
        for (int i = 0; i < frames; ++i)
        {
            world.Step(test::TimeStep);
        }
    }

    std::uint64_t g_AllocCount{ 0 };

    void* CountingAlloc(std::size_t size, int alignment)
    {
        ++g_AllocCount;
#if defined(_MSC_VER)
        return _aligned_malloc(size, static_cast<std::size_t>(alignment));
#else
        return std::aligned_alloc(static_cast<std::size_t>(alignment), size);
#endif
    }

    void CountingFree(void* pMemory, std::size_t)
    {
#if defined(_MSC_VER)
        _aligned_free(pMemory);
#else
        std::free(pMemory);
#endif
    }
} // namespace

TEST_CASE("Contacts of a resting body")
{
    BoxScene scene = MakeBoxScene();
    StepFor(scene.world, 60);

    const auto contacts = scene.box.GetContacts();
    REQUIRE(contacts.size() == 1);
    const ContactData& data = contacts[0];
    CHECK(data.manifold.pointCount > 0);
    CHECK((data.shapeIdA == scene.boxShape.GetId() || data.shapeIdB == scene.boxShape.GetId()));
    CHECK((data.shapeIdA == scene.groundShape.GetId() || data.shapeIdB == scene.groundShape.GetId()));

    CHECK(IsContactValid(data.contactId));
    const auto again = GetContactData(data.contactId);
    REQUIRE(again.has_value());
    CHECK(again->shapeIdA == data.shapeIdA);
    CHECK(again->shapeIdB == data.shapeIdB);

    CHECK(scene.boxShape.GetContacts().size() == 1);
    CHECK(scene.ground.GetContacts().size() == 1);
    CHECK(scene.groundShape.GetContacts().size() == 1);

    CHECK_FALSE(IsContactValid(ContactId{}));
    CHECK_FALSE(GetContactData(ContactId{}).has_value());
}

TEST_CASE("Contact ids go stale after the body is destroyed")
{
    BoxScene scene = MakeBoxScene();
    StepFor(scene.world, 30);
    const auto contacts = scene.box.GetContacts();
    REQUIRE(contacts.size() == 1);
    const ContactId id = contacts[0].contactId;

    scene.box.Destroy();
    StepFor(scene.world, 2);

    CHECK_FALSE(IsContactValid(id));
    CHECK_FALSE(GetContactData(id).has_value());
}

TEST_CASE("Body event flags apply to all shapes")
{
    BoxScene scene = MakeBoxScene();
    auto second = scene.box.CreateShape(ShapeDef{}, Circle{ Vec2{ 2.0f, 0.0f }, 0.25f });
    REQUIRE(second.has_value());

    scene.box.EnableContactEvents(true);
    scene.box.EnableHitEvents(true);
    CHECK(scene.boxShape.AreContactEventsEnabled());
    CHECK(second->AreContactEventsEnabled());
    CHECK(scene.boxShape.AreHitEventsEnabled());
    CHECK(second->AreHitEventsEnabled());

    scene.box.EnableContactEvents(false);
    scene.box.EnableHitEvents(false);
    CHECK_FALSE(scene.boxShape.AreContactEventsEnabled());
    CHECK_FALSE(second->AreContactEventsEnabled());
    CHECK_FALSE(scene.boxShape.AreHitEventsEnabled());
    CHECK_FALSE(second->AreHitEventsEnabled());
}

TEST_CASE("Contact recycling toggles")
{
    BoxScene scene = MakeBoxScene();
    const bool initial = scene.box.IsContactRecyclingEnabled();
    scene.box.EnableContactRecycling(!initial);
    CHECK(scene.box.IsContactRecyclingEnabled() == !initial);
    scene.box.EnableContactRecycling(initial);
    CHECK(scene.box.IsContactRecyclingEnabled() == initial);
}

TEST_CASE("Body extents")
{
    BoxScene scene = MakeBoxScene();
    CHECK(Near(scene.box.GetMinExtent(), 0.5f));
    CHECK(Near(scene.box.GetMaxExtent(), std::sqrt(0.5f)));
    CHECK(scene.box.GetMaxExtentFromOrigin() >= scene.box.GetMaxExtent() - 1.0e-4f);
}

TEST_CASE("Safety factor ignores bad values")
{
    BoxScene scene = MakeBoxScene();
    scene.box.SetSafetyFactor(0.25f);
    CHECK(scene.box.GetSafetyFactor() == 0.25f);

    scene.box.SetSafetyFactor(-1.0f);
    scene.box.SetSafetyFactor(std::nanf(""));
    CHECK(scene.box.GetSafetyFactor() == 0.25f);
}

TEST_CASE("Target transform sets velocity for a kinematic body")
{
    BoxScene scene = MakeBoxScene(2.0f, BodyType::Kinematic);
    scene.box.SetTargetTransform(Transform{ Vec2{ 0.1f, 2.0f }, Rot{} }, test::TimeStep);
    const Vec2 velocity = scene.box.GetLinearVelocity();
    CHECK(Near(velocity.x, 6.0f, 0.01f));
    CHECK(Near(velocity.y, 0.0f, 0.01f));

    scene.box.SetLinearVelocity(Vec2{});
    scene.box.SetTargetTransform(Transform{ Vec2{ std::nanf(""), 0.0f }, Rot{} }, test::TimeStep);
    scene.box.SetTargetTransform(Transform{ Vec2{ 1.0f, 2.0f }, Rot{} }, std::nanf(""));
    CHECK(scene.box.GetLinearVelocity() == Vec2{});

    // Non-positive time steps are ignored by Box2D
    scene.box.SetTargetTransform(Transform{ Vec2{ 1.0f, 2.0f }, Rot{} }, 0.0f);
    CHECK(scene.box.GetLinearVelocity() == Vec2{});
}

TEST_CASE("WakeTouching wakes the bodies resting on a static body")
{
    BoxScene scene = MakeBoxScene();
    StepFor(scene.world, 240);
    REQUIRE_FALSE(scene.box.IsAwake());

    scene.ground.WakeTouching();
    CHECK(scene.box.IsAwake());
}

TEST_CASE("Shape ray cast")
{
    BoxScene scene = MakeBoxScene();
    const CastOutput hit = scene.boxShape.CastRay(Vec2{ -3.0f, 0.5f }, Vec2{ 6.0f, 0.0f });
    CHECK(hit.hit);
    CHECK(Near(hit.fraction, 2.5f / 6.0f));
    CHECK(Near(hit.point.x, -0.5f));
    CHECK(Near(hit.normal.x, -1.0f));

    CHECK_FALSE(scene.boxShape.CastRay(Vec2{ -3.0f, 5.0f }, Vec2{ 6.0f, 0.0f }).hit);
    CHECK_FALSE(scene.boxShape.CastRay(Vec2{ std::nanf(""), 0.5f }, Vec2{ 6.0f, 0.0f }).hit);
    CHECK_FALSE(scene.boxShape.CastRay(Vec2{ -3.0f, 0.5f }, Vec2{ INFINITY, 0.0f }).hit);
}

TEST_CASE("Shape closest point, bounds and mass")
{
    BoxScene scene = MakeBoxScene();
    const Vec2 closest = scene.boxShape.GetClosestPoint(Vec2{ 3.0f, 0.5f });
    CHECK(Near(closest.x, 0.5f));
    CHECK(Near(closest.y, 0.5f));
    CHECK(scene.boxShape.GetClosestPoint(Vec2{ std::nanf(""), 0.0f }) == Vec2{});

    const AABB bounds = scene.boxShape.GetBounds();
    CHECK(bounds.lower.x <= -0.5f);
    CHECK(bounds.upper.x >= 0.5f);
    CHECK(bounds.IsValid());

    const MassData mass = scene.boxShape.ComputeMassData();
    CHECK(Near(mass.mass, 1.0f));
    CHECK(Near(mass.center.x, 0.0f));
    CHECK(Near(mass.mass, scene.box.GetMass()));
}

TEST_CASE("Shape surface material")
{
    BoxScene scene = MakeBoxScene();
    const SurfaceMaterial material{ .friction = 0.25f,
                                    .restitution = 0.5f,
                                    .rollingResistance = 0.1f,
                                    .tangentSpeed = 2.0f,
                                    .userMaterialId = 77,
                                    .customColor = 0x123456 };
    CHECK(scene.boxShape.SetSurfaceMaterial(material));
    CHECK(scene.boxShape.GetSurfaceMaterial() == material);
    CHECK(scene.boxShape.GetFriction() == 0.25f);
    CHECK(scene.boxShape.GetUserMaterial() == 77);

    scene.boxShape.SetUserMaterial(99);
    CHECK(scene.boxShape.GetUserMaterial() == 99);
    CHECK(scene.boxShape.GetSurfaceMaterial().userMaterialId == 99);

    SurfaceMaterial bad = material;
    bad.friction = std::nanf("");
    CHECK_FALSE(scene.boxShape.SetSurfaceMaterial(bad));
    CHECK(scene.boxShape.GetFriction() == 0.25f);
}

TEST_CASE("Shape wind pushes dynamic bodies only")
{
    BoxScene scene = MakeBoxScene(5.0f);
    scene.world.SetGravity(Vec2{});
    scene.boxShape.ApplyWind(Vec2{ 20.0f, 0.0f }, 1.0f, 0.0f);
    StepFor(scene.world, 30);
    CHECK(scene.box.GetLinearVelocity().x > 0.0f);

    scene.boxShape.ApplyWind(Vec2{ std::nanf(""), 0.0f }, 1.0f, 0.0f);
    CHECK(scene.groundShape.GetType() == ShapeType::Polygon);
    scene.groundShape.ApplyWind(Vec2{ 20.0f, 0.0f }, 1.0f, 0.0f);
    CHECK(scene.ground.GetLinearVelocity() == Vec2{});
}

TEST_CASE("Shape geometry can be replaced")
{
    BoxScene scene = MakeBoxScene();
    CHECK(scene.boxShape.SetGeometry(Circle{ Vec2{}, 0.25f }));
    CHECK(scene.boxShape.GetType() == ShapeType::Circle);
    CHECK(scene.boxShape.GetCircle()->radius == 0.25f);

    CHECK(scene.boxShape.SetGeometry(Capsule{ Vec2{ -0.5f, 0.0f }, Vec2{ 0.5f, 0.0f }, 0.2f }));
    CHECK(scene.boxShape.GetType() == ShapeType::Capsule);

    CHECK(scene.boxShape.SetGeometry(Segment{ Vec2{ -1.0f, 0.0f }, Vec2{ 1.0f, 0.0f } }));
    CHECK(scene.boxShape.GetType() == ShapeType::Segment);

    CHECK(scene.boxShape.SetGeometry(Polygon::MakeBox(1.0f, 0.5f)));
    CHECK(scene.boxShape.GetType() == ShapeType::Polygon);

    CHECK(scene.boxShape.SetGeometry(
        ChainSegment{ Vec2{ -2.0f, 0.0f }, Segment{ Vec2{ -1.0f, 0.0f }, Vec2{ 1.0f, 0.0f } }, Vec2{ 2.0f, 0.0f } }));
    CHECK(scene.boxShape.GetType() == ShapeType::ChainSegment);

    CHECK_FALSE(scene.boxShape.SetGeometry(Circle{ Vec2{}, -1.0f }));
    CHECK_FALSE(scene.boxShape.SetGeometry(Capsule{ Vec2{}, Vec2{}, 0.2f }));
    CHECK_FALSE(scene.boxShape.SetGeometry(Segment{ Vec2{}, Vec2{} }));
    CHECK_FALSE(scene.boxShape.SetGeometry(Polygon{}));
    CHECK(scene.boxShape.GetType() == ShapeType::ChainSegment);
}

TEST_CASE("World tuning round trips")
{
    BoxScene scene = MakeBoxScene();
    const WorldRef world = scene.world;

    const ContactTuning defaults = world.GetContactTuning();
    CHECK(defaults == ContactTuning{});
    world.SetContactTuning(ContactTuning{ 20.0f, 5.0f, 2.0f });
    CHECK(world.GetContactTuning() == ContactTuning{ 20.0f, 5.0f, 2.0f });
    world.SetContactTuning(ContactTuning{ std::nanf(""), 5.0f, 2.0f });
    CHECK(world.GetContactTuning() == ContactTuning{ 20.0f, 5.0f, 2.0f });

    world.SetContactRecycleDistance(0.1f);
    CHECK(world.GetContactRecycleDistance() == 0.1f);
    world.SetContactRecycleDistance(INFINITY);
    CHECK(world.GetContactRecycleDistance() == 0.1f);

    world.SetRestitutionIterations(5);
    CHECK(world.GetRestitutionIterations() == 5);
    world.SetRestitutionIterations(-3);
    CHECK(world.GetRestitutionIterations() == 5);

    CHECK_FALSE(world.IsRestitutionPropagationEnabled());
    world.EnableRestitutionPropagation(true);
    CHECK(world.IsRestitutionPropagationEnabled());

    CHECK(world.IsWarmStartingEnabled());
    world.EnableWarmStarting(false);
    CHECK_FALSE(world.IsWarmStartingEnabled());
    world.EnableWarmStarting(true);

    world.EnableSse2Fallback(true);
    StepFor(world, 10);
    world.EnableSse2Fallback(false);

    world.SetWorkerCount(2);
    CHECK(world.GetWorkerCount() == 2);
    world.SetWorkerCount(1000);
    CHECK(world.GetWorkerCount() == 32);
    world.SetWorkerCount(-4);
    CHECK(world.GetWorkerCount() == 1);
}

TEST_CASE("World bounds, profile, capacity and static tree")
{
    BoxScene scene = MakeBoxScene();
    StepFor(scene.world, 10);

    const AABB bounds = scene.world.GetBounds();
    CHECK(bounds.IsValid());
    CHECK(bounds.Contains(scene.boxShape.GetBounds()));
    CHECK(bounds.Contains(scene.groundShape.GetBounds()));

    const Profile profile = scene.world.GetProfile();
    CHECK(profile.step >= 0.0f);
    CHECK(profile.solve >= 0.0f);

    const Capacity capacity = scene.world.GetMaxCapacity();
    CHECK(capacity.staticShapeCount >= 1);
    CHECK(capacity.dynamicShapeCount >= 1);

    scene.world.RebuildStaticTree();
    CHECK(scene.world.CastRayClosest(Vec2{ 0.0f, 5.0f }, Vec2{ 0.0f, -10.0f }, QueryFilter{}).hit);
}

TEST_CASE("Memory stats are written to the current directory")
{
    BoxScene scene = MakeBoxScene();
    const auto directory = std::filesystem::temp_directory_path() / "jade_b2d_memory_stats_test";
    std::filesystem::create_directories(directory);
    const auto previous = std::filesystem::current_path();
    std::filesystem::current_path(directory);

    scene.world.DumpMemoryStats();
    CHECK(std::filesystem::exists(directory / "box2d_memory.txt"));

    std::filesystem::current_path(previous);
    std::filesystem::remove_all(directory);
}

TEST_CASE("Friction mixing callback overrides the default")
{
    const auto slide = [](MixingCallback* pCallback)
    {
        BoxScene scene = MakeBoxScene();
        scene.world.SetFrictionCallback(pCallback);
        scene.box.SetLinearVelocity(Vec2{ 5.0f, 0.0f });
        StepFor(scene.world, 30);
        return scene.box.GetLinearVelocity().x;
    };

    const float normal = slide(nullptr);
    const float frictionless = slide(&ZeroMix);
    CHECK(normal < 3.0f);
    CHECK(frictionless > 4.9f);
}

TEST_CASE("Restitution mixing callback overrides the default")
{
    const auto bounce = [](MixingCallback* pCallback)
    {
        BoxScene scene = MakeBoxScene(3.0f);
        scene.world.SetRestitutionCallback(pCallback);
        float best = 0.0f;
        for (int i = 0; i < 120; ++i)
        {
            scene.world.Step(test::TimeStep);
            best = std::max(best, scene.box.GetLinearVelocity().y);
        }

        return best;
    };

    // The shapes use restitution 0, so only the callback can make the box bounce
    CHECK(bounce(nullptr) < 0.5f);
    CHECK(bounce(&BouncyMix) > 3.0f);
}

TEST_CASE("Math helpers")
{
    for (float angle = -3.0f; angle <= 3.0f; angle += 0.37f)
    {
        const CosSin cs = ComputeCosSin(angle);
        CHECK(Near(cs.cosine, std::cos(angle), 2.0e-3f));
        CHECK(Near(cs.sine, std::sin(angle), 2.0e-3f));
        CHECK(Near(Atan2(std::sin(angle), std::cos(angle)), angle, 2.0e-3f));
    }

    const Rot quarter = ComputeRotationBetweenUnitVectors(Vec2{ 1.0f, 0.0f }, Vec2{ 0.0f, 1.0f });
    CHECK(Near(quarter.c, 0.0f));
    CHECK(Near(quarter.s, 1.0f));
    CHECK(ComputeRotationBetweenUnitVectors(Vec2{ 2.0f, 0.0f }, Vec2{ 0.0f, 1.0f }) == Rot{});
    CHECK(ComputeRotationBetweenUnitVectors(Vec2{ std::nanf(""), 0.0f }, Vec2{ 0.0f, 1.0f }) == Rot{});

    CHECK(IsValidAABB(AABB{ Vec2{ -1.0f, -1.0f }, Vec2{ 1.0f, 1.0f } }));
    CHECK_FALSE(IsValidAABB(AABB{ Vec2{ 1.0f, 1.0f }, Vec2{ -1.0f, -1.0f } }));
    CHECK(IsValidPlane(Plane{ Vec2{ 0.0f, 1.0f }, 2.0f }));
    CHECK_FALSE(IsValidPlane(Plane{ Vec2{ 0.0f, 2.0f }, 2.0f }));
    CHECK(IsValidPosition(Vec2{ 1.0f, 2.0f }));
    CHECK_FALSE(IsValidPosition(Vec2{ std::nanf(""), 2.0f }));
    CHECK(IsValidWorldTransform(Transform{ Vec2{ 1.0f, 2.0f }, Rot{} }));
    CHECK_FALSE(IsValidWorldTransform(Transform{ Vec2{ 1.0f, 2.0f }, Rot{ 2.0f, 0.0f } }));
}

TEST_CASE("Global utilities")
{
    CHECK_FALSE(IsDoublePrecision());
    (void)IsAvx2Available();

    const std::uint64_t start = GetTicks();
    std::uint64_t ticks = start;
    SpinWaitHint();
    CHECK(GetMilliseconds(start) >= 0.0f);
    CHECK(GetMillisecondsAndReset(ticks) >= 0.0f);
    CHECK(ticks >= start);

    const std::byte data[]{ std::byte{ 'a' } };
    CHECK(Hash(5381u, {}) == 5381u);
    CHECK(Hash(5381u, data) == 5381u * 33u + 97u);

    {
        BoxScene scene = MakeBoxScene();
        CHECK(GetByteCount() > 0);
    }
}

TEST_CASE("Custom allocator")
{
    // Half a pair is ignored, so the default allocator stays active
    SetAllocator(&CountingAlloc, nullptr);
    SetAllocator(nullptr, &CountingFree);

    g_AllocCount = 0;
    SetAllocator(&CountingAlloc, &CountingFree);
    {
        BoxScene scene = MakeBoxScene();
        StepFor(scene.world, 5);
    }

    SetAllocator(nullptr, nullptr);
    CHECK(g_AllocCount > 0);
}
