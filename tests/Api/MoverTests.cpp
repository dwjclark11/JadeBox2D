#include "../TestScene.hpp"

#include <cmath>
#include <limits>
#include <vector>

using namespace jade::b2d;
using namespace jade::b2d::test;

namespace
{
    struct GroundScene
    {
        World world;
        Body ground;
        ShapeRef groundShape;
    };

    // Static ground with its top at y = 0
    GroundScene MakeGroundScene(Vec2 gravity = Vec2{ 0.0f, -10.0f })
    {
        GroundScene scene;

        auto world = World::Create(WorldDef{ .gravity = gravity });
        REQUIRE(world.has_value());
        scene.world = std::move(*world);

        auto ground = scene.world.CreateOwnedBody(BodyDef{ .type = BodyType::Static, .position = Vec2{ 0.0f, -1.0f } });
        REQUIRE(ground.has_value());
        scene.ground = std::move(*ground);

        auto shape = scene.ground.CreateShape(ShapeDef{}, Polygon::MakeBox(50.0f, 1.0f));
        REQUIRE(shape.has_value());
        scene.groundShape = *shape;

        return scene;
    }

    bool Near(float value, float expected, float tolerance)
    {
        return std::abs(value - expected) <= tolerance;
    }

    Capsule MakeMover(Vec2 offset = Vec2{})
    {
        return Capsule{ Vec2{ offset.x, offset.y + 0.3f }, Vec2{ offset.x, offset.y + 0.9f }, 0.3f };
    }

    Body MakeBall(const WorldRef& world, Vec2 position, const ShapeDef& def = ShapeDef{})
    {
        auto body = world.CreateOwnedBody(BodyDef{ .type = BodyType::Dynamic, .position = position });
        REQUIRE(body.has_value());
        REQUIRE(body->CreateShape(def, Circle{ Vec2{}, 0.5f }).has_value());
        return std::move(*body);
    }
} // namespace

TEST_CASE("Explosion pushes bodies away from the center")
{
    GroundScene scene = MakeGroundScene(Vec2{});
    Body closeBall = MakeBall(scene.world, Vec2{ 3.0f, 0.0f });
    Body farBall = MakeBall(scene.world, Vec2{ 40.0f, 0.0f });

    scene.world.Explode(
        ExplosionDef{ .position = Vec2{ 0.0f, 0.0f }, .radius = 1.0f, .falloff = 5.0f, .impulsePerLength = 10.0f });

    CHECK(closeBall.GetLinearVelocity().x > 0.1f);
    CHECK(std::abs(closeBall.GetLinearVelocity().y) < 0.01f);
    CHECK(farBall.GetLinearVelocity() == Vec2{});
}

TEST_CASE("Negative impulse implodes")
{
    GroundScene scene = MakeGroundScene(Vec2{});
    Body ball = MakeBall(scene.world, Vec2{ 3.0f, 0.0f });

    scene.world.Explode(
        ExplosionDef{ .position = Vec2{ 0.0f, 0.0f }, .radius = 1.0f, .falloff = 5.0f, .impulsePerLength = -10.0f });
    CHECK(ball.GetLinearVelocity().x < -0.1f);
}

TEST_CASE("Explosion respects the mask")
{
    GroundScene scene = MakeGroundScene(Vec2{});
    Body ball = MakeBall(scene.world, Vec2{ 3.0f, 0.0f }, ShapeDef{ .filter = Filter{ .categoryBits = 0x2 } });

    scene.world.Explode(ExplosionDef{
        .maskBits = 0x1, .position = Vec2{ 0.0f, 0.0f }, .radius = 1.0f, .falloff = 5.0f, .impulsePerLength = 10.0f });
    CHECK(ball.GetLinearVelocity() == Vec2{});

    scene.world.Explode(ExplosionDef{
        .maskBits = 0x2, .position = Vec2{ 0.0f, 0.0f }, .radius = 1.0f, .falloff = 5.0f, .impulsePerLength = 10.0f });
    CHECK(ball.GetLinearVelocity().x > 0.1f);
}

TEST_CASE("Explosion ignores invalid definitions")
{
    GroundScene scene = MakeGroundScene(Vec2{});
    Body ball = MakeBall(scene.world, Vec2{ 3.0f, 0.0f });
    constexpr float nan = std::numeric_limits<float>::quiet_NaN();

    scene.world.Explode(
        ExplosionDef{ .position = Vec2{ nan, 0.0f }, .radius = 1.0f, .falloff = 5.0f, .impulsePerLength = 10.0f });
    scene.world.Explode(
        ExplosionDef{ .position = Vec2{ 0.0f, 0.0f }, .radius = -1.0f, .falloff = 5.0f, .impulsePerLength = 10.0f });
    scene.world.Explode(
        ExplosionDef{ .position = Vec2{ 0.0f, 0.0f }, .radius = 1.0f, .falloff = -5.0f, .impulsePerLength = 10.0f });
    scene.world.Explode(
        ExplosionDef{ .position = Vec2{ 0.0f, 0.0f }, .radius = 1.0f, .falloff = 5.0f, .impulsePerLength = nan });
    CHECK(ball.GetLinearVelocity() == Vec2{});
}

TEST_CASE("CastMover stops at the ground")
{
    GroundScene scene = MakeGroundScene();

    // The capsule bottom sits 0.7 above the ground, two meters of travel hit after 0.7
    const float fraction = scene.world.CastMover(MakeMover(Vec2{ 0.0f, 0.7f }), Vec2{ 0.0f, -2.0f }, QueryFilter{});
    CHECK(fraction == doctest::Approx(0.35f).epsilon(0.1));

    CHECK(scene.world.CastMover(MakeMover(Vec2{ 0.0f, 0.7f }), Vec2{ 0.0f, 2.0f }, QueryFilter{}) == 1.0f);
}

TEST_CASE("CastMover ignores invalid input")
{
    GroundScene scene = MakeGroundScene();
    constexpr float nan = std::numeric_limits<float>::quiet_NaN();

    const Capsule thin{ Vec2{ 0.0f, 1.0f }, Vec2{ 0.0f, 2.0f }, 0.001f };
    CHECK(scene.world.CastMover(thin, Vec2{ 0.0f, -5.0f }, QueryFilter{}) == 1.0f);
    CHECK(scene.world.CastMover(MakeMover(), Vec2{ nan, 0.0f }, QueryFilter{}) == 1.0f);
    CHECK(scene.world.CastMover(Capsule{ Vec2{ nan, 0.0f }, Vec2{}, 0.3f }, Vec2{ 0.0f, -5.0f }, QueryFilter{}) ==
          1.0f);
}

TEST_CASE("CollideMover gathers planes from overlapping shapes")
{
    GroundScene scene = MakeGroundScene();

    // The capsule bottom is 0.1 below the ground top
    std::vector<ShapeId> shapes;
    std::vector<PlaneResult> planes;
    scene.world.CollideMover(MakeMover(Vec2{ 0.0f, -0.1f }), QueryFilter{},
                             [&](ShapeId id, const PlaneResult& plane)
                             {
                                 shapes.push_back(id);
                                 planes.push_back(plane);
                                 return true;
                             });

    REQUIRE(planes.size() == 1);
    CHECK(shapes[0] == scene.groundShape.GetId());
    CHECK(planes[0].hit);
    CHECK(planes[0].plane.normal.y == doctest::Approx(1.0f).epsilon(0.01));
    CHECK(std::abs(planes[0].plane.normal.x) < 0.01f);
    // The mover is 0.1 deep so it needs a translation of 0.1 along the normal to clear the plane
    CHECK(planes[0].plane.offset == doctest::Approx(0.1f).epsilon(0.05));
}

TEST_CASE("CollideMover finds nothing when clear or invalid")
{
    GroundScene scene = MakeGroundScene();

    int calls = 0;
    const auto count = [&](ShapeId, const PlaneResult&)
    {
        ++calls;
        return true;
    };

    scene.world.CollideMover(MakeMover(Vec2{ 0.0f, 5.0f }), QueryFilter{}, count);
    CHECK(calls == 0);

    scene.world.CollideMover(Capsule{ Vec2{ 0.0f, 0.0f }, Vec2{ 0.0f, 1.0f }, 0.001f }, QueryFilter{}, count);
    CHECK(calls == 0);

    scene.world.CollideMover(MakeMover(Vec2{ 0.0f, -0.1f }), QueryFilter{ .maskBits = 0x2 }, count);
    CHECK(calls == 0);
}

TEST_CASE("SolvePlanes pushes the mover out of a plane")
{
    // Floor at y = 0 and a wall at x = 1 that keeps x below 1
    std::vector<CollisionPlane> planes{ CollisionPlane{ .plane = Plane{ Vec2{ 0.0f, 1.0f }, 0.0f } } };

    const PlaneSolverResult floor = SolvePlanes(Vec2{ 0.0f, -1.0f }, planes);
    CHECK(Near(floor.delta.y, 0.0f, 0.02f));
    CHECK(floor.delta.x == 0.0f);
    CHECK(planes[0].push == doctest::Approx(1.0f).epsilon(0.02));
    CHECK(floor.iterationCount >= 1);

    planes.push_back(CollisionPlane{ .plane = Plane{ Vec2{ -1.0f, 0.0f }, -1.0f } });
    const PlaneSolverResult corner = SolvePlanes(Vec2{ 2.0f, -1.0f }, planes);
    CHECK(Near(corner.delta.x, 1.0f, 0.02f));
    CHECK(Near(corner.delta.y, 0.0f, 0.02f));
    CHECK(planes[0].push > 0.9f);
    CHECK(planes[1].push > 0.9f);
}

TEST_CASE("SolvePlanes edge cases")
{
    SUBCASE("no planes")
    {
        const PlaneSolverResult result = SolvePlanes(Vec2{ 1.0f, 2.0f }, std::span<CollisionPlane>{});
        CHECK(result.delta == Vec2{ 1.0f, 2.0f });
        CHECK(result.iterationCount == 0);
    }

    SUBCASE("soft plane push limit")
    {
        std::vector<CollisionPlane> planes{ CollisionPlane{ .plane = Plane{ Vec2{ 0.0f, 1.0f }, 0.0f },
                                                            .pushLimit = 0.1f } };
        const PlaneSolverResult result = SolvePlanes(Vec2{ 0.0f, -1.0f }, planes);
        CHECK(result.delta.y == doctest::Approx(-0.9f).epsilon(0.01));
        CHECK(planes[0].push == doctest::Approx(0.1f));
    }

    SUBCASE("invalid target")
    {
        std::vector<CollisionPlane> planes{ CollisionPlane{ .plane = Plane{ Vec2{ 0.0f, 1.0f }, 0.0f } } };
        const PlaneSolverResult result = SolvePlanes(Vec2{ std::numeric_limits<float>::quiet_NaN(), 0.0f }, planes);
        CHECK(result.iterationCount == 0);
        CHECK(planes[0].push == 0.0f);
    }

    SUBCASE("more planes than the stack buffer")
    {
        std::vector<CollisionPlane> planes(100, CollisionPlane{ .plane = Plane{ Vec2{ 0.0f, 1.0f }, 0.0f } });
        const PlaneSolverResult result = SolvePlanes(Vec2{ 0.0f, -1.0f }, planes);
        CHECK(Near(result.delta.y, 0.0f, 0.02f));
        CHECK(planes[0].push == doctest::Approx(1.0f).epsilon(0.02));
        CHECK(planes[99].push < 0.001f);
    }
}

TEST_CASE("ClipVector removes the velocity into solved planes")
{
    std::vector<CollisionPlane> planes{ CollisionPlane{ .plane = Plane{ Vec2{ 0.0f, 1.0f }, 0.0f } } };
    (void)SolvePlanes(Vec2{ 0.0f, -1.0f }, planes);

    CHECK(ClipVector(Vec2{ 3.0f, -5.0f }, planes) == Vec2{ 3.0f, 0.0f });
    // Moving away from the plane is untouched
    CHECK(ClipVector(Vec2{ 3.0f, 5.0f }, planes) == Vec2{ 3.0f, 5.0f });

    planes[0].clipVelocity = false;
    CHECK(ClipVector(Vec2{ 3.0f, -5.0f }, planes) == Vec2{ 3.0f, -5.0f });

    planes[0].clipVelocity = true;
    planes[0].push = 0.0f;
    CHECK(ClipVector(Vec2{ 3.0f, -5.0f }, planes) == Vec2{ 3.0f, -5.0f });

    CHECK(ClipVector(Vec2{ 3.0f, -5.0f }, std::span<const CollisionPlane>{}) == Vec2{ 3.0f, -5.0f });
}

TEST_CASE("A mover loop lands on the ground")
{
    GroundScene scene = MakeGroundScene();

    Vec2 position{ 0.0f, 2.0f };
    Vec2 velocity{ 0.0f, -6.0f };
    std::vector<CollisionPlane> planes;

    for (int i = 0; i < 120; ++i)
    {
        planes.clear();
        scene.world.CollideMover(MakeMover(position), QueryFilter{},
                                 [&](ShapeId, const PlaneResult& result)
                                 {
                                     if (result.hit)
                                     {
                                         planes.push_back(CollisionPlane{ .plane = result.plane });
                                     }

                                     return true;
                                 });

        const Vec2 target{ velocity.x * TimeStep, velocity.y * TimeStep };
        const PlaneSolverResult solved = SolvePlanes(target, planes);
        position += solved.delta;
        velocity = ClipVector(velocity, planes);
    }

    // The capsule bottom rests on the ground top within the solver slop
    CHECK(Near(position.y, 0.0f, 0.02f));
    CHECK(velocity.y > -0.01f);
}
