#include "../TestScene.hpp"

#include <cmath>
#include <limits>

using namespace jade::b2d;
using namespace jade::b2d::test;

namespace
{
    // Ground top at y = 0 and a static box spanning y 2 to 3
    struct QueryFixture
    {
        World world;
        Body groundBody;
        Body boxBody;
        ShapeRef groundShape;
        ShapeRef boxShape;

        explicit QueryFixture(const ShapeDef& boxDef = {})
        {
            auto created = World::Create();
            REQUIRE(created.has_value());
            world = std::move(*created);

            auto ground = world.CreateOwnedBody(BodyDef{ .type = BodyType::Static, .position = Vec2{ 0.0f, -1.0f } });
            REQUIRE(ground.has_value());
            groundBody = std::move(*ground);
            auto groundCreated = groundBody.CreateShape(ShapeDef{}, Polygon::MakeBox(50.0f, 1.0f));
            REQUIRE(groundCreated.has_value());
            groundShape = *groundCreated;

            auto box = world.CreateOwnedBody(BodyDef{ .type = BodyType::Static, .position = Vec2{ 0.0f, 2.5f } });
            REQUIRE(box.has_value());
            boxBody = std::move(*box);
            auto boxCreated = boxBody.CreateShape(boxDef, Polygon::MakeBox(1.0f, 0.5f));
            REQUIRE(boxCreated.has_value());
            boxShape = *boxCreated;

            world.Step(TimeStep);
        }
    };

    constexpr float NaN = std::numeric_limits<float>::quiet_NaN();
} // namespace

TEST_CASE("Closest ray cast")
{
    QueryFixture f;

    const RayResult result = f.world.CastRayClosest(Vec2{ 0.0f, 10.0f }, Vec2{ 0.0f, -20.0f }, QueryFilter{});
    REQUIRE(result.hit);
    CHECK(result.shapeId == f.boxShape.GetId());
    CHECK(doctest::Approx(result.point.y).epsilon(1e-4) == 3.0);
    CHECK(doctest::Approx(result.normal.y).epsilon(1e-4) == 1.0);
    CHECK(doctest::Approx(result.fraction).epsilon(1e-4) == 0.35);

    const RayResult miss = f.world.CastRayClosest(Vec2{ 0.0f, 10.0f }, Vec2{ 0.0f, 20.0f }, QueryFilter{});
    CHECK(!miss.hit);
}

TEST_CASE("Ray cast query filter")
{
    QueryFixture f{ ShapeDef{ .filter = Filter{ .categoryBits = 4 } } };

    const Vec2 origin{ 0.0f, 10.0f };
    const Vec2 translation{ 0.0f, -20.0f };

    const RayResult onlyBox = f.world.CastRayClosest(origin, translation, QueryFilter{ .maskBits = 4 });
    REQUIRE(onlyBox.hit);
    CHECK(onlyBox.shapeId == f.boxShape.GetId());

    const RayResult onlyGround = f.world.CastRayClosest(origin, translation, QueryFilter{ .maskBits = 1 });
    REQUIRE(onlyGround.hit);
    CHECK(onlyGround.shapeId == f.groundShape.GetId());

    CHECK(!f.world.CastRayClosest(origin, translation, QueryFilter{ .maskBits = 0 }).hit);
}

TEST_CASE("Ray cast callback controls the cast")
{
    QueryFixture f;

    const Vec2 origin{ 0.0f, 10.0f };
    const Vec2 translation{ 0.0f, -20.0f };

    int collected = 0;
    f.world.CastRay(origin, translation, QueryFilter{},
                    [&](const CastHit&) -> float
                    {
                        ++collected;
                        return 1.0f;
                    });
    CHECK(collected == 2);

    int stopped = 0;
    f.world.CastRay(origin, translation, QueryFilter{},
                    [&](const CastHit&) -> float
                    {
                        ++stopped;
                        return 0.0f;
                    });
    CHECK(stopped == 1);

    CastHit closest{};
    closest.fraction = 2.0f;
    f.world.CastRay(origin, translation, QueryFilter{},
                    [&](const CastHit& hit) -> float
                    {
                        if (hit.fraction < closest.fraction)
                        {
                            closest = hit;
                        }

                        return hit.fraction;
                    });
    CHECK(closest.shapeId == f.boxShape.GetId());

    CastHit accepted{};
    accepted.fraction = 2.0f;
    const ShapeId boxId = f.boxShape.GetId();
    f.world.CastRay(origin, translation, QueryFilter{},
                    [&](const CastHit& hit) -> float
                    {
                        if (hit.shapeId == boxId)
                        {
                            return -1.0f;
                        }

                        accepted = hit;
                        return hit.fraction;
                    });
    CHECK(accepted.shapeId == f.groundShape.GetId());
}

TEST_CASE("Overlap AABB")
{
    QueryFixture f;

    int both = 0;
    f.world.OverlapAABB(AABB{ Vec2{ -2.0f, -0.5f }, Vec2{ 2.0f, 4.0f } }, QueryFilter{},
                        [&](ShapeId)
                        {
                            ++both;
                            return true;
                        });
    CHECK(both == 2);

    ShapeId only{};
    int onlyCount = 0;
    f.world.OverlapAABB(AABB{ Vec2{ -2.0f, 1.0f }, Vec2{ 2.0f, 4.0f } }, QueryFilter{},
                        [&](ShapeId id)
                        {
                            only = id;
                            ++onlyCount;
                            return true;
                        });
    CHECK(onlyCount == 1);
    CHECK(only == f.boxShape.GetId());

    int stopped = 0;
    f.world.OverlapAABB(AABB{ Vec2{ -2.0f, -0.5f }, Vec2{ 2.0f, 4.0f } }, QueryFilter{},
                        [&](ShapeId)
                        {
                            ++stopped;
                            return false;
                        });
    CHECK(stopped == 1);
}

TEST_CASE("Overlap shape")
{
    QueryFixture f;

    auto collect = [&f](const ShapeProxy& proxy)
    {
        std::vector<ShapeId> found;
        f.world.OverlapShape(proxy, QueryFilter{},
                             [&found](ShapeId id)
                             {
                                 found.push_back(id);
                                 return true;
                             });
        return found;
    };

    const auto nearBox = collect(ShapeProxy::FromCircle(Circle{ Vec2{ 0.0f, 3.3f }, 0.5f }));
    REQUIRE(nearBox.size() == 1);
    CHECK(nearBox[0] == f.boxShape.GetId());

    const auto polygon = collect(ShapeProxy::FromPolygon(Polygon::MakeOffsetBox(0.5f, 0.5f, Vec2{ 0.0f, 2.5f })));
    REQUIRE(polygon.size() == 1);
    CHECK(polygon[0] == f.boxShape.GetId());

    CHECK(collect(ShapeProxy::FromCircle(Circle{ Vec2{ 0.0f, -10.0f }, 0.5f })).empty());
}

TEST_CASE("Shape cast")
{
    QueryFixture f;

    CastHit closest{};
    closest.fraction = 2.0f;
    f.world.CastShape(ShapeProxy::FromCircle(Circle{ Vec2{ 0.0f, 10.0f }, 0.25f }), Vec2{ 0.0f, -20.0f }, QueryFilter{},
                      [&](const CastHit& hit) -> float
                      {
                          if (hit.fraction < closest.fraction)
                          {
                              closest = hit;
                          }

                          return hit.fraction;
                      });

    CHECK(closest.shapeId == f.boxShape.GetId());
    CHECK(doctest::Approx(closest.fraction).epsilon(1e-3) == 0.3375);
}

TEST_CASE("Invalid query input is rejected without calling back")
{
    QueryFixture f;

    int calls = 0;
    auto count = [&calls](ShapeId)
    {
        ++calls;
        return true;
    };
    auto countCast = [&calls](const CastHit&) -> float
    {
        ++calls;
        return 1.0f;
    };

    CHECK(!f.world.CastRayClosest(Vec2{ NaN, 0.0f }, Vec2{ 0.0f, -1.0f }, QueryFilter{}).hit);
    CHECK(!f.world.CastRayClosest(Vec2{ 0.0f, 0.0f }, Vec2{ 0.0f, NaN }, QueryFilter{}).hit);

    f.world.CastRay(Vec2{ NaN, 0.0f }, Vec2{ 0.0f, -1.0f }, QueryFilter{}, countCast);
    f.world.CastShape(ShapeProxy::FromCircle(Circle{ Vec2{}, 0.5f }), Vec2{ NaN, 0.0f }, QueryFilter{}, countCast);
    f.world.OverlapAABB(AABB{ Vec2{ 1.0f, 1.0f }, Vec2{ -1.0f, -1.0f } }, QueryFilter{}, count);
    f.world.OverlapAABB(AABB{ Vec2{ NaN, 0.0f }, Vec2{ 1.0f, 1.0f } }, QueryFilter{}, count);

    CHECK(calls == 0);
}

TEST_CASE("ShapeProxy factories")
{
    const std::vector<Vec2> points{ Vec2{ 0.0f, 0.0f }, Vec2{ 1.0f, 0.0f }, Vec2{ 0.0f, 1.0f } };

    const auto triangle = ShapeProxy::FromPoints(points, 0.1f);
    REQUIRE(triangle.has_value());
    CHECK(triangle->GetPoints().size() == 3);
    CHECK(triangle->GetRadius() == 0.1f);

    CHECK(!ShapeProxy::FromPoints({}).has_value());
    CHECK(!ShapeProxy::FromPoints(points, -1.0f).has_value());
    CHECK(!ShapeProxy::FromPoints(std::vector<Vec2>(MaxPolygonVertices + 1)).has_value());
    CHECK(!ShapeProxy::FromPoints(std::vector<Vec2>{ Vec2{ NaN, 0.0f } }).has_value());

    CHECK(ShapeProxy::FromCircle(Circle{ Vec2{ 1.0f, 2.0f }, 0.5f }).GetPoints().size() == 1);
    CHECK(ShapeProxy::FromCapsule(Capsule{ Vec2{}, Vec2{ 0.0f, 1.0f }, 0.5f }).GetPoints().size() == 2);

    const ShapeProxy box = ShapeProxy::FromPolygon(Polygon::MakeBox(1.0f, 1.0f));
    CHECK(box.GetPoints().size() == 4);
    CHECK(box.GetRadius() == 0.0f);
}
