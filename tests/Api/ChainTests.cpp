#include "../TestScene.hpp"

#include <limits>
#include <vector>

using namespace jade::b2d;
using namespace jade::b2d::test;

namespace
{
    // Listed right to left so the collision side faces up
    const std::vector<Vec2> TerrainPoints{ Vec2{ 10.0f, 0.0f }, Vec2{ 5.0f, 0.0f }, Vec2{ 0.0f, 1.0f },
                                           Vec2{ -5.0f, 0.0f }, Vec2{ -10.0f, 0.0f } };

    ChainDef MakeTerrain()
    {
        ChainDef def;
        def.points = TerrainPoints;
        def.ghost1 = Vec2{ 11.0f, 0.0f };
        def.ghost2 = Vec2{ -11.0f, 0.0f };
        return def;
    }

    struct ChainScene
    {
        World world;
        Body ground;
    };

    ChainScene MakeChainScene()
    {
        ChainScene scene;

        auto world = World::Create();
        REQUIRE(world.has_value());
        scene.world = std::move(*world);

        auto ground = scene.world.CreateOwnedBody(BodyDef{ .type = BodyType::Static });
        REQUIRE(ground.has_value());
        scene.ground = std::move(*ground);

        return scene;
    }
} // namespace

TEST_CASE("Open chain creates one segment per edge")
{
    ChainScene scene = MakeChainScene();

    auto chain = scene.ground.CreateOwnedChain(MakeTerrain());
    REQUIRE(chain.has_value());
    CHECK(chain->IsValid());
    CHECK(chain->GetWorldId() == scene.world.GetId());
    CHECK(chain->GetSegmentCount() == 4);
    CHECK(scene.ground.GetShapeCount() == 4);

    const std::vector<ShapeRef> segments = chain->GetSegments();
    REQUIRE(segments.size() == 4);
    for (std::size_t i = 0; i < segments.size(); ++i)
    {
        CHECK(segments[i].IsValid());
        CHECK(segments[i].GetType() == ShapeType::ChainSegment);
        CHECK(segments[i].GetParentChain() == chain->GetId());

        const auto segment = segments[i].GetChainSegment();
        REQUIRE(segment.has_value());
        CHECK(segment->segment.point1 == TerrainPoints[i]);
        CHECK(segment->segment.point2 == TerrainPoints[i + 1]);
    }

    CHECK(segments.front().GetChainSegment()->ghost1 == Vec2{ 11.0f, 0.0f });
    CHECK(segments.back().GetChainSegment()->ghost2 == Vec2{ -11.0f, 0.0f });
    CHECK(segments[1].GetChainSegment()->ghost1 == TerrainPoints[0]);
    CHECK(segments[1].GetChainSegment()->ghost2 == TerrainPoints[3]);
}

TEST_CASE("Loop chain connects the last point to the first")
{
    ChainScene scene = MakeChainScene();

    // Counter clockwise square, the collision side faces out
    const std::vector<Vec2> square{ Vec2{ -1.0f, -1.0f }, Vec2{ 1.0f, -1.0f }, Vec2{ 1.0f, 1.0f },
                                    Vec2{ -1.0f, 1.0f } };
    ChainDef def;
    def.points = square;
    def.isLoop = true;

    auto chain = scene.ground.CreateOwnedChain(def);
    REQUIRE(chain.has_value());
    CHECK(chain->GetSegmentCount() == 4);

    const std::vector<ShapeRef> segments = chain->GetSegments();
    REQUIRE(segments.size() == 4);
    CHECK(segments[3].GetChainSegment()->segment.point1 == square[3]);
    CHECK(segments[3].GetChainSegment()->segment.point2 == square[0]);
    CHECK(segments[0].GetChainSegment()->ghost1 == square[3]);
    CHECK(segments[3].GetChainSegment()->ghost2 == square[1]);
}

TEST_CASE("Chain creation rejects bad input")
{
    ChainScene scene = MakeChainScene();
    constexpr float nan = std::numeric_limits<float>::quiet_NaN();

    SUBCASE("too few points")
    {
        const std::vector<Vec2> one{ Vec2{ 0.0f, 0.0f } };
        ChainDef def = MakeTerrain();
        def.points = one;
        CHECK(scene.ground.CreateChain(def).error() == Error::InvalidGeometry);

        const std::vector<Vec2> two{ Vec2{ 0.0f, 0.0f }, Vec2{ 1.0f, 0.0f } };
        def.points = two;
        def.isLoop = true;
        CHECK(scene.ground.CreateChain(def).error() == Error::InvalidGeometry);
    }

    SUBCASE("open chain without ghost points")
    {
        ChainDef def;
        def.points = TerrainPoints;
        CHECK(scene.ground.CreateChain(def).error() == Error::InvalidGeometry);
    }

    SUBCASE("points too close or not finite")
    {
        const std::vector<Vec2> close{ Vec2{ 0.0f, 0.0f }, Vec2{ 0.0001f, 0.0f }, Vec2{ 2.0f, 0.0f } };
        ChainDef def = MakeTerrain();
        def.points = close;
        CHECK(scene.ground.CreateChain(def).error() == Error::InvalidGeometry);

        const std::vector<Vec2> bad{ Vec2{ 0.0f, 0.0f }, Vec2{ nan, 0.0f }, Vec2{ 2.0f, 0.0f } };
        def.points = bad;
        CHECK(scene.ground.CreateChain(def).error() == Error::InvalidGeometry);

        ChainDef closeGhost = MakeTerrain();
        closeGhost.ghost1 = TerrainPoints.front();
        CHECK(scene.ground.CreateChain(closeGhost).error() == Error::InvalidGeometry);
    }

    SUBCASE("materials")
    {
        const std::vector<SurfaceMaterial> two(2);
        ChainDef def = MakeTerrain();
        def.materials = two;
        CHECK(scene.ground.CreateChain(def).error() == Error::InvalidDefinition);

        const std::vector<SurfaceMaterial> negative{ SurfaceMaterial{ .friction = -1.0f } };
        def.materials = negative;
        CHECK(scene.ground.CreateChain(def).error() == Error::InvalidDefinition);
    }

    SUBCASE("bad body")
    {
        CHECK(BodyRef{}.CreateChain(MakeTerrain()).error() == Error::InvalidHandle);
    }

    CHECK(scene.ground.GetShapeCount() == 0);
}

TEST_CASE("Chain owner destroys its segments on scope exit")
{
    ChainScene scene = MakeChainScene();

    ChainRef ref;
    std::vector<ShapeRef> segments;
    {
        auto chain = scene.ground.CreateOwnedChain(MakeTerrain());
        REQUIRE(chain.has_value());
        ref = *chain;
        segments = chain->GetSegments();
        CHECK(scene.ground.GetShapeCount() == 4);
    }

    CHECK_FALSE(ref.IsValid());
    CHECK(scene.ground.GetShapeCount() == 0);
    for (const ShapeRef& segment : segments)
    {
        CHECK_FALSE(segment.IsValid());
    }
}

TEST_CASE("Chain owner move and release")
{
    ChainScene scene = MakeChainScene();

    auto created = scene.ground.CreateOwnedChain(MakeTerrain());
    REQUIRE(created.has_value());

    Chain first = std::move(*created);
    CHECK(first.IsValid());
    CHECK_FALSE(created->IsValid());

    Chain second;
    second = std::move(first);
    CHECK(second.IsValid());
    CHECK(first.GetId().IsNull());

    const ChainRef released = second.Release();
    CHECK(second.GetId().IsNull());
    CHECK(released.IsValid());
    CHECK(scene.ground.GetShapeCount() == 4);

    released.Destroy();
    CHECK_FALSE(released.IsValid());
    CHECK(scene.ground.GetShapeCount() == 0);
}

TEST_CASE("Chain materials")
{
    ChainScene scene = MakeChainScene();

    SUBCASE("default material")
    {
        auto chain = scene.ground.CreateOwnedChain(MakeTerrain());
        REQUIRE(chain.has_value());
        CHECK(chain->GetSurfaceMaterial(0)->friction == doctest::Approx(0.6f));
    }

    SUBCASE("one material for the whole chain")
    {
        const std::vector<SurfaceMaterial> one{ SurfaceMaterial{ .friction = 0.2f, .restitution = 0.3f } };
        ChainDef def = MakeTerrain();
        def.materials = one;

        auto chain = scene.ground.CreateOwnedChain(def);
        REQUIRE(chain.has_value());
        for (const ShapeRef& segment : chain->GetSegments())
        {
            CHECK(segment.GetFriction() == doctest::Approx(0.2f));
            CHECK(segment.GetRestitution() == doctest::Approx(0.3f));
        }
    }

    SUBCASE("one material per segment")
    {
        const std::vector<SurfaceMaterial> four{ SurfaceMaterial{ .friction = 0.1f },
                                                 SurfaceMaterial{ .friction = 0.2f },
                                                 SurfaceMaterial{ .friction = 0.3f },
                                                 SurfaceMaterial{ .friction = 0.4f } };
        ChainDef def = MakeTerrain();
        def.materials = four;

        auto chain = scene.ground.CreateOwnedChain(def);
        REQUIRE(chain.has_value());
        CHECK(chain->GetSurfaceMaterial(2)->friction == doctest::Approx(0.3f));

        CHECK(chain->SetSurfaceMaterial(2, SurfaceMaterial{ .friction = 0.9f }));
        CHECK(chain->GetSurfaceMaterial(2)->friction == doctest::Approx(0.9f));
        CHECK(chain->GetSurfaceMaterial(1)->friction == doctest::Approx(0.2f));

        chain->SetAllSurfaceMaterials(SurfaceMaterial{ .friction = 0.5f });
        CHECK(chain->GetSurfaceMaterial(0)->friction == doctest::Approx(0.5f));
        CHECK(chain->GetSurfaceMaterial(3)->friction == doctest::Approx(0.5f));
    }

    SUBCASE("bad indices and materials are rejected")
    {
        auto chain = scene.ground.CreateOwnedChain(MakeTerrain());
        REQUIRE(chain.has_value());
        CHECK_FALSE(chain->SetSurfaceMaterial(-1, SurfaceMaterial{}));
        CHECK_FALSE(chain->SetSurfaceMaterial(4, SurfaceMaterial{}));
        CHECK_FALSE(chain->SetSurfaceMaterial(0, SurfaceMaterial{ .friction = -1.0f }));
        CHECK_FALSE(chain->GetSurfaceMaterial(-1).has_value());
        CHECK_FALSE(chain->GetSurfaceMaterial(4).has_value());
        CHECK(chain->GetSurfaceMaterial(0)->friction == doctest::Approx(0.6f));
    }
}

TEST_CASE("Ball rests on a chain")
{
    ChainScene scene = MakeChainScene();

    auto chain = scene.ground.CreateOwnedChain(MakeTerrain());
    REQUIRE(chain.has_value());

    auto ball = scene.world.CreateOwnedBody(BodyDef{ .type = BodyType::Dynamic, .position = Vec2{ -7.0f, 4.0f } });
    REQUIRE(ball.has_value());
    REQUIRE(ball->CreateShape(ShapeDef{}, Circle{ Vec2{}, 0.5f }).has_value());

    for (int i = 0; i < 180; ++i)
    {
        scene.world.Step(TimeStep);
    }

    CHECK(ball->GetPosition().y == doctest::Approx(0.5f).epsilon(0.05));
}

TEST_CASE("Chain collides from the right side only")
{
    ChainScene scene = MakeChainScene();

    // The same terrain listed left to right faces down, so a ball dropped from above falls through
    std::vector<Vec2> reversed(TerrainPoints.rbegin(), TerrainPoints.rend());
    ChainDef def;
    def.points = reversed;
    def.ghost1 = Vec2{ -11.0f, 0.0f };
    def.ghost2 = Vec2{ 11.0f, 0.0f };
    auto chain = scene.ground.CreateOwnedChain(def);
    REQUIRE(chain.has_value());

    auto ball = scene.world.CreateOwnedBody(BodyDef{ .type = BodyType::Dynamic, .position = Vec2{ -7.0f, 4.0f } });
    REQUIRE(ball.has_value());
    REQUIRE(ball->CreateShape(ShapeDef{}, Circle{ Vec2{}, 0.5f }).has_value());

    for (int i = 0; i < 120; ++i)
    {
        scene.world.Step(TimeStep);
    }

    CHECK(ball->GetPosition().y < -5.0f);
}

TEST_CASE("Ray cast hits a chain segment")
{
    ChainScene scene = MakeChainScene();

    auto chain = scene.ground.CreateOwnedChain(MakeTerrain());
    REQUIRE(chain.has_value());

    const RayResult hit = scene.world.CastRayClosest(Vec2{ -7.0f, 3.0f }, Vec2{ 0.0f, -6.0f }, QueryFilter{});
    REQUIRE(hit.hit);
    CHECK(hit.point.y == doctest::Approx(0.0f).epsilon(0.01));
    CHECK(hit.normal.y == doctest::Approx(1.0f).epsilon(0.01));
    CHECK(ShapeRef{ hit.shapeId }.GetParentChain() == chain->GetId());
}

TEST_CASE("Standalone chain segment shape")
{
    ChainScene scene = MakeChainScene();

    const ChainSegment segment{ Vec2{ 6.0f, 0.0f }, Segment{ Vec2{ 5.0f, 0.0f }, Vec2{ -5.0f, 0.0f } },
                                Vec2{ -6.0f, 0.0f } };
    auto shape = scene.ground.CreateOwnedShape(ShapeDef{}, segment);
    REQUIRE(shape.has_value());
    CHECK(shape->GetType() == ShapeType::ChainSegment);
    CHECK(shape->GetParentChain().IsNull());
    CHECK(shape->GetChainSegment()->segment == segment.segment);

    const ChainSegment tooShort{ Vec2{ 1.0f, 0.0f }, Segment{ Vec2{ 0.0f, 0.0f }, Vec2{ 0.0001f, 0.0f } },
                                 Vec2{ -1.0f, 0.0f } };
    CHECK(scene.ground.CreateShape(ShapeDef{}, tooShort).error() == Error::InvalidGeometry);

    // Other shape types report no chain data
    auto circle = scene.ground.CreateOwnedShape(ShapeDef{}, Circle{ Vec2{}, 1.0f });
    REQUIRE(circle.has_value());
    CHECK_FALSE(circle->GetChainSegment().has_value());
    CHECK(circle->GetParentChain().IsNull());
}
