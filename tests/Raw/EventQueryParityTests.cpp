#include <jade/b2d/JadeBox2D.hpp>

#include "ConvertWorld.hpp"

#include <doctest/doctest.h>

#include <vector>

using namespace jade::b2d;

namespace
{
    constexpr float TimeStep{ 1.0f / 60.0f };
    constexpr int BodyCount{ 12 };
    constexpr int StepCount{ 150 };

    struct RawScene
    {
        b2WorldId world{};
        b2ShapeId sensor{};
    };

    RawScene BuildRaw()
    {
        RawScene scene;

        b2WorldDef worldDef = b2DefaultWorldDef();
        scene.world = b2CreateWorld(&worldDef);

        b2BodyDef groundDef = b2DefaultBodyDef();
        groundDef.position = b2Vec2{ 0.0f, -1.0f };
        const b2BodyId ground = b2CreateBody(scene.world, &groundDef);
        const b2Polygon groundBox = b2MakeBox(50.0f, 1.0f);
        const b2ShapeDef groundShapeDef = b2DefaultShapeDef();
        b2CreatePolygonShape(ground, &groundShapeDef, &groundBox);

        b2BodyDef sensorBodyDef = b2DefaultBodyDef();
        sensorBodyDef.position = b2Vec2{ 0.0f, 3.0f };
        const b2BodyId sensorBody = b2CreateBody(scene.world, &sensorBodyDef);
        b2ShapeDef sensorDef = b2DefaultShapeDef();
        sensorDef.isSensor = true;
        sensorDef.enableSensorEvents = true;
        const b2Polygon sensorBox = b2MakeBox(3.0f, 1.0f);
        scene.sensor = b2CreatePolygonShape(sensorBody, &sensorDef, &sensorBox);

        for (int i = 0; i < BodyCount; ++i)
        {
            b2BodyDef def = b2DefaultBodyDef();
            def.type = b2_dynamicBody;
            def.position = b2Vec2{ 0.3f * static_cast<float>(i % 3), 2.0f + 1.3f * static_cast<float>(i) };
            const b2BodyId body = b2CreateBody(scene.world, &def);

            b2ShapeDef shapeDef = b2DefaultShapeDef();
            shapeDef.enableContactEvents = true;
            shapeDef.enableHitEvents = true;
            shapeDef.enableSensorEvents = true;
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
        }

        return scene;
    }

    struct WrapperScene
    {
        World world;
        std::vector<Body> bodies;
        ShapeRef sensor;
    };

    WrapperScene BuildWrapper()
    {
        WrapperScene scene;

        auto world = World::Create();
        REQUIRE(world.has_value());
        scene.world = std::move(*world);

        auto ground = scene.world.CreateOwnedBody(BodyDef{ .type = BodyType::Static, .position = Vec2{ 0.0f, -1.0f } });
        REQUIRE(ground.has_value());
        REQUIRE(ground->CreateShape(ShapeDef{}, Polygon::MakeBox(50.0f, 1.0f)).has_value());
        scene.bodies.push_back(std::move(*ground));

        auto sensorBody =
            scene.world.CreateOwnedBody(BodyDef{ .type = BodyType::Static, .position = Vec2{ 0.0f, 3.0f } });
        REQUIRE(sensorBody.has_value());
        auto sensor = sensorBody->CreateShape(ShapeDef{ .isSensor = true, .enableSensorEvents = true },
                                              Polygon::MakeBox(3.0f, 1.0f));
        REQUIRE(sensor.has_value());
        scene.sensor = *sensor;
        scene.bodies.push_back(std::move(*sensorBody));

        for (int i = 0; i < BodyCount; ++i)
        {
            auto body = scene.world.CreateOwnedBody(
                BodyDef{ .type = BodyType::Dynamic,
                         .position = Vec2{ 0.3f * static_cast<float>(i % 3), 2.0f + 1.3f * static_cast<float>(i) } });
            REQUIRE(body.has_value());

            const ShapeDef shapeDef{ .enableSensorEvents = true, .enableContactEvents = true, .enableHitEvents = true };
            if (i % 2 == 0)
            {
                REQUIRE(body->CreateShape(shapeDef, Polygon::MakeBox(0.5f, 0.5f)).has_value());
            }
            else
            {
                REQUIRE(body->CreateShape(shapeDef, Circle{ Vec2{}, 0.5f }).has_value());
            }

            scene.bodies.push_back(std::move(*body));
        }

        return scene;
    }

    // Both worlds exist at once so they sit in different Box2D world slots, compare everything but the slot
    template <typename Id>
    std::uint64_t SlotFree(const Id& id)
    {
        return id.ToU64() & ~(std::uint64_t{ 0xFFFF } << 16);
    }

    bool SameShape(ShapeId a, ShapeId b)
    {
        return SlotFree(a) == SlotFree(b);
    }

    bool SameBody(BodyId a, BodyId b)
    {
        return SlotFree(a) == SlotFree(b);
    }

    bool SameContact(ContactId a, b2ContactId b)
    {
        const b2ContactId other = detail::Cast<b2ContactId>(a);
        return other.index1 == b.index1 && other.generation == b.generation;
    }

    bool SameShapes(const std::vector<ShapeId>& a, const std::vector<ShapeId>& b)
    {
        if (a.size() != b.size())
        {
            return false;
        }

        for (std::size_t i = 0; i < a.size(); ++i)
        {
            if (!SameShape(a[i], b[i]))
            {
                return false;
            }
        }

        return true;
    }

    bool OverlapCollect(b2ShapeId shapeId, void* pContext)
    {
        static_cast<std::vector<ShapeId>*>(pContext)->push_back(detail::FromC(shapeId));
        return true;
    }

    float CastCollect(b2ShapeId shapeId, b2Pos point, b2Vec2 normal, float fraction, void* pContext)
    {
        static_cast<std::vector<CastHit>*>(pContext)->push_back(
            { detail::FromC(shapeId), detail::FromC(point), detail::FromC(normal), fraction });
        return 1.0f;
    }
} // namespace

TEST_CASE("Events match raw Box2D every step")
{
    const RawScene raw = BuildRaw();
    WrapperScene wrapped = BuildWrapper();

    int begins = 0;
    int ends = 0;
    int hits = 0;
    int sensorBegins = 0;
    int moves = 0;

    for (int step = 0; step < StepCount; ++step)
    {
        b2World_Step(raw.world, TimeStep, 4);
        wrapped.world.Step(TimeStep, 4);

        const b2ContactEvents rc = b2World_GetContactEvents(raw.world);
        const ContactEvents wc = wrapped.world.GetContactEvents();
        REQUIRE(static_cast<int>(wc.begin.size()) == rc.beginCount);
        REQUIRE(static_cast<int>(wc.end.size()) == rc.endCount);
        REQUIRE(static_cast<int>(wc.hit.size()) == rc.hitCount);

        for (int i = 0; i < rc.beginCount; ++i)
        {
            CHECK(SameShape(wc.begin[static_cast<std::size_t>(i)].shapeIdA, detail::FromC(rc.beginEvents[i].shapeIdA)));
            CHECK(SameShape(wc.begin[static_cast<std::size_t>(i)].shapeIdB, detail::FromC(rc.beginEvents[i].shapeIdB)));
            CHECK(SameContact(wc.begin[static_cast<std::size_t>(i)].contactId, rc.beginEvents[i].contactId));
        }

        for (int i = 0; i < rc.endCount; ++i)
        {
            CHECK(SameShape(wc.end[static_cast<std::size_t>(i)].shapeIdA, detail::FromC(rc.endEvents[i].shapeIdA)));
            CHECK(SameShape(wc.end[static_cast<std::size_t>(i)].shapeIdB, detail::FromC(rc.endEvents[i].shapeIdB)));
        }

        for (int i = 0; i < rc.hitCount; ++i)
        {
            const ContactHitEvent& w = wc.hit[static_cast<std::size_t>(i)];
            CHECK(SameShape(w.shapeIdA, detail::FromC(rc.hitEvents[i].shapeIdA)));
            CHECK(SameShape(w.shapeIdB, detail::FromC(rc.hitEvents[i].shapeIdB)));
            CHECK(w.point == detail::FromC(rc.hitEvents[i].point));
            CHECK(w.normal == detail::FromC(rc.hitEvents[i].normal));
            CHECK(w.approachSpeed == rc.hitEvents[i].approachSpeed);
        }

        const b2SensorEvents rs = b2World_GetSensorEvents(raw.world);
        const SensorEvents ws = wrapped.world.GetSensorEvents();
        REQUIRE(static_cast<int>(ws.begin.size()) == rs.beginCount);
        REQUIRE(static_cast<int>(ws.end.size()) == rs.endCount);

        for (int i = 0; i < rs.beginCount; ++i)
        {
            CHECK(SameShape(ws.begin[static_cast<std::size_t>(i)].sensorShapeId,
                            detail::FromC(rs.beginEvents[i].sensorShapeId)));
            CHECK(SameShape(ws.begin[static_cast<std::size_t>(i)].visitorShapeId,
                            detail::FromC(rs.beginEvents[i].visitorShapeId)));
        }

        const b2BodyEvents rb = b2World_GetBodyEvents(raw.world);
        const BodyEvents wb = wrapped.world.GetBodyEvents();
        REQUIRE(static_cast<int>(wb.move.size()) == rb.moveCount);

        for (int i = 0; i < rb.moveCount; ++i)
        {
            const BodyMoveEvent& w = wb.move[static_cast<std::size_t>(i)];
            CHECK(SameBody(w.bodyId, detail::FromC(rb.moveEvents[i].bodyId)));
            CHECK(w.transform == detail::FromC(rb.moveEvents[i].transform));
            CHECK(w.fellAsleep == rb.moveEvents[i].fellAsleep);
        }

        begins += rc.beginCount;
        ends += rc.endCount;
        hits += rc.hitCount;
        sensorBegins += rs.beginCount;
        moves += rb.moveCount;
    }

    CHECK(begins > 0);
    CHECK(ends > 0);
    CHECK(hits > 0);
    CHECK(sensorBegins > 0);
    CHECK(moves > 0);
    CHECK(wrapped.world.GetStateHash() == b2World_GetStateHash(raw.world));

    b2DestroyWorld(raw.world);
}

TEST_CASE("Queries match raw Box2D")
{
    const RawScene raw = BuildRaw();
    WrapperScene wrapped = BuildWrapper();

    for (int step = 0; step < 90; ++step)
    {
        b2World_Step(raw.world, TimeStep, 4);
        wrapped.world.Step(TimeStep, 4);
    }

    const b2QueryFilter rawFilter{ B2_DEFAULT_CATEGORY_BITS, B2_DEFAULT_MASK_BITS };
    const QueryFilter filter{};

    const Vec2 origin{ -4.0f, 12.0f };
    const Vec2 translation{ 3.0f, -20.0f };

    const b2RayResult rayRaw =
        b2World_CastRayClosest(raw.world, detail::ToC(origin), detail::ToC(translation), rawFilter);
    const RayResult rayWrapped = wrapped.world.CastRayClosest(origin, translation, filter);
    CHECK(rayWrapped.hit == rayRaw.hit);
    CHECK(SameShape(rayWrapped.shapeId, detail::FromC(rayRaw.shapeId)));
    CHECK(rayWrapped.point == detail::FromC(rayRaw.point));
    CHECK(rayWrapped.normal == detail::FromC(rayRaw.normal));
    CHECK(rayWrapped.fraction == rayRaw.fraction);

    std::vector<CastHit> castRaw;
    b2World_CastRay(raw.world, detail::ToC(origin), detail::ToC(translation), rawFilter, &CastCollect, &castRaw);
    std::vector<CastHit> castWrapped;
    wrapped.world.CastRay(origin, translation, filter,
                          [&castWrapped](const CastHit& hit) -> float
                          {
                              castWrapped.push_back(hit);
                              return 1.0f;
                          });
    REQUIRE(castWrapped.size() == castRaw.size());
    for (std::size_t i = 0; i < castRaw.size(); ++i)
    {
        CHECK(SameShape(castWrapped[i].shapeId, castRaw[i].shapeId));
        CHECK(castWrapped[i].point == castRaw[i].point);
        CHECK(castWrapped[i].normal == castRaw[i].normal);
        CHECK(castWrapped[i].fraction == castRaw[i].fraction);
    }

    const AABB box{ Vec2{ -3.0f, 0.0f }, Vec2{ 3.0f, 8.0f } };
    std::vector<ShapeId> overlapRaw;
    b2World_OverlapAABB(raw.world, b2Pos_zero, detail::ToC(box), rawFilter, &OverlapCollect, &overlapRaw);
    std::vector<ShapeId> overlapWrapped;
    wrapped.world.OverlapAABB(box, filter,
                              [&overlapWrapped](ShapeId id)
                              {
                                  overlapWrapped.push_back(id);
                                  return true;
                              });
    CHECK(!overlapRaw.empty());
    CHECK(SameShapes(overlapWrapped, overlapRaw));

    const b2Vec2 proxyPoints[2]{ { -1.0f, 1.0f }, { 1.0f, 1.0f } };
    const b2ShapeProxy proxyRaw = b2MakeProxy(proxyPoints, 2, 0.75f);
    const ShapeProxy proxyWrapped = ShapeProxy::FromCapsule(Capsule{ Vec2{ -1.0f, 1.0f }, Vec2{ 1.0f, 1.0f }, 0.75f });

    std::vector<ShapeId> shapeOverlapRaw;
    b2World_OverlapShape(raw.world, b2Pos_zero, &proxyRaw, rawFilter, &OverlapCollect, &shapeOverlapRaw);
    std::vector<ShapeId> shapeOverlapWrapped;
    wrapped.world.OverlapShape(proxyWrapped, filter,
                               [&shapeOverlapWrapped](ShapeId id)
                               {
                                   shapeOverlapWrapped.push_back(id);
                                   return true;
                               });
    CHECK(SameShapes(shapeOverlapWrapped, shapeOverlapRaw));

    const b2Vec2 castPoint[1]{ { 0.0f, 20.0f } };
    const b2ShapeProxy castProxyRaw = b2MakeProxy(castPoint, 1, 0.4f);
    std::vector<CastHit> shapeCastRaw;
    b2World_CastShape(raw.world, b2Pos_zero, &castProxyRaw, b2Vec2{ 0.0f, -30.0f }, rawFilter, &CastCollect,
                      &shapeCastRaw);
    std::vector<CastHit> shapeCastWrapped;
    wrapped.world.CastShape(ShapeProxy::FromCircle(Circle{ Vec2{ 0.0f, 20.0f }, 0.4f }), Vec2{ 0.0f, -30.0f }, filter,
                            [&shapeCastWrapped](const CastHit& hit) -> float
                            {
                                shapeCastWrapped.push_back(hit);
                                return 1.0f;
                            });
    REQUIRE(shapeCastWrapped.size() == shapeCastRaw.size());
    CHECK(!shapeCastRaw.empty());
    for (std::size_t i = 0; i < shapeCastRaw.size(); ++i)
    {
        CHECK(SameShape(shapeCastWrapped[i].shapeId, shapeCastRaw[i].shapeId));
        CHECK(shapeCastWrapped[i].fraction == shapeCastRaw[i].fraction);
    }

    b2DestroyWorld(raw.world);
}

TEST_CASE("Sensor overlaps match raw Box2D")
{
    const RawScene raw = BuildRaw();
    WrapperScene wrapped = BuildWrapper();

    for (int step = 0; step < 60; ++step)
    {
        b2World_Step(raw.world, TimeStep, 4);
        wrapped.world.Step(TimeStep, 4);
    }

    const int capacity = b2Shape_GetSensorCapacity(raw.sensor);
    std::vector<b2ShapeId> rawOverlaps(static_cast<std::size_t>(capacity));
    const int count = b2Shape_GetSensorData(raw.sensor, rawOverlaps.data(), capacity);

    const std::vector<ShapeId> wrappedOverlaps = wrapped.sensor.GetSensorOverlaps();
    REQUIRE(static_cast<int>(wrappedOverlaps.size()) == count);
    for (int i = 0; i < count; ++i)
    {
        CHECK(SameShape(wrappedOverlaps[static_cast<std::size_t>(i)],
                        detail::FromC(rawOverlaps[static_cast<std::size_t>(i)])));
    }

    b2DestroyWorld(raw.world);
}

TEST_CASE("Pre-solve manifold round trip matches the C layout")
{
    b2Manifold raw{};
    raw.normal = b2Vec2{ 0.0f, 1.0f };
    raw.rollingImpulse = 0.25f;
    raw.pointCount = 2;
    raw.points[0].separation = -0.01f;
    raw.points[0].id = 7;
    raw.points[0].persisted = true;
    raw.points[1].normalImpulse = 3.0f;
    raw.points[1].anchorB = b2Vec2{ 1.0f, 2.0f };

    const Manifold wrapped = detail::FromC(raw);
    CHECK(wrapped.normal == Vec2{ 0.0f, 1.0f });
    CHECK(wrapped.rollingImpulse == 0.25f);
    CHECK(wrapped.pointCount == 2);
    CHECK(wrapped.points[0].separation == -0.01f);
    CHECK(wrapped.points[0].id == 7);
    CHECK(wrapped.points[0].persisted);
    CHECK(wrapped.points[1].normalImpulse == 3.0f);
    CHECK(wrapped.points[1].anchorB == Vec2{ 1.0f, 2.0f });

    const b2Manifold back = detail::ToC(wrapped);
    CHECK(back.pointCount == raw.pointCount);
    CHECK(back.points[1].anchorB.y == 2.0f);
}
