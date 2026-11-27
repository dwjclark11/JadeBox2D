#include <jade/b2d/JadeBox2D.hpp>

#include "ConvertChain.hpp"
#include "ConvertJoint.hpp"
#include "ConvertMover.hpp"
#include "ConvertWorld.hpp"

#include <doctest/doctest.h>

#include <cmath>
#include <cstdint>
#include <vector>

using namespace jade::b2d;

namespace
{
    constexpr float TimeStep{ 1.0f / 60.0f };
    constexpr float QuarterTurn{ 1.5707964f };

    b2Vec2 V(float x, float y)
    {
        return b2Vec2{ x, y };
    }

    struct Snapshot
    {
        std::vector<Vec2> positions;
        std::vector<Rot> rotations;
        std::vector<int> eventCounts;
        std::uint64_t stateHash{ 0 };
    };

    void CheckSame(const Snapshot& raw, const Snapshot& wrapped)
    {
        REQUIRE(raw.positions.size() == wrapped.positions.size());
        for (std::size_t i = 0; i < raw.positions.size(); ++i)
        {
            CHECK(raw.positions[i] == wrapped.positions[i]);
            CHECK(raw.rotations[i] == wrapped.rotations[i]);
        }

        CHECK(raw.eventCounts == wrapped.eventCounts);
        CHECK(raw.stateHash == wrapped.stateHash);
    }

    // One of every common joint hanging off a static anchor, raw version
    Snapshot RunRawJoints()
    {
        const b2WorldDef worldDef = b2DefaultWorldDef();
        const b2WorldId world = b2CreateWorld(&worldDef);

        b2BodyDef anchorDef = b2DefaultBodyDef();
        anchorDef.position = V(0.0f, 6.0f);
        const b2BodyId anchor = b2CreateBody(world, &anchorDef);

        const b2ShapeDef shapeDef = b2DefaultShapeDef();
        const b2Polygon box = b2MakeBox(0.5f, 0.25f);
        const b2Circle circle{ V(0.0f, 0.0f), 0.4f };

        std::vector<b2BodyId> bodies;
        const auto addBody = [&](b2Vec2 position, bool useBox)
        {
            b2BodyDef def = b2DefaultBodyDef();
            def.type = b2_dynamicBody;
            def.position = position;
            const b2BodyId body = b2CreateBody(world, &def);
            if (useBox)
            {
                b2CreatePolygonShape(body, &shapeDef, &box);
            }
            else
            {
                b2CreateCircleShape(body, &shapeDef, &circle);
            }

            bodies.push_back(body);
            return body;
        };

        const b2BodyId pendulum = addBody(V(2.0f, 6.0f), true);
        const b2BodyId spring = addBody(V(-3.0f, 6.0f), false);
        const b2BodyId slider = addBody(V(0.0f, 4.0f), true);
        const b2BodyId welded = addBody(V(4.0f, 6.0f), true);
        const b2BodyId wheel = addBody(V(-6.0f, 6.0f), false);
        const b2BodyId driven = addBody(V(6.0f, 2.0f), false);

        {
            b2RevoluteJointDef def = b2DefaultRevoluteJointDef();
            def.base.bodyIdA = anchor;
            def.base.bodyIdB = pendulum;
            def.base.localFrameB.p = V(-2.0f, 0.0f);
            def.base.forceThreshold = 1.0f;
            def.enableLimit = true;
            def.lowerAngle = -1.0f;
            def.upperAngle = 0.5f;
            b2CreateRevoluteJoint(world, &def);
        }

        {
            b2DistanceJointDef def = b2DefaultDistanceJointDef();
            def.base.bodyIdA = anchor;
            def.base.bodyIdB = spring;
            def.length = 3.0f;
            def.enableSpring = true;
            def.hertz = 2.0f;
            def.dampingRatio = 0.3f;
            def.enableLimit = true;
            def.minLength = 2.0f;
            def.maxLength = 4.0f;
            b2CreateDistanceJoint(world, &def);
        }

        {
            b2PrismaticJointDef def = b2DefaultPrismaticJointDef();
            def.base.bodyIdA = anchor;
            def.base.bodyIdB = slider;
            def.base.localFrameA.q = b2MakeRot(QuarterTurn);
            def.base.localFrameA.p = V(0.0f, -2.0f);
            def.enableLimit = true;
            def.lowerTranslation = -1.0f;
            def.upperTranslation = 1.0f;
            def.enableMotor = true;
            def.maxMotorForce = 50.0f;
            def.motorSpeed = 1.0f;
            b2CreatePrismaticJoint(world, &def);
        }

        {
            b2WeldJointDef def = b2DefaultWeldJointDef();
            def.base.bodyIdA = pendulum;
            def.base.bodyIdB = welded;
            def.base.localFrameA.p = V(2.0f, 0.0f);
            def.linearHertz = 5.0f;
            def.angularHertz = 5.0f;
            def.linearDampingRatio = 0.7f;
            def.angularDampingRatio = 0.7f;
            b2CreateWeldJoint(world, &def);
        }

        {
            b2WheelJointDef def = b2DefaultWheelJointDef();
            def.base.bodyIdA = anchor;
            def.base.bodyIdB = wheel;
            def.base.localFrameA.q = b2MakeRot(QuarterTurn);
            def.base.localFrameA.p = V(-6.0f, 0.0f);
            def.enableMotor = true;
            def.maxMotorTorque = 20.0f;
            def.motorSpeed = 2.0f;
            b2CreateWheelJoint(world, &def);
        }

        {
            b2MotorJointDef def = b2DefaultMotorJointDef();
            def.base.bodyIdA = anchor;
            def.base.bodyIdB = driven;
            def.linearVelocity = V(1.0f, 0.0f);
            def.maxVelocityForce = 20.0f;
            def.angularVelocity = 0.5f;
            def.maxVelocityTorque = 5.0f;
            b2CreateMotorJoint(world, &def);
        }

        Snapshot result;
        for (int i = 0; i < 240; ++i)
        {
            b2World_Step(world, TimeStep, 4);
            result.eventCounts.push_back(b2World_GetJointEvents(world).count);
        }

        for (const b2BodyId body : bodies)
        {
            result.positions.push_back(detail::FromC(b2Body_GetPosition(body)));
            result.rotations.push_back(detail::FromC(b2Body_GetRotation(body)));
        }

        result.stateHash = b2World_GetStateHash(world);
        b2DestroyWorld(world);
        return result;
    }

    Snapshot RunWrappedJoints()
    {
        auto created = World::Create();
        REQUIRE(created.has_value());
        World world = std::move(*created);

        auto anchor = world.CreateOwnedBody(BodyDef{ .type = BodyType::Static, .position = Vec2{ 0.0f, 6.0f } });
        REQUIRE(anchor.has_value());

        const Polygon box = Polygon::MakeBox(0.5f, 0.25f);
        const Circle circle{ Vec2{}, 0.4f };

        std::vector<Body> bodies;
        const auto addBody = [&](Vec2 position, bool useBox)
        {
            auto body = world.CreateOwnedBody(BodyDef{ .type = BodyType::Dynamic, .position = position });
            REQUIRE(body.has_value());
            if (useBox)
            {
                REQUIRE(body->CreateShape(ShapeDef{}, box).has_value());
            }
            else
            {
                REQUIRE(body->CreateShape(ShapeDef{}, circle).has_value());
            }

            bodies.push_back(std::move(*body));
            return bodies.back().GetId();
        };

        const BodyId pendulum = addBody(Vec2{ 2.0f, 6.0f }, true);
        const BodyId spring = addBody(Vec2{ -3.0f, 6.0f }, false);
        const BodyId slider = addBody(Vec2{ 0.0f, 4.0f }, true);
        const BodyId welded = addBody(Vec2{ 4.0f, 6.0f }, true);
        const BodyId wheel = addBody(Vec2{ -6.0f, 6.0f }, false);
        const BodyId driven = addBody(Vec2{ 6.0f, 2.0f }, false);

        auto revolute =
            world.CreateOwnedJoint(RevoluteJointDef{ .base = { .bodyA = anchor->GetId(),
                                                               .bodyB = pendulum,
                                                               .localFrameB = Transform{ Vec2{ -2.0f, 0.0f }, Rot{} },
                                                               .forceThreshold = 1.0f },
                                                     .enableLimit = true,
                                                     .lowerAngle = -1.0f,
                                                     .upperAngle = 0.5f });
        REQUIRE(revolute.has_value());

        auto distance = world.CreateOwnedJoint(DistanceJointDef{ .base = { .bodyA = anchor->GetId(), .bodyB = spring },
                                                                 .length = 3.0f,
                                                                 .enableSpring = true,
                                                                 .hertz = 2.0f,
                                                                 .dampingRatio = 0.3f,
                                                                 .enableLimit = true,
                                                                 .minLength = 2.0f,
                                                                 .maxLength = 4.0f });
        REQUIRE(distance.has_value());

        auto prismatic = world.CreateOwnedJoint(
            PrismaticJointDef{ .base = { .bodyA = anchor->GetId(),
                                         .bodyB = slider,
                                         .localFrameA = Transform{ Vec2{ 0.0f, -2.0f }, Rot::FromAngle(QuarterTurn) } },
                               .enableLimit = true,
                               .lowerTranslation = -1.0f,
                               .upperTranslation = 1.0f,
                               .enableMotor = true,
                               .maxMotorForce = 50.0f,
                               .motorSpeed = 1.0f });
        REQUIRE(prismatic.has_value());

        auto weld = world.CreateOwnedJoint(WeldJointDef{
            .base = { .bodyA = pendulum, .bodyB = welded, .localFrameA = Transform{ Vec2{ 2.0f, 0.0f }, Rot{} } },
            .linearHertz = 5.0f,
            .angularHertz = 5.0f,
            .linearDampingRatio = 0.7f,
            .angularDampingRatio = 0.7f });
        REQUIRE(weld.has_value());

        auto wheelJoint = world.CreateOwnedJoint(
            WheelJointDef{ .base = { .bodyA = anchor->GetId(),
                                     .bodyB = wheel,
                                     .localFrameA = Transform{ Vec2{ -6.0f, 0.0f }, Rot::FromAngle(QuarterTurn) } },
                           .enableMotor = true,
                           .maxMotorTorque = 20.0f,
                           .motorSpeed = 2.0f });
        REQUIRE(wheelJoint.has_value());

        auto motor = world.CreateOwnedJoint(MotorJointDef{ .base = { .bodyA = anchor->GetId(), .bodyB = driven },
                                                           .linearVelocity = Vec2{ 1.0f, 0.0f },
                                                           .maxVelocityForce = 20.0f,
                                                           .angularVelocity = 0.5f,
                                                           .maxVelocityTorque = 5.0f });
        REQUIRE(motor.has_value());

        Snapshot result;
        for (int i = 0; i < 240; ++i)
        {
            world.Step(TimeStep);
            result.eventCounts.push_back(static_cast<int>(world.GetJointEvents().events.size()));
        }

        for (const Body& body : bodies)
        {
            result.positions.push_back(body.GetPosition());
            result.rotations.push_back(body.GetRotation());
        }

        result.stateHash = world.GetStateHash();
        return result;
    }
} // namespace

TEST_CASE("Joint defs default match Box2D")
{
    CHECK(DistanceJointDef{} == DistanceJointDef::Default());
    CHECK(FilterJointDef{} == FilterJointDef::Default());
    CHECK(MotorJointDef{} == MotorJointDef::Default());
    CHECK(MoverJointDef{} == MoverJointDef::Default());
    CHECK(PogoJointDef{} == PogoJointDef::Default());
    CHECK(PrismaticJointDef{} == PrismaticJointDef::Default());
    CHECK(RevoluteJointDef{} == RevoluteJointDef::Default());
    CHECK(WeldJointDef{} == WeldJointDef::Default());
    CHECK(WheelJointDef{} == WheelJointDef::Default());
    CHECK(ExplosionDef{} == ExplosionDef::Default());

    CHECK(detail::FromC(b2DefaultDistanceJointDef()) == DistanceJointDef{});
    CHECK(detail::FromC(b2DefaultWheelJointDef()) == WheelJointDef{});
    CHECK(detail::FromC(b2DefaultExplosionDef()) == ExplosionDef{});
}

TEST_CASE("Joint defs convert losslessly and keep the Box2D cookie")
{
    DistanceJointDef distance;
    distance.base.localFrameA = Transform{ Vec2{ 1.0f, 2.0f }, Rot::FromAngle(0.4f) };
    distance.base.forceThreshold = 3.0f;
    distance.base.collideConnected = true;
    distance.length = 2.5f;
    distance.enableSpring = true;
    distance.lowerSpringForce = -4.0f;
    distance.upperSpringForce = 5.0f;
    distance.hertz = 6.0f;
    distance.maxLength = 9.0f;
    CHECK(detail::FromC(detail::ToC(distance)) == distance);
    CHECK(detail::ToC(distance).internalValue == b2DefaultDistanceJointDef().internalValue);

    MotorJointDef motor;
    motor.linearVelocity = Vec2{ 1.0f, 2.0f };
    motor.maxSpringTorque = 8.0f;
    CHECK(detail::FromC(detail::ToC(motor)) == motor);
    CHECK(detail::ToC(motor).internalValue == b2DefaultMotorJointDef().internalValue);

    MoverJointDef mover;
    mover.maxVelocityForce = Vec2{ 3.0f, 4.0f };
    CHECK(detail::FromC(detail::ToC(mover)) == mover);

    PogoJointDef pogo;
    pogo.normal = Vec2{ 0.0f, 1.0f };
    pogo.impulse = 2.0f;
    pogo.velocity = 3.0f;
    CHECK(detail::FromC(detail::ToC(pogo)) == pogo);

    PrismaticJointDef prismatic;
    prismatic.targetTranslation = 1.5f;
    prismatic.motorSpeed = 2.0f;
    CHECK(detail::FromC(detail::ToC(prismatic)) == prismatic);

    RevoluteJointDef revolute;
    revolute.targetAngle = 0.5f;
    revolute.maxMotorTorque = 7.0f;
    CHECK(detail::FromC(detail::ToC(revolute)) == revolute);

    WeldJointDef weld;
    weld.angularDampingRatio = 0.6f;
    CHECK(detail::FromC(detail::ToC(weld)) == weld);

    WheelJointDef wheel;
    wheel.hertz = 3.0f;
    CHECK(detail::FromC(detail::ToC(wheel)) == wheel);

    CHECK(detail::ToC(FilterJointDef{}).internalValue == b2DefaultFilterJointDef().internalValue);
}

TEST_CASE("Joint simulation matches raw Box2D")
{
    const Snapshot raw = RunRawJoints();
    const Snapshot wrapped = RunWrappedJoints();
    CheckSame(raw, wrapped);

    int total = 0;
    for (const int count : raw.eventCounts)
    {
        total += count;
    }

    // The pendulum threshold is low enough to report, so the event path is covered
    CHECK(total > 0);
}

TEST_CASE("Chain simulation matches raw Box2D")
{
    const std::vector<Vec2> points{ Vec2{ 10.0f, 0.0f }, Vec2{ 5.0f, 0.0f }, Vec2{ 0.0f, 1.0f }, Vec2{ -5.0f, 0.0f },
                                    Vec2{ -10.0f, 0.0f } };
    const std::vector<SurfaceMaterial> materials{ SurfaceMaterial{ .friction = 0.2f },
                                                  SurfaceMaterial{ .friction = 0.5f },
                                                  SurfaceMaterial{ .friction = 0.7f, .restitution = 0.3f },
                                                  SurfaceMaterial{ .friction = 0.4f } };

    std::vector<b2Vec2> rawPoints;
    for (const Vec2 p : points)
    {
        rawPoints.push_back(detail::ToC(p));
    }

    std::vector<b2SurfaceMaterial> rawMaterials;
    for (const SurfaceMaterial& m : materials)
    {
        rawMaterials.push_back(detail::ToC(m));
    }

    std::uint64_t rawHash = 0;
    std::vector<Vec2> rawPositions;
    {
        const b2WorldDef worldDef = b2DefaultWorldDef();
        const b2WorldId world = b2CreateWorld(&worldDef);

        const b2BodyDef groundDef = b2DefaultBodyDef();
        const b2BodyId ground = b2CreateBody(world, &groundDef);

        b2ChainDef chainDef = b2DefaultChainDef();
        chainDef.points = rawPoints.data();
        chainDef.pointCount = static_cast<int>(rawPoints.size());
        chainDef.ghost1 = V(11.0f, 0.0f);
        chainDef.ghost2 = V(-11.0f, 0.0f);
        chainDef.materials = rawMaterials.data();
        chainDef.materialCount = static_cast<int>(rawMaterials.size());
        b2CreateChain(ground, &chainDef);

        std::vector<b2BodyId> balls;
        for (int i = 0; i < 6; ++i)
        {
            b2BodyDef def = b2DefaultBodyDef();
            def.type = b2_dynamicBody;
            def.position = V(-8.0f + 3.0f * static_cast<float>(i), 3.0f + static_cast<float>(i));
            const b2BodyId ball = b2CreateBody(world, &def);
            const b2ShapeDef shapeDef = b2DefaultShapeDef();
            const b2Circle circle{ V(0.0f, 0.0f), 0.5f };
            b2CreateCircleShape(ball, &shapeDef, &circle);
            balls.push_back(ball);
        }

        for (int i = 0; i < 240; ++i)
        {
            b2World_Step(world, TimeStep, 4);
        }

        for (const b2BodyId ball : balls)
        {
            rawPositions.push_back(detail::FromC(b2Body_GetPosition(ball)));
        }

        rawHash = b2World_GetStateHash(world);
        b2DestroyWorld(world);
    }

    auto world = World::Create();
    REQUIRE(world.has_value());
    auto ground = world->CreateOwnedBody(BodyDef{ .type = BodyType::Static });
    REQUIRE(ground.has_value());

    ChainDef def;
    def.points = points;
    def.ghost1 = Vec2{ 11.0f, 0.0f };
    def.ghost2 = Vec2{ -11.0f, 0.0f };
    def.materials = materials;
    auto chain = ground->CreateOwnedChain(def);
    REQUIRE(chain.has_value());

    std::vector<Body> balls;
    for (int i = 0; i < 6; ++i)
    {
        auto ball = world->CreateOwnedBody(
            BodyDef{ .type = BodyType::Dynamic,
                     .position = Vec2{ -8.0f + 3.0f * static_cast<float>(i), 3.0f + static_cast<float>(i) } });
        REQUIRE(ball.has_value());
        REQUIRE(ball->CreateShape(ShapeDef{}, Circle{ Vec2{}, 0.5f }).has_value());
        balls.push_back(std::move(*ball));
    }

    for (int i = 0; i < 240; ++i)
    {
        world->Step(TimeStep);
    }

    REQUIRE(balls.size() == rawPositions.size());
    for (std::size_t i = 0; i < balls.size(); ++i)
    {
        CHECK(balls[i].GetPosition() == rawPositions[i]);
    }

    CHECK(world->GetStateHash() == rawHash);
}

TEST_CASE("Explosion matches raw Box2D")
{
    std::uint64_t rawHash = 0;
    {
        b2WorldDef worldDef = b2DefaultWorldDef();
        worldDef.gravity = V(0.0f, 0.0f);
        const b2WorldId world = b2CreateWorld(&worldDef);

        for (int i = 0; i < 10; ++i)
        {
            b2BodyDef def = b2DefaultBodyDef();
            def.type = b2_dynamicBody;
            def.position = V(-4.5f + static_cast<float>(i), 1.0f + 0.4f * static_cast<float>(i % 3));
            const b2BodyId body = b2CreateBody(world, &def);
            const b2ShapeDef shapeDef = b2DefaultShapeDef();
            if (i % 2 == 0)
            {
                const b2Polygon box = b2MakeBox(0.4f, 0.3f);
                b2CreatePolygonShape(body, &shapeDef, &box);
            }
            else
            {
                const b2Circle circle{ V(0.0f, 0.0f), 0.4f };
                b2CreateCircleShape(body, &shapeDef, &circle);
            }
        }

        b2ExplosionDef explosion = b2DefaultExplosionDef();
        explosion.position = V(0.0f, 0.0f);
        explosion.radius = 2.0f;
        explosion.falloff = 3.0f;
        explosion.impulsePerLength = 4.0f;
        b2World_Explode(world, &explosion);

        for (int i = 0; i < 60; ++i)
        {
            b2World_Step(world, TimeStep, 4);
        }

        rawHash = b2World_GetStateHash(world);
        b2DestroyWorld(world);
    }

    auto world = World::Create(WorldDef{ .gravity = Vec2{} });
    REQUIRE(world.has_value());

    std::vector<Body> bodies;
    for (int i = 0; i < 10; ++i)
    {
        auto body = world->CreateOwnedBody(
            BodyDef{ .type = BodyType::Dynamic,
                     .position = Vec2{ -4.5f + static_cast<float>(i), 1.0f + 0.4f * static_cast<float>(i % 3) } });
        REQUIRE(body.has_value());
        if (i % 2 == 0)
        {
            REQUIRE(body->CreateShape(ShapeDef{}, Polygon::MakeBox(0.4f, 0.3f)).has_value());
        }
        else
        {
            REQUIRE(body->CreateShape(ShapeDef{}, Circle{ Vec2{}, 0.4f }).has_value());
        }

        bodies.push_back(std::move(*body));
    }

    world->Explode(ExplosionDef{ .position = Vec2{}, .radius = 2.0f, .falloff = 3.0f, .impulsePerLength = 4.0f });

    for (int i = 0; i < 60; ++i)
    {
        world->Step(TimeStep);
    }

    CHECK(world->GetStateHash() == rawHash);
}

TEST_CASE("Mover queries match raw Box2D")
{
    const b2WorldDef worldDef = b2DefaultWorldDef();
    const b2WorldId rawWorld = b2CreateWorld(&worldDef);
    const b2BodyDef groundDef = b2DefaultBodyDef();
    const b2BodyId rawGround = b2CreateBody(rawWorld, &groundDef);
    const b2ShapeDef shapeDef = b2DefaultShapeDef();
    const b2Polygon floor = b2MakeOffsetBox(20.0f, 1.0f, V(0.0f, -1.0f), b2MakeRot(0.0f));
    b2CreatePolygonShape(rawGround, &shapeDef, &floor);
    const b2Polygon block = b2MakeOffsetBox(0.5f, 1.0f, V(3.0f, 1.0f), b2MakeRot(0.3f));
    b2CreatePolygonShape(rawGround, &shapeDef, &block);
    const b2Circle ball{ V(-3.0f, 0.6f), 0.6f };
    b2CreateCircleShape(rawGround, &shapeDef, &ball);

    auto world = World::Create();
    REQUIRE(world.has_value());
    auto ground = world->CreateOwnedBody(BodyDef{ .type = BodyType::Static });
    REQUIRE(ground.has_value());
    REQUIRE(ground->CreateShape(ShapeDef{}, Polygon::MakeOffsetBox(20.0f, 1.0f, Vec2{ 0.0f, -1.0f })).has_value());
    REQUIRE(
        ground->CreateShape(ShapeDef{}, Polygon::MakeOffsetBox(0.5f, 1.0f, Vec2{ 3.0f, 1.0f }, Rot::FromAngle(0.3f)))
            .has_value());
    REQUIRE(ground->CreateShape(ShapeDef{}, Circle{ Vec2{ -3.0f, 0.6f }, 0.6f }).has_value());

    const float xs[]{ -3.5f, -2.0f, 0.0f, 2.4f, 3.0f };
    const float ys[]{ -0.2f, 0.0f, 0.5f, 1.5f };
    int planeChecks = 0;

    for (const float x : xs)
    {
        for (const float y : ys)
        {
            const b2Capsule rawMover{ V(x, y + 0.3f), V(x, y + 0.9f), 0.3f };
            const Capsule mover{ Vec2{ x, y + 0.3f }, Vec2{ x, y + 0.9f }, 0.3f };

            const float rawFraction =
                b2World_CastMover(rawWorld, b2Pos_zero, &rawMover, V(1.5f, -1.0f), b2DefaultQueryFilter());
            CHECK(world->CastMover(mover, Vec2{ 1.5f, -1.0f }, QueryFilter{}) == rawFraction);

            struct RawPlanes
            {
                std::vector<b2PlaneResult> planes;
            } rawPlanes;

            b2World_CollideMover(
                rawWorld, b2Pos_zero, &rawMover, b2DefaultQueryFilter(),
                [](b2ShapeId, const b2PlaneResult* pPlane, void* pContext)
                {
                    static_cast<RawPlanes*>(pContext)->planes.push_back(*pPlane);
                    return true;
                },
                &rawPlanes);

            std::vector<PlaneResult> planes;
            world->CollideMover(mover, QueryFilter{},
                                [&](ShapeId, const PlaneResult& plane)
                                {
                                    planes.push_back(plane);
                                    return true;
                                });

            REQUIRE(planes.size() == rawPlanes.planes.size());
            for (std::size_t i = 0; i < planes.size(); ++i)
            {
                const PlaneResult expected = detail::FromC(rawPlanes.planes[i]);
                CHECK(planes[i].plane == expected.plane);
                CHECK(planes[i].point == expected.point);
                CHECK(planes[i].hit == expected.hit);
                ++planeChecks;
            }
        }
    }

    CHECK(planeChecks > 0);
    b2DestroyWorld(rawWorld);
}

TEST_CASE("Plane solver matches raw Box2D")
{
    std::uint32_t seed = 12345;
    const auto next = [&seed]()
    {
        seed = seed * 1664525u + 1013904223u;
        return static_cast<float>(seed >> 8) / static_cast<float>(1 << 24);
    };

    for (const int count : { 1, 2, 3, 5, 8, 40 })
    {
        std::vector<CollisionPlane> planes;
        std::vector<b2CollisionPlane> rawPlanes;
        for (int i = 0; i < count; ++i)
        {
            const float angle = 6.2831853f * next();
            const CollisionPlane plane{ .plane =
                                            Plane{ Vec2{ std::cos(angle), std::sin(angle) }, 0.2f * next() - 0.1f },
                                        .pushLimit = (i % 3 == 0) ? 0.05f : 100.0f,
                                        .push = 0.0f,
                                        .clipVelocity = (i % 2 == 0) };
            planes.push_back(plane);
            rawPlanes.push_back(detail::ToC(plane));
        }

        const Vec2 target{ 2.0f * next() - 1.0f, 2.0f * next() - 1.0f };
        const b2PlaneSolverResult raw = b2SolvePlanes(detail::ToC(target), rawPlanes.data(), count);
        const PlaneSolverResult wrapped = SolvePlanes(target, planes);

        CHECK(wrapped.delta == detail::FromC(raw.delta));
        CHECK(wrapped.iterationCount == raw.iterationCount);
        for (int i = 0; i < count; ++i)
        {
            CHECK(planes[static_cast<std::size_t>(i)].push == rawPlanes[static_cast<std::size_t>(i)].push);
        }

        const Vec2 velocity{ 4.0f * next() - 2.0f, 4.0f * next() - 2.0f };
        CHECK(ClipVector(velocity, planes) ==
              detail::FromC(b2ClipVector(detail::ToC(velocity), rawPlanes.data(), count)));
    }
}
