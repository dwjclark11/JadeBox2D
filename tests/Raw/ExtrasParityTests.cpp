#include <jade/b2d/JadeBox2D.hpp>

#include "ConvertWorld.hpp"

#include <doctest/doctest.h>

#include <cstdint>
#include <format>
#include <string>
#include <vector>

using namespace jade::b2d;

namespace
{
    constexpr float TimeStep{ 1.0f / 60.0f };

    b2Vec2 V(float x, float y)
    {
        return b2Vec2{ x, y };
    }

    using Log = std::vector<std::string>;

    std::string Fmt(Vec2 v)
    {
        return std::format("({},{})", v.x, v.y);
    }

    std::string Fmt(const Transform& t)
    {
        return std::format("[{} {} {}]", Fmt(t.p), t.q.c, t.q.s);
    }

    std::string FmtVertices(std::span<const Vec2> vertices)
    {
        std::string out;
        for (const Vec2 v : vertices)
        {
            out += Fmt(v);
        }

        return out;
    }

    // Raw callbacks log into the context, the wrapped ones log the same text
    struct RawSink
    {
        Log log;
    };

    Vec2 P(b2Vec2 v)
    {
        return detail::FromC(v);
    }

    void RawPolygon(b2WorldTransform t, const b2Vec2* v, int n, b2HexColor c, void* ctx)
    {
        static_cast<RawSink*>(ctx)->log.push_back(std::format(
            "poly {} {} {}", Fmt(detail::FromC(t)),
            FmtVertices(std::span<const Vec2>(reinterpret_cast<const Vec2*>(v), static_cast<std::size_t>(n))),
            static_cast<unsigned>(c)));
    }

    void RawSolidPolygon(b2WorldTransform t, const b2Vec2* v, int n, float r, b2HexColor c, void* ctx)
    {
        static_cast<RawSink*>(ctx)->log.push_back(std::format(
            "spoly {} {} {} {}", Fmt(detail::FromC(t)),
            FmtVertices(std::span<const Vec2>(reinterpret_cast<const Vec2*>(v), static_cast<std::size_t>(n))), r,
            static_cast<unsigned>(c)));
    }

    void RawCircle(b2Pos p, float r, b2HexColor c, void* ctx)
    {
        static_cast<RawSink*>(ctx)->log.push_back(
            std::format("circle {} {} {}", Fmt(P(p)), r, static_cast<unsigned>(c)));
    }

    void RawSolidCircle(b2WorldTransform t, b2Vec2 center, float r, b2HexColor c, void* ctx)
    {
        static_cast<RawSink*>(ctx)->log.push_back(
            std::format("scircle {} {} {} {}", Fmt(detail::FromC(t)), Fmt(P(center)), r, static_cast<unsigned>(c)));
    }

    void RawCapsule(b2Pos p1, b2Pos p2, float r, b2HexColor c, void* ctx)
    {
        static_cast<RawSink*>(ctx)->log.push_back(
            std::format("capsule {} {} {} {}", Fmt(P(p1)), Fmt(P(p2)), r, static_cast<unsigned>(c)));
    }

    void RawLine(b2Pos p1, b2Pos p2, b2HexColor c, void* ctx)
    {
        static_cast<RawSink*>(ctx)->log.push_back(
            std::format("line {} {} {}", Fmt(P(p1)), Fmt(P(p2)), static_cast<unsigned>(c)));
    }

    void RawTransform(b2WorldTransform t, void* ctx)
    {
        static_cast<RawSink*>(ctx)->log.push_back(std::format("xf {}", Fmt(detail::FromC(t))));
    }

    void RawPoint(b2Pos p, float size, b2HexColor c, void* ctx)
    {
        static_cast<RawSink*>(ctx)->log.push_back(
            std::format("point {} {} {}", Fmt(P(p)), size, static_cast<unsigned>(c)));
    }

    void RawString(b2Pos p, const char* s, b2HexColor c, void* ctx)
    {
        static_cast<RawSink*>(ctx)->log.push_back(std::format("str {} {} {}", Fmt(P(p)), s, static_cast<unsigned>(c)));
    }

    void RawBounds(b2AABB box, b2HexColor c, void* ctx)
    {
        static_cast<RawSink*>(ctx)->log.push_back(
            std::format("bounds {} {} {}", Fmt(P(box.lowerBound)), Fmt(P(box.upperBound)), static_cast<unsigned>(c)));
    }

    struct WrappedSink final : DebugDraw
    {
        Log log;

        void DrawPolygon(const Transform& t, std::span<const Vec2> v, HexColor c) override
        {
            log.push_back(std::format("poly {} {} {}", Fmt(t), FmtVertices(v), c));
        }

        void DrawSolidPolygon(const Transform& t, std::span<const Vec2> v, float r, HexColor c) override
        {
            log.push_back(std::format("spoly {} {} {} {}", Fmt(t), FmtVertices(v), r, c));
        }

        void DrawCircle(Vec2 p, float r, HexColor c) override
        {
            log.push_back(std::format("circle {} {} {}", Fmt(p), r, c));
        }

        void DrawSolidCircle(const Transform& t, Vec2 center, float r, HexColor c) override
        {
            log.push_back(std::format("scircle {} {} {} {}", Fmt(t), Fmt(center), r, c));
        }

        void DrawSolidCapsule(Vec2 p1, Vec2 p2, float r, HexColor c) override
        {
            log.push_back(std::format("capsule {} {} {} {}", Fmt(p1), Fmt(p2), r, c));
        }

        void DrawLine(Vec2 p1, Vec2 p2, HexColor c) override
        {
            log.push_back(std::format("line {} {} {}", Fmt(p1), Fmt(p2), c));
        }

        void DrawTransform(const Transform& t) override
        {
            log.push_back(std::format("xf {}", Fmt(t)));
        }

        void DrawPoint(Vec2 p, float size, HexColor c) override
        {
            log.push_back(std::format("point {} {} {}", Fmt(p), size, c));
        }

        void DrawString(Vec2 p, const char* pText, HexColor c) override
        {
            log.push_back(std::format("str {} {} {}", Fmt(p), pText, c));
        }

        void DrawBounds(const AABB& box, HexColor c) override
        {
            log.push_back(std::format("bounds {} {} {}", Fmt(box.lower), Fmt(box.upper), c));
        }
    };

    b2DebugDraw RawDraw(RawSink& sink)
    {
        b2DebugDraw draw = b2DefaultDebugDraw();
        draw.DrawPolygonFcn = &RawPolygon;
        draw.DrawSolidPolygonFcn = &RawSolidPolygon;
        draw.DrawCircleFcn = &RawCircle;
        draw.DrawSolidCircleFcn = &RawSolidCircle;
        draw.DrawSolidCapsuleFcn = &RawCapsule;
        draw.DrawLineFcn = &RawLine;
        draw.DrawTransformFcn = &RawTransform;
        draw.DrawPointFcn = &RawPoint;
        draw.DrawStringFcn = &RawString;
        draw.DrawBoundsFcn = &RawBounds;
        draw.context = &sink;
        draw.drawShapes = true;
        draw.drawJoints = true;
        draw.drawJointExtras = true;
        draw.drawBounds = true;
        draw.drawMass = true;
        draw.drawBodyNames = true;
        draw.drawContacts = true;
        draw.drawContactNormals = true;
        draw.drawContactForces = true;
        draw.drawFrictionForces = true;
        draw.drawContactFeatures = true;
        draw.drawGraphColors = true;
        draw.drawChainNormals = true;
        draw.drawIslands = true;
        draw.forceScale = 2.0f;
        draw.jointScale = 1.5f;
        return draw;
    }

    DebugDrawOptions AllOptions()
    {
        return DebugDrawOptions{ .forceScale = 2.0f,
                                 .jointScale = 1.5f,
                                 .drawShapes = true,
                                 .drawJoints = true,
                                 .drawJointExtras = true,
                                 .drawBounds = true,
                                 .drawMass = true,
                                 .drawBodyNames = true,
                                 .drawContacts = true,
                                 .drawContactNormals = true,
                                 .drawContactForces = true,
                                 .drawFrictionForces = true,
                                 .drawContactFeatures = true,
                                 .drawGraphColors = true,
                                 .drawChainNormals = true,
                                 .drawIslands = true };
    }
} // namespace

TEST_CASE("Debug draw matches raw Box2D call for call")
{
    const b2WorldDef worldDef = b2DefaultWorldDef();
    const b2WorldId rawWorld = b2CreateWorld(&worldDef);

    b2BodyDef groundDef = b2DefaultBodyDef();
    groundDef.name = "ground";
    const b2BodyId rawGround = b2CreateBody(rawWorld, &groundDef);
    const b2ShapeDef shapeDef = b2DefaultShapeDef();
    const b2Polygon floor = b2MakeOffsetBox(20.0f, 1.0f, V(0.0f, -1.0f), b2MakeRot(0.0f));
    b2CreatePolygonShape(rawGround, &shapeDef, &floor);

    const b2Vec2 chainPoints[]{ V(8.0f, 0.0f), V(6.0f, 0.5f), V(4.0f, 0.0f), V(2.0f, 0.5f) };
    b2ChainDef chainDef = b2DefaultChainDef();
    chainDef.points = chainPoints;
    chainDef.pointCount = 4;
    chainDef.ghost1 = V(10.0f, 0.0f);
    chainDef.ghost2 = V(0.0f, 0.0f);
    b2CreateChain(rawGround, &chainDef);

    b2BodyDef ballDef = b2DefaultBodyDef();
    ballDef.type = b2_dynamicBody;
    ballDef.position = V(-2.0f, 2.0f);
    ballDef.name = "ball";
    const b2BodyId rawBall = b2CreateBody(rawWorld, &ballDef);
    const b2Circle circle{ V(0.0f, 0.0f), 0.5f };
    b2CreateCircleShape(rawBall, &shapeDef, &circle);

    b2BodyDef boxDef = b2DefaultBodyDef();
    boxDef.type = b2_dynamicBody;
    boxDef.position = V(0.0f, 0.5f);
    const b2BodyId rawBox = b2CreateBody(rawWorld, &boxDef);
    const b2Polygon box = b2MakeBox(0.5f, 0.5f);
    b2CreatePolygonShape(rawBox, &shapeDef, &box);

    b2BodyDef capsuleDef = b2DefaultBodyDef();
    capsuleDef.type = b2_dynamicBody;
    capsuleDef.position = V(-5.0f, 1.0f);
    const b2BodyId rawCapsule = b2CreateBody(rawWorld, &capsuleDef);
    const b2Capsule capsule{ V(-0.5f, 0.0f), V(0.5f, 0.0f), 0.25f };
    b2CreateCapsuleShape(rawCapsule, &shapeDef, &capsule);

    b2RevoluteJointDef jointDef = b2DefaultRevoluteJointDef();
    jointDef.base.bodyIdA = rawGround;
    jointDef.base.bodyIdB = rawCapsule;
    jointDef.base.localFrameA.p = V(-5.0f, 3.0f);
    jointDef.base.localFrameB.p = V(0.0f, 2.0f);
    b2CreateRevoluteJoint(rawWorld, &jointDef);

    auto world = World::Create();
    REQUIRE(world.has_value());
    auto ground = world->CreateOwnedBody(BodyDef{ .type = BodyType::Static, .name = "ground" });
    REQUIRE(ground.has_value());
    REQUIRE(ground->CreateShape(ShapeDef{}, Polygon::MakeOffsetBox(20.0f, 1.0f, Vec2{ 0.0f, -1.0f })).has_value());

    const std::vector<Vec2> points{ Vec2{ 8.0f, 0.0f }, Vec2{ 6.0f, 0.5f }, Vec2{ 4.0f, 0.0f }, Vec2{ 2.0f, 0.5f } };
    ChainDef wrappedChain;
    wrappedChain.points = points;
    wrappedChain.ghost1 = Vec2{ 10.0f, 0.0f };
    wrappedChain.ghost2 = Vec2{ 0.0f, 0.0f };
    auto chain = ground->CreateOwnedChain(wrappedChain);
    REQUIRE(chain.has_value());

    auto ball =
        world->CreateOwnedBody(BodyDef{ .type = BodyType::Dynamic, .position = Vec2{ -2.0f, 2.0f }, .name = "ball" });
    REQUIRE(ball.has_value());
    REQUIRE(ball->CreateShape(ShapeDef{}, Circle{ Vec2{}, 0.5f }).has_value());

    auto wrappedBox = world->CreateOwnedBody(BodyDef{ .type = BodyType::Dynamic, .position = Vec2{ 0.0f, 0.5f } });
    REQUIRE(wrappedBox.has_value());
    REQUIRE(wrappedBox->CreateShape(ShapeDef{}, Polygon::MakeBox(0.5f, 0.5f)).has_value());

    auto wrappedCapsule = world->CreateOwnedBody(BodyDef{ .type = BodyType::Dynamic, .position = Vec2{ -5.0f, 1.0f } });
    REQUIRE(wrappedCapsule.has_value());
    REQUIRE(
        wrappedCapsule->CreateShape(ShapeDef{}, Capsule{ Vec2{ -0.5f, 0.0f }, Vec2{ 0.5f, 0.0f }, 0.25f }).has_value());

    RevoluteJointDef wrappedJoint;
    wrappedJoint.base.bodyA = ground->GetId();
    wrappedJoint.base.bodyB = wrappedCapsule->GetId();
    wrappedJoint.base.localFrameA.p = Vec2{ -5.0f, 3.0f };
    wrappedJoint.base.localFrameB.p = Vec2{ 0.0f, 2.0f };
    auto joint = world->CreateOwnedJoint(wrappedJoint);
    REQUIRE(joint.has_value());

    for (int step = 0; step < 90; ++step)
    {
        b2World_Step(rawWorld, TimeStep, 4);
        world->Step(TimeStep);

        if (step % 30 != 29)
        {
            continue;
        }

        RawSink rawSink;
        b2DebugDraw rawDraw = RawDraw(rawSink);
        b2World_Draw(rawWorld, &rawDraw);

        WrappedSink wrappedSink;
        world->Draw(wrappedSink, AllOptions());

        CHECK(rawSink.log.size() > 10);
        REQUIRE(rawSink.log.size() == wrappedSink.log.size());
        for (std::size_t i = 0; i < rawSink.log.size(); ++i)
        {
            CHECK(rawSink.log[i] == wrappedSink.log[i]);
        }
    }

    b2DestroyWorld(rawWorld);
}

TEST_CASE("Contacts, target transform and tuning match raw Box2D")
{
    const b2WorldDef worldDef = b2DefaultWorldDef();
    const b2WorldId rawWorld = b2CreateWorld(&worldDef);
    const b2BodyDef groundDef = b2DefaultBodyDef();
    const b2BodyId rawGround = b2CreateBody(rawWorld, &groundDef);
    const b2ShapeDef shapeDef = b2DefaultShapeDef();
    const b2Polygon floor = b2MakeOffsetBox(20.0f, 1.0f, V(0.0f, -1.0f), b2MakeRot(0.0f));
    b2CreatePolygonShape(rawGround, &shapeDef, &floor);

    b2BodyDef boxDef = b2DefaultBodyDef();
    boxDef.type = b2_dynamicBody;
    boxDef.position = V(0.0f, 0.5f);
    const b2BodyId rawBox = b2CreateBody(rawWorld, &boxDef);
    const b2Polygon box = b2MakeBox(0.5f, 0.5f);
    b2CreatePolygonShape(rawBox, &shapeDef, &box);

    b2BodyDef kinematicDef = b2DefaultBodyDef();
    kinematicDef.type = b2_kinematicBody;
    kinematicDef.position = V(5.0f, 5.0f);
    const b2BodyId rawKinematic = b2CreateBody(rawWorld, &kinematicDef);
    b2CreatePolygonShape(rawKinematic, &shapeDef, &box);

    auto world = World::Create();
    REQUIRE(world.has_value());
    auto ground = world->CreateOwnedBody(BodyDef{ .type = BodyType::Static });
    REQUIRE(ground.has_value());
    REQUIRE(ground->CreateShape(ShapeDef{}, Polygon::MakeOffsetBox(20.0f, 1.0f, Vec2{ 0.0f, -1.0f })).has_value());
    auto wrappedBox = world->CreateOwnedBody(BodyDef{ .type = BodyType::Dynamic, .position = Vec2{ 0.0f, 0.5f } });
    REQUIRE(wrappedBox.has_value());
    REQUIRE(wrappedBox->CreateShape(ShapeDef{}, Polygon::MakeBox(0.5f, 0.5f)).has_value());
    auto kinematic = world->CreateOwnedBody(BodyDef{ .type = BodyType::Kinematic, .position = Vec2{ 5.0f, 5.0f } });
    REQUIRE(kinematic.has_value());
    REQUIRE(kinematic->CreateShape(ShapeDef{}, Polygon::MakeBox(0.5f, 0.5f)).has_value());

    // Tuning defaults and round trip
    float hertz = 0.0f;
    float damping = 0.0f;
    float push = 0.0f;
    b2World_GetContactTuning(rawWorld, &hertz, &damping, &push);
    const ContactTuning tuning = world->GetContactTuning();
    CHECK(tuning.hertz == hertz);
    CHECK(tuning.dampingRatio == damping);
    CHECK(tuning.pushSpeed == push);
    CHECK(world->GetContactRecycleDistance() == b2World_GetContactRecycleDistance(rawWorld));
    CHECK(world->GetRestitutionIterations() == b2World_GetRestitutionIterations(rawWorld));
    CHECK(world->IsWarmStartingEnabled() == b2World_IsWarmStartingEnabled(rawWorld));
    CHECK(world->IsRestitutionPropagationEnabled() == b2World_IsRestitutionPropagationEnabled(rawWorld));

    b2World_SetContactTuning(rawWorld, 12.0f, 3.0f, 1.5f);
    world->SetContactTuning(ContactTuning{ 12.0f, 3.0f, 1.5f });

    // Target transform
    b2Body_SetTargetTransform(rawKinematic, b2Transform{ V(5.2f, 5.1f), b2MakeRot(0.1f) }, TimeStep, true);
    kinematic->SetTargetTransform(Transform{ Vec2{ 5.2f, 5.1f }, Rot::FromAngle(0.1f) }, TimeStep, true);
    CHECK(kinematic->GetLinearVelocity() == detail::FromC(b2Body_GetLinearVelocity(rawKinematic)));
    CHECK(kinematic->GetAngularVelocity() == b2Body_GetAngularVelocity(rawKinematic));

    for (int i = 0; i < 90; ++i)
    {
        b2World_Step(rawWorld, TimeStep, 4);
        world->Step(TimeStep);
    }

    CHECK(world->GetStateHash() == b2World_GetStateHash(rawWorld));

    // Contact data
    b2ContactData rawData[4];
    const int rawCount = b2Body_GetContactData(rawBox, rawData, 4);
    const auto contacts = wrappedBox->GetContacts();
    REQUIRE(static_cast<int>(contacts.size()) == rawCount);
    REQUIRE(rawCount == 1);
    CHECK(contacts[0].manifold == detail::FromC(rawData[0].manifold));
    CHECK(contacts[0].manifold.pointCount == rawData[0].manifold.pointCount);

    // Extents and bounds
    CHECK(wrappedBox->GetMinExtent() == b2Body_GetMinExtent(rawBox));
    CHECK(wrappedBox->GetMaxExtent() == b2Body_GetMaxExtent(rawBox));
    CHECK(wrappedBox->GetMaxExtentFromOrigin() == b2Body_GetMaxExtentFromOrigin(rawBox));
    CHECK(world->GetBounds() == detail::FromC(b2World_GetBounds(rawWorld)));

    // Capacity
    const b2Capacity rawCapacity = b2World_GetMaxCapacity(rawWorld);
    const Capacity capacity = world->GetMaxCapacity();
    CHECK(capacity.staticShapeCount == rawCapacity.staticShapeCount);
    CHECK(capacity.dynamicShapeCount == rawCapacity.dynamicShapeCount);
    CHECK(capacity.contactCount == rawCapacity.contactCount);

    b2DestroyWorld(rawWorld);
}

TEST_CASE("Math helpers match raw Box2D")
{
    for (float angle = -6.0f; angle <= 6.0f; angle += 0.173f)
    {
        const b2CosSin raw = b2ComputeCosSin(angle);
        const CosSin wrapped = ComputeCosSin(angle);
        CHECK(wrapped.cosine == raw.cosine);
        CHECK(wrapped.sine == raw.sine);
        CHECK(Atan2(std::sin(angle), std::cos(angle)) == b2Atan2(std::sin(angle), std::cos(angle)));
    }

    const Vec2 a{ 1.0f, 0.0f };
    const Vec2 b{ 0.6f, 0.8f };
    CHECK(ComputeRotationBetweenUnitVectors(a, b) ==
          detail::FromC(b2ComputeRotationBetweenUnitVectors(detail::ToC(a), detail::ToC(b))));
}


