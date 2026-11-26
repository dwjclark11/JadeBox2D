#include <jade/b2d/JadeBox2D.hpp>

#include <doctest/doctest.h>

#include <cmath>
#include <utility>
#include <string>

using namespace jade::b2d;

namespace
{
    World MakeWorld()
    {
        auto world = World::Create();
        REQUIRE(world.has_value());
        return std::move(*world);
    }
} // namespace

TEST_CASE("Body create from def")
{
    World world = MakeWorld();

    BodyDef def;
    def.type = BodyType::Dynamic;
    def.position = Vec2{ 3.0f, 4.0f };
    def.rotation = Rot::FromAngle(0.5f);
    def.linearVelocity = Vec2{ 1.0f, 2.0f };
    def.gravityScale = 0.5f;
    def.linearDamping = 0.1f;
    def.name = "player";

    auto body = world.CreateOwnedBody(def);
    REQUIRE(body.has_value());
    CHECK(body->IsValid());
    CHECK(body->GetType() == BodyType::Dynamic);
    CHECK(body->GetPosition() == Vec2{ 3.0f, 4.0f });
    CHECK(body->GetLinearVelocity() == Vec2{ 1.0f, 2.0f });
    CHECK(body->GetGravityScale() == 0.5f);
    CHECK(body->GetLinearDamping() == doctest::Approx(0.1f));
    CHECK(body->GetRotation().GetAngle() == doctest::Approx(0.5f).epsilon(2e-3));
    CHECK(std::string{ body->GetName() } == "player");
    CHECK(body->GetWorldId() == world.GetId());
}

TEST_CASE("Body create rejects bad input")
{
    World world = MakeWorld();

    BodyDef nanPosition;
    nanPosition.position = Vec2{ NAN, 0.0f };
    CHECK(world.CreateOwnedBody(nanPosition).error() == Error::InvalidDefinition);

    BodyDef negativeDamping;
    negativeDamping.linearDamping = -1.0f;
    CHECK(world.CreateOwnedBody(negativeDamping).error() == Error::InvalidDefinition);

    BodyDef badRotation;
    badRotation.rotation = Rot{ 2.0f, 2.0f };
    CHECK(world.CreateOwnedBody(badRotation).error() == Error::InvalidDefinition);

    CHECK(Body::Create(WorldId{}, BodyDef{}).error() == Error::InvalidHandle);
}

TEST_CASE("Body destroyed on scope exit and refs go stale")
{
    World world = MakeWorld();

    BodyRef ref;
    {
        auto body = world.CreateOwnedBody(BodyDef{ .type = BodyType::Dynamic });
        REQUIRE(body.has_value());
        ref = *body;
        CHECK(ref.IsValid());
        CHECK(world.GetCounters().bodyCount == 1);
    }

    CHECK_FALSE(ref.IsValid());
    CHECK(world.GetCounters().bodyCount == 0);
}

TEST_CASE("Body release and adopt")
{
    World world = MakeWorld();

    BodyRef ref;
    {
        auto body = world.CreateOwnedBody(BodyDef{ .type = BodyType::Dynamic });
        REQUIRE(body.has_value());
        ref = body->Release();
        CHECK(body->GetId().IsNull());
    }

    CHECK(ref.IsValid());
    CHECK(world.GetCounters().bodyCount == 1);

    {
        Body owner = Body::Adopt(ref);
        CHECK(owner.IsValid());
    }

    CHECK_FALSE(ref.IsValid());
}

TEST_CASE("Body CreateBody is not destroyed with the handle")
{
    World world = MakeWorld();

    auto ref = world.CreateBody(BodyDef{ .type = BodyType::Static });
    REQUIRE(ref.has_value());
    CHECK(ref->IsValid());
    CHECK(world.GetCounters().bodyCount == 1);
    ref->Destroy();
    CHECK_FALSE(ref->IsValid());
}

TEST_CASE("Body move semantics")
{
    World world = MakeWorld();

    auto created = world.CreateOwnedBody(BodyDef{ .type = BodyType::Dynamic });
    REQUIRE(created.has_value());

    Body a = std::move(*created);
    const BodyId id = a.GetId();

    Body b = std::move(a);
    CHECK(a.GetId().IsNull());
    CHECK(b.GetId() == id);
    CHECK(b.IsValid());

    Body c;
    c = std::move(b);
    CHECK(b.GetId().IsNull());
    CHECK(c.IsValid());
    CHECK(world.GetCounters().bodyCount == 1);
}

TEST_CASE("Body transform and velocity setters")
{
    World world = MakeWorld();
    auto body = world.CreateOwnedBody(BodyDef{ .type = BodyType::Dynamic });
    REQUIRE(body.has_value());

    body->SetTransform(Vec2{ 5.0f, 6.0f }, Rot::FromAngle(1.0f));
    CHECK(body->GetPosition() == Vec2{ 5.0f, 6.0f });
    CHECK(body->GetTransform().p == Vec2{ 5.0f, 6.0f });

    body->SetLinearVelocity(Vec2{ 3.0f, -1.0f });
    CHECK(body->GetLinearVelocity() == Vec2{ 3.0f, -1.0f });
    body->SetAngularVelocity(2.0f);
    CHECK(body->GetAngularVelocity() == 2.0f);

    const Vec2 world0 = body->GetWorldPoint(Vec2{ 1.0f, 0.0f });
    const Vec2 local0 = body->GetLocalPoint(world0);
    CHECK(local0.x == doctest::Approx(1.0f).epsilon(1e-4));
    CHECK(local0.y == doctest::Approx(0.0f).scale(1.0).epsilon(1e-4));
}

TEST_CASE("Body mass comes from shapes")
{
    World world = MakeWorld();
    auto body = world.CreateOwnedBody(BodyDef{ .type = BodyType::Dynamic });
    REQUIRE(body.has_value());
    CHECK(body->GetMass() == 0.0f);

    auto shape = body->CreateOwnedShape(ShapeDef{ .density = 2.0f }, Polygon::MakeBox(0.5f, 0.5f));
    REQUIRE(shape.has_value());
    CHECK(body->GetMass() == doctest::Approx(2.0f));
    CHECK(body->GetMassData().mass == doctest::Approx(2.0f));
    CHECK(body->GetRotationalInertia() > 0.0f);
}

TEST_CASE("Body forces and impulses")
{
    World world = MakeWorld();
    auto body = world.CreateOwnedBody(BodyDef{ .type = BodyType::Dynamic, .gravityScale = 0.0f });
    REQUIRE(body.has_value());
    REQUIRE(body->CreateShape(ShapeDef{}, Polygon::MakeBox(0.5f, 0.5f)).has_value());

    body->ApplyLinearImpulseToCenter(Vec2{ 2.0f, 0.0f });
    CHECK(body->GetLinearVelocity().x == doctest::Approx(2.0f / body->GetMass()));

    body->SetLinearVelocity(Vec2{});
    body->ApplyForceToCenter(Vec2{ 10.0f, 0.0f });
    world.Step(1.0f / 60.0f);
    CHECK(body->GetLinearVelocity().x > 0.0f);
}

TEST_CASE("Body flags")
{
    World world = MakeWorld();
    auto body = world.CreateOwnedBody(BodyDef{ .type = BodyType::Dynamic });
    REQUIRE(body.has_value());

    CHECK(body->IsEnabled());
    body->Disable();
    CHECK_FALSE(body->IsEnabled());
    body->Enable();
    CHECK(body->IsEnabled());

    CHECK_FALSE(body->IsBullet());
    body->SetBullet(true);
    CHECK(body->IsBullet());

    body->EnableSleeping(false);
    CHECK_FALSE(body->IsSleepingEnabled());

    body->SetMotionLocks(MotionLocks{ .linearX = true, .angularZ = true });
    const MotionLocks locks = body->GetMotionLocks();
    CHECK(locks.linearX);
    CHECK_FALSE(locks.linearY);
    CHECK(locks.angularZ);

    body->SetType(BodyType::Kinematic);
    CHECK(body->GetType() == BodyType::Kinematic);
}

TEST_CASE("Body typed user data")
{
    struct Payload
    {
        int value{ 0 };
    };

    World world = MakeWorld();
    Payload payload{ 99 };

    auto body = world.CreateOwnedBody(BodyDef{ .type = BodyType::Dynamic, .userData = &payload });
    REQUIRE(body.has_value());
    CHECK(body->GetUserData<Payload>() == &payload);
    CHECK(body->GetUserData<Payload>()->value == 99);

    Payload other{ 5 };
    body->SetUserData(&other);
    CHECK(body->GetUserData<Payload>()->value == 5);

    body->SetUserDataValue(1234);
    CHECK(body->GetUserDataValue() == 1234);
}

TEST_CASE("Body shape listing and bounds")
{
    World world = MakeWorld();
    auto body = world.CreateOwnedBody(BodyDef{ .type = BodyType::Dynamic, .position = Vec2{ 10.0f, 10.0f } });
    REQUIRE(body.has_value());

    auto a = body->CreateOwnedShape(ShapeDef{}, Circle{ Vec2{}, 1.0f });
    auto b = body->CreateOwnedShape(ShapeDef{}, Polygon::MakeBox(2.0f, 0.5f));
    REQUIRE(a.has_value());
    REQUIRE(b.has_value());

    CHECK(body->GetShapeCount() == 2);
    const std::vector<ShapeRef> shapes = body->GetShapes();
    CHECK(shapes.size() == 2);

    const AABB bounds = body->ComputeBounds();
    CHECK(bounds.IsValid());
    CHECK(bounds.Contains(Vec2{ 10.0f, 10.0f }));
    CHECK(bounds.GetExtents().x >= 2.0f);
}
