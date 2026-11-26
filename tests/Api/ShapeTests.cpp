#include <jade/b2d/JadeBox2D.hpp>

#include <doctest/doctest.h>

#include <cmath>
#include <utility>

using namespace jade::b2d;

namespace
{
    struct Fixture
    {
        World world;
        Body body;

        Fixture()
        {
            auto createdWorld = World::Create();
            REQUIRE(createdWorld.has_value());
            world = std::move(*createdWorld);

            auto createdBody = world.CreateOwnedBody(BodyDef{ .type = BodyType::Dynamic });
            REQUIRE(createdBody.has_value());
            body = std::move(*createdBody);
        }
    };
} // namespace

TEST_CASE("Shape kinds")
{
    Fixture f;

    auto circle = f.body.CreateOwnedShape(ShapeDef{}, Circle{ Vec2{ 1.0f, 0.0f }, 0.5f });
    auto capsule = f.body.CreateOwnedShape(ShapeDef{}, Capsule{ Vec2{ 0.0f, -1.0f }, Vec2{ 0.0f, 1.0f }, 0.25f });
    auto segment = f.body.CreateOwnedShape(ShapeDef{}, Segment{ Vec2{ -1.0f, 0.0f }, Vec2{ 1.0f, 0.0f } });
    auto polygon = f.body.CreateOwnedShape(ShapeDef{}, Polygon::MakeBox(1.0f, 1.0f));

    REQUIRE(circle.has_value());
    REQUIRE(capsule.has_value());
    REQUIRE(segment.has_value());
    REQUIRE(polygon.has_value());

    CHECK(circle->GetType() == ShapeType::Circle);
    CHECK(capsule->GetType() == ShapeType::Capsule);
    CHECK(segment->GetType() == ShapeType::Segment);
    CHECK(polygon->GetType() == ShapeType::Polygon);
    CHECK(f.body.GetShapeCount() == 4);

    CHECK(circle->GetBodyId() == f.body.GetId());
    CHECK(circle->GetWorldId() == f.world.GetId());
}

TEST_CASE("Shape geometry getters")
{
    Fixture f;

    auto circle = f.body.CreateOwnedShape(ShapeDef{}, Circle{ Vec2{ 1.0f, 2.0f }, 0.5f });
    REQUIRE(circle.has_value());

    const auto geometry = circle->GetCircle();
    REQUIRE(geometry.has_value());
    CHECK(*geometry == Circle{ Vec2{ 1.0f, 2.0f }, 0.5f });
    CHECK_FALSE(circle->GetCapsule().has_value());
    CHECK_FALSE(circle->GetSegment().has_value());
    CHECK_FALSE(circle->GetPolygon().has_value());

    auto box = f.body.CreateOwnedShape(ShapeDef{}, Polygon::MakeBox(1.0f, 2.0f));
    REQUIRE(box.has_value());
    const auto polygon = box->GetPolygon();
    REQUIRE(polygon.has_value());
    CHECK(polygon->GetCount() == 4);

    auto capsule = f.body.CreateOwnedShape(ShapeDef{}, Capsule{ Vec2{ 0.0f, 0.0f }, Vec2{ 0.0f, 2.0f }, 0.5f });
    REQUIRE(capsule.has_value());
    CHECK(capsule->GetCapsule()->radius == 0.5f);

    auto segment = f.body.CreateOwnedShape(ShapeDef{}, Segment{ Vec2{ 0.0f, 0.0f }, Vec2{ 3.0f, 0.0f } });
    REQUIRE(segment.has_value());
    CHECK(segment->GetSegment()->point2 == Vec2{ 3.0f, 0.0f });
}

TEST_CASE("Shape rejects bad geometry")
{
    Fixture f;

    CHECK(f.body.CreateOwnedShape(ShapeDef{}, Segment{ Vec2{}, Vec2{} }).error() == Error::InvalidGeometry);
    CHECK(f.body.CreateOwnedShape(ShapeDef{}, Segment{ Vec2{}, Vec2{ NAN, 0.0f } }).error() == Error::InvalidGeometry);
    CHECK(f.body.CreateOwnedShape(ShapeDef{}, Capsule{ Vec2{}, Vec2{}, 0.5f }).error() == Error::InvalidGeometry);
    CHECK(f.body.CreateOwnedShape(ShapeDef{}, Circle{ Vec2{}, -1.0f }).error() == Error::InvalidGeometry);
    CHECK(f.body.CreateOwnedShape(ShapeDef{}, Polygon{}).error() == Error::InvalidGeometry);
    CHECK(f.body.GetShapeCount() == 0);
}

TEST_CASE("Shape rejects bad definition and bad body")
{
    Fixture f;

    CHECK(f.body.CreateOwnedShape(ShapeDef{ .density = -1.0f }, Circle{ Vec2{}, 1.0f }).error() ==
          Error::InvalidDefinition);

    ShapeDef negativeFriction;
    negativeFriction.material.friction = -0.5f;
    CHECK(f.body.CreateOwnedShape(negativeFriction, Circle{ Vec2{}, 1.0f }).error() == Error::InvalidDefinition);

    const BodyRef nullBody;
    CHECK(nullBody.CreateOwnedShape(ShapeDef{}, Circle{ Vec2{}, 1.0f }).error() == Error::InvalidHandle);
}

TEST_CASE("Shape owner destroys on scope exit")
{
    Fixture f;
    ShapeRef ref;
    {
        auto shape = f.body.CreateOwnedShape(ShapeDef{}, Circle{ Vec2{}, 1.0f });
        REQUIRE(shape.has_value());
        ref = *shape;
        CHECK(ref.IsValid());
        CHECK(f.body.GetShapeCount() == 1);
    }

    CHECK_FALSE(ref.IsValid());
    CHECK(f.body.GetShapeCount() == 0);
}

TEST_CASE("Shape CreateShape is owned by the body")
{
    Fixture f;
    ShapeRef ref;
    {
        auto added = f.body.CreateShape(ShapeDef{}, Circle{ Vec2{}, 1.0f });
        REQUIRE(added.has_value());
        ref = *added;
    }

    CHECK(ref.IsValid());
    CHECK(f.body.GetShapeCount() == 1);

    f.body.Destroy();
    CHECK_FALSE(ref.IsValid());
}

TEST_CASE("Shape release and adopt")
{
    Fixture f;
    ShapeRef ref;
    {
        auto shape = f.body.CreateOwnedShape(ShapeDef{}, Circle{ Vec2{}, 1.0f });
        REQUIRE(shape.has_value());
        ref = shape->Release();
        CHECK(shape->GetId().IsNull());
    }

    CHECK(ref.IsValid());
    {
        Shape owner = Shape::Adopt(ref);
        CHECK(owner.IsValid());
    }

    CHECK_FALSE(ref.IsValid());
}

TEST_CASE("Shape material, filter and event flags")
{
    Fixture f;

    ShapeDef def;
    def.density = 3.0f;
    def.material.friction = 0.2f;
    def.material.restitution = 0.4f;
    def.filter = Filter{ .categoryBits = 0x2, .maskBits = 0xFFFFFFFF00000000ull, .groupIndex = -3 };
    def.enableContactEvents = true;
    def.enableSensorEvents = true;
    def.enablePreSolveEvents = true;
    def.enableHitEvents = true;

    auto shape = f.body.CreateOwnedShape(def, Circle{ Vec2{}, 1.0f });
    REQUIRE(shape.has_value());

    CHECK(shape->GetDensity() == 3.0f);
    CHECK(shape->GetFriction() == doctest::Approx(0.2f));
    CHECK(shape->GetRestitution() == doctest::Approx(0.4f));
    CHECK(shape->GetFilter() == def.filter);
    CHECK(shape->AreContactEventsEnabled());
    CHECK(shape->AreSensorEventsEnabled());
    CHECK(shape->ArePreSolveEventsEnabled());
    CHECK(shape->AreHitEventsEnabled());
    CHECK_FALSE(shape->IsSensor());

    shape->EnableContactEvents(false);
    CHECK_FALSE(shape->AreContactEventsEnabled());

    shape->SetFilter(Filter{});
    CHECK(shape->GetFilter() == Filter{});

    shape->SetFriction(0.9f);
    shape->SetRestitution(0.1f);
    CHECK(shape->GetFriction() == doctest::Approx(0.9f));
    CHECK(shape->GetRestitution() == doctest::Approx(0.1f));
}

TEST_CASE("Shape default events are opt in")
{
    Fixture f;
    auto shape = f.body.CreateOwnedShape(ShapeDef{}, Circle{ Vec2{}, 1.0f });
    REQUIRE(shape.has_value());

    CHECK_FALSE(shape->AreContactEventsEnabled());
    CHECK_FALSE(shape->AreSensorEventsEnabled());
    CHECK_FALSE(shape->ArePreSolveEventsEnabled());
    CHECK_FALSE(shape->AreHitEventsEnabled());
}

TEST_CASE("Shape sensor flag and point test")
{
    Fixture f;
    auto sensor =
        f.body.CreateOwnedShape(ShapeDef{ .isSensor = true, .enableSensorEvents = true }, Polygon::MakeBox(1.0f, 1.0f));
    REQUIRE(sensor.has_value());
    CHECK(sensor->IsSensor());
    CHECK(sensor->TestPoint(Vec2{ 0.0f, 0.0f }));
    CHECK_FALSE(sensor->TestPoint(Vec2{ 5.0f, 5.0f }));
}

TEST_CASE("Shape typed user data")
{
    Fixture f;
    int tag = 11;
    auto shape = f.body.CreateOwnedShape(ShapeDef{ .userData = &tag }, Circle{ Vec2{}, 1.0f });
    REQUIRE(shape.has_value());
    CHECK(shape->GetUserData<int>() == &tag);

    int other = 12;
    shape->SetUserData(&other);
    CHECK(*shape->GetUserData<int>() == 12);
}
