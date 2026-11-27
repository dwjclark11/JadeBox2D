#include "../TestScene.hpp"

using namespace jade::b2d;
using namespace jade::b2d::test;

TEST_CASE("Events are empty before the first step")
{
    auto scene = MakeDropScene();

    const ContactEvents contacts = scene.world.GetContactEvents();
    CHECK(contacts.begin.empty());
    CHECK(contacts.end.empty());
    CHECK(contacts.hit.empty());

    const SensorEvents sensors = scene.world.GetSensorEvents();
    CHECK(sensors.begin.empty());
    CHECK(sensors.end.empty());

    CHECK(scene.world.GetBodyEvents().move.empty());
}

TEST_CASE("Contact begin and end events")
{
    auto scene = MakeDropScene({ .ballDef = ShapeDef{ .enableContactEvents = true } });

    bool began = false;
    for (int step = 0; step < 180 && !began; ++step)
    {
        scene.world.Step(TimeStep);

        const ContactEvents events = scene.world.GetContactEvents();
        for (const ContactBeginTouchEvent& event : events.begin)
        {
            CHECK(IsPair(event.shapeIdA, event.shapeIdB, scene.groundShape.GetId(), scene.ballShape.GetId()));
            CHECK(!event.contactId.IsNull());
            began = true;
        }
    }
    REQUIRE(began);

    scene.ballBody.SetTransform(Vec2{ 0.0f, 20.0f }, Rot::Identity());
    scene.ballBody.SetLinearVelocity(Vec2{});

    bool ended = false;
    for (int step = 0; step < 5 && !ended; ++step)
    {
        scene.world.Step(TimeStep);

        const ContactEvents events = scene.world.GetContactEvents();
        for (const ContactEndTouchEvent& event : events.end)
        {
            CHECK(IsPair(event.shapeIdA, event.shapeIdB, scene.groundShape.GetId(), scene.ballShape.GetId()));
            ended = true;
        }
    }
    CHECK(ended);
}

TEST_CASE("Shapes must opt in to contact events")
{
    auto scene = MakeDropScene();

    int beginCount = 0;
    for (int step = 0; step < 180; ++step)
    {
        scene.world.Step(TimeStep);
        beginCount += static_cast<int>(scene.world.GetContactEvents().begin.size());
    }

    CHECK(beginCount == 0);
    CHECK(scene.ballBody.GetPosition().y < 1.0f);
    CHECK(scene.ballBody.GetPosition().y > 0.3f);
}

TEST_CASE("Hit events report the impact")
{
    auto scene = MakeDropScene({ .ballDef = ShapeDef{ .enableHitEvents = true } });

    bool hit = false;
    for (int step = 0; step < 180 && !hit; ++step)
    {
        scene.world.Step(TimeStep);

        const ContactEvents events = scene.world.GetContactEvents();
        for (const ContactHitEvent& event : events.hit)
        {
            CHECK(IsPair(event.shapeIdA, event.shapeIdB, scene.groundShape.GetId(), scene.ballShape.GetId()));
            CHECK(event.approachSpeed > scene.world.GetHitEventThreshold());
            CHECK(doctest::Approx(std::abs(event.normal.y)).epsilon(0.01) == 1.0);
            CHECK(std::abs(event.point.y) < 0.5f);
            hit = true;
        }
    }
    CHECK(hit);
}

TEST_CASE("Sensor events and overlaps")
{
    auto world = World::Create();
    REQUIRE(world.has_value());

    auto sensorBody = world->CreateOwnedBody(BodyDef{ .type = BodyType::Static });
    REQUIRE(sensorBody.has_value());
    auto sensor =
        sensorBody->CreateShape(ShapeDef{ .isSensor = true, .enableSensorEvents = true }, Polygon::MakeBox(2.0f, 1.0f));
    REQUIRE(sensor.has_value());
    CHECK(sensor->IsSensor());

    auto ballBody = world->CreateOwnedBody(BodyDef{ .type = BodyType::Dynamic, .position = Vec2{ 0.0f, 5.0f } });
    REQUIRE(ballBody.has_value());
    auto ball = ballBody->CreateShape(ShapeDef{ .enableSensorEvents = true }, Circle{ Vec2{}, 0.5f });
    REQUIRE(ball.has_value());

    int beginCount = 0;
    int endCount = 0;
    bool overlapListed = false;

    for (int step = 0; step < 180; ++step)
    {
        world->Step(TimeStep);

        const SensorEvents events = world->GetSensorEvents();
        for (const SensorBeginTouchEvent& event : events.begin)
        {
            CHECK(event.sensorShapeId == sensor->GetId());
            CHECK(event.visitorShapeId == ball->GetId());
            ++beginCount;

            for (const ShapeId visitor : sensor->GetSensorOverlaps())
            {
                overlapListed = overlapListed || visitor == ball->GetId();
            }
        }

        for (const SensorEndTouchEvent& event : events.end)
        {
            CHECK(event.sensorShapeId == sensor->GetId());
            CHECK(event.visitorShapeId == ball->GetId());
            ++endCount;
        }
    }

    CHECK(beginCount == 1);
    CHECK(endCount == 1);
    CHECK(overlapListed);
    CHECK(sensor->GetSensorOverlaps().empty());
}

TEST_CASE("Body move events")
{
    auto scene = MakeDropScene();

    int marker = 0;
    scene.ballBody.SetUserData(&marker);

    scene.world.Step(TimeStep);

    const BodyEvents events = scene.world.GetBodyEvents();
    REQUIRE(events.move.size() == 1);

    const BodyMoveEvent& event = events.move[0];
    CHECK(event.bodyId == scene.ballBody.GetId());
    CHECK(event.userData == &marker);
    CHECK(event.transform == scene.ballBody.GetTransform());
    CHECK(!event.fellAsleep);
}

TEST_CASE("Body move events report falling asleep")
{
    auto scene = MakeDropScene();

    bool fellAsleep = false;
    for (int step = 0; step < 600 && !fellAsleep; ++step)
    {
        scene.world.Step(TimeStep);

        const BodyEvents events = scene.world.GetBodyEvents();
        for (const BodyMoveEvent& event : events.move)
        {
            fellAsleep = fellAsleep || (event.bodyId == scene.ballBody.GetId() && event.fellAsleep);
        }
    }

    CHECK(fellAsleep);
    CHECK(!scene.ballBody.IsAwake());
}
