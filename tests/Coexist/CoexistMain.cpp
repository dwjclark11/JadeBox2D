#include <box2d/box2d.h>

#include "jade/b2d/JadeBox2D.hpp"

#include <cmath>
#include <cstdio>


namespace
{
    float RunLegacy()
    {
        b2World world{ b2Vec2{ 0.0f, -10.0f } };

        b2BodyDef groundDef;
        groundDef.position.Set(0.0f, -1.0f);
        b2Body* pGround = world.CreateBody(&groundDef);
        b2PolygonShape groundBox;
        groundBox.SetAsBox(50.0f, 1.0f);
        pGround->CreateFixture(&groundBox, 0.0f);

        b2BodyDef boxDef;
        boxDef.type = b2_dynamicBody;
        boxDef.position.Set(0.0f, 4.0f);
        b2Body* pBox = world.CreateBody(&boxDef);
        b2PolygonShape boxShape;
        boxShape.SetAsBox(0.5f, 0.5f);
        pBox->CreateFixture(&boxShape, 1.0f);

        for (int i = 0; i < 240; ++i)
        {
            world.Step(1.0f / 60.0f, 8, 3);
        }

        return pBox->GetPosition().y;
    }

    float RunNew()
    {
        auto world = jade::b2d::World::Create();
        if (!world)
        {
            return -1000.0f;
        }

        auto ground = world->CreateOwnedBody(
            jade::b2d::BodyDef{ .type = jade::b2d::BodyType::Static, .position = jade::b2d::Vec2{ 0.0f, -1.0f } });
        auto box = world->CreateOwnedBody(
            jade::b2d::BodyDef{ .type = jade::b2d::BodyType::Dynamic, .position = jade::b2d::Vec2{ 0.0f, 4.0f } });
        if (!ground || !box)
        {
            return -1000.0f;
        }

        auto groundShape = ground->CreateOwnedShape(jade::b2d::ShapeDef{}, jade::b2d::Polygon::MakeBox(50.0f, 1.0f));
        auto boxShape = box->CreateOwnedShape(jade::b2d::ShapeDef{}, jade::b2d::Polygon::MakeBox(0.5f, 0.5f));
        if (!groundShape || !boxShape)
        {
            return -1000.0f;
        }

        for (int i = 0; i < 240; ++i)
        {
            world->Step(1.0f / 60.0f, 4);
        }

        return box->GetPosition().y;
    }
}

int main()
{
    const float legacyY = RunLegacy();
    const float newY = RunNew();

    std::printf("legacy 2.4.2 resting y = %f\n", static_cast<double>(legacyY));
    std::printf("wrapper 3.2  resting y = %f\n", static_cast<double>(newY));

    const bool legacyOk = std::fabs(legacyY - 0.5f) < 0.05f;
    const bool newOk = std::fabs(newY - 0.5f) < 0.05f;
    const bool agree = std::fabs(legacyY - newY) < 0.05f;

    if (!legacyOk || !newOk || !agree)
    {
        std::printf("coexistence check FAILED\n");
        return 1;
    }

    std::printf("coexistence check passed\n");
    return 0;
}

