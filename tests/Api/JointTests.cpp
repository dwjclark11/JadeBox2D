#include "../TestScene.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

using namespace jade::b2d;
using namespace jade::b2d::test;

namespace
{
    // World first so it is destroyed last
    struct JointScene
    {
        World world;
        Body bodyA;
        Body bodyB;

        [[nodiscard]] JointDef Base() const
        {
            JointDef base;
            base.bodyA = bodyA.GetId();
            base.bodyB = bodyB.GetId();
            return base;
        }
    };

    JointScene MakeJointScene(Vec2 gravity = Vec2{ 0.0f, -10.0f }, Vec2 positionB = Vec2{ 2.0f, 0.0f })
    {
        JointScene scene;

        auto world = World::Create(WorldDef{ .gravity = gravity });
        REQUIRE(world.has_value());
        scene.world = std::move(*world);

        auto bodyA = scene.world.CreateOwnedBody(BodyDef{ .type = BodyType::Static });
        REQUIRE(bodyA.has_value());
        scene.bodyA = std::move(*bodyA);

        auto bodyB = scene.world.CreateOwnedBody(BodyDef{ .type = BodyType::Dynamic, .position = positionB });
        REQUIRE(bodyB.has_value());
        scene.bodyB = std::move(*bodyB);
        REQUIRE(scene.bodyB.CreateShape(ShapeDef{}, Circle{ Vec2{}, 0.5f }).has_value());

        return scene;
    }

    void Run(const WorldRef& world, int steps)
    {
        for (int i = 0; i < steps; ++i)
        {
            world.Step(TimeStep);
        }
    }
} // namespace

TEST_CASE("Every joint type can be created")
{
    JointScene scene = MakeJointScene();
    const JointDef base = scene.Base();

    auto distance = scene.world.CreateOwnedJoint(DistanceJointDef{ .base = base });
    auto filter = scene.world.CreateOwnedJoint(FilterJointDef{ .base = base });
    auto motor = scene.world.CreateOwnedJoint(MotorJointDef{ .base = base });
    auto mover = scene.world.CreateOwnedJoint(MoverJointDef{ .base = base });
    auto pogo = scene.world.CreateOwnedJoint(PogoJointDef{ .base = base, .normal = Vec2{ 0.0f, 1.0f } });
    auto prismatic = scene.world.CreateOwnedJoint(PrismaticJointDef{ .base = base });
    auto revolute = scene.world.CreateOwnedJoint(RevoluteJointDef{ .base = base });
    auto weld = scene.world.CreateOwnedJoint(WeldJointDef{ .base = base });
    auto wheel = scene.world.CreateOwnedJoint(WheelJointDef{ .base = base });

    REQUIRE(distance.has_value());
    REQUIRE(filter.has_value());
    REQUIRE(motor.has_value());
    REQUIRE(mover.has_value());
    REQUIRE(pogo.has_value());
    REQUIRE(prismatic.has_value());
    REQUIRE(revolute.has_value());
    REQUIRE(weld.has_value());
    REQUIRE(wheel.has_value());

    CHECK(distance->GetType() == JointType::Distance);
    CHECK(filter->GetType() == JointType::Filter);
    CHECK(motor->GetType() == JointType::Motor);
    CHECK(mover->GetType() == JointType::Mover);
    CHECK(pogo->GetType() == JointType::Pogo);
    CHECK(prismatic->GetType() == JointType::Prismatic);
    CHECK(revolute->GetType() == JointType::Revolute);
    CHECK(weld->GetType() == JointType::Weld);
    CHECK(wheel->GetType() == JointType::Wheel);

    CHECK(scene.world.GetCounters().jointCount == 9);
    CHECK(revolute->GetBodyA() == scene.bodyA.GetId());
    CHECK(revolute->GetBodyB() == scene.bodyB.GetId());
    CHECK(revolute->GetWorldId() == scene.world.GetId());
    CHECK(scene.bodyB.GetJointCount() == 9);
}

TEST_CASE("As checks the joint type")
{
    JointScene scene = MakeJointScene();

    auto revolute = scene.world.CreateOwnedJoint(RevoluteJointDef{ .base = scene.Base() });
    REQUIRE(revolute.has_value());

    const JointRef generic{ revolute->GetId() };
    CHECK(generic.As<RevoluteJointRef>().has_value());
    CHECK_FALSE(generic.As<WeldJointRef>().has_value());
    CHECK_FALSE(generic.As<DistanceJointRef>().has_value());
    CHECK(generic.As<RevoluteJointRef>()->GetId() == revolute->GetId());

    revolute->Destroy();
    CHECK_FALSE(generic.As<RevoluteJointRef>().has_value());
    CHECK_FALSE(JointRef{}.As<RevoluteJointRef>().has_value());
}

TEST_CASE("Joint creation rejects bad input")
{
    JointScene scene = MakeJointScene();
    const JointDef base = scene.Base();

    SUBCASE("same body")
    {
        JointDef same = base;
        same.bodyB = same.bodyA;
        CHECK(scene.world.CreateJoint(RevoluteJointDef{ .base = same }).error() == Error::InvalidDefinition);
    }

    SUBCASE("null bodies")
    {
        JointDef none = base;
        none.bodyA = BodyId{};
        CHECK(scene.world.CreateJoint(WeldJointDef{ .base = none }).error() == Error::InvalidHandle);
    }

    SUBCASE("body from another world")
    {
        JointScene other = MakeJointScene();
        JointDef mixed = base;
        mixed.bodyB = other.bodyB.GetId();
        CHECK(scene.world.CreateJoint(WeldJointDef{ .base = mixed }).error() == Error::InvalidHandle);
    }

    SUBCASE("null world")
    {
        CHECK(WorldRef{}.CreateJoint(WeldJointDef{ .base = base }).error() == Error::InvalidHandle);
    }

    SUBCASE("bad numbers")
    {
        constexpr float nan = std::numeric_limits<float>::quiet_NaN();

        JointDef negativeThreshold = base;
        negativeThreshold.forceThreshold = -1.0f;
        CHECK(scene.world.CreateJoint(FilterJointDef{ .base = negativeThreshold }).error() == Error::InvalidDefinition);

        JointDef badFrame = base;
        badFrame.localFrameA.q = Rot{ 2.0f, 2.0f };
        CHECK(scene.world.CreateJoint(FilterJointDef{ .base = badFrame }).error() == Error::InvalidDefinition);

        CHECK(scene.world.CreateJoint(DistanceJointDef{ .base = base, .length = 0.0f }).error() ==
              Error::InvalidDefinition);
        CHECK(scene.world.CreateJoint(DistanceJointDef{ .base = base, .hertz = nan }).error() ==
              Error::InvalidDefinition);
        CHECK(scene.world
                  .CreateJoint(DistanceJointDef{ .base = base, .lowerSpringForce = 1.0f, .upperSpringForce = -1.0f })
                  .error() == Error::InvalidDefinition);
        CHECK(scene.world.CreateJoint(MotorJointDef{ .base = base, .linearVelocity = Vec2{ nan, 0.0f } }).error() ==
              Error::InvalidDefinition);
        CHECK(scene.world.CreateJoint(PogoJointDef{ .base = base, .restLength = -1.0f }).error() ==
              Error::InvalidDefinition);
        CHECK(scene.world
                  .CreateJoint(PrismaticJointDef{ .base = base, .lowerTranslation = 1.0f, .upperTranslation = -1.0f })
                  .error() == Error::InvalidDefinition);
        CHECK(scene.world.CreateJoint(RevoluteJointDef{ .base = base, .lowerAngle = 1.0f, .upperAngle = -1.0f })
                  .error() == Error::InvalidDefinition);
        CHECK(
            scene.world.CreateJoint(WheelJointDef{ .base = base, .lowerTranslation = 1.0f, .upperTranslation = -1.0f })
                .error() == Error::InvalidDefinition);
    }

    CHECK(scene.world.GetCounters().jointCount == 0);
}

TEST_CASE("Joint owner destroys on scope exit and refs go stale")
{
    JointScene scene = MakeJointScene();

    JointRef ref;
    {
        auto joint = scene.world.CreateOwnedJoint(RevoluteJointDef{ .base = scene.Base() });
        REQUIRE(joint.has_value());
        ref = *joint;
        CHECK(ref.IsValid());
        CHECK(scene.world.GetCounters().jointCount == 1);
    }

    CHECK_FALSE(ref.IsValid());
    CHECK(scene.world.GetCounters().jointCount == 0);
}

TEST_CASE("Joint owner move and release")
{
    JointScene scene = MakeJointScene();

    auto created = scene.world.CreateOwnedJoint(WeldJointDef{ .base = scene.Base() });
    REQUIRE(created.has_value());

    WeldJoint first = std::move(*created);
    CHECK(first.IsValid());
    CHECK_FALSE(created->IsValid());

    WeldJoint second;
    second = std::move(first);
    CHECK(second.IsValid());
    CHECK(first.GetId().IsNull());

    const WeldJointRef released = second.Release();
    CHECK(second.GetId().IsNull());
    CHECK(released.IsValid());
    CHECK(scene.world.GetCounters().jointCount == 1);

    released.Destroy();
    CHECK_FALSE(released.IsValid());
    CHECK(scene.world.GetCounters().jointCount == 0);
}

TEST_CASE("Destroying a body destroys its joints")
{
    JointScene scene = MakeJointScene();

    auto joint = scene.world.CreateOwnedJoint(RevoluteJointDef{ .base = scene.Base() });
    REQUIRE(joint.has_value());
    CHECK(scene.bodyA.GetJointCount() == 1);

    scene.bodyB.Destroy();
    CHECK_FALSE(joint->IsValid());
    CHECK(scene.bodyA.GetJointCount() == 0);
    CHECK(scene.world.GetCounters().jointCount == 0);
}

TEST_CASE("Body lists its joints")
{
    JointScene scene = MakeJointScene();

    auto revolute = scene.world.CreateOwnedJoint(RevoluteJointDef{ .base = scene.Base() });
    auto weld = scene.world.CreateOwnedJoint(WeldJointDef{ .base = scene.Base() });
    REQUIRE(revolute.has_value());
    REQUIRE(weld.has_value());

    const std::vector<JointRef> joints = scene.bodyB.GetJoints();
    REQUIRE(joints.size() == 2);
    CHECK(((joints[0].GetId() == revolute->GetId() && joints[1].GetId() == weld->GetId()) ||
           (joints[1].GetId() == revolute->GetId() && joints[0].GetId() == weld->GetId())));
}

TEST_CASE("Common joint properties round trip")
{
    JointScene scene = MakeJointScene();

    auto joint = scene.world.CreateOwnedJoint(WeldJointDef{ .base = scene.Base() });
    REQUIRE(joint.has_value());

    const Transform frameA{ Vec2{ 1.0f, 2.0f }, Rot::FromAngle(0.25f) };
    joint->SetLocalFrameA(frameA);
    CHECK(joint->GetLocalFrameA().p == frameA.p);
    joint->SetLocalFrameB(Transform{ Vec2{ -1.0f, 0.5f }, Rot{} });
    CHECK(joint->GetLocalFrameB().p == Vec2{ -1.0f, 0.5f });

    // A bad frame is ignored instead of tripping a Box2D assert
    joint->SetLocalFrameA(Transform{ Vec2{ 9.0f, 9.0f }, Rot{ 2.0f, 2.0f } });
    CHECK(joint->GetLocalFrameA().p == frameA.p);

    CHECK_FALSE(joint->GetCollideConnected());
    joint->SetCollideConnected(true);
    CHECK(joint->GetCollideConnected());

    int marker = 0;
    joint->SetUserData(&marker);
    CHECK(joint->GetUserData<int>() == &marker);

    joint->SetForceThreshold(12.0f);
    joint->SetTorqueThreshold(3.0f);
    CHECK(joint->GetForceThreshold() == 12.0f);
    CHECK(joint->GetTorqueThreshold() == 3.0f);
    joint->SetForceThreshold(-1.0f);
    CHECK(joint->GetForceThreshold() == 12.0f);

    joint->SetConstraintTuning(30.0f, 1.5f);
    CHECK(joint->GetConstraintTuning() == ConstraintTuning{ 30.0f, 1.5f });
    joint->SetConstraintTuning(-1.0f, 1.5f);
    CHECK(joint->GetConstraintTuning() == ConstraintTuning{ 30.0f, 1.5f });

    joint->WakeBodies();
    CHECK(scene.bodyB.IsAwake());
}

TEST_CASE("Distance joint accessors")
{
    JointScene scene = MakeJointScene();
    auto joint = scene.world.CreateOwnedJoint(DistanceJointDef{ .base = scene.Base(), .length = 2.0f });
    REQUIRE(joint.has_value());

    CHECK(joint->GetRestLength() == doctest::Approx(2.0f));
    joint->SetRestLength(3.0f);
    CHECK(joint->GetRestLength() == doctest::Approx(3.0f));

    joint->EnableSpring(true);
    CHECK(joint->IsSpringEnabled());
    joint->SetSpringHertz(4.0f);
    joint->SetSpringDampingRatio(0.5f);
    CHECK(joint->GetSpringHertz() == 4.0f);
    CHECK(joint->GetSpringDampingRatio() == 0.5f);

    // Reversed bounds are sorted instead of tripping a Box2D assert
    joint->SetSpringForceRange(7.0f, -5.0f);
    CHECK(joint->GetSpringForceRange() == FloatRange{ -5.0f, 7.0f });

    joint->EnableLimit(true);
    CHECK(joint->IsLimitEnabled());
    joint->SetLimits(1.0f, 4.0f);
    CHECK(joint->GetLowerLimit() == doctest::Approx(1.0f));
    CHECK(joint->GetUpperLimit() == doctest::Approx(4.0f));

    joint->EnableMotor(true);
    CHECK(joint->IsMotorEnabled());
    joint->SetTargetMotorSpeed(2.5f);
    joint->SetMaxMotorForce(40.0f);
    CHECK(joint->GetTargetMotorSpeed() == 2.5f);
    CHECK(joint->GetMaxMotorForce() == 40.0f);
    CHECK(joint->GetCurrentLength() == doctest::Approx(2.0f).epsilon(0.01));
}

TEST_CASE("Motor and mover joint accessors")
{
    JointScene scene = MakeJointScene();

    auto motor = scene.world.CreateOwnedJoint(MotorJointDef{ .base = scene.Base() });
    REQUIRE(motor.has_value());
    motor->SetLinearVelocity(Vec2{ 1.0f, 2.0f });
    motor->SetAngularVelocity(0.5f);
    motor->SetMaxVelocityForce(10.0f);
    motor->SetMaxVelocityTorque(11.0f);
    motor->SetLinearHertz(2.0f);
    motor->SetLinearDampingRatio(0.3f);
    motor->SetAngularHertz(3.0f);
    motor->SetAngularDampingRatio(0.4f);
    motor->SetMaxSpringForce(12.0f);
    motor->SetMaxSpringTorque(13.0f);
    CHECK(motor->GetLinearVelocity() == Vec2{ 1.0f, 2.0f });
    CHECK(motor->GetAngularVelocity() == 0.5f);
    CHECK(motor->GetMaxVelocityForce() == 10.0f);
    CHECK(motor->GetMaxVelocityTorque() == 11.0f);
    CHECK(motor->GetLinearHertz() == 2.0f);
    CHECK(motor->GetLinearDampingRatio() == 0.3f);
    CHECK(motor->GetAngularHertz() == 3.0f);
    CHECK(motor->GetAngularDampingRatio() == 0.4f);
    CHECK(motor->GetMaxSpringForce() == 12.0f);
    CHECK(motor->GetMaxSpringTorque() == 13.0f);

    auto mover = scene.world.CreateOwnedJoint(MoverJointDef{ .base = scene.Base() });
    REQUIRE(mover.has_value());
    mover->SetLinearVelocity(Vec2{ 3.0f, -1.0f });
    mover->SetMaxVelocityForce(Vec2{ 50.0f, 60.0f });
    CHECK(mover->GetLinearVelocity() == Vec2{ 3.0f, -1.0f });
    CHECK(mover->GetMaxVelocityForce() == Vec2{ 50.0f, 60.0f });
}

TEST_CASE("Pogo joint accessors")
{
    JointScene scene = MakeJointScene();
    auto joint = scene.world.CreateOwnedJoint(PogoJointDef{
        .base = scene.Base(), .normal = Vec2{ 0.0f, 1.0f }, .hertz = 5.0f, .dampingRatio = 0.5f, .restLength = 1.0f });
    REQUIRE(joint.has_value());

    CHECK(joint->GetRestLength() == 1.0f);
    CHECK(joint->GetSpringHertz() == 5.0f);
    CHECK(joint->GetSpringDampingRatio() == 0.5f);
    joint->SetRestLength(2.0f);
    joint->SetSpringHertz(6.0f);
    joint->SetSpringDampingRatio(0.8f);
    CHECK(joint->GetRestLength() == 2.0f);
    CHECK(joint->GetSpringHertz() == 6.0f);
    CHECK(joint->GetSpringDampingRatio() == 0.8f);

    Run(scene.world, 2);
    CHECK(std::isfinite(joint->GetCurrentLength()));
    CHECK(std::isfinite(joint->GetCurrentSpeed()));
    CHECK(std::isfinite(joint->GetImpulse()));
}

TEST_CASE("Prismatic joint accessors")
{
    JointScene scene = MakeJointScene();
    auto joint = scene.world.CreateOwnedJoint(PrismaticJointDef{ .base = scene.Base() });
    REQUIRE(joint.has_value());

    joint->EnableSpring(true);
    joint->SetSpringHertz(2.0f);
    joint->SetSpringDampingRatio(0.6f);
    joint->SetTargetTranslation(0.75f);
    CHECK(joint->IsSpringEnabled());
    CHECK(joint->GetSpringHertz() == 2.0f);
    CHECK(joint->GetSpringDampingRatio() == 0.6f);
    CHECK(joint->GetTargetTranslation() == 0.75f);

    joint->EnableLimit(true);
    joint->SetLimits(2.0f, -3.0f);
    CHECK(joint->IsLimitEnabled());
    CHECK(joint->GetLowerLimit() == -3.0f);
    CHECK(joint->GetUpperLimit() == 2.0f);

    joint->EnableMotor(true);
    joint->SetTargetMotorSpeed(1.5f);
    joint->SetMaxMotorForce(25.0f);
    CHECK(joint->IsMotorEnabled());
    CHECK(joint->GetTargetMotorSpeed() == 1.5f);
    CHECK(joint->GetMaxMotorForce() == 25.0f);
}

TEST_CASE("Revolute joint accessors")
{
    JointScene scene = MakeJointScene();
    auto joint = scene.world.CreateOwnedJoint(RevoluteJointDef{ .base = scene.Base() });
    REQUIRE(joint.has_value());

    joint->EnableSpring(true);
    joint->SetSpringHertz(2.0f);
    joint->SetSpringDampingRatio(0.6f);
    joint->SetTargetAngle(0.5f);
    CHECK(joint->IsSpringEnabled());
    CHECK(joint->GetSpringHertz() == 2.0f);
    CHECK(joint->GetSpringDampingRatio() == 0.6f);
    CHECK(joint->GetTargetAngle() == 0.5f);

    joint->EnableLimit(true);
    joint->SetLimits(0.8f, -0.4f);
    CHECK(joint->IsLimitEnabled());
    CHECK(joint->GetLowerLimit() == doctest::Approx(-0.4f));
    CHECK(joint->GetUpperLimit() == doctest::Approx(0.8f));

    joint->EnableMotor(true);
    joint->SetTargetMotorSpeed(1.5f);
    joint->SetMaxMotorTorque(25.0f);
    CHECK(joint->IsMotorEnabled());
    CHECK(joint->GetTargetMotorSpeed() == 1.5f);
    CHECK(joint->GetMaxMotorTorque() == 25.0f);
}

TEST_CASE("Weld and wheel joint accessors")
{
    JointScene scene = MakeJointScene();

    auto weld = scene.world.CreateOwnedJoint(WeldJointDef{ .base = scene.Base() });
    REQUIRE(weld.has_value());
    weld->SetLinearHertz(2.0f);
    weld->SetLinearDampingRatio(0.3f);
    weld->SetAngularHertz(3.0f);
    weld->SetAngularDampingRatio(0.4f);
    CHECK(weld->GetLinearHertz() == 2.0f);
    CHECK(weld->GetLinearDampingRatio() == 0.3f);
    CHECK(weld->GetAngularHertz() == 3.0f);
    CHECK(weld->GetAngularDampingRatio() == 0.4f);

    auto wheel = scene.world.CreateOwnedJoint(WheelJointDef{ .base = scene.Base() });
    REQUIRE(wheel.has_value());
    CHECK(wheel->IsSpringEnabled());
    CHECK(wheel->GetSpringHertz() == 1.0f);
    CHECK(wheel->GetSpringDampingRatio() == doctest::Approx(0.7f));
    wheel->EnableSpring(false);
    wheel->SetSpringHertz(4.0f);
    wheel->SetSpringDampingRatio(0.9f);
    CHECK_FALSE(wheel->IsSpringEnabled());
    CHECK(wheel->GetSpringHertz() == 4.0f);
    CHECK(wheel->GetSpringDampingRatio() == doctest::Approx(0.9f));

    wheel->EnableLimit(true);
    wheel->SetLimits(1.0f, -1.0f);
    CHECK(wheel->IsLimitEnabled());
    CHECK(wheel->GetLowerLimit() == -1.0f);
    CHECK(wheel->GetUpperLimit() == 1.0f);

    wheel->EnableMotor(true);
    wheel->SetTargetMotorSpeed(2.0f);
    wheel->SetMaxMotorTorque(15.0f);
    CHECK(wheel->IsMotorEnabled());
    CHECK(wheel->GetTargetMotorSpeed() == 2.0f);
    CHECK(wheel->GetMaxMotorTorque() == 15.0f);
}

TEST_CASE("Revolute pendulum keeps its radius")
{
    JointScene scene = MakeJointScene();

    // Pin the anchor at the world origin, body B sits two meters to the right
    JointDef base = scene.Base();
    base.localFrameB.p = Vec2{ -2.0f, 0.0f };
    auto joint = scene.world.CreateOwnedJoint(RevoluteJointDef{ .base = base });
    REQUIRE(joint.has_value());

    float lowest = 0.0f;
    for (int i = 0; i < 180; ++i)
    {
        scene.world.Step(TimeStep);
        CHECK(Distance(scene.bodyB.GetPosition(), Vec2{}) == doctest::Approx(2.0f).epsilon(0.02));
        lowest = std::min(lowest, scene.bodyB.GetPosition().y);
    }

    CHECK(lowest < -1.5f);
    CHECK(joint->GetLinearSeparation() < 0.05f);
    CHECK(std::isfinite(joint->GetCurrentAngle()));
    CHECK(std::isfinite(joint->GetCurrentSpeed()));
}

TEST_CASE("Revolute limit stops the swing")
{
    JointScene scene = MakeJointScene();

    JointDef base = scene.Base();
    base.localFrameB.p = Vec2{ -2.0f, 0.0f };
    auto joint = scene.world.CreateOwnedJoint(
        RevoluteJointDef{ .base = base, .enableLimit = true, .lowerAngle = -0.1f, .upperAngle = 0.1f });
    REQUIRE(joint.has_value());

    Run(scene.world, 240);
    CHECK(std::abs(joint->GetCurrentAngle()) < 0.2f);
    CHECK(scene.bodyB.GetPosition().y > -0.5f);
}

TEST_CASE("Revolute motor reaches its speed")
{
    JointScene scene = MakeJointScene(Vec2{}, Vec2{});

    auto joint = scene.world.CreateOwnedJoint(
        RevoluteJointDef{ .base = scene.Base(), .enableMotor = true, .maxMotorTorque = 1000.0f, .motorSpeed = 2.0f });
    REQUIRE(joint.has_value());

    Run(scene.world, 60);
    CHECK(joint->GetCurrentSpeed() == doctest::Approx(2.0f).epsilon(0.05));
    CHECK(scene.bodyB.GetAngularVelocity() == doctest::Approx(2.0f).epsilon(0.05));
}

TEST_CASE("Rigid distance joint holds its length")
{
    JointScene scene = MakeJointScene(Vec2{ 0.0f, -10.0f }, Vec2{ 0.0f, -3.0f });

    auto joint = scene.world.CreateOwnedJoint(DistanceJointDef{ .base = scene.Base(), .length = 3.0f });
    REQUIRE(joint.has_value());

    Run(scene.world, 180);
    CHECK(scene.bodyB.GetPosition().y == doctest::Approx(-3.0f).epsilon(0.02));
    CHECK(joint->GetCurrentLength() == doctest::Approx(3.0f).epsilon(0.02));
}

TEST_CASE("Distance spring stretches under load")
{
    JointScene scene = MakeJointScene(Vec2{ 0.0f, -10.0f }, Vec2{ 0.0f, -3.0f });

    auto joint = scene.world.CreateOwnedJoint(DistanceJointDef{
        .base = scene.Base(), .length = 3.0f, .enableSpring = true, .hertz = 1.0f, .dampingRatio = 0.5f });
    REQUIRE(joint.has_value());

    Run(scene.world, 300);
    CHECK(joint->GetCurrentLength() > 3.2f);
    CHECK(std::abs(joint->GetSpringForce()) > 1.0f);
}

TEST_CASE("Prismatic limit keeps the body on its rail")
{
    JointScene scene = MakeJointScene(Vec2{ 0.0f, -10.0f }, Vec2{ 0.0f, 0.0f });

    // Rail along the world y axis, rotate frame A by 90 degrees
    JointDef base = scene.Base();
    base.localFrameA.q = Rot::FromAngle(1.5707964f);
    auto joint = scene.world.CreateOwnedJoint(
        PrismaticJointDef{ .base = base, .enableLimit = true, .lowerTranslation = -2.0f, .upperTranslation = 1.0f });
    REQUIRE(joint.has_value());

    Run(scene.world, 240);
    CHECK(joint->GetCurrentTranslation() == doctest::Approx(-2.0f).epsilon(0.02));
    CHECK(scene.bodyB.GetPosition().x == doctest::Approx(0.0f).epsilon(0.01));
    CHECK(scene.bodyB.GetPosition().y == doctest::Approx(-2.0f).epsilon(0.02));
    CHECK(std::isfinite(joint->GetCurrentSpeed()));
}

TEST_CASE("Prismatic motor drives the slide")
{
    JointScene scene = MakeJointScene(Vec2{}, Vec2{});

    auto joint = scene.world.CreateOwnedJoint(
        PrismaticJointDef{ .base = scene.Base(), .enableMotor = true, .maxMotorForce = 500.0f, .motorSpeed = 1.5f });
    REQUIRE(joint.has_value());

    Run(scene.world, 60);
    CHECK(joint->GetCurrentSpeed() == doctest::Approx(1.5f).epsilon(0.05));
    CHECK(scene.bodyB.GetLinearVelocity().x == doctest::Approx(1.5f).epsilon(0.05));
    CHECK(std::isfinite(joint->GetCurrentMotorForce()));
}

TEST_CASE("Weld joint holds the relative pose")
{
    JointScene scene = MakeJointScene(Vec2{ 0.0f, -10.0f }, Vec2{ 2.0f, 0.0f });

    JointDef base = scene.Base();
    base.localFrameB.p = Vec2{ -2.0f, 0.0f };
    auto joint = scene.world.CreateOwnedJoint(WeldJointDef{ .base = base });
    REQUIRE(joint.has_value());

    Run(scene.world, 120);
    CHECK(scene.bodyB.GetPosition().x == doctest::Approx(2.0f).epsilon(0.05));
    CHECK(std::abs(scene.bodyB.GetPosition().y) < 0.1f);
    CHECK(joint->GetAngularSeparation() < 0.05f);
}

TEST_CASE("Wheel joint spins and suspends")
{
    JointScene scene = MakeJointScene(Vec2{ 0.0f, -10.0f }, Vec2{ 0.0f, 0.0f });

    JointDef base = scene.Base();
    base.localFrameA.q = Rot::FromAngle(1.5707964f);
    auto joint = scene.world.CreateOwnedJoint(WheelJointDef{ .base = base,
                                                             .hertz = 4.0f,
                                                             .dampingRatio = 0.7f,
                                                             .enableMotor = true,
                                                             .maxMotorTorque = 100.0f,
                                                             .motorSpeed = 3.0f });
    REQUIRE(joint.has_value());

    Run(scene.world, 240);
    CHECK(scene.bodyB.GetAngularVelocity() == doctest::Approx(3.0f).epsilon(0.05));
    // The spring sags a little under gravity instead of letting the wheel fall freely
    CHECK(scene.bodyB.GetPosition().y < -0.005f);
    CHECK(scene.bodyB.GetPosition().y > -0.5f);
    CHECK(std::isfinite(joint->GetCurrentMotorTorque()));
}

TEST_CASE("Motor joint drives the velocity")
{
    JointScene scene = MakeJointScene(Vec2{}, Vec2{});

    auto joint = scene.world.CreateOwnedJoint(
        MotorJointDef{ .base = scene.Base(), .linearVelocity = Vec2{ 4.0f, 0.0f }, .maxVelocityForce = 1000.0f });
    REQUIRE(joint.has_value());

    Run(scene.world, 60);
    CHECK(scene.bodyB.GetLinearVelocity().x == doctest::Approx(4.0f).epsilon(0.05));
}

TEST_CASE("Mover joint drives the velocity per axis")
{
    JointScene scene = MakeJointScene(Vec2{}, Vec2{});

    auto joint = scene.world.CreateOwnedJoint(MoverJointDef{
        .base = scene.Base(), .linearVelocity = Vec2{ 3.0f, -2.0f }, .maxVelocityForce = Vec2{ 1000.0f, 1000.0f } });
    REQUIRE(joint.has_value());

    Run(scene.world, 60);
    CHECK(scene.bodyB.GetLinearVelocity().x == doctest::Approx(3.0f).epsilon(0.05));
    CHECK(scene.bodyB.GetLinearVelocity().y == doctest::Approx(-2.0f).epsilon(0.05));
}

TEST_CASE("Filter joint disables collision between its bodies")
{
    auto world = World::Create();
    REQUIRE(world.has_value());

    auto ground = world->CreateOwnedBody(BodyDef{ .type = BodyType::Static, .position = Vec2{ 0.0f, -1.0f } });
    auto ball = world->CreateOwnedBody(BodyDef{ .type = BodyType::Dynamic, .position = Vec2{ 0.0f, 3.0f } });
    REQUIRE(ground.has_value());
    REQUIRE(ball.has_value());
    REQUIRE(ground->CreateShape(ShapeDef{}, Polygon::MakeBox(50.0f, 1.0f)).has_value());
    REQUIRE(ball->CreateShape(ShapeDef{}, Circle{ Vec2{}, 0.5f }).has_value());

    auto joint =
        world->CreateOwnedJoint(FilterJointDef{ .base = { .bodyA = ground->GetId(), .bodyB = ball->GetId() } });
    REQUIRE(joint.has_value());

    Run(*world, 120);
    CHECK(ball->GetPosition().y < -3.0f);
}

TEST_CASE("Joint events report a joint over its threshold")
{
    JointScene scene = MakeJointScene();

    JointDef base = scene.Base();
    base.localFrameB.p = Vec2{ -2.0f, 0.0f };
    base.forceThreshold = 1.0f;
    int marker = 0;
    base.userData = &marker;
    auto joint = scene.world.CreateOwnedJoint(RevoluteJointDef{ .base = base });
    REQUIRE(joint.has_value());

    CHECK(scene.world.GetJointEvents().events.empty());

    bool seen = false;
    for (int i = 0; i < 30 && !seen; ++i)
    {
        scene.world.Step(TimeStep);
        for (const JointEvent& event : scene.world.GetJointEvents().events)
        {
            seen = seen || (event.jointId == joint->GetId() && event.userData == &marker);
        }
    }

    CHECK(seen);
    CHECK(Distance(joint->GetConstraintForce(), Vec2{}) > 1.0f);
}

TEST_CASE("Joints stay quiet with the default thresholds")
{
    JointScene scene = MakeJointScene();

    auto joint = scene.world.CreateOwnedJoint(RevoluteJointDef{ .base = scene.Base() });
    REQUIRE(joint.has_value());

    for (int i = 0; i < 30; ++i)
    {
        scene.world.Step(TimeStep);
        CHECK(scene.world.GetJointEvents().events.empty());
    }
}
