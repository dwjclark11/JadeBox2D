#pragma once

#include "jade/b2d/Ids.hpp"
#include "jade/b2d/Transform.hpp"
#include "jade/b2d/Vec2.hpp"

#include <limits>

namespace jade::b2d
{
    // Settings shared by every joint
    struct JointDef
    {
        // Attached bodies, they must differ and belong to the world creating the joint
        BodyId bodyA{};
        BodyId bodyB{};
        // Joint frames measured from each body origin, not the center of mass
        Transform localFrameA{};
        Transform localFrameB{};
        // Opaque user pointer stored on the joint
        void* userData{ nullptr };
        // Force that makes the joint report an event (N), the default never fires
        float forceThreshold{ std::numeric_limits<float>::max() };
        // Torque that makes the joint report an event (N*m), the default never fires
        float torqueThreshold{ std::numeric_limits<float>::max() };
        // Constraint stiffness, advanced
        float constraintHertz{ 60.0f };
        // Constraint damping, advanced
        float constraintDampingRatio{ 2.0f };
        // Debug draw scale
        float drawScale{ 1.0f };
        // Let the attached bodies collide with each other
        bool collideConnected{ false };

        [[nodiscard]] bool operator==(const JointDef&) const noexcept = default;
    };

    // Fixed length or spring between two points, good for ropes and springs
    struct DistanceJointDef
    {
        JointDef base{};
        // Rest length, clamped to a small positive minimum
        float length{ 1.0f };
        // Soft spring instead of a rigid rod, a rigid rod ignores limit and motor
        bool enableSpring{ false };
        // Tension the spring can sustain, a negative force (N)
        float lowerSpringForce{ -std::numeric_limits<float>::max() };
        // Compression the spring can sustain (N)
        float upperSpringForce{ std::numeric_limits<float>::max() };
        // Spring stiffness (Hz)
        float hertz{ 0.0f };
        // Spring damping, 1 is critical
        float dampingRatio{ 0.0f };
        // Clamp the length between minLength and maxLength
        bool enableLimit{ false };
        // Shortest allowed length when the limit is on
        float minLength{ 0.0f };
        // Longest allowed length when the limit is on
        float maxLength{ 100000.0f };
        // Drive the length with a motor
        bool enableMotor{ false };
        // Strongest motor force (N)
        float maxMotorForce{ 0.0f };
        // Target motor speed (m/s)
        float motorSpeed{ 0.0f };

        [[nodiscard]] static DistanceJointDef Default();

        [[nodiscard]] bool operator==(const DistanceJointDef&) const noexcept = default;
    };

    // Only disables collision between the two bodies
    struct FilterJointDef
    {
        JointDef base{};

        [[nodiscard]] static FilterJointDef Default();

        [[nodiscard]] bool operator==(const FilterJointDef&) const noexcept = default;
    };

    // Drives relative velocity and or position, with zero velocity it acts like top down friction
    struct MotorJointDef
    {
        JointDef base{};
        // Target linear velocity (m/s)
        Vec2 linearVelocity{};
        // Strongest linear velocity force (N)
        float maxVelocityForce{ 0.0f };
        // Target angular velocity (rad/s)
        float angularVelocity{ 0.0f };
        // Strongest angular velocity torque (N*m)
        float maxVelocityTorque{ 0.0f };
        // Position spring stiffness (Hz)
        float linearHertz{ 0.0f };
        // Position spring damping
        float linearDampingRatio{ 0.0f };
        // Strongest position spring force (N)
        float maxSpringForce{ 0.0f };
        // Rotation spring stiffness (Hz)
        float angularHertz{ 0.0f };
        // Rotation spring damping
        float angularDampingRatio{ 0.0f };
        // Strongest rotation spring torque (N*m)
        float maxSpringTorque{ 0.0f };

        [[nodiscard]] static MotorJointDef Default();

        [[nodiscard]] bool operator==(const MotorJointDef&) const noexcept = default;
    };

    // Moves a dynamic character with velocity commands, x and y are handled separately, rotation is untouched
    struct MoverJointDef
    {
        JointDef base{};
        // Target linear velocity (m/s)
        Vec2 linearVelocity{};
        // Strongest force per axis (N)
        Vec2 maxVelocityForce{};

        [[nodiscard]] static MoverJointDef Default();

        [[nodiscard]] bool operator==(const MoverJointDef&) const noexcept = default;
    };

    // Spring that holds a dynamic character above the ground, normally recreated every frame
    struct PogoJointDef
    {
        JointDef base{};
        // Contact normal
        Vec2 normal{};
        // Spring stiffness (Hz)
        float hertz{ 0.0f };
        // Spring damping, 1 is critical
        float dampingRatio{ 0.0f };
        // Spring length
        float restLength{ 0.0f };
        // Strongest tension force, how sticky the mover is to the ground (N)
        float maxTensionForce{ 0.0f };
        // Strongest compression force, how hard the pogo pushes the mover up (N)
        float maxCompressionForce{ 0.0f };
        // Starting internal impulse, carry it over when recreating the joint
        float impulse{ 0.0f };
        // Starting internal velocity, carry it over when recreating the joint
        float velocity{ 0.0f };

        [[nodiscard]] static PogoJointDef Default();

        [[nodiscard]] bool operator==(const PogoJointDef&) const noexcept = default;
    };

    // Body B slides along the x axis of frame A and cannot rotate relative to body A
    struct PrismaticJointDef
    {
        JointDef base{};
        // Spring along the axis
        bool enableSpring{ false };
        // Spring stiffness (Hz)
        float hertz{ 0.0f };
        // Spring damping, 1 is critical
        float dampingRatio{ 0.0f };
        // Translation the spring drives toward (m)
        float targetTranslation{ 0.0f };
        // Clamp the translation
        bool enableLimit{ false };
        // Lowest translation (m)
        float lowerTranslation{ 0.0f };
        // Highest translation (m)
        float upperTranslation{ 0.0f };
        // Drive the slide with a motor
        bool enableMotor{ false };
        // Strongest motor force (N)
        float maxMotorForce{ 0.0f };
        // Target motor speed (m/s)
        float motorSpeed{ 0.0f };

        [[nodiscard]] static PrismaticJointDef Default();

        [[nodiscard]] bool operator==(const PrismaticJointDef&) const noexcept = default;
    };

    // A point on body B is pinned to a point on body A, allows relative rotation
    struct RevoluteJointDef
    {
        JointDef base{};
        // Angle the spring drives toward (rad)
        float targetAngle{ 0.0f };
        // Spring on the hinge
        bool enableSpring{ false };
        // Spring stiffness (Hz)
        float hertz{ 0.0f };
        // Spring damping, 1 is critical
        float dampingRatio{ 0.0f };
        // Clamp the angle
        bool enableLimit{ false };
        // Lowest angle (rad), clamped to -0.99 pi
        float lowerAngle{ 0.0f };
        // Highest angle (rad), clamped to 0.99 pi
        float upperAngle{ 0.0f };
        // Drive the hinge with a motor
        bool enableMotor{ false };
        // Strongest motor torque (N*m)
        float maxMotorTorque{ 0.0f };
        // Target motor speed (rad/s)
        float motorSpeed{ 0.0f };

        [[nodiscard]] static RevoluteJointDef Default();

        [[nodiscard]] bool operator==(const RevoluteJointDef&) const noexcept = default;
    };

    // Glues two bodies together, springs make it soft, the solver cannot hold large chains rigidly
    struct WeldJointDef
    {
        JointDef base{};
        // Linear stiffness (Hz), zero is as stiff as possible
        float linearHertz{ 0.0f };
        // Angular stiffness (Hz), zero is as stiff as possible
        float angularHertz{ 0.0f };
        // Linear damping, 1 is critical
        float linearDampingRatio{ 0.0f };
        // Angular damping, 1 is critical
        float angularDampingRatio{ 0.0f };

        [[nodiscard]] static WeldJointDef Default();

        [[nodiscard]] bool operator==(const WeldJointDef&) const noexcept = default;
    };

    // Body B spins freely and slides along the x axis of frame A, with a suspension spring
    struct WheelJointDef
    {
        JointDef base{};
        // Suspension spring along the axis
        bool enableSpring{ true };
        // Spring stiffness (Hz)
        float hertz{ 1.0f };
        // Spring damping, 1 is critical
        float dampingRatio{ 0.7f };
        // Clamp the translation
        bool enableLimit{ false };
        // Lowest translation (m)
        float lowerTranslation{ 0.0f };
        // Highest translation (m)
        float upperTranslation{ 0.0f };
        // Spin the wheel with a motor
        bool enableMotor{ false };
        // Strongest motor torque (N*m)
        float maxMotorTorque{ 0.0f };
        // Target motor speed (rad/s)
        float motorSpeed{ 0.0f };

        [[nodiscard]] static WheelJointDef Default();

        [[nodiscard]] bool operator==(const WheelJointDef&) const noexcept = default;
    };
} // namespace jade::b2d
