#pragma once

#include "Convert.hpp"

#include "jade/b2d/Events.hpp"
#include "jade/b2d/Joint.hpp"
#include "jade/b2d/JointDef.hpp"

#include <cstddef>
#include <span>

namespace jade::b2d::detail
{
    static_assert(sizeof(JointEvent) == sizeof(b2JointEvent));
    static_assert(offsetof(JointEvent, jointId) == offsetof(b2JointEvent, jointId));
    static_assert(offsetof(JointEvent, userData) == offsetof(b2JointEvent, userData));

    static_assert(static_cast<int>(JointType::Distance) == b2_distanceJoint);
    static_assert(static_cast<int>(JointType::Filter) == b2_filterJoint);
    static_assert(static_cast<int>(JointType::Motor) == b2_motorJoint);
    static_assert(static_cast<int>(JointType::Mover) == b2_moverJoint);
    static_assert(static_cast<int>(JointType::Pogo) == b2_pogoJoint);
    static_assert(static_cast<int>(JointType::Prismatic) == b2_prismaticJoint);
    static_assert(static_cast<int>(JointType::Revolute) == b2_revoluteJoint);
    static_assert(static_cast<int>(JointType::Weld) == b2_weldJoint);
    static_assert(static_cast<int>(JointType::Wheel) == b2_wheelJoint);

    [[nodiscard]] inline b2JointId ToC(JointId id) noexcept
    {
        return Cast<b2JointId>(id);
    }

    [[nodiscard]] inline JointId FromC(b2JointId id) noexcept
    {
        return Cast<JointId>(id);
    }

    [[nodiscard]] inline b2JointDef ToC(const JointDef& def) noexcept
    {
        b2JointDef out{};
        out.userData = def.userData;
        out.bodyIdA = ToC(def.bodyA);
        out.bodyIdB = ToC(def.bodyB);
        out.localFrameA = ToC(def.localFrameA);
        out.localFrameB = ToC(def.localFrameB);
        out.forceThreshold = def.forceThreshold;
        out.torqueThreshold = def.torqueThreshold;
        out.constraintHertz = def.constraintHertz;
        out.constraintDampingRatio = def.constraintDampingRatio;
        out.drawScale = def.drawScale;
        out.collideConnected = def.collideConnected;
        return out;
    }

    [[nodiscard]] inline JointDef FromC(const b2JointDef& def) noexcept
    {
        JointDef out;
        out.bodyA = FromC(def.bodyIdA);
        out.bodyB = FromC(def.bodyIdB);
        out.localFrameA = FromC(def.localFrameA);
        out.localFrameB = FromC(def.localFrameB);
        out.userData = def.userData;
        out.forceThreshold = def.forceThreshold;
        out.torqueThreshold = def.torqueThreshold;
        out.constraintHertz = def.constraintHertz;
        out.constraintDampingRatio = def.constraintDampingRatio;
        out.drawScale = def.drawScale;
        out.collideConnected = def.collideConnected;
        return out;
    }

    [[nodiscard]] inline b2DistanceJointDef ToC(const DistanceJointDef& def) noexcept
    {
        b2DistanceJointDef out = b2DefaultDistanceJointDef();
        out.base = ToC(def.base);
        out.length = def.length;
        out.enableSpring = def.enableSpring;
        out.lowerSpringForce = def.lowerSpringForce;
        out.upperSpringForce = def.upperSpringForce;
        out.hertz = def.hertz;
        out.dampingRatio = def.dampingRatio;
        out.enableLimit = def.enableLimit;
        out.minLength = def.minLength;
        out.maxLength = def.maxLength;
        out.enableMotor = def.enableMotor;
        out.maxMotorForce = def.maxMotorForce;
        out.motorSpeed = def.motorSpeed;
        return out;
    }

    [[nodiscard]] inline DistanceJointDef FromC(const b2DistanceJointDef& def) noexcept
    {
        DistanceJointDef out;
        out.base = FromC(def.base);
        out.length = def.length;
        out.enableSpring = def.enableSpring;
        out.lowerSpringForce = def.lowerSpringForce;
        out.upperSpringForce = def.upperSpringForce;
        out.hertz = def.hertz;
        out.dampingRatio = def.dampingRatio;
        out.enableLimit = def.enableLimit;
        out.minLength = def.minLength;
        out.maxLength = def.maxLength;
        out.enableMotor = def.enableMotor;
        out.maxMotorForce = def.maxMotorForce;
        out.motorSpeed = def.motorSpeed;
        return out;
    }

    [[nodiscard]] inline b2FilterJointDef ToC(const FilterJointDef& def) noexcept
    {
        b2FilterJointDef out = b2DefaultFilterJointDef();
        out.base = ToC(def.base);
        return out;
    }

    [[nodiscard]] inline FilterJointDef FromC(const b2FilterJointDef& def) noexcept
    {
        FilterJointDef out;
        out.base = FromC(def.base);
        return out;
    }

    [[nodiscard]] inline b2MotorJointDef ToC(const MotorJointDef& def) noexcept
    {
        b2MotorJointDef out = b2DefaultMotorJointDef();
        out.base = ToC(def.base);
        out.linearVelocity = ToC(def.linearVelocity);
        out.maxVelocityForce = def.maxVelocityForce;
        out.angularVelocity = def.angularVelocity;
        out.maxVelocityTorque = def.maxVelocityTorque;
        out.linearHertz = def.linearHertz;
        out.linearDampingRatio = def.linearDampingRatio;
        out.maxSpringForce = def.maxSpringForce;
        out.angularHertz = def.angularHertz;
        out.angularDampingRatio = def.angularDampingRatio;
        out.maxSpringTorque = def.maxSpringTorque;
        return out;
    }

    [[nodiscard]] inline MotorJointDef FromC(const b2MotorJointDef& def) noexcept
    {
        MotorJointDef out;
        out.base = FromC(def.base);
        out.linearVelocity = FromC(def.linearVelocity);
        out.maxVelocityForce = def.maxVelocityForce;
        out.angularVelocity = def.angularVelocity;
        out.maxVelocityTorque = def.maxVelocityTorque;
        out.linearHertz = def.linearHertz;
        out.linearDampingRatio = def.linearDampingRatio;
        out.maxSpringForce = def.maxSpringForce;
        out.angularHertz = def.angularHertz;
        out.angularDampingRatio = def.angularDampingRatio;
        out.maxSpringTorque = def.maxSpringTorque;
        return out;
    }

    [[nodiscard]] inline b2MoverJointDef ToC(const MoverJointDef& def) noexcept
    {
        b2MoverJointDef out = b2DefaultMoverJointDef();
        out.base = ToC(def.base);
        out.linearVelocity = ToC(def.linearVelocity);
        out.maxVelocityForce = ToC(def.maxVelocityForce);
        return out;
    }

    [[nodiscard]] inline MoverJointDef FromC(const b2MoverJointDef& def) noexcept
    {
        MoverJointDef out;
        out.base = FromC(def.base);
        out.linearVelocity = FromC(def.linearVelocity);
        out.maxVelocityForce = FromC(def.maxVelocityForce);
        return out;
    }

    [[nodiscard]] inline b2PogoJointDef ToC(const PogoJointDef& def) noexcept
    {
        b2PogoJointDef out = b2DefaultPogoJointDef();
        out.base = ToC(def.base);
        out.normal = ToC(def.normal);
        out.hertz = def.hertz;
        out.dampingRatio = def.dampingRatio;
        out.restLength = def.restLength;
        out.maxTensionForce = def.maxTensionForce;
        out.maxCompressionForce = def.maxCompressionForce;
        out.impulse = def.impulse;
        out.velocity = def.velocity;
        return out;
    }

    [[nodiscard]] inline PogoJointDef FromC(const b2PogoJointDef& def) noexcept
    {
        PogoJointDef out;
        out.base = FromC(def.base);
        out.normal = FromC(def.normal);
        out.hertz = def.hertz;
        out.dampingRatio = def.dampingRatio;
        out.restLength = def.restLength;
        out.maxTensionForce = def.maxTensionForce;
        out.maxCompressionForce = def.maxCompressionForce;
        out.impulse = def.impulse;
        out.velocity = def.velocity;
        return out;
    }

    [[nodiscard]] inline b2PrismaticJointDef ToC(const PrismaticJointDef& def) noexcept
    {
        b2PrismaticJointDef out = b2DefaultPrismaticJointDef();
        out.base = ToC(def.base);
        out.enableSpring = def.enableSpring;
        out.hertz = def.hertz;
        out.dampingRatio = def.dampingRatio;
        out.targetTranslation = def.targetTranslation;
        out.enableLimit = def.enableLimit;
        out.lowerTranslation = def.lowerTranslation;
        out.upperTranslation = def.upperTranslation;
        out.enableMotor = def.enableMotor;
        out.maxMotorForce = def.maxMotorForce;
        out.motorSpeed = def.motorSpeed;
        return out;
    }

    [[nodiscard]] inline PrismaticJointDef FromC(const b2PrismaticJointDef& def) noexcept
    {
        PrismaticJointDef out;
        out.base = FromC(def.base);
        out.enableSpring = def.enableSpring;
        out.hertz = def.hertz;
        out.dampingRatio = def.dampingRatio;
        out.targetTranslation = def.targetTranslation;
        out.enableLimit = def.enableLimit;
        out.lowerTranslation = def.lowerTranslation;
        out.upperTranslation = def.upperTranslation;
        out.enableMotor = def.enableMotor;
        out.maxMotorForce = def.maxMotorForce;
        out.motorSpeed = def.motorSpeed;
        return out;
    }

    [[nodiscard]] inline b2RevoluteJointDef ToC(const RevoluteJointDef& def) noexcept
    {
        b2RevoluteJointDef out = b2DefaultRevoluteJointDef();
        out.base = ToC(def.base);
        out.targetAngle = def.targetAngle;
        out.enableSpring = def.enableSpring;
        out.hertz = def.hertz;
        out.dampingRatio = def.dampingRatio;
        out.enableLimit = def.enableLimit;
        out.lowerAngle = def.lowerAngle;
        out.upperAngle = def.upperAngle;
        out.enableMotor = def.enableMotor;
        out.maxMotorTorque = def.maxMotorTorque;
        out.motorSpeed = def.motorSpeed;
        return out;
    }

    [[nodiscard]] inline RevoluteJointDef FromC(const b2RevoluteJointDef& def) noexcept
    {
        RevoluteJointDef out;
        out.base = FromC(def.base);
        out.targetAngle = def.targetAngle;
        out.enableSpring = def.enableSpring;
        out.hertz = def.hertz;
        out.dampingRatio = def.dampingRatio;
        out.enableLimit = def.enableLimit;
        out.lowerAngle = def.lowerAngle;
        out.upperAngle = def.upperAngle;
        out.enableMotor = def.enableMotor;
        out.maxMotorTorque = def.maxMotorTorque;
        out.motorSpeed = def.motorSpeed;
        return out;
    }

    [[nodiscard]] inline b2WeldJointDef ToC(const WeldJointDef& def) noexcept
    {
        b2WeldJointDef out = b2DefaultWeldJointDef();
        out.base = ToC(def.base);
        out.linearHertz = def.linearHertz;
        out.angularHertz = def.angularHertz;
        out.linearDampingRatio = def.linearDampingRatio;
        out.angularDampingRatio = def.angularDampingRatio;
        return out;
    }

    [[nodiscard]] inline WeldJointDef FromC(const b2WeldJointDef& def) noexcept
    {
        WeldJointDef out;
        out.base = FromC(def.base);
        out.linearHertz = def.linearHertz;
        out.angularHertz = def.angularHertz;
        out.linearDampingRatio = def.linearDampingRatio;
        out.angularDampingRatio = def.angularDampingRatio;
        return out;
    }

    [[nodiscard]] inline b2WheelJointDef ToC(const WheelJointDef& def) noexcept
    {
        b2WheelJointDef out = b2DefaultWheelJointDef();
        out.base = ToC(def.base);
        out.enableSpring = def.enableSpring;
        out.hertz = def.hertz;
        out.dampingRatio = def.dampingRatio;
        out.enableLimit = def.enableLimit;
        out.lowerTranslation = def.lowerTranslation;
        out.upperTranslation = def.upperTranslation;
        out.enableMotor = def.enableMotor;
        out.maxMotorTorque = def.maxMotorTorque;
        out.motorSpeed = def.motorSpeed;
        return out;
    }

    [[nodiscard]] inline WheelJointDef FromC(const b2WheelJointDef& def) noexcept
    {
        WheelJointDef out;
        out.base = FromC(def.base);
        out.enableSpring = def.enableSpring;
        out.hertz = def.hertz;
        out.dampingRatio = def.dampingRatio;
        out.enableLimit = def.enableLimit;
        out.lowerTranslation = def.lowerTranslation;
        out.upperTranslation = def.upperTranslation;
        out.enableMotor = def.enableMotor;
        out.maxMotorTorque = def.maxMotorTorque;
        out.motorSpeed = def.motorSpeed;
        return out;
    }

    [[nodiscard]] inline bool IsValid(const Transform& t) noexcept
    {
        return b2IsValidTransform(ToC(t));
    }

    // Mirrors the checks Box2D asserts on, so bad input returns an error instead of aborting
    [[nodiscard]] inline bool IsValid(const JointDef& d) noexcept
    {
        return IsValid(d.localFrameA) && IsValid(d.localFrameB) && IsValidFloat(d.forceThreshold) &&
               d.forceThreshold >= 0.0f && IsValidFloat(d.torqueThreshold) && d.torqueThreshold >= 0.0f &&
               IsValidFloat(d.constraintHertz) && d.constraintHertz >= 0.0f && IsValidFloat(d.constraintDampingRatio) &&
               d.constraintDampingRatio >= 0.0f && IsValidFloat(d.drawScale);
    }

    [[nodiscard]] inline bool IsValid(const DistanceJointDef& d) noexcept
    {
        return IsValid(d.base) && IsValidFloat(d.length) && d.length > 0.0f && IsValidFloat(d.hertz) &&
               IsValidFloat(d.dampingRatio) && IsValidFloat(d.minLength) && IsValidFloat(d.maxLength) &&
               IsValidFloat(d.maxMotorForce) && IsValidFloat(d.motorSpeed) && IsValidFloat(d.lowerSpringForce) &&
               IsValidFloat(d.upperSpringForce) && d.lowerSpringForce <= d.upperSpringForce;
    }

    [[nodiscard]] inline bool IsValid(const FilterJointDef& d) noexcept
    {
        return IsValid(d.base);
    }

    [[nodiscard]] inline bool IsValid(const MotorJointDef& d) noexcept
    {
        return IsValid(d.base) && IsValidVec2(d.linearVelocity) && IsValidFloat(d.maxVelocityForce) &&
               IsValidFloat(d.angularVelocity) && IsValidFloat(d.maxVelocityTorque) && IsValidFloat(d.linearHertz) &&
               IsValidFloat(d.linearDampingRatio) && IsValidFloat(d.maxSpringForce) && IsValidFloat(d.angularHertz) &&
               IsValidFloat(d.angularDampingRatio) && IsValidFloat(d.maxSpringTorque);
    }

    [[nodiscard]] inline bool IsValid(const MoverJointDef& d) noexcept
    {
        return IsValid(d.base) && IsValidVec2(d.linearVelocity) && IsValidVec2(d.maxVelocityForce);
    }

    [[nodiscard]] inline bool IsValid(const PogoJointDef& d) noexcept
    {
        return IsValid(d.base) && IsValidVec2(d.normal) && IsValidFloat(d.restLength) && d.restLength >= 0.0f &&
               IsValidFloat(d.hertz) && d.hertz >= 0.0f && IsValidFloat(d.dampingRatio) && d.dampingRatio >= 0.0f &&
               IsValidFloat(d.maxTensionForce) && d.maxTensionForce >= 0.0f && IsValidFloat(d.maxCompressionForce) &&
               d.maxCompressionForce >= 0.0f && IsValidFloat(d.impulse) && IsValidFloat(d.velocity);
    }

    [[nodiscard]] inline bool IsValid(const PrismaticJointDef& d) noexcept
    {
        return IsValid(d.base) && IsValidFloat(d.hertz) && IsValidFloat(d.dampingRatio) &&
               IsValidFloat(d.targetTranslation) && IsValidFloat(d.lowerTranslation) &&
               IsValidFloat(d.upperTranslation) && d.lowerTranslation <= d.upperTranslation &&
               IsValidFloat(d.maxMotorForce) && IsValidFloat(d.motorSpeed);
    }

    [[nodiscard]] inline bool IsValid(const RevoluteJointDef& d) noexcept
    {
        return IsValid(d.base) && IsValidFloat(d.targetAngle) && IsValidFloat(d.hertz) &&
               IsValidFloat(d.dampingRatio) && IsValidFloat(d.lowerAngle) && IsValidFloat(d.upperAngle) &&
               d.lowerAngle <= d.upperAngle && IsValidFloat(d.maxMotorTorque) && IsValidFloat(d.motorSpeed);
    }

    [[nodiscard]] inline bool IsValid(const WeldJointDef& d) noexcept
    {
        return IsValid(d.base) && IsValidFloat(d.linearHertz) && IsValidFloat(d.angularHertz) &&
               IsValidFloat(d.linearDampingRatio) && IsValidFloat(d.angularDampingRatio);
    }

    [[nodiscard]] inline bool IsValid(const WheelJointDef& d) noexcept
    {
        return IsValid(d.base) && IsValidFloat(d.hertz) && IsValidFloat(d.dampingRatio) &&
               IsValidFloat(d.lowerTranslation) && IsValidFloat(d.upperTranslation) &&
               d.lowerTranslation <= d.upperTranslation && IsValidFloat(d.maxMotorTorque) && IsValidFloat(d.motorSpeed);
    }
} // namespace jade::b2d::detail
