#include "jade/b2d/Joint.hpp"

#include "ConvertJoint.hpp"

#include <algorithm>

namespace jade::b2d
{
    void DistanceJointRef::SetRestLength(float length) const noexcept
    {
        b2DistanceJoint_SetRestLength(detail::ToC(m_Id), length);
    }

    float DistanceJointRef::GetRestLength() const noexcept
    {
        return b2DistanceJoint_GetRestLength(detail::ToC(m_Id));
    }

    float DistanceJointRef::GetCurrentLength() const noexcept
    {
        return b2DistanceJoint_GetCurrentLength(detail::ToC(m_Id));
    }

    void DistanceJointRef::EnableSpring(bool enable) const noexcept
    {
        b2DistanceJoint_EnableSpring(detail::ToC(m_Id), enable);
    }

    bool DistanceJointRef::IsSpringEnabled() const noexcept
    {
        return b2DistanceJoint_IsSpringEnabled(detail::ToC(m_Id));
    }

    void DistanceJointRef::SetSpringHertz(float hertz) const noexcept
    {
        b2DistanceJoint_SetSpringHertz(detail::ToC(m_Id), hertz);
    }

    float DistanceJointRef::GetSpringHertz() const noexcept
    {
        return b2DistanceJoint_GetSpringHertz(detail::ToC(m_Id));
    }

    void DistanceJointRef::SetSpringDampingRatio(float dampingRatio) const noexcept
    {
        b2DistanceJoint_SetSpringDampingRatio(detail::ToC(m_Id), dampingRatio);
    }

    float DistanceJointRef::GetSpringDampingRatio() const noexcept
    {
        return b2DistanceJoint_GetSpringDampingRatio(detail::ToC(m_Id));
    }

    float DistanceJointRef::GetSpringForce() const noexcept
    {
        return b2DistanceJoint_GetSpringForce(detail::ToC(m_Id));
    }

    void DistanceJointRef::EnableLimit(bool enable) const noexcept
    {
        b2DistanceJoint_EnableLimit(detail::ToC(m_Id), enable);
    }

    bool DistanceJointRef::IsLimitEnabled() const noexcept
    {
        return b2DistanceJoint_IsLimitEnabled(detail::ToC(m_Id));
    }

    float DistanceJointRef::GetLowerLimit() const noexcept
    {
        return b2DistanceJoint_GetLowerLimit(detail::ToC(m_Id));
    }

    float DistanceJointRef::GetUpperLimit() const noexcept
    {
        return b2DistanceJoint_GetUpperLimit(detail::ToC(m_Id));
    }

    void DistanceJointRef::EnableMotor(bool enable) const noexcept
    {
        b2DistanceJoint_EnableMotor(detail::ToC(m_Id), enable);
    }

    bool DistanceJointRef::IsMotorEnabled() const noexcept
    {
        return b2DistanceJoint_IsMotorEnabled(detail::ToC(m_Id));
    }

    void DistanceJointRef::SetTargetMotorSpeed(float speed) const noexcept
    {
        b2DistanceJoint_SetTargetMotorSpeed(detail::ToC(m_Id), speed);
    }

    float DistanceJointRef::GetTargetMotorSpeed() const noexcept
    {
        return b2DistanceJoint_GetTargetMotorSpeed(detail::ToC(m_Id));
    }

    void DistanceJointRef::SetMaxMotorForce(float force) const noexcept
    {
        b2DistanceJoint_SetMaxMotorForce(detail::ToC(m_Id), force);
    }

    float DistanceJointRef::GetMaxMotorForce() const noexcept
    {
        return b2DistanceJoint_GetMaxMotorForce(detail::ToC(m_Id));
    }

    float DistanceJointRef::GetCurrentMotorForce() const noexcept
    {
        return b2DistanceJoint_GetCurrentMotorForce(detail::ToC(m_Id));
    }

    void DistanceJointRef::SetSpringForceRange(float lower, float upper) const noexcept
    {
        b2DistanceJoint_SetSpringForceRange(detail::ToC(m_Id), std::min(lower, upper), std::max(lower, upper));
    }

    FloatRange DistanceJointRef::GetSpringForceRange() const noexcept
    {
        FloatRange range;
        b2DistanceJoint_GetSpringForceRange(detail::ToC(m_Id), &range.lower, &range.upper);
        return range;
    }

    void DistanceJointRef::SetLimits(float minLength, float maxLength) const noexcept
    {
        b2DistanceJoint_SetLimits(detail::ToC(m_Id), minLength, maxLength);
    }

    void MotorJointRef::SetLinearVelocity(Vec2 velocity) const noexcept
    {
        b2MotorJoint_SetLinearVelocity(detail::ToC(m_Id), detail::ToC(velocity));
    }

    Vec2 MotorJointRef::GetLinearVelocity() const noexcept
    {
        return detail::FromC(b2MotorJoint_GetLinearVelocity(detail::ToC(m_Id)));
    }

    void MotorJointRef::SetAngularVelocity(float velocity) const noexcept
    {
        b2MotorJoint_SetAngularVelocity(detail::ToC(m_Id), velocity);
    }

    float MotorJointRef::GetAngularVelocity() const noexcept
    {
        return b2MotorJoint_GetAngularVelocity(detail::ToC(m_Id));
    }

    void MotorJointRef::SetMaxVelocityForce(float force) const noexcept
    {
        b2MotorJoint_SetMaxVelocityForce(detail::ToC(m_Id), force);
    }

    float MotorJointRef::GetMaxVelocityForce() const noexcept
    {
        return b2MotorJoint_GetMaxVelocityForce(detail::ToC(m_Id));
    }

    void MotorJointRef::SetMaxVelocityTorque(float torque) const noexcept
    {
        b2MotorJoint_SetMaxVelocityTorque(detail::ToC(m_Id), torque);
    }

    float MotorJointRef::GetMaxVelocityTorque() const noexcept
    {
        return b2MotorJoint_GetMaxVelocityTorque(detail::ToC(m_Id));
    }

    void MotorJointRef::SetLinearHertz(float hertz) const noexcept
    {
        b2MotorJoint_SetLinearHertz(detail::ToC(m_Id), hertz);
    }

    float MotorJointRef::GetLinearHertz() const noexcept
    {
        return b2MotorJoint_GetLinearHertz(detail::ToC(m_Id));
    }

    void MotorJointRef::SetLinearDampingRatio(float dampingRatio) const noexcept
    {
        b2MotorJoint_SetLinearDampingRatio(detail::ToC(m_Id), dampingRatio);
    }

    float MotorJointRef::GetLinearDampingRatio() const noexcept
    {
        return b2MotorJoint_GetLinearDampingRatio(detail::ToC(m_Id));
    }

    void MotorJointRef::SetAngularHertz(float hertz) const noexcept
    {
        b2MotorJoint_SetAngularHertz(detail::ToC(m_Id), hertz);
    }

    float MotorJointRef::GetAngularHertz() const noexcept
    {
        return b2MotorJoint_GetAngularHertz(detail::ToC(m_Id));
    }

    void MotorJointRef::SetAngularDampingRatio(float dampingRatio) const noexcept
    {
        b2MotorJoint_SetAngularDampingRatio(detail::ToC(m_Id), dampingRatio);
    }

    float MotorJointRef::GetAngularDampingRatio() const noexcept
    {
        return b2MotorJoint_GetAngularDampingRatio(detail::ToC(m_Id));
    }

    void MotorJointRef::SetMaxSpringForce(float force) const noexcept
    {
        b2MotorJoint_SetMaxSpringForce(detail::ToC(m_Id), force);
    }

    float MotorJointRef::GetMaxSpringForce() const noexcept
    {
        return b2MotorJoint_GetMaxSpringForce(detail::ToC(m_Id));
    }

    void MotorJointRef::SetMaxSpringTorque(float torque) const noexcept
    {
        b2MotorJoint_SetMaxSpringTorque(detail::ToC(m_Id), torque);
    }

    float MotorJointRef::GetMaxSpringTorque() const noexcept
    {
        return b2MotorJoint_GetMaxSpringTorque(detail::ToC(m_Id));
    }

    void MoverJointRef::SetLinearVelocity(Vec2 velocity) const noexcept
    {
        b2MoverJoint_SetLinearVelocity(detail::ToC(m_Id), detail::ToC(velocity));
    }

    Vec2 MoverJointRef::GetLinearVelocity() const noexcept
    {
        return detail::FromC(b2MoverJoint_GetLinearVelocity(detail::ToC(m_Id)));
    }

    void MoverJointRef::SetMaxVelocityForce(Vec2 force) const noexcept
    {
        b2MoverJoint_SetMaxVelocityForce(detail::ToC(m_Id), detail::ToC(force));
    }

    Vec2 MoverJointRef::GetMaxVelocityForce() const noexcept
    {
        return detail::FromC(b2MoverJoint_GetMaxVelocityForce(detail::ToC(m_Id)));
    }

    void PogoJointRef::SetRestLength(float length) const noexcept
    {
        b2PogoJoint_SetRestLength(detail::ToC(m_Id), length);
    }

    float PogoJointRef::GetRestLength() const noexcept
    {
        return b2PogoJoint_GetRestLength(detail::ToC(m_Id));
    }

    void PogoJointRef::SetSpringHertz(float hertz) const noexcept
    {
        b2PogoJoint_SetSpringHertz(detail::ToC(m_Id), hertz);
    }

    float PogoJointRef::GetSpringHertz() const noexcept
    {
        return b2PogoJoint_GetSpringHertz(detail::ToC(m_Id));
    }

    void PogoJointRef::SetSpringDampingRatio(float dampingRatio) const noexcept
    {
        b2PogoJoint_SetSpringDampingRatio(detail::ToC(m_Id), dampingRatio);
    }

    float PogoJointRef::GetSpringDampingRatio() const noexcept
    {
        return b2PogoJoint_GetSpringDampingRatio(detail::ToC(m_Id));
    }

    float PogoJointRef::GetCurrentLength() const noexcept
    {
        return b2PogoJoint_GetCurrentLength(detail::ToC(m_Id));
    }

    float PogoJointRef::GetCurrentSpeed() const noexcept
    {
        return b2PogoJoint_GetCurrentSpeed(detail::ToC(m_Id));
    }

    float PogoJointRef::GetImpulse() const noexcept
    {
        return b2PogoJoint_GetImpulse(detail::ToC(m_Id));
    }

    void PrismaticJointRef::EnableSpring(bool enable) const noexcept
    {
        b2PrismaticJoint_EnableSpring(detail::ToC(m_Id), enable);
    }

    bool PrismaticJointRef::IsSpringEnabled() const noexcept
    {
        return b2PrismaticJoint_IsSpringEnabled(detail::ToC(m_Id));
    }

    void PrismaticJointRef::SetSpringHertz(float hertz) const noexcept
    {
        b2PrismaticJoint_SetSpringHertz(detail::ToC(m_Id), hertz);
    }

    float PrismaticJointRef::GetSpringHertz() const noexcept
    {
        return b2PrismaticJoint_GetSpringHertz(detail::ToC(m_Id));
    }

    void PrismaticJointRef::SetSpringDampingRatio(float dampingRatio) const noexcept
    {
        b2PrismaticJoint_SetSpringDampingRatio(detail::ToC(m_Id), dampingRatio);
    }

    float PrismaticJointRef::GetSpringDampingRatio() const noexcept
    {
        return b2PrismaticJoint_GetSpringDampingRatio(detail::ToC(m_Id));
    }

    void PrismaticJointRef::SetTargetTranslation(float translation) const noexcept
    {
        b2PrismaticJoint_SetTargetTranslation(detail::ToC(m_Id), translation);
    }

    float PrismaticJointRef::GetTargetTranslation() const noexcept
    {
        return b2PrismaticJoint_GetTargetTranslation(detail::ToC(m_Id));
    }

    void PrismaticJointRef::EnableLimit(bool enable) const noexcept
    {
        b2PrismaticJoint_EnableLimit(detail::ToC(m_Id), enable);
    }

    bool PrismaticJointRef::IsLimitEnabled() const noexcept
    {
        return b2PrismaticJoint_IsLimitEnabled(detail::ToC(m_Id));
    }

    float PrismaticJointRef::GetLowerLimit() const noexcept
    {
        return b2PrismaticJoint_GetLowerLimit(detail::ToC(m_Id));
    }

    float PrismaticJointRef::GetUpperLimit() const noexcept
    {
        return b2PrismaticJoint_GetUpperLimit(detail::ToC(m_Id));
    }

    void PrismaticJointRef::EnableMotor(bool enable) const noexcept
    {
        b2PrismaticJoint_EnableMotor(detail::ToC(m_Id), enable);
    }

    bool PrismaticJointRef::IsMotorEnabled() const noexcept
    {
        return b2PrismaticJoint_IsMotorEnabled(detail::ToC(m_Id));
    }

    void PrismaticJointRef::SetTargetMotorSpeed(float speed) const noexcept
    {
        b2PrismaticJoint_SetTargetMotorSpeed(detail::ToC(m_Id), speed);
    }

    float PrismaticJointRef::GetTargetMotorSpeed() const noexcept
    {
        return b2PrismaticJoint_GetTargetMotorSpeed(detail::ToC(m_Id));
    }

    void PrismaticJointRef::SetMaxMotorForce(float force) const noexcept
    {
        b2PrismaticJoint_SetMaxMotorForce(detail::ToC(m_Id), force);
    }

    float PrismaticJointRef::GetMaxMotorForce() const noexcept
    {
        return b2PrismaticJoint_GetMaxMotorForce(detail::ToC(m_Id));
    }

    float PrismaticJointRef::GetCurrentMotorForce() const noexcept
    {
        return b2PrismaticJoint_GetCurrentMotorForce(detail::ToC(m_Id));
    }

    float PrismaticJointRef::GetCurrentTranslation() const noexcept
    {
        return b2PrismaticJoint_GetCurrentTranslation(detail::ToC(m_Id));
    }

    float PrismaticJointRef::GetCurrentSpeed() const noexcept
    {
        return b2PrismaticJoint_GetCurrentSpeed(detail::ToC(m_Id));
    }

    void PrismaticJointRef::SetLimits(float lower, float upper) const noexcept
    {
        b2PrismaticJoint_SetLimits(detail::ToC(m_Id), std::min(lower, upper), std::max(lower, upper));
    }

    void RevoluteJointRef::EnableSpring(bool enable) const noexcept
    {
        b2RevoluteJoint_EnableSpring(detail::ToC(m_Id), enable);
    }

    bool RevoluteJointRef::IsSpringEnabled() const noexcept
    {
        return b2RevoluteJoint_IsSpringEnabled(detail::ToC(m_Id));
    }

    void RevoluteJointRef::SetSpringHertz(float hertz) const noexcept
    {
        b2RevoluteJoint_SetSpringHertz(detail::ToC(m_Id), hertz);
    }

    float RevoluteJointRef::GetSpringHertz() const noexcept
    {
        return b2RevoluteJoint_GetSpringHertz(detail::ToC(m_Id));
    }

    void RevoluteJointRef::SetSpringDampingRatio(float dampingRatio) const noexcept
    {
        b2RevoluteJoint_SetSpringDampingRatio(detail::ToC(m_Id), dampingRatio);
    }

    float RevoluteJointRef::GetSpringDampingRatio() const noexcept
    {
        return b2RevoluteJoint_GetSpringDampingRatio(detail::ToC(m_Id));
    }

    void RevoluteJointRef::SetTargetAngle(float angle) const noexcept
    {
        b2RevoluteJoint_SetTargetAngle(detail::ToC(m_Id), angle);
    }

    float RevoluteJointRef::GetTargetAngle() const noexcept
    {
        return b2RevoluteJoint_GetTargetAngle(detail::ToC(m_Id));
    }

    void RevoluteJointRef::EnableLimit(bool enable) const noexcept
    {
        b2RevoluteJoint_EnableLimit(detail::ToC(m_Id), enable);
    }

    bool RevoluteJointRef::IsLimitEnabled() const noexcept
    {
        return b2RevoluteJoint_IsLimitEnabled(detail::ToC(m_Id));
    }

    float RevoluteJointRef::GetLowerLimit() const noexcept
    {
        return b2RevoluteJoint_GetLowerLimit(detail::ToC(m_Id));
    }

    float RevoluteJointRef::GetUpperLimit() const noexcept
    {
        return b2RevoluteJoint_GetUpperLimit(detail::ToC(m_Id));
    }

    void RevoluteJointRef::EnableMotor(bool enable) const noexcept
    {
        b2RevoluteJoint_EnableMotor(detail::ToC(m_Id), enable);
    }

    bool RevoluteJointRef::IsMotorEnabled() const noexcept
    {
        return b2RevoluteJoint_IsMotorEnabled(detail::ToC(m_Id));
    }

    void RevoluteJointRef::SetTargetMotorSpeed(float speed) const noexcept
    {
        b2RevoluteJoint_SetTargetMotorSpeed(detail::ToC(m_Id), speed);
    }

    float RevoluteJointRef::GetTargetMotorSpeed() const noexcept
    {
        return b2RevoluteJoint_GetTargetMotorSpeed(detail::ToC(m_Id));
    }

    void RevoluteJointRef::SetMaxMotorTorque(float torque) const noexcept
    {
        b2RevoluteJoint_SetMaxMotorTorque(detail::ToC(m_Id), torque);
    }

    float RevoluteJointRef::GetMaxMotorTorque() const noexcept
    {
        return b2RevoluteJoint_GetMaxMotorTorque(detail::ToC(m_Id));
    }

    float RevoluteJointRef::GetCurrentMotorTorque() const noexcept
    {
        return b2RevoluteJoint_GetCurrentMotorTorque(detail::ToC(m_Id));
    }

    float RevoluteJointRef::GetCurrentAngle() const noexcept
    {
        return b2RevoluteJoint_GetCurrentAngle(detail::ToC(m_Id));
    }

    float RevoluteJointRef::GetCurrentSpeed() const noexcept
    {
        return b2RevoluteJoint_GetCurrentSpeed(detail::ToC(m_Id));
    }

    void RevoluteJointRef::SetLimits(float lower, float upper) const noexcept
    {
        b2RevoluteJoint_SetLimits(detail::ToC(m_Id), std::min(lower, upper), std::max(lower, upper));
    }

    void WeldJointRef::SetLinearHertz(float hertz) const noexcept
    {
        b2WeldJoint_SetLinearHertz(detail::ToC(m_Id), hertz);
    }

    float WeldJointRef::GetLinearHertz() const noexcept
    {
        return b2WeldJoint_GetLinearHertz(detail::ToC(m_Id));
    }

    void WeldJointRef::SetLinearDampingRatio(float dampingRatio) const noexcept
    {
        b2WeldJoint_SetLinearDampingRatio(detail::ToC(m_Id), dampingRatio);
    }

    float WeldJointRef::GetLinearDampingRatio() const noexcept
    {
        return b2WeldJoint_GetLinearDampingRatio(detail::ToC(m_Id));
    }

    void WeldJointRef::SetAngularHertz(float hertz) const noexcept
    {
        b2WeldJoint_SetAngularHertz(detail::ToC(m_Id), hertz);
    }

    float WeldJointRef::GetAngularHertz() const noexcept
    {
        return b2WeldJoint_GetAngularHertz(detail::ToC(m_Id));
    }

    void WeldJointRef::SetAngularDampingRatio(float dampingRatio) const noexcept
    {
        b2WeldJoint_SetAngularDampingRatio(detail::ToC(m_Id), dampingRatio);
    }

    float WeldJointRef::GetAngularDampingRatio() const noexcept
    {
        return b2WeldJoint_GetAngularDampingRatio(detail::ToC(m_Id));
    }

    void WheelJointRef::EnableSpring(bool enable) const noexcept
    {
        b2WheelJoint_EnableSpring(detail::ToC(m_Id), enable);
    }

    bool WheelJointRef::IsSpringEnabled() const noexcept
    {
        return b2WheelJoint_IsSpringEnabled(detail::ToC(m_Id));
    }

    void WheelJointRef::SetSpringHertz(float hertz) const noexcept
    {
        b2WheelJoint_SetSpringHertz(detail::ToC(m_Id), hertz);
    }

    float WheelJointRef::GetSpringHertz() const noexcept
    {
        return b2WheelJoint_GetSpringHertz(detail::ToC(m_Id));
    }

    void WheelJointRef::SetSpringDampingRatio(float dampingRatio) const noexcept
    {
        b2WheelJoint_SetSpringDampingRatio(detail::ToC(m_Id), dampingRatio);
    }

    float WheelJointRef::GetSpringDampingRatio() const noexcept
    {
        return b2WheelJoint_GetSpringDampingRatio(detail::ToC(m_Id));
    }

    void WheelJointRef::EnableLimit(bool enable) const noexcept
    {
        b2WheelJoint_EnableLimit(detail::ToC(m_Id), enable);
    }

    bool WheelJointRef::IsLimitEnabled() const noexcept
    {
        return b2WheelJoint_IsLimitEnabled(detail::ToC(m_Id));
    }

    float WheelJointRef::GetLowerLimit() const noexcept
    {
        return b2WheelJoint_GetLowerLimit(detail::ToC(m_Id));
    }

    float WheelJointRef::GetUpperLimit() const noexcept
    {
        return b2WheelJoint_GetUpperLimit(detail::ToC(m_Id));
    }

    void WheelJointRef::EnableMotor(bool enable) const noexcept
    {
        b2WheelJoint_EnableMotor(detail::ToC(m_Id), enable);
    }

    bool WheelJointRef::IsMotorEnabled() const noexcept
    {
        return b2WheelJoint_IsMotorEnabled(detail::ToC(m_Id));
    }

    void WheelJointRef::SetTargetMotorSpeed(float speed) const noexcept
    {
        b2WheelJoint_SetTargetMotorSpeed(detail::ToC(m_Id), speed);
    }

    float WheelJointRef::GetTargetMotorSpeed() const noexcept
    {
        return b2WheelJoint_GetTargetMotorSpeed(detail::ToC(m_Id));
    }

    void WheelJointRef::SetMaxMotorTorque(float torque) const noexcept
    {
        b2WheelJoint_SetMaxMotorTorque(detail::ToC(m_Id), torque);
    }

    float WheelJointRef::GetMaxMotorTorque() const noexcept
    {
        return b2WheelJoint_GetMaxMotorTorque(detail::ToC(m_Id));
    }

    float WheelJointRef::GetCurrentMotorTorque() const noexcept
    {
        return b2WheelJoint_GetCurrentMotorTorque(detail::ToC(m_Id));
    }

    void WheelJointRef::SetLimits(float lower, float upper) const noexcept
    {
        b2WheelJoint_SetLimits(detail::ToC(m_Id), std::min(lower, upper), std::max(lower, upper));
    }
} // namespace jade::b2d
