#include "jade/b2d/Joint.hpp"

#include "ConvertJoint.hpp"

namespace jade::b2d
{
    bool JointRef::IsValid() const noexcept
    {
        return b2Joint_IsValid(detail::ToC(m_Id));
    }

    JointType JointRef::GetType() const noexcept
    {
        return static_cast<JointType>(b2Joint_GetType(detail::ToC(m_Id)));
    }

    WorldId JointRef::GetWorldId() const noexcept
    {
        return detail::FromC(b2Joint_GetWorld(detail::ToC(m_Id)));
    }

    BodyId JointRef::GetBodyA() const noexcept
    {
        return detail::FromC(b2Joint_GetBodyA(detail::ToC(m_Id)));
    }

    BodyId JointRef::GetBodyB() const noexcept
    {
        return detail::FromC(b2Joint_GetBodyB(detail::ToC(m_Id)));
    }

    Transform JointRef::GetLocalFrameA() const noexcept
    {
        return detail::FromC(b2Joint_GetLocalFrameA(detail::ToC(m_Id)));
    }

    void JointRef::SetLocalFrameA(const Transform& frame) const noexcept
    {
        if (detail::IsValid(frame))
        {
            b2Joint_SetLocalFrameA(detail::ToC(m_Id), detail::ToC(frame));
        }
    }

    Transform JointRef::GetLocalFrameB() const noexcept
    {
        return detail::FromC(b2Joint_GetLocalFrameB(detail::ToC(m_Id)));
    }

    void JointRef::SetLocalFrameB(const Transform& frame) const noexcept
    {
        if (detail::IsValid(frame))
        {
            b2Joint_SetLocalFrameB(detail::ToC(m_Id), detail::ToC(frame));
        }
    }

    bool JointRef::GetCollideConnected() const noexcept
    {
        return b2Joint_GetCollideConnected(detail::ToC(m_Id));
    }

    void JointRef::SetCollideConnected(bool collide) const noexcept
    {
        b2Joint_SetCollideConnected(detail::ToC(m_Id), collide);
    }

    void* JointRef::GetRawUserData() const noexcept
    {
        return b2Joint_GetUserData(detail::ToC(m_Id));
    }

    void JointRef::SetRawUserData(void* pUserData) const noexcept
    {
        b2Joint_SetUserData(detail::ToC(m_Id), pUserData);
    }

    void JointRef::WakeBodies() const noexcept
    {
        b2Joint_WakeBodies(detail::ToC(m_Id));
    }

    Vec2 JointRef::GetConstraintForce() const noexcept
    {
        return detail::FromC(b2Joint_GetConstraintForce(detail::ToC(m_Id)));
    }

    float JointRef::GetConstraintTorque() const noexcept
    {
        return b2Joint_GetConstraintTorque(detail::ToC(m_Id));
    }

    float JointRef::GetLinearSeparation() const noexcept
    {
        return b2Joint_GetLinearSeparation(detail::ToC(m_Id));
    }

    float JointRef::GetAngularSeparation() const noexcept
    {
        return b2Joint_GetAngularSeparation(detail::ToC(m_Id));
    }

    ConstraintTuning JointRef::GetConstraintTuning() const noexcept
    {
        ConstraintTuning tuning;
        b2Joint_GetConstraintTuning(detail::ToC(m_Id), &tuning.hertz, &tuning.dampingRatio);
        return tuning;
    }

    void JointRef::SetConstraintTuning(float hertz, float dampingRatio) const noexcept
    {
        // Box2D asserts on negative values
        if (detail::IsValidFloat(hertz) && hertz >= 0.0f && detail::IsValidFloat(dampingRatio) && dampingRatio >= 0.0f)
        {
            b2Joint_SetConstraintTuning(detail::ToC(m_Id), hertz, dampingRatio);
        }
    }

    float JointRef::GetForceThreshold() const noexcept
    {
        return b2Joint_GetForceThreshold(detail::ToC(m_Id));
    }

    void JointRef::SetForceThreshold(float threshold) const noexcept
    {
        if (detail::IsValidFloat(threshold) && threshold >= 0.0f)
        {
            b2Joint_SetForceThreshold(detail::ToC(m_Id), threshold);
        }
    }

    float JointRef::GetTorqueThreshold() const noexcept
    {
        return b2Joint_GetTorqueThreshold(detail::ToC(m_Id));
    }

    void JointRef::SetTorqueThreshold(float threshold) const noexcept
    {
        if (detail::IsValidFloat(threshold) && threshold >= 0.0f)
        {
            b2Joint_SetTorqueThreshold(detail::ToC(m_Id), threshold);
        }
    }

    void JointRef::Destroy() const noexcept
    {
        if (b2Joint_IsValid(detail::ToC(m_Id)))
        {
            b2DestroyJoint(detail::ToC(m_Id));
        }
    }
} // namespace jade::b2d
