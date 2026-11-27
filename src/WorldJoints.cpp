#include "jade/b2d/World.hpp"

#include "ConvertJoint.hpp"
#include "ConvertWorld.hpp"

#include <utility>

namespace jade::b2d
{
    namespace
    {
        template <typename RefT, typename Def, typename CDef, typename CreateFn>
        Result<RefT> CreateJointImpl(WorldId worldId, const Def& def, CreateFn createFn)
        {
            const b2WorldId cWorld = detail::ToC(worldId);
            if (!b2World_IsValid(cWorld))
            {
                return std::unexpected{ Error::InvalidHandle };
            }

            const JointDef& base = def.base;
            const b2BodyId bodyA = detail::ToC(base.bodyA);
            const b2BodyId bodyB = detail::ToC(base.bodyB);
            if (!b2Body_IsValid(bodyA) || !b2Body_IsValid(bodyB))
            {
                return std::unexpected{ Error::InvalidHandle };
            }

            // Box2D asserts when a body belongs to another world
            if (detail::FromC(b2Body_GetWorld(bodyA)) != worldId || detail::FromC(b2Body_GetWorld(bodyB)) != worldId)
            {
                return std::unexpected{ Error::InvalidHandle };
            }

            if (base.bodyA == base.bodyB || !detail::IsValid(def))
            {
                return std::unexpected{ Error::InvalidDefinition };
            }

            const CDef cDef = detail::ToC(def);
            const b2JointId id = createFn(cWorld, &cDef);
            if (B2_IS_NULL(id))
            {
                return std::unexpected{ Error::CreationFailed };
            }

            return RefT{ detail::FromC(id) };
        }

        template <typename RefT, typename Def, typename CDef, typename CreateFn>
        Result<OwnedJoint<RefT>> CreateOwnedJointImpl(WorldId worldId, const Def& def, CreateFn createFn)
        {
            Result<RefT> ref = CreateJointImpl<RefT, Def, CDef>(worldId, def, createFn);
            if (!ref)
            {
                return std::unexpected{ ref.error() };
            }

            return OwnedJoint<RefT>::Adopt(*ref);
        }
    } // namespace

    JointEvents WorldRef::GetJointEvents() const noexcept
    {
        const b2JointEvents events = b2World_GetJointEvents(detail::ToC(m_Id));
        return { detail::MakeSpan<JointEvent>(events.jointEvents, events.count) };
    }

    Result<DistanceJointRef> WorldRef::CreateJoint(const DistanceJointDef& def) const
    {
        return CreateJointImpl<DistanceJointRef, DistanceJointDef, b2DistanceJointDef>(m_Id, def,
                                                                                       &b2CreateDistanceJoint);
    }

    Result<FilterJointRef> WorldRef::CreateJoint(const FilterJointDef& def) const
    {
        return CreateJointImpl<FilterJointRef, FilterJointDef, b2FilterJointDef>(m_Id, def, &b2CreateFilterJoint);
    }

    Result<MotorJointRef> WorldRef::CreateJoint(const MotorJointDef& def) const
    {
        return CreateJointImpl<MotorJointRef, MotorJointDef, b2MotorJointDef>(m_Id, def, &b2CreateMotorJoint);
    }

    Result<MoverJointRef> WorldRef::CreateJoint(const MoverJointDef& def) const
    {
        return CreateJointImpl<MoverJointRef, MoverJointDef, b2MoverJointDef>(m_Id, def, &b2CreateMoverJoint);
    }

    Result<PogoJointRef> WorldRef::CreateJoint(const PogoJointDef& def) const
    {
        return CreateJointImpl<PogoJointRef, PogoJointDef, b2PogoJointDef>(m_Id, def, &b2CreatePogoJoint);
    }

    Result<PrismaticJointRef> WorldRef::CreateJoint(const PrismaticJointDef& def) const
    {
        return CreateJointImpl<PrismaticJointRef, PrismaticJointDef, b2PrismaticJointDef>(m_Id, def,
                                                                                          &b2CreatePrismaticJoint);
    }

    Result<RevoluteJointRef> WorldRef::CreateJoint(const RevoluteJointDef& def) const
    {
        return CreateJointImpl<RevoluteJointRef, RevoluteJointDef, b2RevoluteJointDef>(m_Id, def,
                                                                                       &b2CreateRevoluteJoint);
    }

    Result<WeldJointRef> WorldRef::CreateJoint(const WeldJointDef& def) const
    {
        return CreateJointImpl<WeldJointRef, WeldJointDef, b2WeldJointDef>(m_Id, def, &b2CreateWeldJoint);
    }

    Result<WheelJointRef> WorldRef::CreateJoint(const WheelJointDef& def) const
    {
        return CreateJointImpl<WheelJointRef, WheelJointDef, b2WheelJointDef>(m_Id, def, &b2CreateWheelJoint);
    }

    Result<DistanceJoint> WorldRef::CreateOwnedJoint(const DistanceJointDef& def) const
    {
        return CreateOwnedJointImpl<DistanceJointRef, DistanceJointDef, b2DistanceJointDef>(m_Id, def,
                                                                                            &b2CreateDistanceJoint);
    }

    Result<FilterJoint> WorldRef::CreateOwnedJoint(const FilterJointDef& def) const
    {
        return CreateOwnedJointImpl<FilterJointRef, FilterJointDef, b2FilterJointDef>(m_Id, def, &b2CreateFilterJoint);
    }

    Result<MotorJoint> WorldRef::CreateOwnedJoint(const MotorJointDef& def) const
    {
        return CreateOwnedJointImpl<MotorJointRef, MotorJointDef, b2MotorJointDef>(m_Id, def, &b2CreateMotorJoint);
    }

    Result<MoverJoint> WorldRef::CreateOwnedJoint(const MoverJointDef& def) const
    {
        return CreateOwnedJointImpl<MoverJointRef, MoverJointDef, b2MoverJointDef>(m_Id, def, &b2CreateMoverJoint);
    }

    Result<PogoJoint> WorldRef::CreateOwnedJoint(const PogoJointDef& def) const
    {
        return CreateOwnedJointImpl<PogoJointRef, PogoJointDef, b2PogoJointDef>(m_Id, def, &b2CreatePogoJoint);
    }

    Result<PrismaticJoint> WorldRef::CreateOwnedJoint(const PrismaticJointDef& def) const
    {
        return CreateOwnedJointImpl<PrismaticJointRef, PrismaticJointDef, b2PrismaticJointDef>(m_Id, def,
                                                                                               &b2CreatePrismaticJoint);
    }

    Result<RevoluteJoint> WorldRef::CreateOwnedJoint(const RevoluteJointDef& def) const
    {
        return CreateOwnedJointImpl<RevoluteJointRef, RevoluteJointDef, b2RevoluteJointDef>(m_Id, def,
                                                                                            &b2CreateRevoluteJoint);
    }

    Result<WeldJoint> WorldRef::CreateOwnedJoint(const WeldJointDef& def) const
    {
        return CreateOwnedJointImpl<WeldJointRef, WeldJointDef, b2WeldJointDef>(m_Id, def, &b2CreateWeldJoint);
    }

    Result<WheelJoint> WorldRef::CreateOwnedJoint(const WheelJointDef& def) const
    {
        return CreateOwnedJointImpl<WheelJointRef, WheelJointDef, b2WheelJointDef>(m_Id, def, &b2CreateWheelJoint);
    }
} // namespace jade::b2d
