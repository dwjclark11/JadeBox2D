#include "jade/b2d/Contact.hpp"

#include "ConvertWorld.hpp"

namespace jade::b2d
{
    namespace detail
    {
        static_assert(sizeof(ContactData) == sizeof(b2ContactData) && alignof(ContactData) == alignof(b2ContactData));
        static_assert(offsetof(ContactData, contactId) == offsetof(b2ContactData, contactId));
        static_assert(offsetof(ContactData, shapeIdA) == offsetof(b2ContactData, shapeIdA));
        static_assert(offsetof(ContactData, shapeIdB) == offsetof(b2ContactData, shapeIdB));
        static_assert(offsetof(ContactData, manifold) == offsetof(b2ContactData, manifold));
    } // namespace detail

    bool IsContactValid(ContactId id) noexcept
    {
        return b2Contact_IsValid(detail::Cast<b2ContactId>(id));
    }

    std::optional<ContactData> GetContactData(ContactId id) noexcept
    {
        if (!IsContactValid(id))
        {
            return std::nullopt;
        }

        return detail::Cast<ContactData>(b2Contact_GetData(detail::Cast<b2ContactId>(id)));
    }
} // namespace jade::b2d
