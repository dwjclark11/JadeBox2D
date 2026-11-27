#pragma once

#include "jade/b2d/Ids.hpp"
#include "jade/b2d/Manifold.hpp"

#include <optional>

namespace jade::b2d
{
    // Snapshot of a contact between two shapes
    struct ContactData
    {
        // Can be held across steps, check IsContactValid before use
        ContactId contactId{};
        ShapeId shapeIdA{};
        ShapeId shapeIdB{};
        // Copied from the contact, has no points when not touching
        Manifold manifold{};

        [[nodiscard]] constexpr bool operator==(const ContactData&) const noexcept = default;
    };

    // False for null, destroyed or recycled contact ids
    [[nodiscard]] bool IsContactValid(ContactId id) noexcept;

    // Empty when the id is not valid
    [[nodiscard]] std::optional<ContactData> GetContactData(ContactId id) noexcept;
} // namespace jade::b2d
