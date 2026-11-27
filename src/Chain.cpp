#include "jade/b2d/Chain.hpp"
#include "jade/b2d/Body.hpp"

#include "ConvertChain.hpp"

#include <utility>

namespace jade::b2d
{
    bool ChainRef::IsValid() const noexcept
    {
        return b2Chain_IsValid(detail::ToC(m_Id));
    }

    WorldId ChainRef::GetWorldId() const noexcept
    {
        return detail::FromC(b2Chain_GetWorld(detail::ToC(m_Id)));
    }

    int ChainRef::GetSegmentCount() const noexcept
    {
        return b2Chain_GetSegmentCount(detail::ToC(m_Id));
    }

    std::vector<ShapeRef> ChainRef::GetSegments() const
    {
        const int count = b2Chain_GetSegmentCount(detail::ToC(m_Id));
        std::vector<b2ShapeId> raw(static_cast<std::size_t>(count));
        const int written = b2Chain_GetSegments(detail::ToC(m_Id), raw.data(), count);

        std::vector<ShapeRef> segments;
        segments.reserve(static_cast<std::size_t>(written));
        for (int i = 0; i < written; ++i)
        {
            segments.emplace_back(detail::FromC(raw[static_cast<std::size_t>(i)]));
        }

        return segments;
    }

    void ChainRef::SetAllSurfaceMaterials(const SurfaceMaterial& material) const noexcept
    {
        if (detail::IsValid(material))
        {
            const b2SurfaceMaterial cMaterial = detail::ToC(material);
            b2Chain_SetAllSurfaceMaterials(detail::ToC(m_Id), &cMaterial);
        }
    }

    bool ChainRef::SetSurfaceMaterial(int segmentIndex, const SurfaceMaterial& material) const noexcept
    {
        if (segmentIndex < 0 || segmentIndex >= b2Chain_GetSegmentCount(detail::ToC(m_Id)) ||
            !detail::IsValid(material))
        {
            return false;
        }

        const b2SurfaceMaterial cMaterial = detail::ToC(material);
        b2Chain_SetSurfaceMaterial(detail::ToC(m_Id), &cMaterial, segmentIndex);
        return true;
    }

    std::optional<SurfaceMaterial> ChainRef::GetSurfaceMaterial(int segmentIndex) const noexcept
    {
        if (segmentIndex < 0 || segmentIndex >= b2Chain_GetSegmentCount(detail::ToC(m_Id)))
        {
            return std::nullopt;
        }

        return detail::FromC(b2Chain_GetSurfaceMaterial(detail::ToC(m_Id), segmentIndex));
    }

    void ChainRef::Destroy() const noexcept
    {
        if (b2Chain_IsValid(detail::ToC(m_Id)))
        {
            b2DestroyChain(detail::ToC(m_Id));
        }
    }

    Chain::Chain(Chain&& other) noexcept
    {
        m_Id = std::exchange(other.m_Id, ChainId{});
    }

    Chain& Chain::operator=(Chain&& other) noexcept
    {
        if (this != &other)
        {
            Destroy();
            m_Id = std::exchange(other.m_Id, ChainId{});
        }

        return *this;
    }

    Chain::~Chain()
    {
        Destroy();
    }

    Chain Chain::Adopt(ChainRef ref) noexcept
    {
        Chain chain;
        chain.m_Id = ref.GetId();
        return chain;
    }

    ChainRef Chain::Release() noexcept
    {
        return ChainRef{ std::exchange(m_Id, ChainId{}) };
    }

    void Chain::Destroy() noexcept
    {
        ChainRef::Destroy();
        m_Id = ChainId{};
    }

    Result<ChainRef> BodyRef::CreateChain(const ChainDef& def) const
    {
        if (!b2Body_IsValid(detail::ToC(m_Id)))
        {
            return std::unexpected{ Error::InvalidHandle };
        }

        if (!detail::IsValidChainGeometry(def))
        {
            return std::unexpected{ Error::InvalidGeometry };
        }

        if (!detail::IsValidChainMaterials(def))
        {
            return std::unexpected{ Error::InvalidDefinition };
        }

        const detail::ChainDefStorage storage = detail::ToC(def);
        const b2ChainId id = b2CreateChain(detail::ToC(m_Id), &storage.def);
        if (B2_IS_NULL(id))
        {
            return std::unexpected{ Error::CreationFailed };
        }

        return ChainRef{ detail::FromC(id) };
    }

    Result<Chain> BodyRef::CreateOwnedChain(const ChainDef& def) const
    {
        Result<ChainRef> ref = CreateChain(def);
        if (!ref)
        {
            return std::unexpected{ ref.error() };
        }

        return Chain::Adopt(*ref);
    }
} // namespace jade::b2d
