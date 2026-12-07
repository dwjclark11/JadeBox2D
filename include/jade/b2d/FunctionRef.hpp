#pragma once
#include <type_traits>
#include <concepts>
#include <functional>
#include <utility>
#include <memory>

namespace jade::b2d
{
    template <typename Signature>
    class FunctionRef;

    // Non-owning callable view, the callable must outlive every call
    template <typename R, typename... Args>
    class FunctionRef<R(Args...)>
    {
    public:
        template <typename F>
            requires(!std::is_same_v<std::remove_cvref_t<F>, FunctionRef> &&
                     !std::is_function_v<std::remove_reference_t<F>> && std::is_invocable_r_v<R, F&, Args...>)
        constexpr FunctionRef(F&& callable) noexcept
            : m_pObject{ const_cast<void*>(static_cast<const void*>(std::addressof(callable))) },
              m_pInvoke{ [](void* pObject, Args... args) -> R
                         {
                             return std::invoke(*static_cast<std::remove_reference_t<F>*>(pObject),
                                                std::forward<Args>(args)...);
                         } }
        {
        }

        constexpr R operator()(Args... args) const
        {
            return m_pInvoke(m_pObject, std::forward<Args>(args)...);
        }

    private:
        void* m_pObject{ nullptr };
        R (*m_pInvoke)(void*, Args...){ nullptr };
    };

} // namespace jade::b2d
