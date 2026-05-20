#pragma once

#include <type_traits>
#include <utility>

namespace util {

template <typename F>
class ScopeExit {
public:
    explicit ScopeExit(F&& func) noexcept(std::is_nothrow_move_constructible_v<F>)
        : m_func(std::forward<F>(func)) {}

    ScopeExit(ScopeExit&& other) noexcept(std::is_nothrow_move_constructible_v<F>)
        : m_func(std::move(other.m_func)), m_active(other.m_active) {
        other.m_active = false;
    }

    ScopeExit(const ScopeExit&) = delete;
    ScopeExit& operator=(const ScopeExit&) = delete;
    ScopeExit& operator=(ScopeExit&&) = delete;

    ~ScopeExit() noexcept {
        if (m_active) {
            m_func();
        }
    }

    void Release() noexcept { m_active = false; }

private:
    F m_func;
    bool m_active = true;
};

template <typename F>
ScopeExit<std::decay_t<F>> MakeScopeExit(F&& func) {
    return ScopeExit<std::decay_t<F>>(std::forward<F>(func));
}

} // namespace util
