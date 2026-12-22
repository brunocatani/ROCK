#pragma once

namespace rock::provider::borrowed_callback
{
    inline thread_local bool active = false;

    class Scope
    {
        bool _previous{ active };

    public:
        Scope() noexcept { active = true; }

        ~Scope() { active = _previous; }

        Scope(const Scope&) = delete;
        Scope& operator=(const Scope&) = delete;
    };
}
