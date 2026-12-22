#pragma once

namespace RE
{
    class NiAVObject;
}

namespace rock::native_secondary_melee
{
    [[nodiscard]] bool install() noexcept;

    void present(RE::NiAVObject* model) noexcept;

    void beforeModelRetired(const RE::NiAVObject* root) noexcept;

    class ImpactRoute
    {
    public:
        ImpactRoute(const void* contactEvent, const void* collisionEvent) noexcept;
        ~ImpactRoute();
        ImpactRoute(const ImpactRoute&) = delete;
        ImpactRoute& operator=(const ImpactRoute&) = delete;

        [[nodiscard]] bool routed() const noexcept { return _routed; }

    private:
        bool _routed = false;
        bool _previous = false;
    };

    [[nodiscard]] bool routedContact() noexcept;
}
