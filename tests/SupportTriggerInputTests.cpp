#include <cassert>
#include "api/ProviderRuntimeServices.h"
#include "physics-interaction/input/InputRemapRuntime.h"
#include "physics-interaction/input/SupportTriggerInput.h"

namespace
{
    rock::api::Sample sample{ 10, 1, 1, 2, 3, 4 };
    rock::api::weapon::WeaponState weapon;
    rock::api::weapon::Grip grip;
    std::uint64_t interactionKey{ 456 };
    bool firingLeft{};
    rock::input_remap_runtime::RawButtonState raw{ true };
}

namespace rock::provider::runtime
{
    std::uint64_t currentGameFrameIndex() { return ::sample.frameIndex; }

    api::Sample sample() { return ::sample; }

    api::Status copyPublishedWeaponState(api::weapon::WeaponState& out, std::uint32_t)
    {
        out = ::weapon;
        return api::Status::Ok;
    }

    std::uint64_t weaponInteractionKey(std::uint32_t) { return ::interactionKey; }

    api::Status getWeaponGrip(api::weapon::Grip& out, std::uint32_t)
    {
        out = ::grip;
        return api::Status::Ok;
    }

    bool queryWeaponHandling(provider_state_policy::WeaponHandling& out)
    {
        out = {};
        out.weaponPresent = true;
        out.twoHandGrip = true;
        out.firingHand = ::firingLeft ? api::Hand::Left : api::Hand::Right;
        return true;
    }
}

namespace rock::input_remap_runtime
{
    RawButtonState peekRawButtonState(bool, int) { return ::raw; }
}

int main()
{
    using namespace rock;
    using namespace api;
    namespace control = support_trigger_input;
    constexpr auto trigger = 1ull << 33, gripButton = 1ull << 2;
    ::weapon.weaponFormId = 123;
    ::weapon.flags = 1 | 512;
    for (bool left : { true, false }) {
        ::interactionKey = 456;
        control::reset();
        control::gameMask(true, 0);
        control::gameMask(false, 0);
        ::grip.flags = 1;
        ::firingLeft = !left;
        raw = { true, true };
        input::SupportTriggerRequest request;
        request.weaponFormId = 123;
        request.weaponGenerationKey = 456;
        request.sample = sample;
        request.hand = left ? Hand::Left : Hand::Right;
        assert(control::set(1, request) == Status::Ok);
        input::SupportTriggerState state;
        control::read(state);
        auto before = state.pressSequence;
        assert(control::gameMask(left, trigger | gripButton) == trigger && control::gameMask(!left, trigger) == 0);
        assert(control::set(2, request) == Status::Busy && control::clear(2) == Status::Busy);
        auto tick = [&] {
            ++sample.frameIndex;
            request.sample = sample;
            assert(control::set(1, request) == Status::Ok);
            control::beginFrame(sample.frameIndex);
            control::read(state);
        };
        tick();
        assert(state.pressSequence == before); // entering support with trigger held
        raw = { true, false };
        tick();
        raw = { true, true };
        tick();
        assert(state.pressSequence == ++before);
        tick();
        assert(state.pressSequence == before); // holding never repeats
        raw = {};
        tick();
        raw = { true, true };
        tick();
        assert(state.pressSequence == before); // UI/lost input
        raw = { true, false };
        tick();
        raw = { true, true };
        tick();
        assert(state.pressSequence == ++before);
        control::clear(1);
        assert(control::gameMask(left, trigger) == trigger);
        assert(control::gameMask(left, 0) == 0);
        assert(control::set(1, request) == Status::Ok);
        ::firingLeft = !::firingLeft;
        control::beginFrame(sample.frameIndex);
        control::read(state);
        assert(!state.active); // handoff cancels and drains
        assert(control::gameMask(left, trigger) == trigger);
        control::gameMask(left, 0);
        ::firingLeft = !::firingLeft;
        raw = { true, false };
        assert(control::set(1, request) == Status::Ok);
        sample.frameIndex += request.leaseFrames - 1;
        control::beginFrame(sample.frameIndex);
        control::read(state);
        assert(state.active);
        ++sample.frameIndex;
        control::beginFrame(sample.frameIndex);
        control::read(state);
        assert(!state.active);
        assert(control::set(1, request) == Status::GenerationMismatch);
        request.sample = sample;
        assert(control::set(1, request) == Status::Ok);
        // Expired lease is pruned before Busy check even if beginFrame has not yet run.
        sample.frameIndex += request.leaseFrames;
        request.sample = sample;
        assert(control::set(2, request) == Status::Ok);
        assert(control::clear(2) == Status::Ok);
        control::gameMask(left, 0);
        assert(control::set(1, request) == Status::Ok);
        control::clearOwner(2);
        control::read(state);
        assert(state.active);
        control::clearOwner(1);
        control::read(state);
        assert(!state.active);
        request.hand = left ? Hand::Right : Hand::Left;
        assert(control::set(1, request) == Status::GenerationMismatch);

        // The colliders arriving change the key, not the lease: a press on that
        // very frame still counts and the renewed claim continues.
        request.hand = left ? Hand::Left : Hand::Right;
        raw = { true, false };
        assert(control::set(1, request) == Status::Ok);
        control::read(state);
        before = state.pressSequence;
        control::adoptWeaponKey(456, 789);
        ::interactionKey = 789;
        raw = { true, true };
        control::beginFrame(sample.frameIndex);
        control::read(state);
        assert(state.active && state.pressSequence == before + 1);
        assert(control::set(1, request) == Status::GenerationMismatch); // the old key
        request.weaponGenerationKey = 789;
        assert(control::set(1, request) == Status::Ok);
        control::read(state);
        assert(state.active && state.held && state.pressSequence == before + 1);
    }
}
