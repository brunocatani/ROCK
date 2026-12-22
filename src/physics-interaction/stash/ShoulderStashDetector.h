#pragma once

#include "physics-interaction/body/BodyBoneColliderSet.h"
#include "physics-interaction/body/BodyContactRuntime.h"
#include "physics-interaction/stash/ShoulderStashMath.h"

#include "RE/Havok/hknpWorld.h"
#include "RE/NetImmerse/NiPoint.h"

#include <cstdint>
#include <vector>

namespace rock::shoulder_stash
{
    struct DetectorConfig
    {
        bool enabled = true;
        bool useBodyZoneColliders = true;
        bool useHmdBackVolume = true;
        float enterPaddingGameUnits = 5.0f;
        float exitPaddingGameUnits = 8.0f;
        float recentContactSeconds = 4.0f / 90.0f;
        float sustainedContactMissSeconds = 18.0f / 90.0f;
        RE::NiPoint3 hmdBackRightOffsetGameUnits{ 14.0f, -18.0f, -6.85f };
        RE::NiPoint3 hmdBackLeftOffsetGameUnits{ -14.0f, -18.0f, -6.85f };
        float hmdBackRadiusGameUnits = 11.0f;
        float hmdBackEnterPaddingGameUnits = 0.0f;
        float hmdBackExitPaddingGameUnits = 2.0f;
        float hmdBackMinBehindGameUnits = 4.0f;
    };

    struct DetectorInput
    {
        RE::hknpWorld* world = nullptr;
        const BodyBoneColliderSet* bodyColliders = nullptr;
        const body_contact_runtime::BodyContactRuntime* bodyContacts = nullptr;
        const std::vector<std::uint32_t>* heldBodyIds = nullptr;
        double contactElapsedSeconds = 0.0;
        bool isLeftHand = false;
        Probe probe{};
        Probe hmdProbe{};
        bool hasHmdProbe = false;
        bool hasHmdFrame = false;
        RE::NiPoint3 hmdPositionWorld{};
        RE::NiPoint3 hmdForwardWorld{};
        float deltaSeconds = 0.0f;
        DetectorConfig config{};
    };

    void resetRuntime(RuntimeState& state) noexcept;

    [[nodiscard]] Decision evaluate(const DetectorInput& input, RuntimeState& runtime);
}
