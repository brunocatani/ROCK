#include "physics-interaction/native/havok/NativeImpactAudio.h"
#include "physics-interaction/performance/ContactPairProfile.h"
#include "physics-interaction/performance/PerformanceProfiler.h"

#include "physics-interaction/PhysicsLog.h"
#include "physics-interaction/collision/ImpactAudioPolicy.h"
#include "physics-interaction/native/EntryTrampolineHook.h"
#include "physics-interaction/native/NativeCodeBytes.h"
#include "physics-interaction/native/NativeMemory.h"
#include "physics-interaction/native/havok/HavokRuntime.h"

#include "RockConfig.h"

#include <array>
#include <atomic>

namespace rock::native_impact_audio
{
    namespace
    {
        // FO4VR 1.2.72: 14061B923..14061B96B constructs this value and
        // 140D643D0 consumes its material IDs and severity.
        struct SoundEvent
        {
            std::uint32_t materialA;
            std::uint32_t materialB;
            float pointGame[3];
            float severity;
        };

        static_assert(sizeof(SoundEvent) == 0x18);

        using Listener = void (*)(void*, RE::hknpWorld**, const void*);
        using Consumer = std::uint32_t (*)(void*, const SoundEvent*, void*);

        Listener originalListener = nullptr;
        Consumer originalConsumer = nullptr;
        bool active = false;

        struct ContactContext
        {
            std::uint32_t bodies[2]{};
            std::uint32_t layers[2]{};
            bool generated = false;
        };

        // The native listener calls the manager+0x10 consumer synchronously:
        // 140D91F7B installs vtable 142D78C70; its +8 slot is 140D643D0.
        // Stack-scoped TLS handles nested callbacks without sharing pointers
        // between threads or retaining a body/event beyond its native callback.
        thread_local ContactContext* currentContact = nullptr;

        struct ContactScope
        {
            ContactContext* previous = currentContact;

            explicit ContactScope(ContactContext& context) noexcept { currentContact = &context; }

            ~ContactScope() { currentContact = previous; }
        };

        /*
         * A weapon on flesh sounds as the flesh alone.
         *
         * The consumer plays each material's own Havok impact set against the
         * other material (140D66240, called both ways at 140D643D0). A metal's
         * set answers every material with its clank: Fallout4.esm's
         * PHYGenericMetalMediumImpactSet holds one entry, for the root
         * material every other descends from. So a sword laid on an arm
         * clanked as it does on a wall, over the body's own thump.
         *
         * For a weapon collider against a flesh material, the event is sent on
         * with the weapon's material replaced by that root material
         * (Material__GenericMaster, 000223D2): the root has no set of its own
         * to play, and the flesh's set answers it like anything else, so only
         * the flesh's thump is heard (PHYBodyMediumImpactSet for skin).
         *
         * Flesh is every game material under MaterialActorSkin (00022954) or
         * Material_Organic (00012F3D). The human ragdoll's limb shapes carry
         * "Skin" (MaterialOrganicSkin), read from the skeleton's ragdoll data.
         * Metal actors, power armor and every other surface keep both sounds.
         *
         * Written once by resolveMaterials (game thread) and published by
         * fleshReady; physics threads read it only after seeing fleshReady.
         */
        constexpr std::uint32_t kActorSkinMaterialForm = 0x00022954;
        constexpr std::uint32_t kOrganicMaterialForm = 0x00012F3D;
        constexpr std::uint32_t kRootMaterialForm = 0x000223D2;

        struct FleshMaterials
        {
            std::array<std::uint32_t, 32> ids{};
            std::uint32_t count = 0;
            std::uint32_t root = 0;
        };

        FleshMaterials flesh;
        std::atomic<bool> fleshReady{ false };

        bool isFlesh(const std::uint32_t material) noexcept
        {
            for (std::uint32_t i = 0; i < flesh.count; ++i) {
                if (flesh.ids[i] == material)
                    return true;
            }
            return false;
        }

        bool readPair(RE::hknpWorld* world, ContactContext& context) noexcept
        {
            std::uint32_t filterA = 0;
            std::uint32_t filterB = 0;
            if (!havok_runtime::tryReadFilterInfo(world, { context.bodies[0] }, filterA) ||
                !havok_runtime::tryReadFilterInfo(world, { context.bodies[1] }, filterB))
                return false;
            context.layers[0] = filterA & collision_layer_policy::FO4_LAYER_FILTER_MASK;
            context.layers[1] = filterB & collision_layer_policy::FO4_LAYER_FILTER_MASK;
            context.generated = collision_layer_policy::isRockGeneratedColliderLayer(context.layers[0]) ||
                collision_layer_policy::isRockGeneratedColliderLayer(context.layers[1]);
            return true;
        }

        std::uint32_t onConsumer(void* manager, const SoundEvent* event, void* source) noexcept
        {
            performance_profiler::ScopedTimer timer(performance_profiler::Scope::NativeImpactConsumer);
            if (active && currentContact && currentContact->generated &&
                impact_audio_policy::muteShellPair(currentContact->layers[0], currentContact->layers[1])) {
                // Mute only this sound event. The listener still executes
                // native collision/gameplay handling after the audio call.
                return 0;
            }
            // The listener builds the event's materials in the order of the
            // contact's bodies (14061B923..14061B96B), which is the order of
            // the context's layers.
            if (active && event && currentContact && currentContact->generated &&
                fleshReady.load(std::memory_order_acquire)) {
                const int weapon =
                    impact_audio_policy::weaponColliderSide(currentContact->layers[0], currentContact->layers[1]);
                if (weapon >= 0 && isFlesh(weapon == 0 ? event->materialB : event->materialA)) {
                    SoundEvent fleshOnly = *event;
                    (weapon == 0 ? fleshOnly.materialA : fleshOnly.materialB) = flesh.root;
                    ROCK_LOG_SAMPLE_INFO(Weapon, g_rockConfig.rockLogSampleMilliseconds,
                        "Weapon on flesh: weaponMaterial=0x{:08X} fleshMaterial=0x{:08X} layers={}/{} severity={:.2f}; "
                        "the flesh sounds alone",
                        weapon == 0 ? event->materialA : event->materialB,
                        weapon == 0 ? event->materialB : event->materialA, currentContact->layers[0],
                        currentContact->layers[1], event->severity);
                    return originalConsumer(manager, &fleshOnly, source);
                }
            }
            return originalConsumer(manager, event, source);
        }

        void onListener(void* listener, RE::hknpWorld** worldHolder, const void* event) noexcept
        {
            performance_profiler::ScopedTimer timer(performance_profiler::Scope::NativeImpactListener);
            const auto dispatch = [&] {
                performance_profiler::ScopedTimer nativeTimer(performance_profiler::Scope::NativeImpactDispatch);
                originalListener(listener, worldHolder, event);
            };
            ContactContext context{};
            if (!active || !worldHolder || !*worldHolder || !native_memory::tryReadField(event, 0x08, context.bodies) ||
                !readPair(*worldHolder, context) || !context.generated) {
                // Clear an outer generated context during nested native events.
                ContactScope scope(context);
                dispatch();
                return;
            }
            ContactScope scope(context);
            performance_profiler::observeContactPair(
                {
                    .world = reinterpret_cast<std::uintptr_t>(*worldHolder),
                    .bodyA = context.bodies[0],
                    .bodyB = context.bodies[1],
                    .layerA = context.layers[0],
                    .layerB = context.layers[1],
                },
                performance_profiler::ContactStage::Impulse);
            dispatch();
        }

        using native_code::bytesMatch;
    }

    bool install() noexcept
    {
        if (active)
            return true;
        static bool attempted = false;
        if (attempted)
            return false;
        attempted = true;
        // Whole position-independent instructions, verified against raw VR
        // disassembly and the unpacked executable. No runtime tuning writes.
        constexpr std::array<std::uint8_t, 14> listenerEntry{ 0x48, 0x8B, 0xC4, 0x48, 0x89, 0x50, 0x10, 0x48, 0x89,
            0x48, 0x08, 0x55, 0x53, 0x56 };
        constexpr std::array<std::uint8_t, 14> consumerEntry{ 0x48, 0x89, 0x5C, 0x24, 0x08, 0x48, 0x89, 0x6C, 0x24,
            0x18, 0x56, 0x57, 0x41, 0x56 };
        if (!REL::Module::IsVR() || REL::Module::get().version() != F4SE::RUNTIME_VR_1_2_72 ||
            !bytesMatch(0x61B5C0, listenerEntry) || !bytesMatch(0xD643D0, consumerEntry)) {
            ROCK_LOG_ERROR(Init, "Impact audio unavailable: native entry validation failed");
            return false;
        }
        void* original = nullptr;
        if (!entry_trampoline_hook::install("Impact audio consumer", 0xD643D0, consumerEntry.data(),
                consumerEntry.size(), reinterpret_cast<void*>(&onConsumer), original))
            return false;
        originalConsumer = reinterpret_cast<Consumer>(original);
        if (!entry_trampoline_hook::install("Impact audio contact context", 0x61B5C0, listenerEntry.data(),
                listenerEntry.size(), reinterpret_cast<void*>(&onListener), original))
            return false;
        originalListener = reinterpret_cast<Listener>(original);
        active = true;
        ROCK_LOG_INFO(Init, "Impact audio active: shell/generated audio muted; native physics preserved");
        return true;
    }

    void resolveMaterials() noexcept
    {
        if (!active || fleshReady.load(std::memory_order_acquire))
            return;
        auto* dataHandler = RE::TESDataHandler::GetSingleton();
        const auto* root = RE::TESForm::GetFormByID<RE::BGSMaterialType>(kRootMaterialForm);
        // A root material with a set of its own would play it in the weapon's place.
        if (!dataHandler || !root || root->materialID == 0 || root->havokImpactDataSet) {
            ROCK_LOG_WARN(Init,
                "Impact audio: the root material is not the game's own (form={} id=0x{:08X} set={}); a weapon on flesh "
                "keeps its native sounds",
                root != nullptr, root ? root->materialID : 0u, root && root->havokImpactDataSet);
            return;
        }
        FleshMaterials found{};
        found.root = root->materialID;
        std::size_t fleshForms = 0;
        for (const auto* material : dataHandler->GetFormArray<RE::BGSMaterialType>()) {
            if (!material || material->materialID == 0)
                continue;
            bool descends = false;
            const auto* ancestor = material;
            for (int depth = 0; ancestor && depth < 16 && !descends; ++depth, ancestor = ancestor->parentType) {
                descends = ancestor->formID == kActorSkinMaterialForm || ancestor->formID == kOrganicMaterialForm;
            }
            if (!descends)
                continue;
            ++fleshForms;
            if (found.count < found.ids.size())
                found.ids[found.count++] = material->materialID;
        }
        if (found.count == 0) {
            ROCK_LOG_WARN(Init, "Impact audio: no flesh material found; a weapon on flesh keeps its native sounds");
            return;
        }
        flesh = found;
        fleshReady.store(true, std::memory_order_release);
        ROCK_LOG_INFO(Init, "Impact audio: a weapon on flesh sounds as the flesh alone ({} of {} flesh materials, root "
                            "id=0x{:08X})",
            found.count, fleshForms, found.root);
    }

    void observeManifold(RE::hknpWorld* world, std::uint32_t bodyA, std::uint32_t bodyB, std::uint32_t shapeKeyA,
        std::uint32_t shapeKeyB) noexcept
    {
        if (!active || !performance_profiler::enabled())
            return;
        performance_profiler::ScopedTimer timer(performance_profiler::Scope::NativeImpactManifoldObserve);
        ContactContext context{};
        context.bodies[0] = bodyA;
        context.bodies[1] = bodyB;
        if (!readPair(world, context) || !context.generated)
            return;
        performance_profiler::observeContactPair(
            {
                .world = reinterpret_cast<std::uintptr_t>(world),
                .bodyA = bodyA,
                .bodyB = bodyB,
                .shapeA = shapeKeyA,
                .shapeB = shapeKeyB,
                .layerA = context.layers[0],
                .layerB = context.layers[1],
            },
            performance_profiler::ContactStage::Manifold);
    }
}
