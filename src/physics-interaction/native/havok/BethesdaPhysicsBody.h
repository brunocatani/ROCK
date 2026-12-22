#pragma once

#include <cstddef>
#include <cstdint>
#include <cstring>

#include "physics-interaction/PhysicsLog.h"
#include "physics-interaction/native/havok/HavokTransform.h"

#include "RE/Havok/hknpBodyId.h"
#include "RE/Havok/hknpWorld.h"

namespace rock
{

    enum class BethesdaMotionType : int
    {
        Static = 0,
        Dynamic = 1,
        Keyframed = 2
    };

    enum class BethesdaGeneratedBodyQuality : std::uint8_t
    {
        Default = 0,
        ForcedLinearCollisionLookAhead = 1,
    };

    struct BethesdaPhysicsBodyCreationOptions
    {
        float collisionLookAheadDistanceHavok = 0.0f;
        BethesdaGeneratedBodyQuality bodyQuality = BethesdaGeneratedBodyQuality::Default;
    };

    // FO4VR 1.2.72: cinfo+0x1C = collision look-ahead (+0x3C), cinfo+0x50 = quality byte (+0x7E; profile 1 = forced linear look-ahead).
    inline constexpr BethesdaPhysicsBodyCreationOptions kTrackedDynamicBodyCreationOptions{
        0.10f,
        BethesdaGeneratedBodyQuality::ForcedLinearCollisionLookAhead,
    };

    struct RetiredBethesdaPhysicsBodyPayload
    {
        void* collisionObject = nullptr;
        void* niNode = nullptr;
        RE::hknpWorld* retiredHknpWorld = nullptr;
        std::uint32_t bodyId = 0x7FFF'FFFF;

        [[nodiscard]] bool occupied() const { return collisionObject != nullptr || niNode != nullptr; }
    };

    class BethesdaPhysicsBody
    {
    public:
        BethesdaPhysicsBody() = default;
        ~BethesdaPhysicsBody() = default;

        BethesdaPhysicsBody(const BethesdaPhysicsBody&) = delete;
        BethesdaPhysicsBody& operator=(const BethesdaPhysicsBody&) = delete;
        BethesdaPhysicsBody(BethesdaPhysicsBody&&) = delete;
        BethesdaPhysicsBody& operator=(BethesdaPhysicsBody&&) = delete;

        bool create(RE::hknpWorld* world, void* bhkWorld, RE::hknpShape* shape, std::uint32_t filterInfo,
            RE::hknpMaterialId materialId, BethesdaMotionType motionType, const char* name = "ROCK_Body",
            const BethesdaPhysicsBodyCreationOptions& options = {});

        void destroy(void* bhkWorld);

        bool retireFromWorld(void* bhkWorld, RetiredBethesdaPhysicsBodyPayload& outPayload);

        void retireDeferred(void* bhkWorld);

        static void serviceRetiredDeferredPayloads(RE::hknpWorld* currentWorld,
            std::uint32_t completedPhysicsSteps = 1);

        static bool quarantineRetiredPayload(RetiredBethesdaPhysicsBodyPayload& payload);

        static void retainRetiredPayloadForProcessLifetime(RetiredBethesdaPhysicsBodyPayload& payload,
            const char* owner, std::size_t capacity);

        void reset();

        bool createNiNode(const char* name);

        void destroyNiNode();

        bool isValid() const { return _created && _collisionObject != nullptr; }

        RE::hknpBodyId getBodyId() const { return _bodyId; }

        void* getCollisionObject() const { return _collisionObject; }

        void* getPhysicsSystem() const { return _physicsSystem; }

        bool driveToKeyFrame(const HavokTransform& target, float dt);

        bool setTransform(const HavokTransform& transform);

        bool setVelocity(const float* linVel, const float* angVel);

        void setMotionType(BethesdaMotionType type);

        void setCollisionFilterInfo(std::uint32_t filterInfo, std::uint32_t rebuildMode = 0);

        bool refreshCollisionFilter(RE::hknpWorld* world);

        void setMass(float mass);

        bool getCenterOfMassWorld(float& outX, float& outY, float& outZ);

        std::uint32_t getCollisionFilterInfo();

        void* getShape();

        bool isConstrained();

        bool setPointVelocity(const float* targetVel, const float* worldPoint);

        void enableBodyFlags(std::uint32_t flags, std::uint32_t mode);

        void activateBody();

        void registerContactSignal(const char* signalName);

        void* getNiNode() const { return _niNode; }

    private:
        [[nodiscard]] bool matchesCreationWorld(RE::hknpWorld* world, void* bhkWorld) const;

        void* _collisionObject = nullptr;
        void* _physicsSystem = nullptr;
        void* _systemData = nullptr;
        void* _niNode = nullptr;
        RE::hknpWorld* _createdHknpWorld = nullptr;
        void* _createdBhkWorld = nullptr;
        RE::hknpBodyId _bodyId{ 0x7FFF'FFFF };
        bool _created = false;
    };

    bool setCollisionObjectVelocity(void* collisionObject, const float* linVel, const float* angVel);

}
