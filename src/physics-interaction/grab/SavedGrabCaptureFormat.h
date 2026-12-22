#pragma once

#include "physics-interaction/grab/SavedGrabOffsetFormat.h"

#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace rock::saved_grab_capture
{
    // v2 fixes nodeInObjectRoot/bodyInObjectNode to ordinary Ni frame relations (v1 used generated-proxy adapter).
    inline constexpr std::uint32_t kFormatVersion = 2;
    inline constexpr std::size_t kFingerCount = 5;
    inline constexpr std::size_t kFingerJointValueCount = 15;

    // Row-major: rotate[row * 3 + col].
    struct Frame
    {
        bool valid{ false };
        float translate[3]{ 0.0f, 0.0f, 0.0f };
        float rotate[9]{ 1.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 1.0f };
        float scale{ 1.0f };
    };

    struct ColliderSlot
    {
        bool valid{ false };
        std::string role;
        Frame frameProxyLocal;
        float length{ 0.0f };
        float radius{ 0.0f };
        float convexRadius{ 0.0f };
    };

    struct MeshCapture
    {
        bool valid{ false };
        std::uint32_t triangleCount{ 0 };
        std::vector<float> verticesObjectLocal;
        float aabbMinObjectLocal[3]{ 0.0f, 0.0f, 0.0f };
        float aabbMaxObjectLocal[3]{ 0.0f, 0.0f, 0.0f };
        float areaCentroidObjectLocal[3]{ 0.0f, 0.0f, 0.0f };
        Frame nodeInObjectRoot;
    };

    struct PhysicsCapture
    {
        bool valid{ false };
        std::uint32_t bodyId{ 0 };
        float mass{ 0.0f };
        Frame bodyInObjectNode;
        // hknpMotion::centerOfMassAndMassFactor is at +0x00 (reflection table 0x142E93930).
        bool hasCenterOfMass{ false };
        bool comTrusted{ false };
        float comObjectLocal[3]{ 0.0f, 0.0f, 0.0f };
    };

    struct FingerContactCapture
    {
        bool touching{ false };
        float pointObjectLocal[3]{ 0.0f, 0.0f, 0.0f };
        float normalObjectLocal[3]{ 0.0f, 0.0f, 0.0f };
        float curl{ 0.0f };
    };

    struct SeatCapture
    {
        bool valid{ false };
        Frame objectProxyLocal;
        std::string shapeClass;
        float elongationRatio{ 0.0f };
        float secondElongationRatio{ 0.0f };
        float alignmentAngleDegrees{ 0.0f };
        std::string alignmentReason;
        float rollAngleDegrees{ 0.0f };
        std::string rollReason;
        float depthGameUnits{ 0.0f };
        float depthOffsetGameUnits{ 0.0f };
        std::string depthReason;
        float penetrationBackstopGameUnits{ 0.0f };
        std::string penetrationBackstopReason;
        float gripPointObjectLocal[3]{ 0.0f, 0.0f, 0.0f };
        float pivotProxyLocal[3]{ 0.0f, 0.0f, 0.0f };
        std::string seatMode;
        std::string pivotAuthoritySource;
    };

    struct TuningCapture
    {
        float seatDepthMaxGameUnits{ 0.0f };
        float seatDepthFootprintRadiusGameUnits{ 0.0f };
        float seatPenetrationBackstopFootprintRadiusGameUnits{ 0.0f };
        float seatDepthSkinGameUnits{ 0.0f };
        float gripInsetGameUnits{ 0.0f };
        float pullPresentationMinElongationRatio{ 0.0f };
        float pullPresentationGripAxisTiltDegrees{ 0.0f };
        float seatRollMinSecondElongationRatio{ 0.0f };
        float pocketDepthGameUnits{ 0.0f };
        float pocketRadiusGameUnits{ 0.0f };
    };

    struct HandCapture
    {
        bool present{ false };
        std::string acquisition;
        Frame objectProxyLocal;
        float objectScale{ 1.0f };
        MeshCapture mesh;
        PhysicsCapture physics;
        ColliderSlot palm;
        std::vector<ColliderSlot> fingerSegments;
        std::array<FingerContactCapture, kFingerCount> fingerContacts{};
        float fingerCurls[kFingerCount]{};
        bool hasFingerJointValues{ false };
        float fingerJointValues[kFingerJointValueCount]{};
        SeatCapture seat;
        TuningCapture tuning;
    };

    struct SavedGrabCaptureFile
    {
        std::uint32_t formatVersion{ kFormatVersion };
        saved_grab_offset::FormRef object;
        std::string objectName;
        std::string hand;
        std::string rockVersion;
        std::string capturedUtc;
        HandCapture capture;
    };

    [[nodiscard]] std::string serialize(const SavedGrabCaptureFile& file);
}
