#pragma once

#include "physics-interaction/grab/MeshGrab.h"
#include "physics-interaction/weapon/collision/WeaponTriangleIndex.h"

#include <memory>

namespace rock
{
    struct GeneratedWeaponMeshGeometry
    {
        std::vector<TriangleData> localTrianglesGame;
        std::vector<TriangleData> sourceLocalTrianglesGame;
    };

    struct GeneratedWeaponMeshIndices
    {
        WeaponTriangleIndex localIndex;
        WeaponTriangleIndex sourceIndex;
    };

    struct GeneratedWeaponHullGeometry
    {
        std::vector<RE::NiPoint3> localPointsGame;
        std::vector<RE::NiPoint3> sourceLocalPointsGame;
        std::vector<std::vector<RE::NiPoint3>> childLocalPointCloudsGame;
        std::shared_ptr<const GeneratedWeaponMeshGeometry> mesh;
    };
}
