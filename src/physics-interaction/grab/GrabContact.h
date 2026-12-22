#pragma once

#include "physics-interaction/VectorMath.h"

namespace rock::grab_contact_source_policy
{
    template <class Node>
    [[nodiscard]] bool isSingleBodyOwnerlessVisualBranch(const Node* root, const Node* bodyOwner,
        const Node* visualNode)
    {
        if (!root || !bodyOwner || !bodyOwner->collisionObject || !visualNode) {
            return false;
        }
        const Node* ownerAncestor = bodyOwner;
        for (unsigned depth = 0; ownerAncestor && depth < 64; ++depth) {
            if (ownerAncestor == root) {
                for (unsigned visualDepth = 0; visualNode && visualDepth < 64; ++visualDepth) {
                    if (visualNode == root)
                        return true;
                    if (visualNode->collisionObject)
                        return false;
                    visualNode = visualNode->parent;
                }
                return false;
            }
            ownerAncestor = ownerAncestor->parent;
        }
        return false;
    }

}

#include "physics-interaction/TransformMath.h"
#include "physics-interaction/hand/HandColliderTypes.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <vector>
