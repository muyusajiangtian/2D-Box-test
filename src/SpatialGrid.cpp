#include "SpatialGrid.h"
#include <cmath>

SpatialGrid::SpatialGrid(float cellSize) : cellSize(cellSize) {}

void SpatialGrid::clear() {
    cells.clear();
}

SpatialGrid::CellKey SpatialGrid::getCellKey(float x, float y) const {
    return {(int)std::floor(x / cellSize), (int)std::floor(y / cellSize)};
}

void SpatialGrid::insert(RigidBody* body) {
    AABB aabb = body->getAABB();
    CellKey minKey = getCellKey(aabb.min.x, aabb.min.y);
    CellKey maxKey = getCellKey(aabb.max.x, aabb.max.y);

    for (int y = minKey.y; y <= maxKey.y; y++) {
        for (int x = minKey.x; x <= maxKey.x; x++) {
            cells[{x, y}].push_back(body);
        }
    }
}

std::vector<CollisionPair> SpatialGrid::getPotentialPairs() {
    std::unordered_set<CollisionPair, CollisionPairHash> pairSet;

    for (auto& [key, bodies] : cells) {
        for (size_t i = 0; i < bodies.size(); i++) {
            for (size_t j = i + 1; j < bodies.size(); j++) {
                // 跳过两个静态物体之间的碰撞
                if (bodies[i]->isStatic && bodies[j]->isStatic) continue;

                CollisionPair pair{bodies[i]->id, bodies[j]->id};
                pairSet.insert(pair);
            }
        }
    }

    return std::vector<CollisionPair>(pairSet.begin(), pairSet.end());
}
