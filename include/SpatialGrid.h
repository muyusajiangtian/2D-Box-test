#pragma once
#include "RigidBody.h"
#include <vector>
#include <unordered_map>
#include <unordered_set>
#include <utility>

// 碰撞对
struct CollisionPair {
    uint32_t a;
    uint32_t b;
    bool operator==(const CollisionPair& other) const {
        return (a == other.a && b == other.b) || (a == other.b && b == other.a);
    }
};

struct CollisionPairHash {
    size_t operator()(const CollisionPair& p) const {
        uint32_t minId = std::min(p.a, p.b);
        uint32_t maxId = std::max(p.a, p.b);
        return std::hash<uint64_t>()(((uint64_t)minId << 32) | maxId);
    }
};

// 空间哈希网格
class SpatialGrid {
public:
    SpatialGrid(float cellSize = 64.0f);

    // 清空网格
    void clear();

    // 插入物体
    void insert(RigidBody* body);

    // 获取所有潜在碰撞对
    std::vector<CollisionPair> getPotentialPairs();

private:
    float cellSize;

    struct CellKey {
        int x, y;
        bool operator==(const CellKey& other) const { return x == other.x && y == other.y; }
    };

    struct CellKeyHash {
        size_t operator()(const CellKey& k) const {
            return std::hash<int>()(k.x) ^ (std::hash<int>()(k.y) << 16);
        }
    };

    std::unordered_map<CellKey, std::vector<RigidBody*>, CellKeyHash> cells;

    CellKey getCellKey(float x, float y) const;
};
