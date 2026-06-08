#pragma once
#include "RigidBody.h"
#include "SoftBody.h"
#include "Collision.h"
#include "SpatialGrid.h"
#include "SPHFluid.h"
#include "DestructibleTerrain.h"
#include "Recorder.h"
#include <vector>
#include <unordered_map>

// 物理世界
class PhysicsWorld {
public:
    PhysicsWorld(float width, float height);

    // 添加刚体
    void addRigidBody(const RigidBody& body);

    // 添加软体
    void addSoftBody(const SoftBody& body);

    // 物理步进
    void step(float dt);

    // 清空所有物体
    void clear();

    // 获取物体列表
    std::vector<RigidBody>& getRigidBodies() { return rigidBodies; }
    std::vector<SoftBody>& getSoftBodies() { return softBodies; }
    const std::vector<RigidBody>& getRigidBodies() const { return rigidBodies; }
    const std::vector<SoftBody>& getSoftBodies() const { return softBodies; }

    // 获取物体总数
    int getObjectCount() const;

    // 获取流体系统
    SPHFluid& getFluid() { return fluid; }
    const SPHFluid& getFluid() const { return fluid; }

    // 获取可破坏地形
    DestructibleTerrain& getTerrain() { return terrain; }
    const DestructibleTerrain& getTerrain() const { return terrain; }

    // 通过ID查找刚体
    RigidBody* findRigidBody(uint32_t id);

    // 查找鼠标位置处的刚体
    RigidBody* findBodyAt(const Vec2& pos);

    // 重力
    Vec2 gravity = {0.0f, 980.0f};

    // 场景尺寸
    float worldWidth;
    float worldHeight;

private:
    std::vector<RigidBody> rigidBodies;
    std::vector<SoftBody> softBodies;
    SPHFluid fluid;
    DestructibleTerrain terrain;
    SpatialGrid spatialGrid;

    // 创建静态边界
    void createBounds();

    // 宽相位碰撞检测
    void broadPhase();

    // 窄相位碰撞检测和响应
    void narrowPhase();

    // 刚体与地形碰撞检测
    void terrainCollision();

    // 边界约束
    void enforceBounds();

    // 潜在碰撞对
    std::vector<CollisionPair> potentialPairs;

    // ID->索引映射
    std::unordered_map<uint32_t, size_t> idToIndex;

    void rebuildIndex();
};
