#pragma once
#include "Math2D.h"
#include "RigidBody.h"
#include "SoftBody.h"
#include <vector>
#include <unordered_map>
#include <cstdint>

// SPH流体参数
struct SPHParams {
    float smoothingRadius = 16.0f;      // 光滑半径 h
    float restDensity = 18.0f;          // 静息密度(匹配mass=1000时的实际密度)
    float gasConstant = 120000.0f;      // 气体常数(压力刚度，降低减少沸腾)
    float viscosity = 350.0f;           // 粘性系数(提高增加阻尼)
    float mass = 1000.0f;               // 单粒子质量(大值使密度有意义)
    float surfaceTension = 3000.0f;     // 表面张力系数
    float surfaceThreshold = 0.05f;     // 表面法线检测阈值
    float vorticityEpsilon = 5.0f;      // 涡度修正系数(降低减少扰动)
    float boundaryDamping = 0.4f;       // 边界反弹阻尼
    int maxParticles = 4000;            // 最大粒子数
};

// 流体发射器(水龙头)
struct FluidEmitter {
    Vec2 position;
    Vec2 direction;         // 发射方向(单位向量)
    float speed = 200.0f;   // 发射速度
    float spread = 0.3f;    // 扩散角度(弧度)
    float rate = 80.0f;     // 每秒发射粒子数
    bool active = false;
    float accumulator = 0.0f;
};

// SPH流体系统
class SPHFluid {
public:
    SPHFluid();

    // 参数
    SPHParams params;

    // 粒子数据(SoA布局，缓存友好)
    std::vector<Vec2> positions;
    std::vector<Vec2> velocities;
    std::vector<Vec2> forces;
    std::vector<float> densities;
    std::vector<float> pressures;

    // 发射器
    std::vector<FluidEmitter> emitters;

    // 获取粒子数量
    int getParticleCount() const { return (int)positions.size(); }

    // 添加单个粒子
    bool addParticle(const Vec2& pos, const Vec2& vel = {0, 0});

    // 批量添加粒子(矩形区域)
    void addParticleBlock(const Vec2& center, float width, float height, float spacing);

    // 主更新循环
    void update(float dt, const Vec2& gravity);

    // 与刚体双向耦合
    void coupleWithRigidBodies(std::vector<RigidBody>& bodies, float dt);

    // 与软体双向耦合
    void coupleWithSoftBodies(std::vector<SoftBody>& bodies, float dt);

    // 清空所有粒子
    void clear();

    // 更新发射器
    void updateEmitters(float dt);

    // 创建默认水龙头
    void createDefaultEmitter(const Vec2& pos, const Vec2& dir);

    // 世界边界
    float worldWidth = 1280.0f;
    float worldHeight = 720.0f;
    float boundaryMargin = 25.0f;

private:
    // 专用邻域搜索网格
    struct CellKey {
        int x, y;
        bool operator==(const CellKey& o) const { return x == o.x && y == o.y; }
    };

    struct CellKeyHash {
        size_t operator()(const CellKey& k) const {
            return (size_t)(k.x * 73856093) ^ (size_t)(k.y * 19349663);
        }
    };

    std::unordered_map<CellKey, std::vector<int>, CellKeyHash> grid;
    std::vector<std::vector<int>> neighborLists;

    // 涡度数据
    std::vector<float> vorticities;

    // 计算步骤
    void buildNeighborStructure();
    void computeDensityPressure();
    void computeForces(const Vec2& gravity);
    void computeSurfaceTension();
    void computeVorticityConfinement();
    void integrate(float dt);
    void enforceBoundary();
    void applyBoundaryGhostDensity();
};
