#pragma once
#include "Math2D.h"
#include <vector>
#include <cstdint>

// 形状类型
enum class ShapeType {
    Circle,
    Polygon
};

// 刚体
class RigidBody {
public:
    // 唯一ID
    uint32_t id = 0;

    // 位置和运动状态
    Vec2 position;
    Vec2 velocity;
    float angle = 0.0f;
    float angularVelocity = 0.0f;

    // 作用力/力矩累加
    Vec2 force;
    float torque = 0.0f;

    // 物理属性
    float mass = 1.0f;
    float invMass = 1.0f;
    float inertia = 1.0f;
    float invInertia = 1.0f;
    float restitution = 0.5f;   // 弹性系数
    float friction = 0.3f;      // 摩擦系数

    // 形状数据
    ShapeType shapeType = ShapeType::Circle;
    float radius = 20.0f;                      // 圆形半径
    std::vector<Vec2> localVertices;           // 多边形局部顶点
    std::vector<Vec2> worldVertices;           // 多边形世界坐标顶点

    // 是否静态物体
    bool isStatic = false;

    // 生成帧计数(用于流体交互冷却期)
    int spawnCooldown = 0;

    // 颜色(用于渲染)
    float colorR = 0.5f, colorG = 0.7f, colorB = 1.0f;

    // 创建圆形刚体
    static RigidBody createCircle(Vec2 pos, float radius, float density = 1.0f);

    // 创建正多边形刚体
    static RigidBody createPolygon(Vec2 pos, const std::vector<Vec2>& vertices, float density = 1.0f);

    // 创建正多边形(便捷方法)
    static RigidBody createRegularPolygon(Vec2 pos, int sides, float size, float density = 1.0f);

    // 设为静态
    void setStatic();

    // 施加力(作用于质心)
    void applyForce(const Vec2& f);

    // 施加冲量
    void applyImpulse(const Vec2& impulse, const Vec2& contactVector);

    // 积分(更新位置和速度)
    void integrate(float dt, const Vec2& gravity);

    // 更新世界坐标顶点
    void updateWorldVertices();

    // 获取AABB包围盒
    AABB getAABB() const;
};
