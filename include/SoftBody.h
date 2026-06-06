#pragma once
#include "Math2D.h"
#include "RigidBody.h"
#include <vector>

// 质点
struct MassPoint {
    Vec2 position;
    Vec2 velocity;
    Vec2 force;
    float mass = 1.0f;
    float invMass = 1.0f;
    float radius = 3.0f;  // 用于碰撞检测
};

// 弹簧
struct Spring {
    int pointA;
    int pointB;
    float restLength;
    float stiffness;    // 刚度系数
    float damping;      // 阻尼系数
};

// 软体
class SoftBody {
public:
    uint32_t id = 0;
    std::vector<MassPoint> points;
    std::vector<Spring> springs;
    float colorR = 1.0f, colorG = 0.4f, colorB = 0.4f;

    // 创建矩形软体
    static SoftBody createRect(Vec2 center, float width, float height,
                               int cols, int rows,
                               float stiffness = 500.0f, float damping = 5.0f);

    // 创建圆形软体
    static SoftBody createCircle(Vec2 center, float radius, int segments,
                                 float stiffness = 500.0f, float damping = 5.0f);

    // 更新物理
    void update(float dt, const Vec2& gravity);

    // 与刚体的碰撞检测和响应
    void collideWithRigidBody(RigidBody& body);

    // 获取质心
    Vec2 getCenter() const;

    // 获取AABB
    AABB getAABB() const;

private:
    void applySpringForces();
    void integratePoints(float dt, const Vec2& gravity);
};
