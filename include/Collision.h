#pragma once
#include "RigidBody.h"
#include <vector>

// 碰撞信息
struct CollisionInfo {
    bool colliding = false;
    Vec2 normal;          // 碰撞法线(从A指向B)
    float depth = 0.0f;   // 穿透深度
    Vec2 contactPoint;    // 接触点
};

// CCD结果
struct CCDResult {
    bool willCollide = false;
    float timeOfImpact = 1.0f;  // 碰撞发生时间(0~1)
};

namespace Collision {
    // 窄相位碰撞检测(主入口)
    CollisionInfo detect(RigidBody& a, RigidBody& b);

    // 圆-圆碰撞
    CollisionInfo circleVsCircle(RigidBody& a, RigidBody& b);

    // 多边形-多边形碰撞(SAT)
    CollisionInfo polygonVsPolygon(RigidBody& a, RigidBody& b);

    // 圆-多边形碰撞
    CollisionInfo circleVsPolygon(RigidBody& circle, RigidBody& polygon);

    // SAT投影检测辅助
    bool overlapOnAxis(const std::vector<Vec2>& vertsA,
                       const std::vector<Vec2>& vertsB,
                       const Vec2& axis, float& overlap);

    // CCD连续碰撞检测(防止高速穿透)
    CCDResult continuousDetect(RigidBody& a, RigidBody& b, float dt);

    // 碰撞响应(施加冲量)
    void resolveCollision(RigidBody& a, RigidBody& b, const CollisionInfo& info);

    // 位置修正(防止物体重叠)
    void positionalCorrection(RigidBody& a, RigidBody& b, const CollisionInfo& info);
}
