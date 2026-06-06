#include "Collision.h"
#include <cmath>
#include <limits>
#include <algorithm>

static void projectVertices(const std::vector<Vec2>& verts, const Vec2& axis, float& minProj, float& maxProj) {
    minProj = std::numeric_limits<float>::max();
    maxProj = -std::numeric_limits<float>::max();
    for (const auto& v : verts) {
        float proj = v.dot(axis);
        minProj = std::min(minProj, proj);
        maxProj = std::max(maxProj, proj);
    }
}

static void projectCircle(const Vec2& center, float radius, const Vec2& axis, float& minProj, float& maxProj) {
    float proj = center.dot(axis);
    minProj = proj - radius;
    maxProj = proj + radius;
}

static Vec2 closestPointOnPolygon(const Vec2& point, const std::vector<Vec2>& verts) {
    float minDist = std::numeric_limits<float>::max();
    Vec2 closest;
    for (size_t i = 0; i < verts.size(); i++) {
        Vec2 a = verts[i];
        Vec2 b = verts[(i + 1) % verts.size()];
        Vec2 edge = b - a;
        float lenSq = edge.lengthSq();
        if (lenSq < EPSILON) continue;
        float t = std::max(0.0f, std::min(1.0f, (point - a).dot(edge) / lenSq));
        Vec2 proj = a + edge * t;
        float dist = (point - proj).lengthSq();
        if (dist < minDist) {
            minDist = dist;
            closest = proj;
        }
    }
    return closest;
}

// 估算物体的特征尺寸(用于判断深度穿透)
static float getBodySize(const RigidBody& body) {
    if (body.shapeType == ShapeType::Circle) return body.radius * 2.0f;
    AABB aabb = body.getAABB();
    Vec2 size = aabb.max - aabb.min;
    return std::min(size.x, size.y);
}

CollisionInfo Collision::detect(RigidBody& a, RigidBody& b) {
    if (a.shapeType == ShapeType::Circle && b.shapeType == ShapeType::Circle) {
        return circleVsCircle(a, b);
    }
    if (a.shapeType == ShapeType::Polygon && b.shapeType == ShapeType::Polygon) {
        return polygonVsPolygon(a, b);
    }
    if (a.shapeType == ShapeType::Circle && b.shapeType == ShapeType::Polygon) {
        return circleVsPolygon(a, b);
    }
    if (a.shapeType == ShapeType::Polygon && b.shapeType == ShapeType::Circle) {
        auto info = circleVsPolygon(b, a);
        info.normal = info.normal * -1.0f;
        return info;
    }
    return {};
}

CollisionInfo Collision::circleVsCircle(RigidBody& a, RigidBody& b) {
    CollisionInfo info;
    Vec2 diff = b.position - a.position;
    float dist = diff.length();
    float sumRadius = a.radius + b.radius;

    if (dist >= sumRadius) return info;

    info.colliding = true;
    if (dist < EPSILON) {
        // 质心重合：用默认方向推开
        info.normal = {0, -1};
        info.depth = sumRadius;
    } else {
        info.normal = diff / dist;
        info.depth = sumRadius - dist;
    }
    info.contactPoint = a.position + info.normal * (a.radius - info.depth * 0.5f);
    return info;
}

bool Collision::overlapOnAxis(const std::vector<Vec2>& vertsA,
                              const std::vector<Vec2>& vertsB,
                              const Vec2& axis, float& overlap) {
    float minA, maxA, minB, maxB;
    projectVertices(vertsA, axis, minA, maxA);
    projectVertices(vertsB, axis, minB, maxB);

    if (maxA <= minB || maxB <= minA) return false;

    float overlapAB = maxA - minB;
    float overlapBA = maxB - minA;
    overlap = std::min(overlapAB, overlapBA);
    return true;
}

CollisionInfo Collision::polygonVsPolygon(RigidBody& a, RigidBody& b) {
    CollisionInfo info;
    float minOverlap = std::numeric_limits<float>::max();
    Vec2 bestAxis;

    auto checkAxes = [&](const std::vector<Vec2>& verts) -> bool {
        for (size_t i = 0; i < verts.size(); i++) {
            Vec2 edge = verts[(i + 1) % verts.size()] - verts[i];
            Vec2 axis = edge.perpendicular().normalized();
            if (axis.lengthSq() < EPSILON) continue;

            float minA, maxA, minB, maxB;
            projectVertices(a.worldVertices, axis, minA, maxA);
            projectVertices(b.worldVertices, axis, minB, maxB);

            if (maxA <= minB || maxB <= minA) return false;

            float overlapAB = maxA - minB;
            float overlapBA = maxB - minA;

            float currentOverlap;
            Vec2 currentAxis;
            if (overlapAB < overlapBA) {
                currentOverlap = overlapAB;
                currentAxis = axis;
            } else {
                currentOverlap = overlapBA;
                currentAxis = axis * -1.0f;
            }

            if (currentOverlap < minOverlap) {
                minOverlap = currentOverlap;
                bestAxis = currentAxis;
            }
        }
        return true;
    };

    if (!checkAxes(a.worldVertices)) return info;
    if (!checkAxes(b.worldVertices)) return info;

    info.colliding = true;
    info.depth = minOverlap;
    info.normal = bestAxis;

    // 深度穿透修正：当穿透深度超过物体尺寸的一半时，SAT法线不可靠
    // 回退到质心连线方向作为分离方向
    float minBodySize = std::min(getBodySize(a), getBodySize(b));
    if (info.depth > minBodySize * 0.5f) {
        Vec2 dir = b.position - a.position;
        float dirLen = dir.length();
        if (dirLen > EPSILON) {
            info.normal = dir / dirLen;
        } else {
            // 质心完全重合：用默认方向推开
            info.normal = {0, -1};
        }
    }

    // 接触点：找穿透最深的顶点
    float maxProj = -std::numeric_limits<float>::max();
    for (const auto& v : b.worldVertices) {
        float proj = (v - a.position).dot(info.normal * -1.0f);
        if (proj > maxProj) {
            maxProj = proj;
            info.contactPoint = v;
        }
    }
    for (const auto& v : a.worldVertices) {
        float proj = (v - b.position).dot(info.normal);
        if (proj > maxProj) {
            maxProj = proj;
            info.contactPoint = v;
        }
    }

    return info;
}

CollisionInfo Collision::circleVsPolygon(RigidBody& circle, RigidBody& polygon) {
    CollisionInfo info;
    float minOverlap = std::numeric_limits<float>::max();
    Vec2 bestAxis;

    const auto& verts = polygon.worldVertices;

    for (size_t i = 0; i < verts.size(); i++) {
        Vec2 edge = verts[(i + 1) % verts.size()] - verts[i];
        Vec2 axis = edge.perpendicular().normalized();
        if (axis.lengthSq() < EPSILON) continue;

        float minA, maxA, minB, maxB;
        projectCircle(circle.position, circle.radius, axis, minA, maxA);
        projectVertices(verts, axis, minB, maxB);

        if (maxA <= minB || maxB <= minA) return info;

        float overlapAB = maxA - minB;
        float overlapBA = maxB - minA;

        float currentOverlap;
        Vec2 currentAxis;
        if (overlapAB < overlapBA) {
            currentOverlap = overlapAB;
            currentAxis = axis;
        } else {
            currentOverlap = overlapBA;
            currentAxis = axis * -1.0f;
        }

        if (currentOverlap < minOverlap) {
            minOverlap = currentOverlap;
            bestAxis = currentAxis;
        }
    }

    // 圆心到多边形最近点的轴
    Vec2 closest = closestPointOnPolygon(circle.position, verts);
    Vec2 toClosest = closest - circle.position;
    float dist = toClosest.length();
    Vec2 axis = (dist > EPSILON) ? toClosest / dist : Vec2{0, 1};

    float minA, maxA, minB, maxB;
    projectCircle(circle.position, circle.radius, axis, minA, maxA);
    projectVertices(verts, axis, minB, maxB);

    if (maxA <= minB || maxB <= minA) return info;

    float overlapAB = maxA - minB;
    float overlapBA = maxB - minA;

    float currentOverlap;
    Vec2 currentAxis;
    if (overlapAB < overlapBA) {
        currentOverlap = overlapAB;
        currentAxis = axis;
    } else {
        currentOverlap = overlapBA;
        currentAxis = axis * -1.0f;
    }

    if (currentOverlap < minOverlap) {
        minOverlap = currentOverlap;
        bestAxis = currentAxis;
    }

    info.colliding = true;
    info.depth = minOverlap;
    info.normal = bestAxis;

    // 深度穿透修正：圆深度嵌入多边形时SAT退化，回退到质心连线
    float bodySize = circle.radius * 2.0f;
    if (info.depth > bodySize * 0.5f) {
        Vec2 dir = polygon.position - circle.position;
        float dirLen = dir.length();
        if (dirLen > EPSILON) {
            info.normal = dir / dirLen;
        } else {
            info.normal = {0, -1};
        }
    }

    info.contactPoint = circle.position + info.normal * (circle.radius - info.depth * 0.5f);

    return info;
}

CCDResult Collision::continuousDetect(RigidBody& a, RigidBody& b, float dt) {
    CCDResult result;

    Vec2 relVel = a.velocity - b.velocity;
    float speed = relVel.length();

    float minSize = (a.shapeType == ShapeType::Circle) ? a.radius : 10.0f;
    if (b.shapeType == ShapeType::Circle) minSize = std::min(minSize, b.radius);

    if (speed * dt < minSize * 0.5f) return result;

    Vec2 posA = a.position;
    Vec2 posB = b.position;
    float low = 0.0f, high = 1.0f;

    for (int iter = 0; iter < 8; iter++) {
        float mid = (low + high) * 0.5f;
        a.position = posA + a.velocity * (dt * mid);
        b.position = posB + b.velocity * (dt * mid);
        a.updateWorldVertices();
        b.updateWorldVertices();

        auto col = detect(a, b);
        if (col.colliding) {
            high = mid;
            result.willCollide = true;
        } else {
            low = mid;
        }
    }

    a.position = posA;
    b.position = posB;
    a.updateWorldVertices();
    b.updateWorldVertices();

    result.timeOfImpact = low;
    return result;
}

void Collision::resolveCollision(RigidBody& a, RigidBody& b, const CollisionInfo& info) {
    if (!info.colliding) return;

    Vec2 rA = info.contactPoint - a.position;
    Vec2 rB = info.contactPoint - b.position;

    // 接触点处的速度（含旋转贡献）
    Vec2 velA = a.velocity + Vec2{-a.angularVelocity * rA.y, a.angularVelocity * rA.x};
    Vec2 velB = b.velocity + Vec2{-b.angularVelocity * rB.y, b.angularVelocity * rB.x};
    Vec2 relVel = velA - velB;

    float contactVelN = relVel.dot(info.normal);

    // 正在分离则不处理
    if (contactVelN < 0) return;

    // 法线冲量
    float e = std::min(a.restitution, b.restitution);
    float rACrossN = rA.cross(info.normal);
    float rBCrossN = rB.cross(info.normal);
    float invMassSum = a.invMass + b.invMass +
                       rACrossN * rACrossN * a.invInertia +
                       rBCrossN * rBCrossN * b.invInertia;

    if (invMassSum < EPSILON) return;

    float j = -(1.0f + e) * contactVelN / invMassSum;

    Vec2 impulse = info.normal * j;
    a.applyImpulse(impulse, rA);
    b.applyImpulse(impulse * -1.0f, rB);

    // 重新计算相对速度用于摩擦
    velA = a.velocity + Vec2{-a.angularVelocity * rA.y, a.angularVelocity * rA.x};
    velB = b.velocity + Vec2{-b.angularVelocity * rB.y, b.angularVelocity * rB.x};
    relVel = velA - velB;

    // 切线方向摩擦
    Vec2 tangent = relVel - info.normal * relVel.dot(info.normal);
    float tangentLen = tangent.length();
    if (tangentLen > EPSILON) {
        tangent = tangent / tangentLen;

        float rACrossT = rA.cross(tangent);
        float rBCrossT = rB.cross(tangent);
        float invMassSumT = a.invMass + b.invMass +
                            rACrossT * rACrossT * a.invInertia +
                            rBCrossT * rBCrossT * b.invInertia;

        if (invMassSumT < EPSILON) return;

        // jt: 完全消除切线滑动所需的冲量
        // tangent是滑动方向，relVel.dot(tangent)>0，所以jt<0（反向）
        float jt = -relVel.dot(tangent) / invMassSumT;

        // 库仑摩擦: 摩擦冲量不超过 mu * |法线冲量|
        float mu = (a.friction + b.friction) * 0.5f;
        float maxFriction = std::abs(j) * mu;
        Vec2 frictionImpulse;
        if (std::abs(jt) <= maxFriction) {
            // 静摩擦：可以完全阻止滑动
            frictionImpulse = tangent * jt;
        } else {
            // 动摩擦：限制大小，保持方向与jt一致(反向于滑动)
            float sign = (jt < 0) ? -1.0f : 1.0f;
            frictionImpulse = tangent * (sign * maxFriction);
        }

        a.applyImpulse(frictionImpulse, rA);
        b.applyImpulse(frictionImpulse * -1.0f, rB);
    }
}

void Collision::positionalCorrection(RigidBody& a, RigidBody& b, const CollisionInfo& info) {
    const float percent = 0.4f;
    const float slop = 0.01f;
    const float maxCorrection = 50.0f;  // 单次最大修正距离

    float totalInvMass = a.invMass + b.invMass;
    if (totalInvMass < EPSILON) return;

    float correctionMag = std::max(info.depth - slop, 0.0f) / totalInvMass * percent;
    // 限制单次修正量，防止深度穿透时过度弹射
    correctionMag = std::min(correctionMag, maxCorrection);

    Vec2 correction = info.normal * correctionMag;

    a.position -= correction * a.invMass;
    b.position += correction * b.invMass;

    a.updateWorldVertices();
    b.updateWorldVertices();
}
