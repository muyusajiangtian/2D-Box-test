#include "SoftBody.h"
#include <cmath>
#include <algorithm>

static uint32_t s_softNextId = 10000;

SoftBody SoftBody::createRect(Vec2 center, float width, float height,
                              int cols, int rows,
                              float stiffness, float damping) {
    SoftBody sb;
    sb.id = s_softNextId++;

    float dx = width / (cols - 1);
    float dy = height / (rows - 1);
    Vec2 topLeft = center - Vec2{width * 0.5f, height * 0.5f};

    // 创建质点
    for (int r = 0; r < rows; r++) {
        for (int c = 0; c < cols; c++) {
            MassPoint p;
            p.position = topLeft + Vec2{c * dx, r * dy};
            p.mass = 1.0f;
            p.invMass = 1.0f;
            sb.points.push_back(p);
        }
    }

    // 创建弹簧：结构弹簧(水平和垂直) + 剪切弹簧(对角线)
    auto addSpring = [&](int a, int b) {
        Spring s;
        s.pointA = a;
        s.pointB = b;
        s.restLength = (sb.points[a].position - sb.points[b].position).length();
        s.stiffness = stiffness;
        s.damping = damping;
        sb.springs.push_back(s);
    };

    for (int r = 0; r < rows; r++) {
        for (int c = 0; c < cols; c++) {
            int idx = r * cols + c;
            // 水平弹簧
            if (c < cols - 1) addSpring(idx, idx + 1);
            // 垂直弹簧
            if (r < rows - 1) addSpring(idx, idx + cols);
            // 对角线弹簧
            if (c < cols - 1 && r < rows - 1) {
                addSpring(idx, idx + cols + 1);
                addSpring(idx + 1, idx + cols);
            }
        }
    }

    return sb;
}

SoftBody SoftBody::createCircle(Vec2 center, float radius, int segments,
                                float stiffness, float damping) {
    SoftBody sb;
    sb.id = s_softNextId++;

    // 中心点
    MassPoint cp;
    cp.position = center;
    cp.mass = 2.0f;
    cp.invMass = 0.5f;
    sb.points.push_back(cp);

    // 外圈质点
    for (int i = 0; i < segments; i++) {
        float angle = 2.0f * PI * i / segments;
        MassPoint p;
        p.position = center + Vec2{std::cos(angle) * radius, std::sin(angle) * radius};
        p.mass = 1.0f;
        p.invMass = 1.0f;
        sb.points.push_back(p);
    }

    auto addSpring = [&](int a, int b) {
        Spring s;
        s.pointA = a;
        s.pointB = b;
        s.restLength = (sb.points[a].position - sb.points[b].position).length();
        s.stiffness = stiffness;
        s.damping = damping;
        sb.springs.push_back(s);
    };

    // 中心到外圈
    for (int i = 1; i <= segments; i++) {
        addSpring(0, i);
    }
    // 外圈相邻
    for (int i = 1; i <= segments; i++) {
        int next = (i % segments) + 1;
        addSpring(i, next);
    }
    // 外圈跨一个连接(增加结构稳定性)
    for (int i = 1; i <= segments; i++) {
        int skip = ((i - 1 + segments / 2) % segments) + 1;
        addSpring(i, skip);
    }

    return sb;
}

void SoftBody::applySpringForces() {
    for (auto& spring : springs) {
        MassPoint& a = points[spring.pointA];
        MassPoint& b = points[spring.pointB];

        Vec2 diff = b.position - a.position;
        float dist = diff.length();
        if (dist < EPSILON) continue;

        Vec2 dir = diff / dist;
        float stretch = dist - spring.restLength;

        // 胡克定律 + 阻尼
        Vec2 relVel = b.velocity - a.velocity;
        float dampForce = relVel.dot(dir) * spring.damping;
        float force = stretch * spring.stiffness + dampForce;

        Vec2 f = dir * force;
        a.force += f;
        b.force -= f;
    }
}

void SoftBody::integratePoints(float dt, const Vec2& gravity) {
    for (auto& p : points) {
        Vec2 acc = gravity + p.force * p.invMass;
        p.velocity += acc * dt;
        p.velocity *= 0.995f;  // 速度阻尼
        p.position += p.velocity * dt;
        p.force = {0, 0};
    }
}

void SoftBody::update(float dt, const Vec2& gravity) {
    applySpringForces();
    integratePoints(dt, gravity);
}

void SoftBody::collideWithRigidBody(RigidBody& body) {
    for (auto& point : points) {
        Vec2 diff = point.position - body.position;

        if (body.shapeType == ShapeType::Circle) {
            float dist = diff.length();
            if (dist < body.radius + point.radius) {
                if (dist < EPSILON) continue;
                Vec2 normal = diff / dist;
                float overlap = body.radius + point.radius - dist;

                // 推出质点
                point.position += normal * overlap;

                // 反弹速度
                float velN = point.velocity.dot(normal);
                if (velN < 0) {
                    point.velocity -= normal * (1.5f * velN);

                    // 给刚体施加反作用力
                    if (!body.isStatic) {
                        Vec2 impulse = normal * (-velN * point.mass * 0.5f);
                        Vec2 r = point.position - body.position;
                        body.applyImpulse(impulse * -1.0f, r);
                    }
                }
            }
        } else if (body.shapeType == ShapeType::Polygon) {
            // 简化：检查质点是否在多边形内部
            const auto& verts = body.worldVertices;
            bool inside = true;
            float minPen = std::numeric_limits<float>::max();
            Vec2 bestNormal;

            for (size_t i = 0; i < verts.size(); i++) {
                Vec2 edge = verts[(i + 1) % verts.size()] - verts[i];
                Vec2 normal = edge.perpendicular().normalized();
                float d = (point.position - verts[i]).dot(normal);
                if (d > point.radius) {
                    inside = false;
                    break;
                }
                float pen = point.radius - d;
                if (pen < minPen) {
                    minPen = pen;
                    bestNormal = normal;
                }
            }

            if (inside && minPen < 50.0f) {
                point.position += bestNormal * minPen;
                float velN = point.velocity.dot(bestNormal);
                if (velN < 0) {
                    point.velocity -= bestNormal * (1.5f * velN);

                    if (!body.isStatic) {
                        Vec2 impulse = bestNormal * (-velN * point.mass * 0.3f);
                        Vec2 r = point.position - body.position;
                        body.applyImpulse(impulse * -1.0f, r);
                    }
                }
            }
        }
    }
}

Vec2 SoftBody::getCenter() const {
    Vec2 center;
    for (const auto& p : points) center += p.position;
    return center / (float)points.size();
}

AABB SoftBody::getAABB() const {
    AABB aabb;
    aabb.min = points[0].position;
    aabb.max = points[0].position;
    for (const auto& p : points) {
        aabb.min.x = std::min(aabb.min.x, p.position.x);
        aabb.min.y = std::min(aabb.min.y, p.position.y);
        aabb.max.x = std::max(aabb.max.x, p.position.x);
        aabb.max.y = std::max(aabb.max.y, p.position.y);
    }
    return aabb;
}
