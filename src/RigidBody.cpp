#include "RigidBody.h"
#include <cmath>

static uint32_t s_nextId = 1;

RigidBody RigidBody::createCircle(Vec2 pos, float r, float density) {
    RigidBody body;
    body.id = s_nextId++;
    body.position = pos;
    body.shapeType = ShapeType::Circle;
    body.radius = r;
    body.mass = PI * r * r * density;
    body.invMass = 1.0f / body.mass;
    // 圆形转动惯量: I = 0.5 * m * r^2
    body.inertia = 0.5f * body.mass * r * r;
    body.invInertia = 1.0f / body.inertia;
    return body;
}

RigidBody RigidBody::createPolygon(Vec2 pos, const std::vector<Vec2>& vertices, float density) {
    RigidBody body;
    body.id = s_nextId++;
    body.position = pos;
    body.shapeType = ShapeType::Polygon;
    body.localVertices = vertices;
    body.worldVertices.resize(vertices.size());

    // 计算多边形面积和转动惯量
    float area = 0.0f;
    float inertiaSum = 0.0f;
    int n = (int)vertices.size();
    for (int i = 0; i < n; i++) {
        Vec2 v0 = vertices[i];
        Vec2 v1 = vertices[(i + 1) % n];
        float cross = v0.cross(v1);
        area += cross;
        inertiaSum += cross * (v0.dot(v0) + v0.dot(v1) + v1.dot(v1));
    }
    area = std::abs(area) * 0.5f;
    body.mass = area * density;
    body.invMass = 1.0f / body.mass;
    body.inertia = std::abs(inertiaSum) * density / 6.0f;
    if (body.inertia < EPSILON) body.inertia = 1.0f;
    body.invInertia = 1.0f / body.inertia;

    body.updateWorldVertices();
    return body;
}

RigidBody RigidBody::createRegularPolygon(Vec2 pos, int sides, float size, float density) {
    std::vector<Vec2> verts;
    for (int i = 0; i < sides; i++) {
        float a = 2.0f * PI * i / sides - PI / 2.0f;
        verts.push_back({std::cos(a) * size, std::sin(a) * size});
    }
    auto body = createPolygon(pos, verts, density);
    return body;
}

void RigidBody::setStatic() {
    isStatic = true;
    mass = 0.0f;
    invMass = 0.0f;
    inertia = 0.0f;
    invInertia = 0.0f;
    velocity = {0, 0};
    angularVelocity = 0.0f;
}

void RigidBody::applyForce(const Vec2& f) {
    force += f;
}

void RigidBody::applyImpulse(const Vec2& impulse, const Vec2& contactVector) {
    if (isStatic) return;
    velocity += impulse * invMass;
    angularVelocity += contactVector.cross(impulse) * invInertia;
}

void RigidBody::integrate(float dt, const Vec2& gravity) {
    if (isStatic) return;

    // 半隐式欧拉积分
    velocity += (gravity + force * invMass) * dt;
    position += velocity * dt;
    angularVelocity += torque * invInertia * dt;
    angle += angularVelocity * dt;

    // 清零累加量
    force = {0, 0};
    torque = 0.0f;

    // 角速度阻尼
    angularVelocity *= 0.99f;

    updateWorldVertices();
}

void RigidBody::updateWorldVertices() {
    if (shapeType != ShapeType::Polygon) return;
    float cosA = std::cos(angle);
    float sinA = std::sin(angle);
    for (size_t i = 0; i < localVertices.size(); i++) {
        Vec2 v = localVertices[i];
        worldVertices[i] = {
            position.x + v.x * cosA - v.y * sinA,
            position.y + v.x * sinA + v.y * cosA
        };
    }
}

AABB RigidBody::getAABB() const {
    AABB aabb;
    if (shapeType == ShapeType::Circle) {
        aabb.min = {position.x - radius, position.y - radius};
        aabb.max = {position.x + radius, position.y + radius};
    } else {
        aabb.min = worldVertices[0];
        aabb.max = worldVertices[0];
        for (const auto& v : worldVertices) {
            aabb.min.x = std::min(aabb.min.x, v.x);
            aabb.min.y = std::min(aabb.min.y, v.y);
            aabb.max.x = std::max(aabb.max.x, v.x);
            aabb.max.y = std::max(aabb.max.y, v.y);
        }
    }
    return aabb;
}
