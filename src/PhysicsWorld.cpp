#include "PhysicsWorld.h"
#include <algorithm>

PhysicsWorld::PhysicsWorld(float width, float height)
    : worldWidth(width), worldHeight(height), spatialGrid(80.0f) {
    createBounds();
}

void PhysicsWorld::createBounds() {
    float thickness = 20.0f;

    // 地面
    auto ground = RigidBody::createPolygon({worldWidth / 2, worldHeight - thickness / 2},
        {{-worldWidth / 2, -thickness / 2}, {worldWidth / 2, -thickness / 2},
         {worldWidth / 2, thickness / 2}, {-worldWidth / 2, thickness / 2}}, 1.0f);
    ground.setStatic();
    ground.colorR = 0.3f; ground.colorG = 0.3f; ground.colorB = 0.4f;
    rigidBodies.push_back(ground);

    // 左墙
    auto leftWall = RigidBody::createPolygon({thickness / 2, worldHeight / 2},
        {{-thickness / 2, -worldHeight / 2}, {thickness / 2, -worldHeight / 2},
         {thickness / 2, worldHeight / 2}, {-thickness / 2, worldHeight / 2}}, 1.0f);
    leftWall.setStatic();
    leftWall.colorR = 0.3f; leftWall.colorG = 0.3f; leftWall.colorB = 0.4f;
    rigidBodies.push_back(leftWall);

    // 右墙
    auto rightWall = RigidBody::createPolygon({worldWidth - thickness / 2, worldHeight / 2},
        {{-thickness / 2, -worldHeight / 2}, {thickness / 2, -worldHeight / 2},
         {thickness / 2, worldHeight / 2}, {-thickness / 2, worldHeight / 2}}, 1.0f);
    rightWall.setStatic();
    rightWall.colorR = 0.3f; rightWall.colorG = 0.3f; rightWall.colorB = 0.4f;
    rigidBodies.push_back(rightWall);

    // 天花板
    auto ceiling = RigidBody::createPolygon({worldWidth / 2, thickness / 2},
        {{-worldWidth / 2, -thickness / 2}, {worldWidth / 2, -thickness / 2},
         {worldWidth / 2, thickness / 2}, {-worldWidth / 2, thickness / 2}}, 1.0f);
    ceiling.setStatic();
    ceiling.colorR = 0.3f; ceiling.colorG = 0.3f; ceiling.colorB = 0.4f;
    rigidBodies.push_back(ceiling);
}

void PhysicsWorld::addRigidBody(const RigidBody& body) {
    rigidBodies.push_back(body);
}

void PhysicsWorld::addSoftBody(const SoftBody& body) {
    softBodies.push_back(body);
}

void PhysicsWorld::step(float dt) {
    // 积分(更新速度和位置)
    for (auto& body : rigidBodies) {
        body.integrate(dt, gravity);
    }

    // 更新软体
    for (auto& sb : softBodies) {
        sb.update(dt, gravity);
    }

    // 多次碰撞求解迭代，让深度重叠的物体逐步分离
    const int solverIterations = 4;
    for (int iter = 0; iter < solverIterations; iter++) {
        broadPhase();
        narrowPhase();
    }

    // 低速休眠：清除微小速度防止永远滑动
    const float linearSleepThreshold = 0.5f;
    const float angularSleepThreshold = 0.01f;
    for (auto& body : rigidBodies) {
        if (body.isStatic) continue;
        if (std::abs(body.velocity.x) < linearSleepThreshold &&
            std::abs(body.velocity.y) < linearSleepThreshold &&
            std::abs(body.angularVelocity) < angularSleepThreshold) {
            body.velocity = {0, 0};
            body.angularVelocity = 0;
        }
    }

    // 软体与刚体碰撞
    for (auto& sb : softBodies) {
        for (auto& rb : rigidBodies) {
            sb.collideWithRigidBody(rb);
        }
    }

    // 边界约束
    enforceBounds();
}

void PhysicsWorld::broadPhase() {
    spatialGrid.clear();
    for (auto& body : rigidBodies) {
        spatialGrid.insert(&body);
    }
    potentialPairs = spatialGrid.getPotentialPairs();
}

void PhysicsWorld::narrowPhase() {
    rebuildIndex();

    for (const auto& pair : potentialPairs) {
        auto itA = idToIndex.find(pair.a);
        auto itB = idToIndex.find(pair.b);
        if (itA == idToIndex.end() || itB == idToIndex.end()) continue;

        RigidBody& a = rigidBodies[itA->second];
        RigidBody& b = rigidBodies[itB->second];

        // AABB预检查
        if (!a.getAABB().overlaps(b.getAABB())) continue;

        // CCD检测(高速物体)
        float relSpeed = (a.velocity - b.velocity).length();
        float minDim = (a.shapeType == ShapeType::Circle) ? a.radius * 2 : 20.0f;
        if (relSpeed > minDim * 10.0f) {
            auto ccd = Collision::continuousDetect(a, b, 1.0f / 60.0f);
            if (ccd.willCollide && ccd.timeOfImpact < 1.0f) {
                // 回退到碰撞时刻
                float dt = (1.0f / 60.0f) * ccd.timeOfImpact;
                a.position += a.velocity * (-dt * 0.5f);
                b.position += b.velocity * (-dt * 0.5f);
                a.updateWorldVertices();
                b.updateWorldVertices();
            }
        }

        // 精确碰撞检测
        auto info = Collision::detect(a, b);
        if (info.colliding) {
            Collision::resolveCollision(a, b, info);
            Collision::positionalCorrection(a, b, info);
        }
    }
}

void PhysicsWorld::enforceBounds() {
    // 软体边界约束
    for (auto& sb : softBodies) {
        for (auto& p : sb.points) {
            float margin = 25.0f;
            if (p.position.x < margin) {
                p.position.x = margin;
                p.velocity.x = std::abs(p.velocity.x) * 0.5f;
            }
            if (p.position.x > worldWidth - margin) {
                p.position.x = worldWidth - margin;
                p.velocity.x = -std::abs(p.velocity.x) * 0.5f;
            }
            if (p.position.y < margin) {
                p.position.y = margin;
                p.velocity.y = std::abs(p.velocity.y) * 0.5f;
            }
            if (p.position.y > worldHeight - margin) {
                p.position.y = worldHeight - margin;
                p.velocity.y = -std::abs(p.velocity.y) * 0.5f;
            }
        }
    }
}

void PhysicsWorld::clear() {
    rigidBodies.clear();
    softBodies.clear();
    createBounds();
}

int PhysicsWorld::getObjectCount() const {
    return (int)rigidBodies.size() + (int)softBodies.size();
}

RigidBody* PhysicsWorld::findRigidBody(uint32_t id) {
    for (auto& body : rigidBodies) {
        if (body.id == id) return &body;
    }
    return nullptr;
}

RigidBody* PhysicsWorld::findBodyAt(const Vec2& pos) {
    for (auto& body : rigidBodies) {
        if (body.isStatic) continue;
        if (body.shapeType == ShapeType::Circle) {
            if ((pos - body.position).length() <= body.radius) return &body;
        } else {
            // 点是否在多边形内
            bool inside = true;
            for (size_t i = 0; i < body.worldVertices.size(); i++) {
                Vec2 edge = body.worldVertices[(i + 1) % body.worldVertices.size()] - body.worldVertices[i];
                Vec2 toPoint = pos - body.worldVertices[i];
                if (edge.cross(toPoint) < 0) { inside = false; break; }
            }
            if (inside) return &body;
        }
    }
    return nullptr;
}

void PhysicsWorld::rebuildIndex() {
    idToIndex.clear();
    for (size_t i = 0; i < rigidBodies.size(); i++) {
        idToIndex[rigidBodies[i].id] = i;
    }
}
