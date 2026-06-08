#include "PhysicsWorld.h"
#include <algorithm>

PhysicsWorld::PhysicsWorld(float width, float height)
    : worldWidth(width), worldHeight(height), spatialGrid(80.0f) {
    fluid.worldWidth = width;
    fluid.worldHeight = height;
    // 创建默认水龙头(左上方向下喷射)
    fluid.createDefaultEmitter({150.0f, 80.0f}, {0.5f, 1.0f});
    createBounds();
    // 生成默认可破坏地形
    terrain.generateDefault(width, height);
    terrain.rebuildEdges();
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
    RigidBody b = body;
    b.spawnCooldown = 10; // 10帧流体交互冷却

    // 检测生成位置是否与地形重叠，若重叠则向上推出
    float checkRadius = (b.shapeType == ShapeType::Circle) ? b.radius : 20.0f;
    int maxAttempts = 30;
    for (int attempt = 0; attempt < maxAttempts; attempt++) {
        bool overlapping = false;
        // 检测物体覆盖区域内是否有实体地形
        for (float dy = -checkRadius; dy <= checkRadius; dy += terrain.getCellSize() * 0.5f) {
            for (float dx = -checkRadius; dx <= checkRadius; dx += terrain.getCellSize() * 0.5f) {
                if (dx * dx + dy * dy > checkRadius * checkRadius) continue;
                if (terrain.isSolidAt(b.position.x + dx, b.position.y + dy)) {
                    overlapping = true;
                    break;
                }
            }
            if (overlapping) break;
        }
        if (!overlapping) break;
        // 向上推出一个网格单位
        b.position.y -= terrain.getCellSize();
    }

    b.updateWorldVertices();
    rigidBodies.push_back(b);
}

void PhysicsWorld::addSoftBody(const SoftBody& body) {
    SoftBody sb = body;

    // 检测软体质点是否与地形重叠，若重叠则整体向上推出
    float cs = terrain.getCellSize();
    int maxAttempts = 30;
    for (int attempt = 0; attempt < maxAttempts; attempt++) {
        bool overlapping = false;
        for (const auto& p : sb.points) {
            if (terrain.isSolidAt(p.position.x, p.position.y)) {
                overlapping = true;
                break;
            }
        }
        if (!overlapping) break;
        // 整体上移
        for (auto& p : sb.points) {
            p.position.y -= cs;
        }
    }

    softBodies.push_back(sb);
}

void PhysicsWorld::step(float dt) {
    // 递减生成冷却期
    for (auto& body : rigidBodies) {
        if (body.spawnCooldown > 0) body.spawnCooldown--;
    }

    // 流体模拟(每帧一次，不参与子步)
    fluid.updateEmitters(dt);
    fluid.update(dt, gravity);
    fluid.coupleWithRigidBodies(rigidBodies, dt);
    fluid.coupleWithSoftBodies(softBodies, dt);

    // 子步：每个子步都做完整的积分+碰撞检测+位置修正
    const int subSteps = 2;
    float subDt = dt / subSteps;

    for (int s = 0; s < subSteps; s++) {
        // 积分(更新速度和位置)
        for (auto& body : rigidBodies) {
            body.integrate(subDt, gravity);
        }

        // 更新软体
        for (auto& sb : softBodies) {
            sb.update(subDt, gravity);
        }

        // 碰撞求解：每个子步内多次迭代确保穿透被完全修正
        const int solverIterations = 3;
        for (int iter = 0; iter < solverIterations; iter++) {
            broadPhase();
            narrowPhase();
        }

        // 刚体与地形碰撞
        terrainCollision();

        // 软体与刚体碰撞
        for (auto& sb : softBodies) {
            for (auto& rb : rigidBodies) {
                sb.collideWithRigidBody(rb);
            }
        }
    }

    // 地形碰撞面重建(仅在破坏发生后)
    if (terrain.dirty) {
        terrain.rebuildEdges();
    }

    // 流体与地形交互：粒子不能穿过实体地形
    {
        int n = fluid.getParticleCount();
        float damping = fluid.params.boundaryDamping;
        float cs = terrain.getCellSize();
        for (int i = 0; i < n; i++) {
            if (terrain.isSolidAt(fluid.positions[i].x, fluid.positions[i].y)) {
                // 粒子在地形内部，需要推出
                // 搜索最近的空洞方向推出
                float px = fluid.positions[i].x;
                float py = fluid.positions[i].y;
                float bestDist = 1e10f;
                Vec2 pushDir = {0, -1};

                // 四个方向探测
                float dirs[4][2] = {{0, -1}, {0, 1}, {-1, 0}, {1, 0}};
                for (auto& d : dirs) {
                    for (float dist = cs; dist < cs * 5; dist += cs * 0.5f) {
                        float tx = px + d[0] * dist;
                        float ty = py + d[1] * dist;
                        if (!terrain.isSolidAt(tx, ty)) {
                            if (dist < bestDist) {
                                bestDist = dist;
                                pushDir = {d[0], d[1]};
                            }
                            break;
                        }
                    }
                }

                // 推出粒子
                fluid.positions[i] += pushDir * (bestDist + 2.0f);
                float vn = fluid.velocities[i].dot(pushDir);
                if (vn < 0) {
                    fluid.velocities[i] -= pushDir * (vn * (1.0f + damping));
                }
            }

            // 粒子在地形边缘附近的排斥(防止穿透)
            const auto& edges = terrain.getEdges();
            float h = fluid.params.smoothingRadius * 0.3f;
            for (const auto& edge : edges) {
                // 快速AABB过滤
                float minX = std::min(edge.start.x, edge.end.x) - h;
                float maxX = std::max(edge.start.x, edge.end.x) + h;
                float minY = std::min(edge.start.y, edge.end.y) - h;
                float maxY = std::max(edge.start.y, edge.end.y) + h;
                if (fluid.positions[i].x < minX || fluid.positions[i].x > maxX ||
                    fluid.positions[i].y < minY || fluid.positions[i].y > maxY) continue;

                // 点到线段的距离
                Vec2 seg = edge.end - edge.start;
                Vec2 toP = fluid.positions[i] - edge.start;
                float segLen = seg.length();
                if (segLen < EPSILON) continue;
                float t = toP.dot(seg) / (segLen * segLen);
                t = std::max(0.0f, std::min(1.0f, t));
                Vec2 closest = edge.start + seg * t;
                Vec2 diff = fluid.positions[i] - closest;
                float dist = diff.length();

                if (dist < h && dist > EPSILON) {
                    // 排斥力，让粒子不穿过地形边缘
                    float penetration = h - dist;
                    Vec2 pushN = diff / dist;
                    // 确保朝法线方向推
                    if (pushN.dot(edge.normal) < 0) pushN = pushN * (-1.0f);
                    fluid.positions[i] += pushN * (penetration * 0.8f);
                    float vn2 = fluid.velocities[i].dot(pushN);
                    if (vn2 < 0) {
                        fluid.velocities[i] -= pushN * (vn2 * 1.2f);
                    }
                }
            }
        }
    }

    // 低速休眠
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

void PhysicsWorld::terrainCollision() {
    const auto& edges = terrain.getEdges();
    if (edges.empty()) return;

    for (auto& body : rigidBodies) {
        if (body.isStatic) continue;

        // 深度穿透检测：物体质心在地形内部时强制推出
        if (terrain.isSolidAt(body.position.x, body.position.y)) {
            float cs = terrain.getCellSize();
            float bestDist = 1e10f;
            Vec2 bestDir = {0, -1};
            // 八方向搜索最近空洞
            float searchDirs[8][2] = {{0,-1},{0,1},{-1,0},{1,0},{-0.707f,-0.707f},{0.707f,-0.707f},{-0.707f,0.707f},{0.707f,0.707f}};
            for (auto& d : searchDirs) {
                for (float dist = cs; dist < cs * 10; dist += cs * 0.5f) {
                    float tx = body.position.x + d[0] * dist;
                    float ty = body.position.y + d[1] * dist;
                    if (!terrain.isSolidAt(tx, ty)) {
                        if (dist < bestDist) {
                            bestDist = dist;
                            bestDir = {d[0], d[1]};
                        }
                        break;
                    }
                }
            }
            float pushDist = bestDist + body.radius + 2.0f;
            body.position += bestDir * pushDist;
            // 消除朝地形内部的速度分量
            float vn = body.velocity.dot(bestDir);
            if (vn < 0) {
                body.velocity -= bestDir * vn;
            }
            body.updateWorldVertices();
            continue; // 已强制推出，跳过边缘碰撞
        }

        AABB bodyAABB = body.getAABB();

        for (const auto& edge : edges) {
            // AABB快速过滤
            float edgeMinX = std::min(edge.start.x, edge.end.x);
            float edgeMaxX = std::max(edge.start.x, edge.end.x);
            float edgeMinY = std::min(edge.start.y, edge.end.y);
            float edgeMaxY = std::max(edge.start.y, edge.end.y);
            float margin = body.radius + 5.0f;

            if (bodyAABB.max.x < edgeMinX - margin || bodyAABB.min.x > edgeMaxX + margin ||
                bodyAABB.max.y < edgeMinY - margin || bodyAABB.min.y > edgeMaxY + margin) continue;

            // 检测碰撞：刚体与地形边缘线段
            Vec2 seg = edge.end - edge.start;
            float segLen = seg.length();
            if (segLen < EPSILON) continue;
            Vec2 segDir = seg / segLen;

            float dist = 0.0f;
            Vec2 contactPoint;

            if (body.shapeType == ShapeType::Circle) {
                Vec2 toCenter = body.position - edge.start;
                float t = toCenter.dot(segDir);
                t = std::max(0.0f, std::min(segLen, t));
                Vec2 closest = edge.start + segDir * t;
                Vec2 diff = body.position - closest;
                dist = diff.length() - body.radius;
                contactPoint = closest;
            } else {
                float minDist = 1e10f;
                Vec2 bestContact;
                for (const auto& vert : body.worldVertices) {
                    Vec2 toVert = vert - edge.start;
                    float t = toVert.dot(segDir);
                    t = std::max(0.0f, std::min(segLen, t));
                    Vec2 closest = edge.start + segDir * t;
                    Vec2 diff = vert - closest;
                    float d = diff.length();
                    if (d < minDist) {
                        minDist = d;
                        bestContact = closest;
                    }
                }
                dist = minDist;
                contactPoint = bestContact;

                Vec2 toBody = body.position - contactPoint;
                if (toBody.dot(edge.normal) < 0) dist = -dist;
            }

            // 穿透响应
            if (dist < 2.0f) {
                float penetration = 2.0f - dist;
                Vec2 normal = edge.normal;

                // 位置修正(加大修正比例，防止挤压时沉入)
                body.position += normal * (penetration * 1.0f);
                body.updateWorldVertices();

                // 速度反射
                float vn = body.velocity.dot(normal);
                if (vn < 0) {
                    Vec2 contactVec = contactPoint - body.position;
                    float impulseMag = -(1.0f + body.restitution * 0.5f) * vn;
                    body.velocity += normal * impulseMag;
                    body.angularVelocity += contactVec.cross(normal * impulseMag) * body.invInertia;

                    // 地形耐久度伤害：仅在接触点本身所在的单元格造成破坏
                    float impactSpeed = std::abs(vn);
                    if (impactSpeed > 80.0f) {
                        terrain.applyImpactDamage(contactPoint, body.velocity * (-1.0f), body.mass);
                    }
                }

                // 摩擦
                Vec2 tangent = {-normal.y, normal.x};
                float vt = body.velocity.dot(tangent);
                body.velocity -= tangent * (vt * body.friction * 0.3f);
            }
        }
    }
}

void PhysicsWorld::enforceBounds() {
    // 刚体硬边界：不允许进入地底和墙壁
    float margin = 22.0f;
    for (auto& body : rigidBodies) {
        if (body.isStatic) continue;
        float r = (body.shapeType == ShapeType::Circle) ? body.radius : 15.0f;

        if (body.position.x - r < margin) {
            body.position.x = margin + r;
            if (body.velocity.x < 0) body.velocity.x = -body.velocity.x * 0.3f;
        }
        if (body.position.x + r > worldWidth - margin) {
            body.position.x = worldWidth - margin - r;
            if (body.velocity.x > 0) body.velocity.x = -body.velocity.x * 0.3f;
        }
        if (body.position.y - r < margin) {
            body.position.y = margin + r;
            if (body.velocity.y < 0) body.velocity.y = -body.velocity.y * 0.3f;
        }
        if (body.position.y + r > worldHeight - margin) {
            body.position.y = worldHeight - margin - r;
            if (body.velocity.y > 0) body.velocity.y = -body.velocity.y * 0.3f;
        }
        body.updateWorldVertices();
    }

    // 软体边界约束
    for (auto& sb : softBodies) {
        for (auto& p : sb.points) {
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
            // 软体质点不能进入地形
            if (terrain.isSolidAt(p.position.x, p.position.y)) {
                float cs = terrain.getCellSize();
                float bestDist = 1e10f;
                Vec2 bestDir = {0, -1};
                float dirs[4][2] = {{0,-1},{0,1},{-1,0},{1,0}};
                for (auto& d : dirs) {
                    for (float dist = cs * 0.5f; dist < cs * 5; dist += cs * 0.5f) {
                        if (!terrain.isSolidAt(p.position.x + d[0]*dist, p.position.y + d[1]*dist)) {
                            if (dist < bestDist) { bestDist = dist; bestDir = {d[0], d[1]}; }
                            break;
                        }
                    }
                }
                p.position += bestDir * (bestDist + 2.0f);
                float vn = p.velocity.dot(bestDir);
                if (vn < 0) p.velocity -= bestDir * vn;
            }
        }
    }
}

void PhysicsWorld::clear() {
    rigidBodies.clear();
    softBodies.clear();
    fluid.clear();
    // 重建默认水龙头
    fluid.createDefaultEmitter({150.0f, 80.0f}, {0.5f, 1.0f});
    createBounds();
    // 重建地形
    terrain.generateDefault(worldWidth, worldHeight);
    terrain.rebuildEdges();
}

int PhysicsWorld::getObjectCount() const {
    int count = 0;
    for (const auto& b : rigidBodies) {
        if (!b.isStatic) count++;
    }
    return count + (int)softBodies.size() + fluid.getParticleCount();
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
