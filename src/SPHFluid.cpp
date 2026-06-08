#include "SPHFluid.h"
#include "SPHKernels.h"
#include <cmath>
#include <algorithm>
#include <cstdlib>

SPHFluid::SPHFluid() {
    neighborLists.reserve(2000);
}

bool SPHFluid::addParticle(const Vec2& pos, const Vec2& vel) {
    if ((int)positions.size() >= params.maxParticles) return false;
    positions.push_back(pos);
    velocities.push_back(vel);
    forces.push_back({0, 0});
    densities.push_back(0.0f);
    pressures.push_back(0.0f);
    return true;
}

void SPHFluid::addParticleBlock(const Vec2& center, float width, float height, float spacing) {
    float startX = center.x - width * 0.5f;
    float startY = center.y - height * 0.5f;
    for (float y = startY; y <= center.y + height * 0.5f; y += spacing) {
        for (float x = startX; x <= center.x + width * 0.5f; x += spacing) {
            // 加入微小抖动防止规则排列引起的数值问题
            float jitterX = ((std::rand() % 100) / 100.0f - 0.5f) * spacing * 0.1f;
            float jitterY = ((std::rand() % 100) / 100.0f - 0.5f) * spacing * 0.1f;
            addParticle({x + jitterX, y + jitterY});
        }
    }
}

void SPHFluid::clear() {
    positions.clear();
    velocities.clear();
    forces.clear();
    densities.clear();
    pressures.clear();
    vorticities.clear();
    neighborLists.clear();
    grid.clear();
    emitters.clear();
}

void SPHFluid::createDefaultEmitter(const Vec2& pos, const Vec2& dir) {
    FluidEmitter emitter;
    emitter.position = pos;
    emitter.direction = dir.normalized();
    emitter.speed = 200.0f;
    emitter.spread = 0.25f;
    emitter.rate = 80.0f;
    emitter.active = false;
    emitter.accumulator = 0.0f;
    emitters.push_back(emitter);
}

void SPHFluid::updateEmitters(float dt) {
    for (auto& emitter : emitters) {
        if (!emitter.active) continue;
        if ((int)positions.size() >= params.maxParticles) break;

        emitter.accumulator += dt * emitter.rate;
        while (emitter.accumulator >= 1.0f && (int)positions.size() < params.maxParticles) {
            emitter.accumulator -= 1.0f;
            // 在扩散角内随机方向
            float angle = std::atan2(emitter.direction.y, emitter.direction.x);
            float randAngle = angle + ((std::rand() % 1000) / 1000.0f - 0.5f) * emitter.spread;
            Vec2 dir = {std::cos(randAngle), std::sin(randAngle)};
            Vec2 vel = dir * emitter.speed;
            // 发射位置加微小偏移
            float offset = ((std::rand() % 100) / 100.0f - 0.5f) * params.smoothingRadius * 0.3f;
            Vec2 pos = emitter.position + dir.perpendicular() * offset;
            addParticle(pos, vel);
        }
    }
}

void SPHFluid::update(float dt, const Vec2& gravity) {
    int n = getParticleCount();
    if (n == 0) return;

    buildNeighborStructure();
    computeDensityPressure();
    applyBoundaryGhostDensity();
    computeForces(gravity);
    computeSurfaceTension();
    computeVorticityConfinement();
    integrate(dt);
    enforceBoundary();
}

void SPHFluid::buildNeighborStructure() {
    int n = getParticleCount();
    float cellSize = params.smoothingRadius;
    float hSq = params.smoothingRadius * params.smoothingRadius;

    // 清空并重建网格
    grid.clear();
    for (int i = 0; i < n; i++) {
        CellKey key;
        key.x = (int)std::floor(positions[i].x / cellSize);
        key.y = (int)std::floor(positions[i].y / cellSize);
        grid[key].push_back(i);
    }

    // 构建邻居列表
    neighborLists.resize(n);
    for (int i = 0; i < n; i++) {
        neighborLists[i].clear();
        CellKey baseKey;
        baseKey.x = (int)std::floor(positions[i].x / cellSize);
        baseKey.y = (int)std::floor(positions[i].y / cellSize);

        // 搜索3x3邻域
        for (int dx = -1; dx <= 1; dx++) {
            for (int dy = -1; dy <= 1; dy++) {
                CellKey neighborKey = {baseKey.x + dx, baseKey.y + dy};
                auto it = grid.find(neighborKey);
                if (it == grid.end()) continue;
                for (int j : it->second) {
                    if (j == i) continue;
                    Vec2 diff = positions[i] - positions[j];
                    if (diff.lengthSq() < hSq) {
                        neighborLists[i].push_back(j);
                    }
                }
            }
        }
    }
}

void SPHFluid::computeDensityPressure() {
    int n = getParticleCount();
    float h = params.smoothingRadius;
    float m = params.mass;

    for (int i = 0; i < n; i++) {
        // 自身贡献
        densities[i] = m * SPHKernel::poly6(0.0f, h);

        // 邻居贡献
        for (int j : neighborLists[i]) {
            Vec2 diff = positions[i] - positions[j];
            float rSq = diff.lengthSq();
            densities[i] += m * SPHKernel::poly6(rSq, h);
        }

        // WCSPH状态方程(钳位非负，防止负压导致底部振荡)
        pressures[i] = std::max(0.0f, params.gasConstant * (densities[i] - params.restDensity));
    }
}

void SPHFluid::applyBoundaryGhostDensity() {
    // 虚拟镜像粒子补偿边界密度不足(半强度防止边界振荡)
    int n = getParticleCount();
    float h = params.smoothingRadius;
    float m = params.mass * 0.5f;  // 半强度：防止过度补偿导致反弹振荡

    for (int i = 0; i < n; i++) {
        float distLeft = positions[i].x - boundaryMargin;
        if (distLeft < h && distLeft > 0) {
            float mirrorDist = 2.0f * distLeft;
            densities[i] += m * SPHKernel::poly6(mirrorDist * mirrorDist, h);
        }
        float distRight = worldWidth - boundaryMargin - positions[i].x;
        if (distRight < h && distRight > 0) {
            float mirrorDist = 2.0f * distRight;
            densities[i] += m * SPHKernel::poly6(mirrorDist * mirrorDist, h);
        }
        float distTop = positions[i].y - boundaryMargin;
        if (distTop < h && distTop > 0) {
            float mirrorDist = 2.0f * distTop;
            densities[i] += m * SPHKernel::poly6(mirrorDist * mirrorDist, h);
        }
        float distBottom = worldHeight - boundaryMargin - positions[i].y;
        if (distBottom < h && distBottom > 0) {
            float mirrorDist = 2.0f * distBottom;
            densities[i] += m * SPHKernel::poly6(mirrorDist * mirrorDist, h);
        }
    }
}

void SPHFluid::computeForces(const Vec2& gravity) {
    int n = getParticleCount();
    float h = params.smoothingRadius;
    float m = params.mass;
    float mu = params.viscosity;

    for (int i = 0; i < n; i++) {
        Vec2 fPressure = {0, 0};
        Vec2 fViscosity = {0, 0};

        for (int j : neighborLists[i]) {
            Vec2 rVec = positions[i] - positions[j];
            float rLen = rVec.length();

            if (rLen < EPSILON) continue;

            // 压力力: -m * (p_i + p_j) / (2 * rho_j) * grad_spiky
            float pAvg = (pressures[i] + pressures[j]) * 0.5f;
            Vec2 gradSpiky = SPHKernel::spikyGradient(rVec, rLen, h);
            fPressure += gradSpiky * (-m * pAvg / std::max(densities[j], EPSILON));

            // 粘性力: mu * m * (v_j - v_i) / rho_j * lap_viscosity
            float lapVisc = SPHKernel::viscosityLaplacian(rLen, h);
            Vec2 velDiff = velocities[j] - velocities[i];
            fViscosity += velDiff * (mu * m / std::max(densities[j], EPSILON) * lapVisc);
        }

        // 重力
        Vec2 fGravity = gravity * densities[i];

        forces[i] = fPressure + fViscosity + fGravity;
    }
}

void SPHFluid::computeSurfaceTension() {
    int n = getParticleCount();
    float h = params.smoothingRadius;
    float m = params.mass;
    float sigma = params.surfaceTension;
    float threshold = params.surfaceThreshold;

    for (int i = 0; i < n; i++) {
        Vec2 normal = {0, 0};
        float laplacian = 0.0f;

        for (int j : neighborLists[i]) {
            Vec2 rVec = positions[i] - positions[j];
            float rSq = rVec.lengthSq();

            float invDensity = 1.0f / std::max(densities[j], EPSILON);
            normal += SPHKernel::poly6Gradient(rVec, rSq, h) * (m * invDensity);
            laplacian += SPHKernel::poly6Laplacian(rSq, h) * (m * invDensity);
        }

        float normalLen = normal.length();
        if (normalLen > threshold) {
            forces[i] += normal.normalized() * (-sigma * laplacian);
        }
    }
}

void SPHFluid::computeVorticityConfinement() {
    int n = getParticleCount();
    float h = params.smoothingRadius;
    float m = params.mass;
    float epsilon = params.vorticityEpsilon;

    // 计算涡度(2D标量)
    vorticities.resize(n, 0.0f);
    for (int i = 0; i < n; i++) {
        float omega = 0.0f;
        for (int j : neighborLists[i]) {
            Vec2 rVec = positions[i] - positions[j];
            float rLen = rVec.length();
            if (rLen < EPSILON) continue;

            Vec2 velDiff = velocities[j] - velocities[i];
            Vec2 gradSpiky = SPHKernel::spikyGradient(rVec, rLen, h);
            float invDensity = 1.0f / std::max(densities[j], EPSILON);
            // 2D旋度: vx*gy - vy*gx (叉积z分量)
            omega += m * invDensity * velDiff.cross(gradSpiky);
        }
        vorticities[i] = omega;
    }

    // 计算涡度梯度方向并施加修正力
    for (int i = 0; i < n; i++) {
        Vec2 eta = {0, 0};
        for (int j : neighborLists[i]) {
            Vec2 rVec = positions[i] - positions[j];
            float rLen = rVec.length();
            if (rLen < EPSILON) continue;

            Vec2 gradSpiky = SPHKernel::spikyGradient(rVec, rLen, h);
            float invDensity = 1.0f / std::max(densities[j], EPSILON);
            eta += gradSpiky * (m * invDensity * std::abs(vorticities[j]));
        }

        float etaLen = eta.length();
        if (etaLen < EPSILON) continue;

        Vec2 N = eta / etaLen;
        // 2D涡度修正力: epsilon * (N_perp * omega)
        Vec2 fVorticity = N.perpendicular() * (epsilon * vorticities[i]);
        forces[i] += fVorticity;
    }
}

void SPHFluid::integrate(float dt) {
    int n = getParticleCount();
    for (int i = 0; i < n; i++) {
        float invDensity = 1.0f / std::max(densities[i], EPSILON);
        velocities[i] += forces[i] * (invDensity * dt);

        // 速度限幅防止爆炸
        float maxSpeed = 500.0f;
        float speed = velocities[i].length();
        if (speed > maxSpeed) {
            velocities[i] = velocities[i] * (maxSpeed / speed);
        }

        positions[i] += velocities[i] * dt;
    }
}

void SPHFluid::enforceBoundary() {
    int n = getParticleCount();
    float damping = params.boundaryDamping;
    float h = params.smoothingRadius;

    for (int i = 0; i < n; i++) {
        // 硬边界约束
        if (positions[i].x < boundaryMargin) {
            positions[i].x = boundaryMargin;
            velocities[i].x = std::abs(velocities[i].x) * damping;
        }
        if (positions[i].x > worldWidth - boundaryMargin) {
            positions[i].x = worldWidth - boundaryMargin;
            velocities[i].x = -std::abs(velocities[i].x) * damping;
        }
        if (positions[i].y < boundaryMargin) {
            positions[i].y = boundaryMargin;
            velocities[i].y = std::abs(velocities[i].y) * damping;
        }
        if (positions[i].y > worldHeight - boundaryMargin) {
            positions[i].y = worldHeight - boundaryMargin;
            velocities[i].y = -std::abs(velocities[i].y) * damping;
        }

        // 近边界额外阻尼(防止底部沸腾振荡)
        float distToBottom = worldHeight - boundaryMargin - positions[i].y;
        if (distToBottom < h * 0.5f) {
            velocities[i].y *= 0.85f;
            velocities[i].x *= 0.95f;
        }
        float distToLeft = positions[i].x - boundaryMargin;
        if (distToLeft < h * 0.5f) {
            velocities[i].x *= 0.85f;
        }
        float distToRight = worldWidth - boundaryMargin - positions[i].x;
        if (distToRight < h * 0.5f) {
            velocities[i].x *= 0.85f;
        }
    }

    // 移除逃出边界过远的粒子(安全网)
    for (int i = (int)positions.size() - 1; i >= 0; i--) {
        if (positions[i].x < -100 || positions[i].x > worldWidth + 100 ||
            positions[i].y < -100 || positions[i].y > worldHeight + 100) {
            int last = (int)positions.size() - 1;
            if (i != last) {
                positions[i] = positions[last];
                velocities[i] = velocities[last];
                forces[i] = forces[last];
                densities[i] = densities[last];
                pressures[i] = pressures[last];
            }
            positions.pop_back();
            velocities.pop_back();
            forces.pop_back();
            densities.pop_back();
            pressures.pop_back();
        }
    }
}

void SPHFluid::coupleWithRigidBodies(std::vector<RigidBody>& bodies, float dt) {
    int n = getParticleCount();
    if (n == 0) return;

    float h = params.smoothingRadius;

    for (auto& body : bodies) {
        // 冷却期内的新生物体跳过流体交互
        if (body.spawnCooldown > 0) continue;

        if (body.isStatic) {
            // 静态刚体只推开粒子
            for (int i = 0; i < n; i++) {
                float dist = 0.0f;
                Vec2 normal = {0, 0};

                if (body.shapeType == ShapeType::Circle) {
                    Vec2 diff = positions[i] - body.position;
                    dist = diff.length() - body.radius;
                    if (dist < h && diff.length() > EPSILON) {
                        normal = diff.normalized();
                    } else {
                        continue;
                    }
                } else {
                    // 多边形：找最近边的法线和距离
                    float minDist = 1e10f;
                    Vec2 bestNormal = {0, 0};
                    bool inside = true;
                    for (size_t v = 0; v < body.worldVertices.size(); v++) {
                        Vec2 edge = body.worldVertices[(v + 1) % body.worldVertices.size()] - body.worldVertices[v];
                        Vec2 toParticle = positions[i] - body.worldVertices[v];
                        float edgeLen = edge.length();
                        if (edgeLen < EPSILON) continue;
                        Vec2 edgeNorm = edge / edgeLen;
                        float proj = toParticle.dot(edgeNorm);
                        proj = std::max(0.0f, std::min(proj, edgeLen));
                        Vec2 closest = body.worldVertices[v] + edgeNorm * proj;
                        Vec2 diff = positions[i] - closest;
                        float d = diff.length();
                        Vec2 outwardNormal = {-edge.y / edgeLen, edge.x / edgeLen};
                        if (toParticle.dot(outwardNormal) < 0) inside = false;
                        if (d < minDist) {
                            minDist = d;
                            bestNormal = diff.length() > EPSILON ? diff.normalized() : outwardNormal;
                        }
                    }
                    dist = inside ? -minDist : minDist;
                    normal = bestNormal;
                    if (dist >= h) continue;
                }

                // 粒子在刚体内部或非常接近表面
                if (dist < 0) {
                    // 推出粒子
                    positions[i] += normal * (-dist + 1.0f);
                    float vn = velocities[i].dot(normal);
                    if (vn < 0) {
                        velocities[i] -= normal * (1.2f * vn);
                    }
                    // 近壁阻尼：降低切向速度防止沸腾
                    Vec2 tangent = {-normal.y, normal.x};
                    float vt = velocities[i].dot(tangent);
                    velocities[i] -= tangent * (vt * 0.1f);
                } else if (dist < h * 0.5f) {
                    // 排斥力(降低强度防止沸腾)
                    float strength = (h * 0.5f - dist) / (h * 0.5f) * 800.0f;
                    velocities[i] += normal * (strength * dt);
                    // 近壁阻尼
                    velocities[i] *= 0.98f;
                }
            }
            continue;
        }

        // 动态刚体：双向耦合
        Vec2 totalForceOnBody = {0, 0};
        float totalTorqueOnBody = 0.0f;
        int submergedCount = 0;

        for (int i = 0; i < n; i++) {
            float dist = 0.0f;
            Vec2 normal = {0, 0};
            Vec2 contactPoint = positions[i];

            if (body.shapeType == ShapeType::Circle) {
                Vec2 diff = positions[i] - body.position;
                float dLen = diff.length();
                dist = dLen - body.radius;
                if (dLen > EPSILON) normal = diff / dLen;
                else normal = {0, -1};
            } else {
                float minDist = 1e10f;
                Vec2 bestNormal = {0, 0};
                bool inside = true;
                for (size_t v = 0; v < body.worldVertices.size(); v++) {
                    Vec2 va = body.worldVertices[v];
                    Vec2 vb = body.worldVertices[(v + 1) % body.worldVertices.size()];
                    Vec2 edge = vb - va;
                    float edgeLen = edge.length();
                    if (edgeLen < EPSILON) continue;
                    Vec2 edgeNorm = edge / edgeLen;
                    Vec2 toP = positions[i] - va;
                    float proj = std::max(0.0f, std::min(toP.dot(edgeNorm), edgeLen));
                    Vec2 closest = va + edgeNorm * proj;
                    Vec2 diff = positions[i] - closest;
                    float d = diff.length();
                    Vec2 outN = {-edge.y / edgeLen, edge.x / edgeLen};
                    if (toP.dot(outN) < 0) inside = false;
                    if (d < minDist) {
                        minDist = d;
                        bestNormal = d > EPSILON ? diff.normalized() : outN;
                        contactPoint = closest;
                    }
                }
                dist = inside ? -minDist : minDist;
                normal = bestNormal;
            }

            if (dist > h) continue;

            if (dist < 0) {
                // 粒子在刚体内部：温和推出，避免反作用力爆炸
                float penetration = -dist;
                // 深度穿透(刚体刚生成在流体中)：仅推出粒子，不施加反作用力
                if (penetration > h * 0.5f) {
                    positions[i] += normal * (penetration + 1.0f);
                    velocities[i] = velocities[i] * 0.5f;
                    submergedCount++;
                    continue;
                }
                positions[i] += normal * (penetration + 1.0f);
                float vn = velocities[i].dot(normal);
                if (vn < 0) {
                    velocities[i] -= normal * (1.2f * vn);
                }
                // 近壁阻尼
                velocities[i] *= 0.97f;
                submergedCount++;

                // 粒子对刚体的反作用力(降低耦合系数)
                float forceMag = std::min(-vn * 150.0f, 3000.0f);
                Vec2 particleForce = normal * forceMag;
                totalForceOnBody += particleForce;
                Vec2 r = contactPoint - body.position;
                totalTorqueOnBody += r.cross(particleForce);
            } else if (dist < h) {
                submergedCount++;
                // 刚体运动推开周围粒子(降低推力系数)
                Vec2 bodyVelAtPoint = body.velocity + Vec2{-body.angularVelocity * (contactPoint.y - body.position.y),
                                                            body.angularVelocity * (contactPoint.x - body.position.x)};
                float influence = 1.0f - dist / h;
                velocities[i] += bodyVelAtPoint * (influence * 0.15f * dt * 60.0f);
            }
        }

        // 限制总力防止大量粒子同时重叠导致爆炸
        float maxForce = 30000.0f;
        float forceLen = totalForceOnBody.length();
        if (forceLen > maxForce) {
            totalForceOnBody = totalForceOnBody * (maxForce / forceLen);
            totalTorqueOnBody = totalTorqueOnBody * (maxForce / forceLen);
        }

        // 浮力: 近似被排开的流体体积（限制submergedCount贡献）
        if (submergedCount > 0) {
            int effectiveCount = std::min(submergedCount, 80);
            float submergedFraction = (float)effectiveCount / std::max(1.0f, (float)n * 0.1f);
            submergedFraction = std::min(submergedFraction, 1.0f);
            float bodyArea = (body.shapeType == ShapeType::Circle) ?
                PI * body.radius * body.radius : body.radius * body.radius * 4.0f;
            Vec2 buoyancy = {0, -980.0f * submergedFraction * bodyArea * 0.005f};
            body.applyForce(buoyancy);

            // 流体阻力(降低系数，更柔和)
            Vec2 drag = body.velocity * (-0.3f * effectiveCount);
            body.applyForce(drag);

            // 来自粒子的力
            body.applyForce(totalForceOnBody * 0.01f);
            body.torque += totalTorqueOnBody * 0.01f;
        }
    }
}

void SPHFluid::coupleWithSoftBodies(std::vector<SoftBody>& bodies, float dt) {
    int n = getParticleCount();
    if (n == 0) return;
    float h = params.smoothingRadius;

    for (auto& sb : bodies) {
        for (auto& point : sb.points) {
            for (int i = 0; i < n; i++) {
                Vec2 diff = positions[i] - point.position;
                float dist = diff.length();
                if (dist > h || dist < EPSILON) continue;

                Vec2 normal = diff / dist;
                float overlap = point.radius + h * 0.3f - dist;

                if (overlap > 0) {
                    // 推开粒子
                    positions[i] += normal * (overlap * 0.5f);
                    float vn = velocities[i].dot(normal);
                    if (vn < 0) velocities[i] -= normal * (1.2f * vn);

                    // 对质点施加反力(浮力效应)
                    Vec2 reaction = normal * (-overlap * 50.0f);
                    point.force += reaction;
                }

                // 质点运动推开粒子
                float influence = 1.0f - dist / h;
                velocities[i] += point.velocity * (influence * 0.2f * dt * 60.0f);
            }
        }
    }
}
