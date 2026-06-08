#include "DestructibleTerrain.h"
#include <cmath>
#include <algorithm>

DestructibleTerrain::DestructibleTerrain() {}

float DestructibleTerrain::getMaterialDurability(TerrainMaterial mat) {
    switch (mat) {
        case TerrainMaterial::Dirt:   return 80.0f;
        case TerrainMaterial::Gravel: return 200.0f;
        case TerrainMaterial::Rock:   return 500.0f;
    }
    return 100.0f;
}

void DestructibleTerrain::init(float sx, float sy, float width, float height, float cs) {
    startX = sx;
    startY = sy;
    cellSize = cs;
    gridW = (int)std::ceil(width / cellSize);
    gridH = (int)std::ceil(height / cellSize);
    cells.resize(gridW * gridH);
    // 默认全部为泥土
    for (auto& cell : cells) {
        cell.material = TerrainMaterial::Dirt;
        cell.maxDurability = getMaterialDurability(TerrainMaterial::Dirt);
        cell.durability = cell.maxDurability;
        cell.alive = true;
    }
    dirty = true;
}

void DestructibleTerrain::fillRect(float x, float y, float w, float h, TerrainMaterial mat) {
    int gx0, gy0, gx1, gy1;
    worldToGrid(x, y, gx0, gy0);
    worldToGrid(x + w, y + h, gx1, gy1);
    gx0 = std::max(0, gx0);
    gy0 = std::max(0, gy0);
    gx1 = std::min(gridW - 1, gx1);
    gy1 = std::min(gridH - 1, gy1);

    float dur = getMaterialDurability(mat);
    for (int gy = gy0; gy <= gy1; gy++) {
        for (int gx = gx0; gx <= gx1; gx++) {
            auto& cell = cells[gy * gridW + gx];
            cell.material = mat;
            cell.maxDurability = dur;
            cell.durability = dur;
            cell.alive = true;
        }
    }
    dirty = true;
}

void DestructibleTerrain::generateDefault(float worldWidth, float worldHeight) {
    // 地形区域：从底部往上覆盖约1/3高度
    float terrainHeight = worldHeight * 0.35f;
    float terrainY = worldHeight - terrainHeight - 20.0f; // 留底部边界

    init(20.0f, terrainY, worldWidth - 40.0f, terrainHeight, 15.0f);

    // 底层：岩石(最底下几行)
    float rockHeight = terrainHeight * 0.25f;
    fillRect(20.0f, terrainY + terrainHeight - rockHeight, worldWidth - 40.0f, rockHeight, TerrainMaterial::Rock);

    // 中层：碎石
    float gravelHeight = terrainHeight * 0.35f;
    fillRect(20.0f, terrainY + terrainHeight * 0.4f, worldWidth - 40.0f, gravelHeight, TerrainMaterial::Gravel);

    // 顶层：泥土(已经是默认)
    // 挖一个中间的洞作为初始演示
    float holeX = worldWidth * 0.5f - 60.0f;
    float holeY = terrainY;
    for (int gy = 0; gy < std::min(4, gridH); gy++) {
        for (int gx = 0; gx < gridW; gx++) {
            float wx = startX + gx * cellSize;
            if (wx >= holeX && wx <= holeX + 120.0f) {
                cells[gy * gridW + gx].alive = false;
                cells[gy * gridW + gx].durability = 0.0f;
            }
        }
    }

    dirty = true;
}

bool DestructibleTerrain::worldToGrid(float worldX, float worldY, int& gx, int& gy) const {
    gx = (int)std::floor((worldX - startX) / cellSize);
    gy = (int)std::floor((worldY - startY) / cellSize);
    return gx >= 0 && gx < gridW && gy >= 0 && gy < gridH;
}

bool DestructibleTerrain::isSolidAt(float worldX, float worldY) const {
    int gx, gy;
    if (!worldToGrid(worldX, worldY, gx, gy)) return false;
    return cells[gy * gridW + gx].alive;
}

TerrainCell* DestructibleTerrain::getCellAt(float worldX, float worldY) {
    int gx, gy;
    if (!worldToGrid(worldX, worldY, gx, gy)) return nullptr;
    return &cells[gy * gridW + gx];
}

const TerrainCell* DestructibleTerrain::getCellAt(float worldX, float worldY) const {
    int gx, gy;
    if (!worldToGrid(worldX, worldY, gx, gy)) return nullptr;
    return &cells[gy * gridW + gx];
}

void DestructibleTerrain::damageCellAt(float worldX, float worldY, float damage) {
    int gx, gy;
    if (!worldToGrid(worldX, worldY, gx, gy)) return;
    auto& cell = cells[gy * gridW + gx];
    if (!cell.alive) return;

    cell.durability -= damage;
    if (cell.durability <= 0.0f) {
        cell.durability = 0.0f;
        cell.alive = false;
        dirty = true;
    }
}

void DestructibleTerrain::explodeAt(float worldX, float worldY, float radius, float damage) {
    // 计算受影响的网格范围
    int gx0, gy0, gx1, gy1;
    worldToGrid(worldX - radius, worldY - radius, gx0, gy0);
    worldToGrid(worldX + radius, worldY + radius, gx1, gy1);
    gx0 = std::max(0, gx0);
    gy0 = std::max(0, gy0);
    gx1 = std::min(gridW - 1, gx1);
    gy1 = std::min(gridH - 1, gy1);

    float radiusSq = radius * radius;
    bool anyDestroyed = false;

    for (int gy = gy0; gy <= gy1; gy++) {
        for (int gx = gx0; gx <= gx1; gx++) {
            auto& cell = cells[gy * gridW + gx];
            if (!cell.alive) continue;

            // 计算网格中心到爆炸中心的距离
            float cx = startX + (gx + 0.5f) * cellSize;
            float cy = startY + (gy + 0.5f) * cellSize;
            float dx = cx - worldX;
            float dy = cy - worldY;
            float distSq = dx * dx + dy * dy;

            if (distSq < radiusSq) {
                // 伤害随距离衰减
                float dist = std::sqrt(distSq);
                float falloff = 1.0f - dist / radius;
                float actualDamage = damage * falloff * falloff; // 二次衰减
                cell.durability -= actualDamage;
                if (cell.durability <= 0.0f) {
                    cell.durability = 0.0f;
                    cell.alive = false;
                    anyDestroyed = true;
                }
            }
        }
    }

    if (anyDestroyed) dirty = true;
}

void DestructibleTerrain::applyImpactDamage(const Vec2& contactPoint, const Vec2& impactVelocity, float mass) {
    float speed = impactVelocity.length();
    if (speed < 100.0f) return;

    // 冲击力计算(收紧系数)
    float impactForce = speed * mass * 0.008f;

    // 破坏范围严格限制在接触点附近1.5个网格内
    float radius = cellSize * 1.5f;
    // 高冲击力最多扩展到2个网格
    if (impactForce > 50.0f) radius = cellSize * 2.0f;

    // 仅破坏接触点所在的网格及直接相邻格
    int gx, gy;
    if (!worldToGrid(contactPoint.x, contactPoint.y, gx, gy)) return;

    bool anyDestroyed = false;
    int range = (impactForce > 50.0f) ? 2 : 1;

    for (int dy = -range; dy <= range; dy++) {
        for (int dx = -range; dx <= range; dx++) {
            int cx = gx + dx;
            int cy = gy + dy;
            if (cx < 0 || cx >= gridW || cy < 0 || cy >= gridH) continue;

            auto& cell = cells[cy * gridW + cx];
            if (!cell.alive) continue;

            // 计算该格中心到接触点的距离
            float cellCenterX = startX + (cx + 0.5f) * cellSize;
            float cellCenterY = startY + (cy + 0.5f) * cellSize;
            float distX = cellCenterX - contactPoint.x;
            float distY = cellCenterY - contactPoint.y;
            float distSq = distX * distX + distY * distY;

            if (distSq > radius * radius) continue;

            float dist = std::sqrt(distSq);
            float falloff = 1.0f - dist / radius;
            float actualDamage = impactForce * falloff;

            cell.durability -= actualDamage;
            if (cell.durability <= 0.0f) {
                cell.durability = 0.0f;
                cell.alive = false;
                anyDestroyed = true;
            }
        }
    }

    if (anyDestroyed) dirty = true;
}

bool DestructibleTerrain::isCellAlive(int gx, int gy) const {
    if (gx < 0 || gx >= gridW || gy < 0 || gy >= gridH) return false;
    return cells[gy * gridW + gx].alive;
}

void DestructibleTerrain::rebuildEdges() {
    if (!dirty) return;
    edges.clear();

    // Marching squares风格：找到实体与空洞的边界，生成碰撞线段
    for (int gy = 0; gy < gridH; gy++) {
        for (int gx = 0; gx < gridW; gx++) {
            if (!cells[gy * gridW + gx].alive) continue;

            float x0 = startX + gx * cellSize;
            float y0 = startY + gy * cellSize;
            float x1 = x0 + cellSize;
            float y1 = y0 + cellSize;

            // 检查四个方向的邻居，暴露面生成碰撞边
            // 上方
            if (!isCellAlive(gx, gy - 1)) {
                edges.push_back({{x0, y0}, {x1, y0}, {0, -1}});
            }
            // 下方
            if (!isCellAlive(gx, gy + 1)) {
                edges.push_back({{x1, y1}, {x0, y1}, {0, 1}});
            }
            // 左方
            if (!isCellAlive(gx - 1, gy)) {
                edges.push_back({{x0, y1}, {x0, y0}, {-1, 0}});
            }
            // 右方
            if (!isCellAlive(gx + 1, gy)) {
                edges.push_back({{x1, y0}, {x1, y1}, {1, 0}});
            }
        }
    }

    dirty = false;
}

int DestructibleTerrain::getAliveCellCount() const {
    int count = 0;
    for (const auto& cell : cells) {
        if (cell.alive) count++;
    }
    return count;
}
