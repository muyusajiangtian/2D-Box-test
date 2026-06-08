#pragma once
#include "Math2D.h"
#include <vector>
#include <cstdint>

// 地形材质类型
enum class TerrainMaterial : uint8_t {
    Dirt = 0,     // 泥土(最容易破坏)
    Gravel = 1,   // 碎石(中等)
    Rock = 2      // 岩石(最坚硬)
};

// 单个地形网格单元
struct TerrainCell {
    float durability = 100.0f;    // 当前耐久度
    float maxDurability = 100.0f; // 最大耐久度
    TerrainMaterial material = TerrainMaterial::Dirt;
    bool alive = true;            // 是否存活(耐久归零则死亡)
};

// 碰撞面段(地形边缘上可与物体碰撞的线段)
struct TerrainEdge {
    Vec2 start;
    Vec2 end;
    Vec2 normal; // 朝外法线
};

// 可破坏地形系统
class DestructibleTerrain {
public:
    DestructibleTerrain();

    // 初始化网格(指定区域和分辨率)
    void init(float startX, float startY, float width, float height, float cellSize);

    // 在指定区域生成特定材质的地形
    void fillRect(float x, float y, float w, float h, TerrainMaterial mat);

    // 生成默认地形布局(底部厚地层+中部平台)
    void generateDefault(float worldWidth, float worldHeight);

    // 对指定网格造成伤害
    void damageCellAt(float worldX, float worldY, float damage);

    // 圆形范围爆破(鼠标点击/爆炸)
    void explodeAt(float worldX, float worldY, float radius, float damage);

    // 刚体碰撞时根据冲击力造成伤害
    void applyImpactDamage(const Vec2& contactPoint, const Vec2& impactVelocity, float mass);

    // 查询某点是否在实体地形内
    bool isSolidAt(float worldX, float worldY) const;

    // 查询某点的地形单元(如不存在返回nullptr)
    TerrainCell* getCellAt(float worldX, float worldY);
    const TerrainCell* getCellAt(float worldX, float worldY) const;

    // 获取网格索引
    bool worldToGrid(float worldX, float worldY, int& gx, int& gy) const;

    // 获取当前所有碰撞边缘(每帧在地形破坏后调用rebuildEdges更新)
    const std::vector<TerrainEdge>& getEdges() const { return edges; }

    // 重新生成碰撞面
    void rebuildEdges();

    // 获取网格数据(用于渲染)
    int getGridWidth() const { return gridW; }
    int getGridHeight() const { return gridH; }
    float getCellSize() const { return cellSize; }
    float getStartX() const { return startX; }
    float getStartY() const { return startY; }
    const std::vector<TerrainCell>& getCells() const { return cells; }

    // 统计存活网格数
    int getAliveCellCount() const;

    // 标记是否需要重建边缘(优化：仅破坏发生时才重建)
    bool dirty = false;

private:
    std::vector<TerrainCell> cells;
    std::vector<TerrainEdge> edges;

    int gridW = 0, gridH = 0;
    float cellSize = 20.0f;
    float startX = 0.0f, startY = 0.0f;

    // 获取材质对应的耐久度
    static float getMaterialDurability(TerrainMaterial mat);

    // 内部辅助：获取单元格是否存活
    bool isCellAlive(int gx, int gy) const;
};
