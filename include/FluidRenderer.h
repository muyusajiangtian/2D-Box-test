#pragma once
#include "SPHFluid.h"
#include "SPHKernels.h"
#include <SFML/Graphics.hpp>
#include <vector>

// 流体渲染器（Marching Squares等值面提取）
class FluidRenderer {
public:
    FluidRenderer(sf::RenderWindow& window);

    // 渲染流体等值面
    void render(const SPHFluid& fluid);

    // 根据裸位置数据渲染(用于录制回放)
    void renderFromPositions(const std::vector<Vec2>& positions, int count, float mass, float h);

    // 渲染参数
    float isoThreshold = 6.0f;          // 等值面密度阈值
    int cellSize = 5;                   // 网格单元尺寸(像素)

private:
    sf::RenderWindow& window;

    // 密度场
    int gridWidth = 0;
    int gridHeight = 0;
    std::vector<float> densityField;

    // 用于渲染的AABB
    float fieldMinX = 0, fieldMinY = 0;
    float fieldMaxX = 0, fieldMaxY = 0;

    // 构建密度场
    void buildDensityField(const std::vector<Vec2>& positions, int count, float mass, float h);

    // Marching Squares提取并渲染
    void extractAndRender();

    // 在密度场坐标(gx, gy)处处理单个网格单元
    void marchCell(int gx, int gy, std::vector<sf::Vertex>& triangles);

    // 根据密度值计算深度颜色
    sf::Color depthColor(float density) const;

    // 线性插值求等值面交点
    Vec2 lerpEdge(const Vec2& p1, const Vec2& p2, float v1, float v2) const;

    // Marching Squares查找表
    static const int edgeTable[16];
};
