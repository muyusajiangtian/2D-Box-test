#include "FluidRenderer.h"
#include <cmath>
#include <algorithm>

// Marching Squares边表：每个case的连线方式
// 4位索引 = (TL<<3 | TR<<2 | BR<<1 | BL)
// 值编码要绘制的三角形数(低4位)和边索引
const int FluidRenderer::edgeTable[16] = {
    0x0, 0x1, 0x2, 0x3, 0x4, 0x5, 0x6, 0x7,
    0x8, 0x9, 0xA, 0xB, 0xC, 0xD, 0xE, 0xF
};

FluidRenderer::FluidRenderer(sf::RenderWindow& win) : window(win) {}

void FluidRenderer::render(const SPHFluid& fluid) {
    int count = fluid.getParticleCount();
    if (count == 0) return;
    buildDensityField(fluid.positions, count, fluid.params.mass, fluid.params.smoothingRadius);
    extractAndRender();
}

void FluidRenderer::renderFromPositions(const std::vector<Vec2>& positions, int count, float mass, float h) {
    if (count == 0) return;
    buildDensityField(positions, count, mass, h);
    extractAndRender();
}

void FluidRenderer::buildDensityField(const std::vector<Vec2>& positions, int count, float mass, float h) {
    // 计算流体粒子的AABB(含padding)
    float padding = h * 2.0f;
    fieldMinX = 1e10f; fieldMinY = 1e10f;
    fieldMaxX = -1e10f; fieldMaxY = -1e10f;

    for (int i = 0; i < count; i++) {
        fieldMinX = std::min(fieldMinX, positions[i].x);
        fieldMinY = std::min(fieldMinY, positions[i].y);
        fieldMaxX = std::max(fieldMaxX, positions[i].x);
        fieldMaxY = std::max(fieldMaxY, positions[i].y);
    }

    fieldMinX -= padding;
    fieldMinY -= padding;
    fieldMaxX += padding;
    fieldMaxY += padding;

    // 计算网格尺寸
    gridWidth = (int)std::ceil((fieldMaxX - fieldMinX) / cellSize) + 1;
    gridHeight = (int)std::ceil((fieldMaxY - fieldMinY) / cellSize) + 1;

    // 限制网格大小防止过大分配
    gridWidth = std::min(gridWidth, 400);
    gridHeight = std::min(gridHeight, 300);

    densityField.assign(gridWidth * gridHeight, 0.0f);

    // 对每个粒子，贡献密度到附近网格顶点
    float hSq = h * h;
    int cellRadius = (int)std::ceil(h / cellSize) + 1;

    for (int p = 0; p < count; p++) {
        // 粒子在网格中的位置
        int cx = (int)((positions[p].x - fieldMinX) / cellSize);
        int cy = (int)((positions[p].y - fieldMinY) / cellSize);

        // 遍历粒子影响范围内的网格点
        int minGX = std::max(0, cx - cellRadius);
        int maxGX = std::min(gridWidth - 1, cx + cellRadius);
        int minGY = std::max(0, cy - cellRadius);
        int maxGY = std::min(gridHeight - 1, cy + cellRadius);

        for (int gy = minGY; gy <= maxGY; gy++) {
            for (int gx = minGX; gx <= maxGX; gx++) {
                float wx = fieldMinX + gx * cellSize;
                float wy = fieldMinY + gy * cellSize;
                float dx = wx - positions[p].x;
                float dy = wy - positions[p].y;
                float rSq = dx * dx + dy * dy;
                if (rSq < hSq) {
                    densityField[gy * gridWidth + gx] += mass * SPHKernel::poly6(rSq, h);
                }
            }
        }
    }
}

void FluidRenderer::extractAndRender() {
    std::vector<sf::Vertex> triangles;
    triangles.reserve(gridWidth * gridHeight * 3);

    for (int gy = 0; gy < gridHeight - 1; gy++) {
        for (int gx = 0; gx < gridWidth - 1; gx++) {
            marchCell(gx, gy, triangles);
        }
    }

    if (!triangles.empty()) {
        window.draw(triangles.data(), triangles.size(), sf::PrimitiveType::Triangles);
    }
}

void FluidRenderer::marchCell(int gx, int gy, std::vector<sf::Vertex>& triangles) {
    // 四个角的密度值 (左上、右上、右下、左下)
    float tl = densityField[gy * gridWidth + gx];
    float tr = densityField[gy * gridWidth + gx + 1];
    float br = densityField[(gy + 1) * gridWidth + gx + 1];
    float bl = densityField[(gy + 1) * gridWidth + gx];

    // 构建case索引
    int caseIndex = 0;
    if (tl >= isoThreshold) caseIndex |= 8;
    if (tr >= isoThreshold) caseIndex |= 4;
    if (br >= isoThreshold) caseIndex |= 2;
    if (bl >= isoThreshold) caseIndex |= 1;

    if (caseIndex == 0 || caseIndex == 15) return;

    // 四个角的世界坐标
    Vec2 pTL = {fieldMinX + gx * cellSize, fieldMinY + gy * cellSize};
    Vec2 pTR = {fieldMinX + (gx + 1) * cellSize, fieldMinY + gy * cellSize};
    Vec2 pBR = {fieldMinX + (gx + 1) * cellSize, fieldMinY + (gy + 1) * cellSize};
    Vec2 pBL = {fieldMinX + gx * cellSize, fieldMinY + (gy + 1) * cellSize};

    // 四条边上的插值交点
    Vec2 top = lerpEdge(pTL, pTR, tl, tr);
    Vec2 right = lerpEdge(pTR, pBR, tr, br);
    Vec2 bottom = lerpEdge(pBL, pBR, bl, br);
    Vec2 left = lerpEdge(pTL, pBL, tl, bl);

    // 计算单元格平均密度用于着色
    float avgDensity = (tl + tr + br + bl) * 0.25f;
    sf::Color color = depthColor(avgDensity);

    auto addTri = [&](const Vec2& a, const Vec2& b, const Vec2& c) {
        triangles.push_back(sf::Vertex{sf::Vector2f{a.x, a.y}, color});
        triangles.push_back(sf::Vertex{sf::Vector2f{b.x, b.y}, color});
        triangles.push_back(sf::Vertex{sf::Vector2f{c.x, c.y}, color});
    };

    // Marching Squares 16种情况的三角化
    switch (caseIndex) {
        case 1: // 仅左下
            addTri(pBL, bottom, left);
            break;
        case 2: // 仅右下
            addTri(pBR, right, bottom);
            break;
        case 3: // 下方两个
            addTri(pBL, pBR, right);
            addTri(pBL, right, left);
            break;
        case 4: // 仅右上
            addTri(pTR, top, right);
            break;
        case 5: // 右上+左下(对角)
            addTri(pTR, top, right);
            addTri(pBL, bottom, left);
            break;
        case 6: // 右侧两个
            addTri(pTR, top, bottom);
            addTri(pTR, bottom, pBR);
            break;
        case 7: // 除左上外全部
            addTri(pBL, pBR, pTR);
            addTri(pBL, pTR, top);
            addTri(pBL, top, left);
            break;
        case 8: // 仅左上
            addTri(pTL, left, top);
            break;
        case 9: // 左侧两个
            addTri(pTL, pBL, bottom);
            addTri(pTL, bottom, top);
            break;
        case 10: // 左上+右下(对角)
            addTri(pTL, left, top);
            addTri(pBR, right, bottom);
            break;
        case 11: // 除右上外全部
            addTri(pTL, pBL, pBR);
            addTri(pTL, pBR, right);
            addTri(pTL, right, top);
            break;
        case 12: // 上方两个
            addTri(pTL, pTR, right);
            addTri(pTL, right, left);
            break;
        case 13: // 除右下外全部
            addTri(pTL, pTR, right);
            addTri(pTL, right, bottom);
            addTri(pTL, bottom, pBL);
            break;
        case 14: // 除左下外全部
            addTri(pTL, pTR, pBR);
            addTri(pTL, pBR, bottom);
            addTri(pTL, bottom, left);
            break;
        default:
            break;
    }
}

sf::Color FluidRenderer::depthColor(float density) const {
    // 按密度深度渐变着色(密度范围约6-25)
    float t = (density - isoThreshold) / (isoThreshold * 2.5f);
    t = std::max(0.0f, std::min(t, 1.0f));

    // 从浅蓝(表面) -> 蓝色(中层) -> 深蓝(深处)
    uint8_t r, g, b, a;
    if (t < 0.5f) {
        float s = t * 2.0f;
        r = (uint8_t)(100 - s * 70);
        g = (uint8_t)(180 - s * 80);
        b = (uint8_t)(255 - s * 35);
        a = (uint8_t)(180 + s * 50);
    } else {
        float s = (t - 0.5f) * 2.0f;
        r = (uint8_t)(30 - s * 20);
        g = (uint8_t)(100 - s * 60);
        b = (uint8_t)(220 - s * 100);
        a = (uint8_t)(230 + s * 25);
    }
    return sf::Color(r, g, b, a);
}

Vec2 FluidRenderer::lerpEdge(const Vec2& p1, const Vec2& p2, float v1, float v2) const {
    if (std::abs(v2 - v1) < 1e-6f) return (p1 + p2) * 0.5f;
    float t = (isoThreshold - v1) / (v2 - v1);
    t = std::max(0.0f, std::min(t, 1.0f));
    return p1 + (p2 - p1) * t;
}
