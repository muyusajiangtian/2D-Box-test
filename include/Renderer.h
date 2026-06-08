#pragma once
#include "RigidBody.h"
#include "SoftBody.h"
#include "SPHFluid.h"
#include "DestructibleTerrain.h"
#include "Recorder.h"
#include <SFML/Graphics.hpp>
#include <string>

// 渲染器
class Renderer {
public:
    Renderer(sf::RenderWindow& window);

    // 绘制刚体
    void drawRigidBody(const RigidBody& body);

    // 绘制软体
    void drawSoftBody(const SoftBody& body);

    // 从录制帧状态绘制
    void drawFrameState(const FrameState& frame);

    // 绘制可破坏地形
    void drawTerrain(const DestructibleTerrain& terrain);

    // 绘制UI面板
    void drawUI(int objectCount, float fps, bool paused,
                Recorder::State recState, int recFrames,
                const std::string& currentShape,
                int fluidParticles, bool faucetActive,
                const SPHParams& fluidParams,
                int terrainCells);

    // 绘制鼠标拖拽力的线
    void drawForceLine(const Vec2& start, const Vec2& end);

    // 绘制边界
    void drawBounds(float width, float height);

    // 绘制爆破预览圈
    void drawExplosionPreview(const Vec2& pos, float radius);

private:
    sf::RenderWindow& window;
    sf::Font font;
    bool fontLoaded = false;

    void loadFont();
};
