#pragma once
#include "RigidBody.h"
#include "SoftBody.h"
#include <vector>
#include <string>
#include <fstream>

// 单帧刚体状态
struct RigidBodyState {
    uint32_t id;
    Vec2 position;
    float angle;
    Vec2 velocity;
    float angularVelocity;
    ShapeType shapeType;
    float radius;
    std::vector<Vec2> localVertices;
    bool isStatic;
    float colorR, colorG, colorB;
};

// 单帧软体状态
struct SoftBodyState {
    uint32_t id;
    std::vector<Vec2> positions;
    std::vector<Vec2> velocities;
    std::vector<Spring> springs;
    float colorR, colorG, colorB;
};

// 一帧的完整场景状态
struct FrameState {
    float timestamp;
    std::vector<RigidBodyState> rigidBodies;
    std::vector<SoftBodyState> softBodies;
};

// 录制回放器
class Recorder {
public:
    enum class State {
        Idle,       // 空闲
        Recording,  // 录制中
        Playing     // 回放中
    };

    State getState() const { return state; }
    int getFrameCount() const { return (int)frames.size(); }
    int getCurrentFrame() const { return currentFrame; }

    // 开始录制
    void startRecording();

    // 停止录制
    void stopRecording();

    // 录制一帧
    void captureFrame(float timestamp,
                      const std::vector<RigidBody>& rigidBodies,
                      const std::vector<SoftBody>& softBodies);

    // 开始回放
    void startPlayback();

    // 停止回放
    void stopPlayback();

    // 获取下一帧(回放时调用)
    const FrameState* nextFrame();

    // 保存到文件
    bool saveToFile(const std::string& filename);

    // 从文件加载
    bool loadFromFile(const std::string& filename);

    // 清空录制数据
    void clear();

private:
    State state = State::Idle;
    std::vector<FrameState> frames;
    int currentFrame = 0;
};
