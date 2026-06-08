#include "Recorder.h"
#include <iostream>

void Recorder::startRecording() {
    frames.clear();
    currentFrame = 0;
    state = State::Recording;
}

void Recorder::stopRecording() {
    state = State::Idle;
}

void Recorder::captureFrame(float timestamp,
                            const std::vector<RigidBody>& rigidBodies,
                            const std::vector<SoftBody>& softBodies,
                            const SPHFluid& fluid) {
    if (state != State::Recording) return;

    FrameState frame;
    frame.timestamp = timestamp;

    for (const auto& rb : rigidBodies) {
        RigidBodyState rbs;
        rbs.id = rb.id;
        rbs.position = rb.position;
        rbs.angle = rb.angle;
        rbs.velocity = rb.velocity;
        rbs.angularVelocity = rb.angularVelocity;
        rbs.shapeType = rb.shapeType;
        rbs.radius = rb.radius;
        rbs.localVertices = rb.localVertices;
        rbs.isStatic = rb.isStatic;
        rbs.colorR = rb.colorR;
        rbs.colorG = rb.colorG;
        rbs.colorB = rb.colorB;
        frame.rigidBodies.push_back(rbs);
    }

    for (const auto& sb : softBodies) {
        SoftBodyState sbs;
        sbs.id = sb.id;
        sbs.colorR = sb.colorR;
        sbs.colorG = sb.colorG;
        sbs.colorB = sb.colorB;
        sbs.springs = sb.springs;
        for (const auto& p : sb.points) {
            sbs.positions.push_back(p.position);
            sbs.velocities.push_back(p.velocity);
        }
        frame.softBodies.push_back(sbs);
    }

    // 流体状态
    frame.fluid.particleCount = fluid.getParticleCount();
    frame.fluid.positions = fluid.positions;
    frame.fluid.velocities = fluid.velocities;

    frames.push_back(frame);
}

void Recorder::startPlayback() {
    if (frames.empty()) return;
    currentFrame = 0;
    state = State::Playing;
}

void Recorder::stopPlayback() {
    state = State::Idle;
}

const FrameState* Recorder::nextFrame() {
    if (state != State::Playing || frames.empty()) return nullptr;
    if (currentFrame >= (int)frames.size()) {
        currentFrame = 0;
    }
    return &frames[currentFrame++];
}

bool Recorder::saveToFile(const std::string& filename) {
    std::ofstream file(filename, std::ios::binary);
    if (!file.is_open()) return false;

    // v1格式: 写入魔数和版本
    file.write((char*)&MAGIC, sizeof(MAGIC));
    uint32_t version = VERSION_1;
    file.write((char*)&version, sizeof(version));

    uint32_t frameCount = (uint32_t)frames.size();
    file.write((char*)&frameCount, sizeof(frameCount));

    for (const auto& frame : frames) {
        file.write((char*)&frame.timestamp, sizeof(float));

        // 写入刚体
        uint32_t rbCount = (uint32_t)frame.rigidBodies.size();
        file.write((char*)&rbCount, sizeof(rbCount));
        for (const auto& rb : frame.rigidBodies) {
            file.write((char*)&rb.id, sizeof(rb.id));
            file.write((char*)&rb.position, sizeof(Vec2));
            file.write((char*)&rb.angle, sizeof(float));
            file.write((char*)&rb.velocity, sizeof(Vec2));
            file.write((char*)&rb.angularVelocity, sizeof(float));
            file.write((char*)&rb.shapeType, sizeof(ShapeType));
            file.write((char*)&rb.radius, sizeof(float));
            file.write((char*)&rb.isStatic, sizeof(bool));
            file.write((char*)&rb.colorR, sizeof(float));
            file.write((char*)&rb.colorG, sizeof(float));
            file.write((char*)&rb.colorB, sizeof(float));
            uint32_t vertCount = (uint32_t)rb.localVertices.size();
            file.write((char*)&vertCount, sizeof(vertCount));
            for (const auto& v : rb.localVertices) {
                file.write((char*)&v, sizeof(Vec2));
            }
        }

        // 写入软体
        uint32_t sbCount = (uint32_t)frame.softBodies.size();
        file.write((char*)&sbCount, sizeof(sbCount));
        for (const auto& sb : frame.softBodies) {
            file.write((char*)&sb.id, sizeof(sb.id));
            file.write((char*)&sb.colorR, sizeof(float));
            file.write((char*)&sb.colorG, sizeof(float));
            file.write((char*)&sb.colorB, sizeof(float));
            uint32_t ptCount = (uint32_t)sb.positions.size();
            file.write((char*)&ptCount, sizeof(ptCount));
            for (const auto& p : sb.positions) {
                file.write((char*)&p, sizeof(Vec2));
            }
            uint32_t sprCount = (uint32_t)sb.springs.size();
            file.write((char*)&sprCount, sizeof(sprCount));
            for (const auto& s : sb.springs) {
                file.write((char*)&s, sizeof(Spring));
            }
        }

        // 写入流体
        uint32_t fluidCount = (uint32_t)frame.fluid.particleCount;
        file.write((char*)&fluidCount, sizeof(fluidCount));
        for (int i = 0; i < (int)fluidCount; i++) {
            file.write((char*)&frame.fluid.positions[i], sizeof(Vec2));
        }
        for (int i = 0; i < (int)fluidCount; i++) {
            file.write((char*)&frame.fluid.velocities[i], sizeof(Vec2));
        }
    }

    file.close();
    return true;
}

bool Recorder::loadFromFile(const std::string& filename) {
    std::ifstream file(filename, std::ios::binary);
    if (!file.is_open()) return false;

    frames.clear();

    // 读取前4字节判断格式版本
    uint32_t header;
    file.read((char*)&header, sizeof(header));

    if (header == MAGIC) {
        // v1新格式
        return loadV1Format(file);
    } else {
        // v0旧格式：header实际是frameCount
        return loadLegacyFormat(file, header);
    }
}

bool Recorder::loadLegacyFormat(std::ifstream& file, uint32_t frameCount) {
    for (uint32_t f = 0; f < frameCount; f++) {
        FrameState frame;
        file.read((char*)&frame.timestamp, sizeof(float));

        uint32_t rbCount;
        file.read((char*)&rbCount, sizeof(rbCount));
        for (uint32_t i = 0; i < rbCount; i++) {
            RigidBodyState rb;
            file.read((char*)&rb.id, sizeof(rb.id));
            file.read((char*)&rb.position, sizeof(Vec2));
            file.read((char*)&rb.angle, sizeof(float));
            file.read((char*)&rb.velocity, sizeof(Vec2));
            file.read((char*)&rb.angularVelocity, sizeof(float));
            file.read((char*)&rb.shapeType, sizeof(ShapeType));
            file.read((char*)&rb.radius, sizeof(float));
            file.read((char*)&rb.isStatic, sizeof(bool));
            file.read((char*)&rb.colorR, sizeof(float));
            file.read((char*)&rb.colorG, sizeof(float));
            file.read((char*)&rb.colorB, sizeof(float));
            uint32_t vertCount;
            file.read((char*)&vertCount, sizeof(vertCount));
            rb.localVertices.resize(vertCount);
            for (uint32_t j = 0; j < vertCount; j++) {
                file.read((char*)&rb.localVertices[j], sizeof(Vec2));
            }
            frame.rigidBodies.push_back(rb);
        }

        uint32_t sbCount;
        file.read((char*)&sbCount, sizeof(sbCount));
        for (uint32_t i = 0; i < sbCount; i++) {
            SoftBodyState sb;
            file.read((char*)&sb.id, sizeof(sb.id));
            file.read((char*)&sb.colorR, sizeof(float));
            file.read((char*)&sb.colorG, sizeof(float));
            file.read((char*)&sb.colorB, sizeof(float));
            uint32_t ptCount;
            file.read((char*)&ptCount, sizeof(ptCount));
            sb.positions.resize(ptCount);
            for (uint32_t j = 0; j < ptCount; j++) {
                file.read((char*)&sb.positions[j], sizeof(Vec2));
            }
            uint32_t sprCount;
            file.read((char*)&sprCount, sizeof(sprCount));
            sb.springs.resize(sprCount);
            for (uint32_t j = 0; j < sprCount; j++) {
                file.read((char*)&sb.springs[j], sizeof(Spring));
            }
            frame.softBodies.push_back(sb);
        }

        // 旧格式无流体数据
        frame.fluid.particleCount = 0;
        frames.push_back(frame);
    }

    file.close();
    return true;
}

bool Recorder::loadV1Format(std::ifstream& file) {
    uint32_t version;
    file.read((char*)&version, sizeof(version));

    uint32_t frameCount;
    file.read((char*)&frameCount, sizeof(frameCount));

    for (uint32_t f = 0; f < frameCount; f++) {
        FrameState frame;
        file.read((char*)&frame.timestamp, sizeof(float));

        // 读取刚体
        uint32_t rbCount;
        file.read((char*)&rbCount, sizeof(rbCount));
        for (uint32_t i = 0; i < rbCount; i++) {
            RigidBodyState rb;
            file.read((char*)&rb.id, sizeof(rb.id));
            file.read((char*)&rb.position, sizeof(Vec2));
            file.read((char*)&rb.angle, sizeof(float));
            file.read((char*)&rb.velocity, sizeof(Vec2));
            file.read((char*)&rb.angularVelocity, sizeof(float));
            file.read((char*)&rb.shapeType, sizeof(ShapeType));
            file.read((char*)&rb.radius, sizeof(float));
            file.read((char*)&rb.isStatic, sizeof(bool));
            file.read((char*)&rb.colorR, sizeof(float));
            file.read((char*)&rb.colorG, sizeof(float));
            file.read((char*)&rb.colorB, sizeof(float));
            uint32_t vertCount;
            file.read((char*)&vertCount, sizeof(vertCount));
            rb.localVertices.resize(vertCount);
            for (uint32_t j = 0; j < vertCount; j++) {
                file.read((char*)&rb.localVertices[j], sizeof(Vec2));
            }
            frame.rigidBodies.push_back(rb);
        }

        // 读取软体
        uint32_t sbCount;
        file.read((char*)&sbCount, sizeof(sbCount));
        for (uint32_t i = 0; i < sbCount; i++) {
            SoftBodyState sb;
            file.read((char*)&sb.id, sizeof(sb.id));
            file.read((char*)&sb.colorR, sizeof(float));
            file.read((char*)&sb.colorG, sizeof(float));
            file.read((char*)&sb.colorB, sizeof(float));
            uint32_t ptCount;
            file.read((char*)&ptCount, sizeof(ptCount));
            sb.positions.resize(ptCount);
            for (uint32_t j = 0; j < ptCount; j++) {
                file.read((char*)&sb.positions[j], sizeof(Vec2));
            }
            uint32_t sprCount;
            file.read((char*)&sprCount, sizeof(sprCount));
            sb.springs.resize(sprCount);
            for (uint32_t j = 0; j < sprCount; j++) {
                file.read((char*)&sb.springs[j], sizeof(Spring));
            }
            frame.softBodies.push_back(sb);
        }

        // 读取流体
        uint32_t fluidCount;
        file.read((char*)&fluidCount, sizeof(fluidCount));
        frame.fluid.particleCount = (int)fluidCount;
        frame.fluid.positions.resize(fluidCount);
        for (uint32_t i = 0; i < fluidCount; i++) {
            file.read((char*)&frame.fluid.positions[i], sizeof(Vec2));
        }
        frame.fluid.velocities.resize(fluidCount);
        for (uint32_t i = 0; i < fluidCount; i++) {
            file.read((char*)&frame.fluid.velocities[i], sizeof(Vec2));
        }

        frames.push_back(frame);
    }

    file.close();
    return true;
}

void Recorder::clear() {
    frames.clear();
    currentFrame = 0;
    state = State::Idle;
}
