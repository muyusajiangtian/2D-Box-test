#include "PhysicsWorld.h"
#include "Renderer.h"
#include "FluidRenderer.h"
#include "Recorder.h"
#include <SFML/Graphics.hpp>
#include <cstdlib>
#include <ctime>
#include <string>

constexpr int WINDOW_WIDTH = 1280;
constexpr int WINDOW_HEIGHT = 720;

static void randomColor(float& r, float& g, float& b) {
    r = 0.3f + (std::rand() % 70) / 100.0f;
    g = 0.3f + (std::rand() % 70) / 100.0f;
    b = 0.3f + (std::rand() % 70) / 100.0f;
}

int main() {
    std::srand((unsigned)std::time(nullptr));

    sf::RenderWindow window(sf::VideoMode(sf::Vector2u{(unsigned)WINDOW_WIDTH, (unsigned)WINDOW_HEIGHT}),
                            "2D-Box Physics Engine", sf::Style::Close);
    window.setFramerateLimit(60);

    PhysicsWorld world((float)WINDOW_WIDTH, (float)WINDOW_HEIGHT);
    Renderer renderer(window);
    FluidRenderer fluidRenderer(window);
    Recorder recorder;

    bool paused = false;
    float simulationTime = 0.0f;
    float dt = 1.0f / 60.0f;

    // 当前形状: 0=圆, 1=三角形, 2=矩形, 3=五边形, 4=软体, 5=流体, 6=爆破
    int currentShape = 0;
    const char* shapeNames[] = {
        "\xe5\x9c\x86\xe5\xbd\xa2",
        "\xe4\xb8\x89\xe8\xa7\x92\xe5\xbd\xa2",
        "\xe7\x9f\xa9\xe5\xbd\xa2",
        "\xe4\xba\x94\xe8\xbe\xb9\xe5\xbd\xa2",
        "\xe8\xbd\xaf\xe4\xbd\x93",
        "\xe6\xb5\x81\xe4\xbd\x93",
        "\xe7\x88\x86\xe7\xa0\xb4"
    };

    // FPS计算
    sf::Clock fpsClock;
    float fps = 60.0f;
    int frameCount = 0;
    float fpsTimer = 0.0f;

    // 鼠标拖拽
    bool rightDragging = false;
    Vec2 dragStart;

    // 爆破参数
    float explosionRadius = 50.0f;

    while (window.isOpen()) {
        while (const auto event = window.pollEvent()) {
            if (event->is<sf::Event::Closed>()) {
                window.close();
            }

            if (const auto* keyEvt = event->getIf<sf::Event::KeyPressed>()) {
                switch (keyEvt->code) {
                    case sf::Keyboard::Key::Space:
                        paused = !paused;
                        break;
                    case sf::Keyboard::Key::Num1: currentShape = 0; break;
                    case sf::Keyboard::Key::Num2: currentShape = 1; break;
                    case sf::Keyboard::Key::Num3: currentShape = 2; break;
                    case sf::Keyboard::Key::Num4: currentShape = 3; break;
                    case sf::Keyboard::Key::Num5: currentShape = 4; break;
                    case sf::Keyboard::Key::Num6: currentShape = 5; break;
                    case sf::Keyboard::Key::Num7: currentShape = 6; break;
                    case sf::Keyboard::Key::F:
                        // 切换水龙头
                        if (!world.getFluid().emitters.empty()) {
                            world.getFluid().emitters[0].active = !world.getFluid().emitters[0].active;
                        }
                        break;
                    case sf::Keyboard::Key::LBracket:
                        // 减少粘性
                        world.getFluid().params.viscosity = std::max(50.0f, world.getFluid().params.viscosity - 50.0f);
                        break;
                    case sf::Keyboard::Key::RBracket:
                        // 增加粘性
                        world.getFluid().params.viscosity = std::min(1000.0f, world.getFluid().params.viscosity + 50.0f);
                        break;
                    case sf::Keyboard::Key::Hyphen:
                        // 减少密度
                        world.getFluid().params.restDensity = std::max(200.0f, world.getFluid().params.restDensity - 100.0f);
                        break;
                    case sf::Keyboard::Key::Equal:
                        // 增加密度
                        world.getFluid().params.restDensity = std::min(3000.0f, world.getFluid().params.restDensity + 100.0f);
                        break;
                    case sf::Keyboard::Key::C:
                        world.clear();
                        recorder.clear();
                        break;
                    case sf::Keyboard::Key::R:
                        if (recorder.getState() == Recorder::State::Recording) {
                            recorder.stopRecording();
                        } else {
                            recorder.startRecording();
                        }
                        break;
                    case sf::Keyboard::Key::P:
                        if (recorder.getState() == Recorder::State::Playing) {
                            recorder.stopPlayback();
                        } else {
                            recorder.startPlayback();
                            paused = true;
                        }
                        break;
                    case sf::Keyboard::Key::S:
                        recorder.saveToFile("recording.2dbox");
                        break;
                    case sf::Keyboard::Key::L:
                        if (recorder.loadFromFile("recording.2dbox")) {
                            recorder.startPlayback();
                            paused = true;
                        }
                        break;
                    default: break;
                }
            }

            if (const auto* mbEvt = event->getIf<sf::Event::MouseButtonPressed>()) {
                Vec2 pos((float)mbEvt->position.x, (float)mbEvt->position.y);

                if (mbEvt->button == sf::Mouse::Button::Left) {
                    // 不在UI面板区域创建
                    if (pos.x > 300 || pos.y > 420) {
                        float r, g, b;
                        randomColor(r, g, b);

                        if (currentShape == 0) {
                            float radius = 15.0f + (std::rand() % 20);
                            auto body = RigidBody::createCircle(pos, radius);
                            body.colorR = r; body.colorG = g; body.colorB = b;
                            world.addRigidBody(body);
                        } else if (currentShape == 1) {
                            float size = 20.0f + (std::rand() % 15);
                            auto body = RigidBody::createRegularPolygon(pos, 3, size);
                            body.colorR = r; body.colorG = g; body.colorB = b;
                            world.addRigidBody(body);
                        } else if (currentShape == 2) {
                            float w = 20.0f + (std::rand() % 30);
                            float h = 15.0f + (std::rand() % 25);
                            std::vector<Vec2> verts = {{-w, -h}, {w, -h}, {w, h}, {-w, h}};
                            auto body = RigidBody::createPolygon(pos, verts);
                            body.colorR = r; body.colorG = g; body.colorB = b;
                            world.addRigidBody(body);
                        } else if (currentShape == 3) {
                            float size = 20.0f + (std::rand() % 15);
                            auto body = RigidBody::createRegularPolygon(pos, 5, size);
                            body.colorR = r; body.colorG = g; body.colorB = b;
                            world.addRigidBody(body);
                        } else if (currentShape == 4) {
                            auto sb = SoftBody::createCircle(pos, 30.0f, 10);
                            sb.colorR = r; sb.colorG = g; sb.colorB = b;
                            world.addSoftBody(sb);
                        } else if (currentShape == 5) {
                            // 流体模式：创建一块流体
                            float spacing = world.getFluid().params.smoothingRadius * 0.5f;
                            world.getFluid().addParticleBlock(pos, 80.0f, 80.0f, spacing);
                        } else if (currentShape == 6) {
                            // 爆破模式：定点爆破地形
                            world.getTerrain().explodeAt(pos.x, pos.y, explosionRadius, 600.0f);
                        }
                    }
                }

                // 鼠标中键：无论当前模式都直接爆破
                if (mbEvt->button == sf::Mouse::Button::Middle) {
                    world.getTerrain().explodeAt(pos.x, pos.y, explosionRadius, 600.0f);
                }

                if (mbEvt->button == sf::Mouse::Button::Right) {
                    rightDragging = true;
                    dragStart = pos;
                }
            }

            if (const auto* mbEvt = event->getIf<sf::Event::MouseButtonReleased>()) {
                if (mbEvt->button == sf::Mouse::Button::Right && rightDragging) {
                    Vec2 dragEnd((float)mbEvt->position.x, (float)mbEvt->position.y);
                    Vec2 forceDir = dragEnd - dragStart;

                    RigidBody* target = world.findBodyAt(dragStart);
                    if (target) {
                        target->applyImpulse(forceDir * target->mass * 2.0f, {0, 0});
                    }
                    rightDragging = false;
                }
            }
        }

        // 物理更新
        if (!paused && recorder.getState() != Recorder::State::Playing) {
            world.step(dt);
            simulationTime += dt;

            if (recorder.getState() == Recorder::State::Recording) {
                recorder.captureFrame(simulationTime, world.getRigidBodies(),
                                      world.getSoftBodies(), world.getFluid());
            }
        }

        // FPS计算
        frameCount++;
        fpsTimer += fpsClock.restart().asSeconds();
        if (fpsTimer >= 0.5f) {
            fps = frameCount / fpsTimer;
            frameCount = 0;
            fpsTimer = 0.0f;
        }

        // 渲染
        window.clear(sf::Color(15, 15, 25));

        renderer.drawBounds((float)WINDOW_WIDTH, (float)WINDOW_HEIGHT);

        // 绘制可破坏地形(在物体下方)
        renderer.drawTerrain(world.getTerrain());

        if (recorder.getState() == Recorder::State::Playing) {
            const FrameState* frame = recorder.nextFrame();
            if (frame) {
                renderer.drawFrameState(*frame);
                // 回放流体
                if (frame->fluid.particleCount > 0) {
                    fluidRenderer.renderFromPositions(frame->fluid.positions,
                        frame->fluid.particleCount,
                        world.getFluid().params.mass,
                        world.getFluid().params.smoothingRadius);
                }
            }
        } else {
            // 先渲染流体(在物体底层)
            fluidRenderer.render(world.getFluid());

            for (const auto& body : world.getRigidBodies()) {
                renderer.drawRigidBody(body);
            }
            for (const auto& sb : world.getSoftBodies()) {
                renderer.drawSoftBody(sb);
            }
        }

        // 拖拽力线
        if (rightDragging) {
            sf::Vector2i mousePos = sf::Mouse::getPosition(window);
            Vec2 currentMouse((float)mousePos.x, (float)mousePos.y);
            renderer.drawForceLine(dragStart, currentMouse);
        }

        // 水龙头指示器
        if (!world.getFluid().emitters.empty() && world.getFluid().emitters[0].active) {
            const auto& em = world.getFluid().emitters[0];
            sf::CircleShape dot(5.0f);
            dot.setOrigin(sf::Vector2f{5.0f, 5.0f});
            dot.setPosition(sf::Vector2f{em.position.x, em.position.y});
            dot.setFillColor(sf::Color(50, 200, 255, 200));
            window.draw(dot);
        }

        // 爆破模式预览圈
        if (currentShape == 6) {
            sf::Vector2i mousePos = sf::Mouse::getPosition(window);
            Vec2 mPos((float)mousePos.x, (float)mousePos.y);
            renderer.drawExplosionPreview(mPos, explosionRadius);
        }

        // UI
        bool faucetActive = !world.getFluid().emitters.empty() && world.getFluid().emitters[0].active;
        renderer.drawUI(
            world.getObjectCount(), fps, paused,
            recorder.getState(), recorder.getFrameCount(),
            shapeNames[currentShape],
            world.getFluid().getParticleCount(),
            faucetActive,
            world.getFluid().params,
            world.getTerrain().getAliveCellCount()
        );

        window.display();
    }

    return 0;
}
