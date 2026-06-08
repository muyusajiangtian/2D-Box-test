#include "Renderer.h"
#include <cmath>
#include <cstdint>
#include <sstream>

Renderer::Renderer(sf::RenderWindow& win) : window(win) {
    loadFont();
}

void Renderer::loadFont() {
    const char* fontPaths[] = {
        "C:/Windows/Fonts/msyh.ttc",
        "C:/Windows/Fonts/simhei.ttf",
        "C:/Windows/Fonts/arial.ttf",
        "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
        "/System/Library/Fonts/Helvetica.ttf",
        "assets/font.ttf"
    };
    for (const auto* path : fontPaths) {
        if (font.openFromFile(path)) {
            fontLoaded = true;
            return;
        }
    }
}

void Renderer::drawRigidBody(const RigidBody& body) {
    sf::Color color(
        (uint8_t)(body.colorR * 255),
        (uint8_t)(body.colorG * 255),
        (uint8_t)(body.colorB * 255)
    );
    sf::Color outlineColor(255, 255, 255, 100);

    if (body.shapeType == ShapeType::Circle) {
        sf::CircleShape shape(body.radius);
        shape.setOrigin(sf::Vector2f{body.radius, body.radius});
        shape.setPosition(sf::Vector2f{body.position.x, body.position.y});
        shape.setRotation(sf::radians(body.angle));
        shape.setFillColor(color);
        shape.setOutlineColor(outlineColor);
        shape.setOutlineThickness(1.0f);
        window.draw(shape);

        // 画一条线表示旋转方向
        float cosA = std::cos(body.angle);
        float sinA = std::sin(body.angle);
        sf::Vertex line[] = {
            sf::Vertex{sf::Vector2f{body.position.x, body.position.y}, sf::Color::White},
            sf::Vertex{sf::Vector2f{
                body.position.x + cosA * body.radius * 0.8f,
                body.position.y + sinA * body.radius * 0.8f}, sf::Color::White}
        };
        window.draw(line, 2, sf::PrimitiveType::Lines);
    } else {
        sf::ConvexShape shape(body.worldVertices.size());
        for (size_t i = 0; i < body.worldVertices.size(); i++) {
            shape.setPoint(i, sf::Vector2f{body.worldVertices[i].x, body.worldVertices[i].y});
        }
        shape.setFillColor(color);
        shape.setOutlineColor(outlineColor);
        shape.setOutlineThickness(1.0f);
        window.draw(shape);
    }
}

void Renderer::drawSoftBody(const SoftBody& body) {
    sf::Color color(
        (uint8_t)(body.colorR * 255),
        (uint8_t)(body.colorG * 255),
        (uint8_t)(body.colorB * 255)
    );
    sf::Color springColor(color.r, color.g, color.b, 120);

    for (const auto& spring : body.springs) {
        const Vec2& pa = body.points[spring.pointA].position;
        const Vec2& pb = body.points[spring.pointB].position;
        sf::Vertex line[] = {
            sf::Vertex{sf::Vector2f{pa.x, pa.y}, springColor},
            sf::Vertex{sf::Vector2f{pb.x, pb.y}, springColor}
        };
        window.draw(line, 2, sf::PrimitiveType::Lines);
    }

    for (const auto& p : body.points) {
        sf::CircleShape dot(p.radius);
        dot.setOrigin(sf::Vector2f{p.radius, p.radius});
        dot.setPosition(sf::Vector2f{p.position.x, p.position.y});
        dot.setFillColor(color);
        window.draw(dot);
    }
}

void Renderer::drawFrameState(const FrameState& frame) {
    for (const auto& rbs : frame.rigidBodies) {
        sf::Color color(
            (uint8_t)(rbs.colorR * 255),
            (uint8_t)(rbs.colorG * 255),
            (uint8_t)(rbs.colorB * 255)
        );

        if (rbs.shapeType == ShapeType::Circle) {
            sf::CircleShape shape(rbs.radius);
            shape.setOrigin(sf::Vector2f{rbs.radius, rbs.radius});
            shape.setPosition(sf::Vector2f{rbs.position.x, rbs.position.y});
            shape.setRotation(sf::radians(rbs.angle));
            shape.setFillColor(color);
            shape.setOutlineColor(sf::Color(255, 255, 255, 100));
            shape.setOutlineThickness(1.0f);
            window.draw(shape);
        } else {
            float cosA = std::cos(rbs.angle);
            float sinA = std::sin(rbs.angle);
            sf::ConvexShape shape(rbs.localVertices.size());
            for (size_t i = 0; i < rbs.localVertices.size(); i++) {
                Vec2 v = rbs.localVertices[i];
                float wx = rbs.position.x + v.x * cosA - v.y * sinA;
                float wy = rbs.position.y + v.x * sinA + v.y * cosA;
                shape.setPoint(i, sf::Vector2f{wx, wy});
            }
            shape.setFillColor(color);
            shape.setOutlineColor(sf::Color(255, 255, 255, 100));
            shape.setOutlineThickness(1.0f);
            window.draw(shape);
        }
    }

    for (const auto& sbs : frame.softBodies) {
        sf::Color color(
            (uint8_t)(sbs.colorR * 255),
            (uint8_t)(sbs.colorG * 255),
            (uint8_t)(sbs.colorB * 255)
        );
        sf::Color springColor(color.r, color.g, color.b, 120);

        for (const auto& spring : sbs.springs) {
            if (spring.pointA < (int)sbs.positions.size() && spring.pointB < (int)sbs.positions.size()) {
                const Vec2& pa = sbs.positions[spring.pointA];
                const Vec2& pb = sbs.positions[spring.pointB];
                sf::Vertex line[] = {
                    sf::Vertex{sf::Vector2f{pa.x, pa.y}, springColor},
                    sf::Vertex{sf::Vector2f{pb.x, pb.y}, springColor}
                };
                window.draw(line, 2, sf::PrimitiveType::Lines);
            }
        }
        for (const auto& p : sbs.positions) {
            sf::CircleShape dot(3.0f);
            dot.setOrigin(sf::Vector2f{3.0f, 3.0f});
            dot.setPosition(sf::Vector2f{p.x, p.y});
            dot.setFillColor(color);
            window.draw(dot);
        }
    }
}

void Renderer::drawUI(int objectCount, float fps, bool paused,
                      Recorder::State recState, int recFrames,
                      const std::string& currentShape,
                      int fluidParticles, bool faucetActive,
                      const SPHParams& fluidParams,
                      int terrainCells) {
    if (!fontLoaded) return;

    float panelX = 10.0f;
    float panelY = 10.0f;

    // 背景面板
    sf::RectangleShape panel(sf::Vector2f{280.0f, 400.0f});
    panel.setPosition(sf::Vector2f{panelX, panelY});
    panel.setFillColor(sf::Color(20, 20, 30, 200));
    panel.setOutlineColor(sf::Color(80, 80, 120));
    panel.setOutlineThickness(1.0f);
    window.draw(panel);

    auto drawText = [&](const std::string& str, float x, float y, unsigned int size, sf::Color col) {
        sf::Text text(font, sf::String::fromUtf8(str.begin(), str.end()), size);
        text.setFillColor(col);
        text.setPosition(sf::Vector2f{x, y});
        window.draw(text);
    };

    float y = panelY + 8.0f;
    float lineH = 22.0f;

    drawText("2D-Box \xe7\x89\xa9\xe7\x90\x86\xe5\xbc\x95\xe6\x93\x8e", panelX + 10, y, 16, sf::Color(100, 200, 255));
    y += lineH + 4;

    std::stringstream ss;
    ss << "\xe7\x89\xa9\xe4\xbd\x93\xe6\x95\xb0\xe9\x87\x8f: " << objectCount;
    drawText(ss.str(), panelX + 10, y, 13, sf::Color::White);
    y += lineH;

    ss.str(""); ss << "FPS: " << (int)fps;
    drawText(ss.str(), panelX + 10, y, 13, sf::Color::White);
    y += lineH;

    ss.str(""); ss << "\xe5\xbd\x93\xe5\x89\x8d\xe5\xbd\xa2\xe7\x8a\xb6: " << currentShape;
    drawText(ss.str(), panelX + 10, y, 13, sf::Color(200, 200, 100));
    y += lineH;

    std::string stateStr = paused ? "[\xe5\xb7\xb2\xe6\x9a\x82\xe5\x81\x9c]" : "[\xe8\xbf\x90\xe8\xa1\x8c\xe4\xb8\xad]";
    drawText(stateStr, panelX + 10, y, 13, paused ? sf::Color(255, 100, 100) : sf::Color(100, 255, 100));
    y += lineH;

    std::string recStr;
    if (recState == Recorder::State::Recording) recStr = "[\xe5\xbd\x95\xe5\x88\xb6\xe4\xb8\xad] " + std::to_string(recFrames) + "\xe5\xb8\xa7";
    else if (recState == Recorder::State::Playing) recStr = "[\xe5\x9b\x9e\xe6\x94\xbe\xe4\xb8\xad]";
    else recStr = "[\xe7\xa9\xba\xe9\x97\xb2]";
    drawText(recStr, panelX + 10, y, 13, sf::Color(255, 200, 50));
    y += lineH + 4;

    // 流体信息
    ss.str(""); ss << "\xe6\xb5\x81\xe4\xbd\x93\xe7\xb2\x92\xe5\xad\x90: " << fluidParticles;
    drawText(ss.str(), panelX + 10, y, 13, sf::Color(100, 180, 255));
    y += lineH;

    ss.str(""); ss << "\xe6\xb0\xb4\xe9\xbe\x99\xe5\xa4\xb4: " << (faucetActive ? "[\xe5\xbc\x80\xe5\x90\xaf]" : "[\xe5\x85\xb3\xe9\x97\xad]");
    drawText(ss.str(), panelX + 10, y, 13, faucetActive ? sf::Color(50, 255, 150) : sf::Color(150, 150, 150));
    y += lineH;

    ss.str(""); ss << "\xe7\xb2\x98\xe6\x80\xa7:" << (int)fluidParams.viscosity
                   << " \xe5\xaf\x86\xe5\xba\xa6:" << (int)fluidParams.restDensity;
    drawText(ss.str(), panelX + 10, y, 11, sf::Color(180, 180, 200));
    y += lineH;

    // 地形信息
    ss.str(""); ss << "\xe5\x9c\xb0\xe5\xbd\xa2\xe7\xbd\x91\xe6\xa0\xbc: " << terrainCells;
    drawText(ss.str(), panelX + 10, y, 13, sf::Color(180, 140, 80));
    y += lineH + 4;

    drawText("--- \xe6\x93\x8d\xe4\xbd\x9c\xe6\x8f\x90\xe7\xa4\xba ---", panelX + 10, y, 12, sf::Color(150, 150, 150));
    y += lineH;
    drawText("\xe5\xb7\xa6\xe9\x94\xae:\xe5\x88\x9b\xe5\xbb\xba\xe7\x89\xa9\xe4\xbd\x93 \xe5\x8f\xb3\xe9\x94\xae\xe6\x8b\x96\xe6\x8b\xbd:\xe6\x96\xbd\xe5\x8a\xa0\xe5\x8a\x9b", panelX + 10, y, 11, sf::Color(180, 180, 180));
    y += lineH - 4;
    drawText("1-5:\xe5\x88\x87\xe6\x8d\xa2\xe5\xbd\xa2\xe7\x8a\xb6 6:\xe6\xb5\x81\xe4\xbd\x93 Space:\xe6\x9a\x82\xe5\x81\x9c", panelX + 10, y, 11, sf::Color(180, 180, 180));
    y += lineH - 4;
    drawText("F:\xe6\xb0\xb4\xe9\xbe\x99\xe5\xa4\xb4 [/]:\xe7\xb2\x98\xe6\x80\xa7 -/=:\xe5\xaf\x86\xe5\xba\xa6", panelX + 10, y, 11, sf::Color(180, 180, 180));
    y += lineH - 4;
    drawText("\xe4\xb8\xad\xe9\x94\xae:\xe7\x88\x86\xe7\xa0\xb4\xe5\x9c\xb0\xe5\xbd\xa2 R:\xe5\xbd\x95\xe5\x88\xb6 C:\xe6\xb8\x85\xe7\xa9\xba", panelX + 10, y, 11, sf::Color(180, 180, 180));
}

void Renderer::drawForceLine(const Vec2& start, const Vec2& end) {
    sf::Vertex line[] = {
        sf::Vertex{sf::Vector2f{start.x, start.y}, sf::Color(255, 255, 0, 200)},
        sf::Vertex{sf::Vector2f{end.x, end.y}, sf::Color(255, 100, 0, 200)}
    };
    window.draw(line, 2, sf::PrimitiveType::Lines);

    Vec2 dir = (end - start).normalized();
    Vec2 perp = dir.perpendicular();
    float arrowSize = 10.0f;
    Vec2 tip = end;
    Vec2 left = tip - dir * arrowSize + perp * (arrowSize * 0.5f);
    Vec2 right = tip - dir * arrowSize - perp * (arrowSize * 0.5f);

    sf::ConvexShape arrow(3);
    arrow.setPoint(0, sf::Vector2f{tip.x, tip.y});
    arrow.setPoint(1, sf::Vector2f{left.x, left.y});
    arrow.setPoint(2, sf::Vector2f{right.x, right.y});
    arrow.setFillColor(sf::Color(255, 150, 0, 200));
    window.draw(arrow);
}

void Renderer::drawBounds(float width, float height) {
    sf::RectangleShape border(sf::Vector2f{width - 4, height - 4});
    border.setPosition(sf::Vector2f{2.f, 2.f});
    border.setFillColor(sf::Color::Transparent);
    border.setOutlineColor(sf::Color(60, 60, 80));
    border.setOutlineThickness(2.0f);
    window.draw(border);
}

void Renderer::drawTerrain(const DestructibleTerrain& terrain) {
    int gw = terrain.getGridWidth();
    int gh = terrain.getGridHeight();
    float cs = terrain.getCellSize();
    float sx = terrain.getStartX();
    float sy = terrain.getStartY();
    const auto& cells = terrain.getCells();

    for (int gy = 0; gy < gh; gy++) {
        for (int gx = 0; gx < gw; gx++) {
            const auto& cell = cells[gy * gw + gx];
            if (!cell.alive) continue;

            float x = sx + gx * cs;
            float y = sy + gy * cs;

            // 根据材质和耐久度选择颜色
            sf::Color color;
            float durRatio = cell.durability / cell.maxDurability;
            switch (cell.material) {
                case TerrainMaterial::Dirt:
                    color = sf::Color(
                        (uint8_t)(120 * durRatio + 40),
                        (uint8_t)(80 * durRatio + 20),
                        (uint8_t)(30 * durRatio + 10));
                    break;
                case TerrainMaterial::Gravel:
                    color = sf::Color(
                        (uint8_t)(100 * durRatio + 50),
                        (uint8_t)(100 * durRatio + 50),
                        (uint8_t)(80 * durRatio + 40));
                    break;
                case TerrainMaterial::Rock:
                    color = sf::Color(
                        (uint8_t)(80 * durRatio + 60),
                        (uint8_t)(80 * durRatio + 60),
                        (uint8_t)(90 * durRatio + 70));
                    break;
            }

            sf::RectangleShape rect(sf::Vector2f{cs - 0.5f, cs - 0.5f});
            rect.setPosition(sf::Vector2f{x + 0.25f, y + 0.25f});
            rect.setFillColor(color);
            window.draw(rect);
        }
    }

    // 绘制碰撞边缘(调试可视化，半透明)
    const auto& edges = terrain.getEdges();
    for (const auto& edge : edges) {
        sf::Vertex line[] = {
            sf::Vertex{sf::Vector2f{edge.start.x, edge.start.y}, sf::Color(255, 255, 100, 40)},
            sf::Vertex{sf::Vector2f{edge.end.x, edge.end.y}, sf::Color(255, 255, 100, 40)}
        };
        window.draw(line, 2, sf::PrimitiveType::Lines);
    }
}

void Renderer::drawExplosionPreview(const Vec2& pos, float radius) {
    sf::CircleShape circle(radius);
    circle.setOrigin(sf::Vector2f{radius, radius});
    circle.setPosition(sf::Vector2f{pos.x, pos.y});
    circle.setFillColor(sf::Color(255, 100, 0, 40));
    circle.setOutlineColor(sf::Color(255, 200, 0, 150));
    circle.setOutlineThickness(2.0f);
    window.draw(circle);
}
