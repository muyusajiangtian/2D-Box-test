# 2D-Box 物理引擎

一个使用 C++ 和 SFML 从零实现的 2D 物理引擎，支持刚体和软体模拟。

## 功能特性

- **刚体物理**：支持圆形和凸多边形，重力、摩擦力、弹性碰撞
- **碰撞检测**：SAT 分离轴算法（多边形-多边形、圆-多边形）
- **CCD 连续碰撞**：防止高速物体穿透
- **空间网格**：宽相位加速碰撞检测
- **软体模拟**：质点-弹簧模型，可与刚体交互
- **录制回放**：完整模拟过程的序列化保存与回放
- **交互操作**：鼠标创建物体、拖拽施力
- **UI 面板**：实时显示物体数量、FPS、操作提示

## 模块结构

```
include/
├── Math2D.h        - 向量类和数学工具
├── RigidBody.h     - 刚体定义
├── Collision.h     - 碰撞检测(SAT+CCD)
├── SpatialGrid.h   - 空间哈希网格(宽相位)
├── SoftBody.h      - 软体(质点-弹簧模型)
├── Recorder.h      - 录制回放系统
├── Renderer.h      - SFML渲染器
└── PhysicsWorld.h  - 物理世界管理
src/
├── main.cpp        - 主程序入口
├── RigidBody.cpp   - 刚体实现
├── Collision.cpp   - 碰撞检测实现
├── SpatialGrid.cpp - 空间网格实现
├── SoftBody.cpp    - 软体实现
├── Recorder.cpp    - 录制器实现
├── Renderer.cpp    - 渲染实现
└── PhysicsWorld.cpp- 物理世界实现
```

## 构建方法

### 依赖

- CMake 3.16+
- C++17 编译器
- SFML 2.5+（graphics、window、system 模块）

### Windows 构建

```bash
# 安装SFML（使用vcpkg）
vcpkg install sfml:x64-windows

# 构建
mkdir build && cd build
cmake .. -DCMAKE_TOOLCHAIN_FILE=[vcpkg路径]/scripts/buildsystems/vcpkg.cmake
cmake --build . --config Release
```

或手动指定 SFML 路径：
```bash
mkdir build && cd build
cmake .. -DSFML_DIR="C:/SFML-2.5/lib/cmake/SFML"
cmake --build . --config Release
```

### Linux 构建

```bash
# 安装依赖
sudo apt install libsfml-dev cmake g++

# 构建
mkdir build && cd build
cmake ..
make -j$(nproc)
```

### macOS 构建

```bash
brew install sfml cmake
mkdir build && cd build
cmake ..
make -j$(sysctl -n hw.ncpu)
```

## 运行

```bash
./build/2D-Box          # Linux/macOS
build\Release\2D-Box.exe  # Windows
```

## 操作说明

| 操作 | 功能 |
|------|------|
| 鼠标左键 | 在点击位置创建物体 |
| 鼠标右键拖拽 | 对物体施加力（方向=拖拽方向） |
| 数字键 1 | 切换为圆形 |
| 数字键 2 | 切换为三角形 |
| 数字键 3 | 切换为矩形 |
| 数字键 4 | 切换为五边形 |
| 数字键 5 | 切换为软体 |
| Space | 暂停/继续模拟 |
| R | 开始/停止录制 |
| P | 开始/停止回放 |
| S | 保存录制到文件 |
| L | 从文件加载录制 |
| C | 清空场景 |

## 技术细节

### 碰撞检测

- **宽相位**：空间哈希网格将场景划分为固定大小的格子，只检测同一格子内的物体对
- **窄相位**：SAT（Separating Axis Theorem）精确检测多边形重叠
- **CCD**：对高速物体使用二分法搜索碰撞时刻，防止穿透

### 物理模拟

- 半隐式欧拉积分
- 冲量法碰撞响应（含旋转）
- 库仑摩擦模型
- 位置修正防止物体堆叠穿透

### 软体

- 质点-弹簧模型（胡克定律 + 阻尼）
- 结构弹簧 + 剪切弹簧保持形状
- 与刚体碰撞检测和力反馈

---

# 2D-Box Physics Engine

A 2D physics engine built from scratch with C++ and SFML, supporting rigid body and soft body simulation.

## Features

- **Rigid Body Physics**: Circles and convex polygons with gravity, friction, elastic collisions
- **Collision Detection**: SAT (Separating Axis Theorem) for polygon-polygon and circle-polygon
- **CCD (Continuous Collision Detection)**: Prevents tunneling of high-speed objects
- **Spatial Grid**: Broad-phase acceleration for collision detection
- **Soft Body Simulation**: Mass-spring model with rigid body interaction
- **Recording & Playback**: Serialize and replay the entire simulation
- **Interactive Controls**: Mouse click to create objects, right-click drag to apply force
- **UI Panel**: Real-time display of object count, FPS, and controls

## Building

### Prerequisites

- CMake 3.16+
- C++17 compiler
- SFML 2.5+ (graphics, window, system modules)

### Build Instructions

```bash
mkdir build && cd build
cmake ..
cmake --build . --config Release
```

For Windows with vcpkg:
```bash
cmake .. -DCMAKE_TOOLCHAIN_FILE=[vcpkg-root]/scripts/buildsystems/vcpkg.cmake
```

## Controls

| Input | Action |
|-------|--------|
| Left Click | Create object at cursor |
| Right Click Drag | Apply force to object |
| 1-5 | Switch shape (circle/triangle/rect/pentagon/soft) |
| Space | Pause/Resume |
| R | Start/Stop recording |
| P | Start/Stop playback |
| S | Save recording |
| L | Load recording |
| C | Clear scene |

## Architecture

Modular design with independent headers:
- `Math2D.h` - Vector math utilities
- `RigidBody.h` - Rigid body definition and physics
- `Collision.h` - SAT + CCD collision detection
- `SpatialGrid.h` - Spatial hash grid (broad phase)
- `SoftBody.h` - Mass-spring soft body model
- `Recorder.h` - Simulation recording/playback
- `Renderer.h` - SFML rendering
- `PhysicsWorld.h` - World management

## License

MIT
