# 2D-Box 物理引擎

一个使用 C++ 和 SFML 从零实现的 2D 物理引擎，支持刚体、软体和 SPH 流体模拟。

## 功能特性

- **刚体物理**：支持圆形和凸多边形，重力、摩擦力、弹性碰撞
- **碰撞检测**：SAT 分离轴算法（多边形-多边形、圆-多边形）
- **CCD 连续碰撞**：防止高速物体穿透
- **空间网格**：宽相位加速碰撞检测
- **软体模拟**：质点-弹簧模型，可与刚体交互
- **SPH 流体模拟**：WCSPH 算法实现粒子流体，支持 2000+ 粒子 60fps
- **流体渲染**：Marching Squares 等值面提取，深度颜色渐变连续水面
- **双向耦合**：流体与刚体/软体完全双向交互（浮力、排开、阻力）
- **表面张力 & 涡度约束**：防止粒子飞散和过快静止
- **镜像边界粒子**：虚拟粒子技术防止边界密度异常
- **水龙头发射器**：持续喷射粒子，可调参数
- **录制回放**：完整模拟过程的序列化保存与回放（含流体，向后兼容旧格式）
- **交互操作**：鼠标创建物体/流体、拖拽施力
- **UI 面板**：实时显示物体数量、粒子数、FPS、流体参数

## 模块结构

```
include/
├── Math2D.h          - 向量类和数学工具
├── RigidBody.h       - 刚体定义
├── Collision.h       - 碰撞检测(SAT+CCD)
├── SpatialGrid.h     - 空间哈希网格(宽相位)
├── SoftBody.h        - 软体(质点-弹簧模型)
├── SPHKernels.h      - SPH核函数(Poly6/Spiky/Viscosity)
├── SPHFluid.h        - SPH流体系统(WCSPH+邻域搜索)
├── FluidRenderer.h   - 流体渲染器(Marching Squares)
├── Recorder.h        - 录制回放系统(v1含流体)
├── Renderer.h        - SFML渲染器
└── PhysicsWorld.h    - 物理世界管理
src/
├── main.cpp          - 主程序入口
├── RigidBody.cpp     - 刚体实现
├── Collision.cpp     - 碰撞检测实现
├── SpatialGrid.cpp   - 空间网格实现
├── SoftBody.cpp      - 软体实现
├── SPHKernels.cpp    - SPH核函数实现
├── SPHFluid.cpp      - SPH流体模拟实现
├── FluidRenderer.cpp - Marching Squares渲染实现
├── Recorder.cpp      - 录制器实现
├── Renderer.cpp      - 渲染实现
└── PhysicsWorld.cpp  - 物理世界实现
```

## 构建方法

### 依赖

- CMake 3.16+
- C++17 编译器
- SFML 3.0+（Graphics、Window、System 模块）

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
cmake .. -DSFML_DIR="C:/SFML-3.0/lib/cmake/SFML"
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
build\2D-Box.exe        # Windows
```

## 操作说明

| 操作 | 功能 |
|------|------|
| 鼠标左键 | 在点击位置创建物体/流体 |
| 鼠标右键拖拽 | 对物体施加力（方向=拖拽方向） |
| 数字键 1 | 切换为圆形 |
| 数字键 2 | 切换为三角形 |
| 数字键 3 | 切换为矩形 |
| 数字键 4 | 切换为五边形 |
| 数字键 5 | 切换为软体 |
| 数字键 6 | 切换为流体 |
| F | 开关水龙头（持续喷射粒子） |
| [ / ] | 减少/增加流体粘性 |
| - / = | 减少/增加流体密度 |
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

### SPH 流体模拟

- **算法**：WCSPH（弱可压缩 SPH），Tait 状态方程
- **核函数**：
  - Poly6：密度估计和表面法线
  - Spiky 梯度：压力梯度计算
  - Viscosity 拉普拉斯：粘性力计算
- **邻域搜索**：专用空间哈希网格（cell = smoothingRadius），3×3邻域查询
- **边界处理**：虚拟镜像粒子（ghost particles）补偿边界密度不足
- **表面张力**：颜色场法线+拉普拉斯检测表面并施加内聚力
- **涡度约束**：防止数值过阻尼导致流体过快静止
- **双向耦合**：
  - 粒子对刚体施加浮力和流体阻力
  - 刚体表面速度传递推开周围粒子
  - 软体质点同理
- **渲染**：Marching Squares 等值面提取，16种情况三角化，深度渐变着色
- **性能**：SoA 数据布局 + 邻居缓存 + 批量渲染，2000+ 粒子 60fps

### 录制格式

- **v1 格式**（新）：`[MAGIC:0x42445832][VERSION:1][frameCount][frames...]`，含流体粒子数据
- **v0 格式**（旧）：`[frameCount][frames...]`，仅刚体+软体
- 加载时自动检测格式版本，完全向后兼容

---

# 2D-Box Physics Engine

A 2D physics engine built from scratch with C++ and SFML, supporting rigid body, soft body, and SPH fluid simulation.

## Features

- **Rigid Body Physics**: Circles and convex polygons with gravity, friction, elastic collisions
- **Collision Detection**: SAT (Separating Axis Theorem) for polygon-polygon and circle-polygon
- **CCD (Continuous Collision Detection)**: Prevents tunneling of high-speed objects
- **Spatial Grid**: Broad-phase acceleration for collision detection
- **Soft Body Simulation**: Mass-spring model with rigid body interaction
- **SPH Fluid Simulation**: WCSPH algorithm, 2000+ particles at 60fps
- **Fluid Rendering**: Marching Squares isosurface extraction with depth-based color gradient
- **Two-Way Coupling**: Full bidirectional interaction between fluid and rigid/soft bodies
- **Surface Tension & Vorticity Confinement**: Prevents particle scattering and over-damping
- **Mirror Boundary Particles**: Ghost particle technique for wall density correction
- **Faucet Emitter**: Continuous particle emission with adjustable parameters
- **Recording & Playback**: Full simulation serialization including fluid (backward compatible)
- **Interactive Controls**: Mouse click to create objects/fluid, right-click drag to apply force
- **UI Panel**: Real-time display of counts, FPS, fluid parameters

## Building

### Prerequisites

- CMake 3.16+
- C++17 compiler
- SFML 3.0+ (Graphics, Window, System modules)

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
| Left Click | Create object/fluid at cursor |
| Right Click Drag | Apply force to object |
| 1-5 | Switch shape (circle/triangle/rect/pentagon/soft) |
| 6 | Switch to fluid mode |
| F | Toggle faucet (continuous emission) |
| [ / ] | Decrease/Increase viscosity |
| - / = | Decrease/Increase density |
| Space | Pause/Resume |
| R | Start/Stop recording |
| P | Start/Stop playback |
| S | Save recording |
| L | Load recording |
| C | Clear scene |

## Technical Details

### SPH Fluid

- WCSPH with Tait equation of state
- Poly6 kernel (density), Spiky gradient (pressure), Viscosity Laplacian (viscous forces)
- Dedicated spatial hash grid for O(n) neighbor search
- Ghost/mirror boundary particles for wall density correction
- Surface tension via color field method
- Vorticity confinement to prevent numerical over-damping
- Marching Squares isosurface rendering with depth-gradient coloring
- SoA data layout + neighbor caching for performance

### Recording Format

- v1 (new): includes fluid particle positions/velocities, magic header `0x42445832`
- v0 (legacy): rigid + soft body only, auto-detected on load

## License

MIT
