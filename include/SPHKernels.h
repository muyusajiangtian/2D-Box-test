#pragma once
#include "Math2D.h"

// SPH核函数命名空间
namespace SPHKernel {

    // Poly6核：用于密度估计
    // W(r, h) = 315 / (64 * PI * h^9) * (h^2 - r^2)^3
    float poly6(float rSq, float h);

    // Poly6核梯度：用于表面张力法线计算
    Vec2 poly6Gradient(const Vec2& rVec, float rSq, float h);

    // Poly6核拉普拉斯：用于表面张力
    float poly6Laplacian(float rSq, float h);

    // Spiky核梯度：用于压力梯度计算
    // grad W = -45 / (PI * h^6) * (h - r)^2 * (rVec / r)
    Vec2 spikyGradient(const Vec2& rVec, float rLen, float h);

    // 粘性核拉普拉斯：用于粘性力计算
    // lap W = 45 / (PI * h^6) * (h - r)
    float viscosityLaplacian(float r, float h);

}
