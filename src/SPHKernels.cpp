#include "SPHKernels.h"
#include <cmath>

namespace SPHKernel {

float poly6(float rSq, float h) {
    if (rSq >= h * h) return 0.0f;
    float hSq = h * h;
    float diff = hSq - rSq;
    // 2D归一化系数: 4 / (PI * h^8)
    float coeff = 4.0f / (PI * std::pow(h, 8));
    return coeff * diff * diff * diff;
}

Vec2 poly6Gradient(const Vec2& rVec, float rSq, float h) {
    if (rSq >= h * h) return {0.0f, 0.0f};
    float hSq = h * h;
    float diff = hSq - rSq;
    // 2D梯度系数: -24 / (PI * h^8)
    float coeff = -24.0f / (PI * std::pow(h, 8));
    return rVec * (coeff * diff * diff);
}

float poly6Laplacian(float rSq, float h) {
    if (rSq >= h * h) return 0.0f;
    float hSq = h * h;
    float r = std::sqrt(rSq);
    // 2D拉普拉斯: -24 / (PI * h^8) * (h^2 - r^2) * (3*h^2 - 7*r^2)
    float coeff = -24.0f / (PI * std::pow(h, 8));
    float diff = hSq - rSq;
    return coeff * diff * (3.0f * hSq - 7.0f * rSq);
}

Vec2 spikyGradient(const Vec2& rVec, float rLen, float h) {
    if (rLen >= h || rLen < EPSILON) return {0.0f, 0.0f};
    float diff = h - rLen;
    // 2D梯度系数: -30 / (PI * h^5)
    float coeff = -30.0f / (PI * std::pow(h, 5));
    return rVec * (coeff * diff * diff / rLen);
}

float viscosityLaplacian(float r, float h) {
    if (r >= h) return 0.0f;
    // 2D拉普拉斯: 20 / (PI * h^5) * (h - r)
    float coeff = 20.0f / (PI * std::pow(h, 5));
    return coeff * (h - r);
}

}
