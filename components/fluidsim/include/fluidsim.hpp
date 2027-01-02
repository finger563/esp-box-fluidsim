#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <memory>
#include <vector>

#include "fast_math.hpp"

/// This file contains a simple FLIP fluid simulation implementation. It is
/// based on the presentation / video by Matthias Müller-Fischer:
/// - https://youtu.be/XmzBREkK8kY
/// - https://github.com/matthias-research/pages/blob/master/tenMinutePhysics/18-flip.html
///
/// The implementation is made for simplicity and readability, and only optimized
/// where most of the time goes: see solveIncompressibility(). It is not meant to
/// be used in production code, but as a reference for understanding the basics of
/// FLIP simulations.
namespace fluid {
enum CellType : uint8_t {
  FLUID,
  AIR,
  SOLID,
}; // enum class CellType

/// C++ version of the above javascript code:
/// @tparam Allocator Where the data is. It is read and written many times for each picture, so a
///         fast memory makes a large difference. What is used the most is allocated first.
template <template <typename> class Allocator = std::allocator> class FlipFluid {
public:
  template <typename T> using Data = std::vector<T, Allocator<T>>;

  FlipFluid(int width, int height, float spacing, float particleRadius, int maxParticles)
      : fNumX(std::floor(width / spacing) + 1)
      , fNumY(std::floor(height / spacing) + 1)
      , h(std::max(width / fNumX, height / fNumY))
      , fInvSpacing(1.0f / h)
      , fNumCells(fNumX * fNumY)
      , u(fNumCells)
      , v(fNumCells)
      , s(fNumCells)
      , cellType(fNumCells)
      , fluidCells(std::min(fNumCells, maxParticles)) // there is a particle in each
      , maxParticles(maxParticles)
      , particlePos(2 * maxParticles)
      , particleVel(2 * maxParticles)
      , particleColor(3 * maxParticles)
      , particleDensity(fNumCells)
      , du(fNumCells)
      , dv(fNumCells)
      , prevU(fNumCells)
      , prevV(fNumCells)
      , particleRestDensity(0.0f)
      , particleRadius(particleRadius)
      , pInvSpacing(1.0f / (2.2f * particleRadius))
      , pNumX(std::floor(width * pInvSpacing) + 1)
      , pNumY(std::floor(height * pInvSpacing) + 1)
      , pNumCells(pNumX * pNumY)
      , numCellParticles(pNumCells)
      , firstCellParticle(pNumCells + 1)
      , cellParticleIds(maxParticles)
      , numParticles(0) {
    // water is blue, also where it has not been foam yet
    for (int i = 0; i < maxParticles; i++)
      particleColor[3 * i + 2] = 1.0f;
  }

  void integrateParticles(float dt, float gravityX, float gravityY) {
    for (int i = 0; i < numParticles; i++) {
      particleVel[2 * i] += dt * gravityX;
      particleVel[2 * i + 1] += dt * gravityY;
      particlePos[2 * i] += particleVel[2 * i] * dt;
      particlePos[2 * i + 1] += particleVel[2 * i + 1] * dt;
    }
  }

  void pushParticlesApart(int numIters) {
    // count particles per cell
    std::fill(numCellParticles.begin(), numCellParticles.end(), 0);

    for (int i = 0; i < numParticles; i++) {
      float x = particlePos[2 * i];
      float y = particlePos[2 * i + 1];

      int xi = std::clamp(static_cast<int>(x * pInvSpacing), 0, pNumX - 1);
      int yi = std::clamp(static_cast<int>(y * pInvSpacing), 0, pNumY - 1);
      int cellNr = xi * pNumY + yi;
      numCellParticles[cellNr]++;
    }

    // partial sums
    int first = 0;
    for (int i = 0; i < pNumCells; i++) {
      first += numCellParticles[i];
      firstCellParticle[i] = first;
    }
    firstCellParticle[pNumCells] = first; // guard

    // fill particles into cells
    for (int i = 0; i < numParticles; i++) {
      float x = particlePos[2 * i];
      float y = particlePos[2 * i + 1];

      int xi = std::clamp(static_cast<int>(x * pInvSpacing), 0, pNumX - 1);
      int yi = std::clamp(static_cast<int>(y * pInvSpacing), 0, pNumY - 1);
      int cellNr = xi * pNumY + yi;
      firstCellParticle[cellNr]--;
      cellParticleIds[firstCellParticle[cellNr]] = i;
    }

    // push particles apart
    float minDist = 2.0f * particleRadius;
    float minDist2 = minDist * minDist;

    for (int iter = 0; iter < numIters; iter++) {
      for (int i = 0; i < numParticles; i++) {
        float px = particlePos[2 * i];
        float py = particlePos[2 * i + 1];

        int pxi = static_cast<int>(px * pInvSpacing);
        int pyi = static_cast<int>(py * pInvSpacing);
        int x0 = std::max(pxi - 1, 0);
        int y0 = std::max(pyi - 1, 0);
        int x1 = std::min(pxi + 1, pNumX - 1);
        int y1 = std::min(pyi + 1, pNumY - 1);

        for (int xi = x0; xi <= x1; xi++) {
          for (int yi = y0; yi <= y1; yi++) {
            int cellNr = xi * pNumY + yi;
            int firstP = firstCellParticle[cellNr];
            int lastP = firstCellParticle[cellNr + 1];
            for (int j = firstP; j < lastP; j++) {
              int id = cellParticleIds[j];
              if (id == i)
                continue;
              float qx = particlePos[2 * id];
              float qy = particlePos[2 * id + 1];

              float dx = qx - px;
              float dy = qy - py;
              float d2 = dx * dx + dy * dy;
              if (d2 > minDist2 || d2 == 0.0f)
                continue;
              float inv_d = espp::fast_inv_sqrt(d2);
              float s_ = 0.5f * (minDist * inv_d - 1.0f);
              dx *= s_;
              dy *= s_;
              particlePos[2 * i] -= dx;
              particlePos[2 * i + 1] -= dy;
              particlePos[2 * id] += dx;
              particlePos[2 * id + 1] += dy;
            }
          }
        }
      }
    }
  }

  void handleParticleCollisions(float obstacleX, float obstacleY, float obstacleRadius) {
    float h_ = 1.0f / fInvSpacing;
    float r = particleRadius;
    // float or_ = obstacleRadius;
    // float or2 = or_ * or_;
    float minDist = obstacleRadius + r;
    float minDist2 = minDist * minDist;

    float minX = h_ + r;
    float maxX = (fNumX - 1) * h_ - r;
    float minY = h_ + r;
    float maxY = (fNumY - 1) * h_ - r;

    for (int i = 0; i < numParticles; i++) {
      float x = particlePos[2 * i];
      float y = particlePos[2 * i + 1];

      float dx = x - obstacleX;
      float dy = y - obstacleY;
      float d2 = dx * dx + dy * dy;

      // obstacle collision
      if (d2 < minDist2) {
        // obstacle collision velocity response
        particleVel[2 * i] = obstacle_velX;
        particleVel[2 * i + 1] = obstacle_velY;
      }

      // wall collisions
      if (x < minX) {
        x = minX;
        particleVel[2 * i] = 0.0f;
      }
      if (x > maxX) {
        x = maxX;
        particleVel[2 * i] = 0.0f;
      }
      if (y < minY) {
        y = minY;
        particleVel[2 * i + 1] = 0.0f;
      }
      if (y > maxY) {
        y = maxY;
        particleVel[2 * i + 1] = 0.0f;
      }
      particlePos[2 * i] = x;
      particlePos[2 * i + 1] = y;
    }
  }

  void updateParticleDensity() {
    float n = fNumY;
    float h_ = this->h;
    float h1 = fInvSpacing;
    float h2 = 0.5f * h_;

    std::fill(particleDensity.begin(), particleDensity.end(), 0.0f);

    for (int i = 0; i < numParticles; i++) {
      float x = particlePos[2 * i];
      float y = particlePos[2 * i + 1];

      x = std::clamp(x, h_, (fNumX - 1) * h_);
      y = std::clamp(y, h_, (fNumY - 1) * h_);

      int x0 = std::floor((x - h2) * h1);
      float tx = ((x - h2) - x0 * h_) * h1;
      int x1 = std::min(x0 + 1, fNumX - 2);

      int y0 = std::floor((y - h2) * h1);
      float ty = ((y - h2) - y0 * h_) * h1;
      int y1 = std::min(y0 + 1, fNumY - 2);

      float sx = 1.0f - tx;
      float sy = 1.0f - ty;

      if (x0 < fNumX && y0 < fNumY)
        particleDensity[x0 * n + y0] += sx * sy;
      if (x1 < fNumX && y0 < fNumY)
        particleDensity[x1 * n + y0] += tx * sy;
      if (x1 < fNumX && y1 < fNumY)
        particleDensity[x1 * n + y1] += tx * ty;
      if (x0 < fNumX && y1 < fNumY)
        particleDensity[x0 * n + y1] += sx * ty;
    }

    if (particleRestDensity == 0.0f) {
      float sum = 0.0f;
      int numFluidCells = 0;

      for (int i = 0; i < fNumCells; i++) {
        if (cellType[i] == CellType::FLUID) {
          sum += particleDensity[i];
          numFluidCells++;
        }
      }

      if (numFluidCells > 0)
        particleRestDensity = sum / numFluidCells;
    }
  }

  void transferVelocities(bool toGrid, float flipRatio) {
    float n = fNumY;
    float h_ = this->h;
    float h1 = fInvSpacing;
    float h2 = 0.5f * h_;

    if (toGrid) {
      prevU = u;
      prevV = v;

      std::fill(du.begin(), du.end(), 0.0f);
      std::fill(dv.begin(), dv.end(), 0.0f);
      std::fill(u.begin(), u.end(), 0.0f);
      std::fill(v.begin(), v.end(), 0.0f);

      for (int i = 0; i < fNumCells; i++)
        cellType[i] = s[i] == 0.0f ? CellType::SOLID : CellType::AIR;

      for (int i = 0; i < numParticles; i++) {
        float x = particlePos[2 * i];
        float y = particlePos[2 * i + 1];
        int xi = std::clamp(static_cast<int>(x * h1), 0, fNumX - 1);
        int yi = std::clamp(static_cast<int>(y * h1), 0, fNumY - 1);
        int cellNr = xi * n + yi;
        if (cellType[cellNr] == CellType::AIR)
          cellType[cellNr] = CellType::FLUID;
      }
    }

    for (int component = 0; component < 2; component++) {
      float dx = component == 0 ? 0.0f : h2;
      float dy = component == 0 ? h2 : 0.0f;

      auto &f = component == 0 ? u : v;
      auto &prevF = component == 0 ? prevU : prevV;
      auto &d = component == 0 ? du : dv;

      for (int i = 0; i < numParticles; i++) {
        float x = particlePos[2 * i];
        float y = particlePos[2 * i + 1];

        x = std::clamp(x, h_, (fNumX - 1) * h_);
        y = std::clamp(y, h_, (fNumY - 1) * h_);

        int x0 = std::min(static_cast<int>((x - dx) * h1), fNumX - 2);
        float tx = ((x - dx) - x0 * h_) * h1;
        int x1 = std::min(x0 + 1, fNumX - 2);

        int y0 = std::min(static_cast<int>((y - dy) * h1), fNumY - 2);
        float ty = ((y - dy) - y0 * h_) * h1;
        int y1 = std::min(y0 + 1, fNumY - 2);

        float sx = 1.0f - tx;
        float sy = 1.0f - ty;

        float d0 = sx * sy;
        float d1 = tx * sy;
        float d2 = tx * ty;
        float d3 = sx * ty;

        int nr0 = x0 * n + y0;
        int nr1 = x1 * n + y0;
        int nr2 = x1 * n + y1;
        int nr3 = x0 * n + y1;

        if (toGrid) {
          float pv = particleVel[2 * i + component];
          f[nr0] += pv * d0;
          d[nr0] += d0;
          f[nr1] += pv * d1;
          d[nr1] += d1;
          f[nr2] += pv * d2;
          d[nr2] += d2;
          f[nr3] += pv * d3;
          d[nr3] += d3;
        } else {
          int offset = component == 0 ? n : 1;
          float valid0 = cellType[nr0] != CellType::AIR || cellType[nr0 - offset] != CellType::AIR
                             ? 1.0f
                             : 0.0f;
          float valid1 = cellType[nr1] != CellType::AIR || cellType[nr1 - offset] != CellType::AIR
                             ? 1.0f
                             : 0.0f;
          float valid2 = cellType[nr2] != CellType::AIR || cellType[nr2 - offset] != CellType::AIR
                             ? 1.0f
                             : 0.0f;
          float valid3 = cellType[nr3] != CellType::AIR || cellType[nr3 - offset] != CellType::AIR
                             ? 1.0f
                             : 0.0f;

          float d_ = valid0 * d0 + valid1 * d1 + valid2 * d2 + valid3 * d3;

          if (d_ > 0.0f) {
            float vel = particleVel[2 * i + component];
            float picV = (valid0 * d0 * f[nr0] + valid1 * d1 * f[nr1] + valid2 * d2 * f[nr2] +
                          valid3 * d3 * f[nr3]) /
                         d_;
            float corr =
                (valid0 * d0 * (f[nr0] - prevF[nr0]) + valid1 * d1 * (f[nr1] - prevF[nr1]) +
                 valid2 * d2 * (f[nr2] - prevF[nr2]) + valid3 * d3 * (f[nr3] - prevF[nr3])) /
                d_;
            float flipV = vel + corr;

            particleVel[2 * i + component] = (1.0f - flipRatio) * picV + flipRatio * flipV;
          }
        }
      }

      if (toGrid) {
        for (size_t i = 0; i < f.size(); i++) {
          if (d[i] > 0.0f)
            f[i] /= d[i];
        }

        // restore solid cells
        for (int i = 0; i < fNumX; i++) {
          for (int j = 0; j < fNumY; j++) {
            bool solid = cellType[i * n + j] == CellType::SOLID;
            if (solid || (i > 0 && cellType[(i - 1) * n + j] == CellType::SOLID))
              u[i * n + j] = prevU[i * n + j];
            if (solid || (j > 0 && cellType[i * n + j - 1] == CellType::SOLID))
              v[i * n + j] = prevV[i * n + j];
          }
        }
      }
    }
  }

  void solveIncompressibility(int numIters, float overRelaxation, bool compensateDrift = true) {
    prevU = u;
    prevV = v;

    // What stays the same in all of the rounds: which cells there are, and what each needs
    const int n = fNumY;
    fluidCells.clear();
    for (int i = 1; i < fNumX - 1; i++) {
      for (int j = 1; j < fNumY - 1; j++) {
        const int center = i * n + j;
        if (cellType[center] != CellType::FLUID)
          continue;

        // how many of its neighbors are not solid
        const float open = s[center - n] + s[center + n] + s[center - 1] + s[center + 1];
        if (open == 0.0f)
          continue;

        float compression = 0.0f;
        if (particleRestDensity > 0.0f && compensateDrift)
          compression = std::max(particleDensity[center] - particleRestDensity, 0.0f);

        fluidCells.push_back({center, open == 4.0f, overRelaxation / open, compression});
      }
    }

    for (int iter = 0; iter < numIters; iter++) {
      for (const auto &cell : fluidCells) {
        const int center = cell.index;
        const int left = center - n;
        const int right = center + n;
        const int bottom = center - 1;
        const int top = center + 1;

        const float div = u[right] - u[center] + v[top] - v[center] - cell.compression;
        const float p = -div * cell.factor;

        if (cell.allOpen) {
          u[center] -= p;
          u[right] += p;
          v[center] -= p;
          v[top] += p;
        } else {
          u[center] -= s[left] * p;
          u[right] += s[right] * p;
          v[center] -= s[bottom] * p;
          v[top] += s[top] * p;
        }
      }
    }
  }

  void updateParticleColors(float dt) {
    float h1 = fInvSpacing;
    // for each second and not for each picture, so that there is as much foam with many of them
    // as with few
    const float fade = 0.07f * dt;

    for (int i = 0; i < numParticles; i++) {
      particleColor[3 * i] = std::clamp(particleColor[3 * i] - fade, 0.0f, 1.0f);
      particleColor[3 * i + 1] = std::clamp(particleColor[3 * i + 1] - fade, 0.0f, 1.0f);
      particleColor[3 * i + 2] = std::clamp(particleColor[3 * i + 2] + fade, 0.0f, 1.0f);

      float x = particlePos[2 * i];
      float y = particlePos[2 * i + 1];
      int xi = std::clamp(static_cast<int>(x * h1), 1, fNumX - 1);
      int yi = std::clamp(static_cast<int>(y * h1), 1, fNumY - 1);
      int cellNr = xi * fNumY + yi;

      float d0 = particleRestDensity;

      if (d0 > 0.0f) {
        float relDensity = particleDensity[cellNr] / d0;
        if (relDensity < 0.7f) {
          particleColor[3 * i] = 0.8f;
          particleColor[3 * i + 1] = 0.8f;
          particleColor[3 * i + 2] = 1.0f;
        }
      }
    }
  }

  void setSciColor(int cellNr, float val, float minVal, float maxVal) {
    val = std::min(std::max(val, minVal), maxVal - 0.0001f);
    float d = maxVal - minVal;
    val = d == 0.0f ? 0.5f : (val - minVal) / d;
    float m = 0.25f;
    int num = std::floor(val / m);
    float s_ = (val - num * m) / m;
    float r = 0.0f, g = 0.0f, b = 0.0f;

    switch (num) {
    case 0:
      r = 0.0f;
      g = s_;
      b = 1.0f;
      break;
    case 1:
      r = 0.0f;
      g = 1.0f;
      b = 1.0f - s_;
      break;
    case 2:
      r = s_;
      g = 1.0f;
      b = 0.0f;
      break;
    case 3:
      r = 1.0f;
      g = 1.0f - s_;
      b = 0.0f;
      break;
    }

    cellColor[3 * cellNr] = r;
    cellColor[3 * cellNr + 1] = g;
    cellColor[3 * cellNr + 2] = b;
  }

  /// For who draws the grid. simulate() does not need them, and does not call this.
  void updateCellColors() {
    cellColor.assign(3 * fNumCells, 0.0f);

    for (int i = 0; i < fNumCells; i++) {
      if (cellType[i] == CellType::SOLID) {
        cellColor[3 * i] = 0.5f;
        cellColor[3 * i + 1] = 0.5f;
        cellColor[3 * i + 2] = 0.5f;
      } else if (cellType[i] == CellType::FLUID) {
        float d = particleDensity[i];
        if (particleRestDensity > 0.0f)
          d /= particleRestDensity;
        setSciColor(i, d, 0.0f, 2.0f);
      }
    }
  }

  void set_obstacle(float x, float y, float radius, bool reset, float dt) {
    float vx = 0.0f;
    float vy = 0.0f;

    if (!reset) {
      // If it jumps to another place, that is from one picture to the next. So without a limit
      // it would splash more with more pictures a second
      vx = std::clamp((x - prev_obstacleX) / dt, -maxObstacleSpeed, maxObstacleSpeed);
      vy = std::clamp((y - prev_obstacleY) / dt, -maxObstacleSpeed, maxObstacleSpeed);
    }

    prev_obstacleX = x;
    prev_obstacleY = y;
    float r = radius;
    int n = fNumY;
    // float cd = 1.0f / espp::fast_inv_sqrt(2) * h;

    for (int i = 1; i < fNumX - 1; i++) {
      for (int j = 1; j < fNumY - 1; j++) {
        const int center = i * n + j;

        s[center] = 1.0f;

        // NOTE: in float, as double is calculated in software on many chips
        float dx = (i + 0.5f) * h - x;
        float dy = (j + 0.5f) * h - y;

        if (dx * dx + dy * dy < r * r) {
          s[center] = 0.0f;
          // It moves the water at each of its sides, but not through the walls of the tank: what
          // is set there stays, as they are solid, and would go on when it is somewhere else
          if (i > 1)
            u[center] = vx;
          if (i < fNumX - 2)
            u[center + n] = vx;
          if (j > 1)
            v[center] = vy;
          if (j < fNumY - 2)
            v[center + 1] = vy;
        }
      }
    }

    obstacle_velX = vx;
    obstacle_velY = vy;
  }

  void simulate(float dt, float gravityX, float gravityY, float flipRatio, int numPressureIters,
                int numParticleIters, float overRelaxation, bool compensateDrift,
                bool separateParticles, float obstacleX, float obstacleY, float obstacleRadius) {
    int numSubSteps = 1;
    float sdt = dt / numSubSteps;

    for (int step = 0; step < numSubSteps; step++) {
      integrateParticles(sdt, gravityX, gravityY);
      if (separateParticles)
        pushParticlesApart(numParticleIters);
      handleParticleCollisions(obstacleX, obstacleY, obstacleRadius);
      transferVelocities(true, 0.0f); // TODO: what value here?
      updateParticleDensity();
      solveIncompressibility(numPressureIters, overRelaxation, compensateDrift);
      transferVelocities(false, flipRatio);
    }

    updateParticleColors(dt);
  }

  // Added:
  float prev_obstacleX = 0.0f;
  float prev_obstacleY = 0.0f;
  float obstacle_velX = 0.0f;
  float obstacle_velY = 0.0f;
  float maxObstacleSpeed = 1200.0f; ///< of it in each direction

  // Original:
  int fNumX, fNumY;
  float h, fInvSpacing;
  int fNumCells;
  // (They are allocated in this order)
  Data<float> u, v, s;
  Data<uint8_t> cellType;
  /// A cell with water in it, for solveIncompressibility()
  struct FluidCell {
    int index{0};
    bool allOpen{false};  ///< none of its neighbors is solid
    float factor{0};      ///< from what flows out of it to what each side has to change
    float compression{0}; ///< how much denser it is than water at rest
  };
  Data<FluidCell> fluidCells;
  int maxParticles;
  Data<float> particlePos, particleVel, particleColor;
  Data<float> particleDensity;
  Data<float> du, dv, prevU, prevV;
  float particleRestDensity, particleRadius;
  float pInvSpacing;
  int pNumX, pNumY, pNumCells;
  Data<int> numCellParticles, firstCellParticle, cellParticleIds;
  int numParticles;
  /// empty until updateCellColors()
  Data<float> cellColor;
}; // class FlipFluid
} // namespace fluid
