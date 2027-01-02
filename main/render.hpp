#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

#include "esp-box.hpp"

/// What there is in a picture, in pixels.
struct Scene {
  struct Dot {
    int16_t x;
    int16_t y;
    uint16_t color; ///< as RGB565
  };
  std::vector<Dot> dots; ///< the particles
  int ball_x{0};
  int ball_y{0};
};

/// The largest radius of what is drawn, in pixels
static constexpr int max_disc_radius = 160;

/// Starts the task that draws and sends the pictures, on core 0.
/// @param num_dots How many there are in each Scene.
/// @param dot_radius Of the particles, in pixels, up to max_disc_radius.
/// @param ball_radius Of the ball, in pixels, up to max_disc_radius.
bool initialize_render(size_t num_dots, int dot_radius, int ball_radius);

/// The scene to fill for the next picture. Waits until there is one that is not being drawn.
Scene &next_scene();

/// Draws the scene from next_scene(), while the caller goes on.
void push_scene(Scene &scene);
