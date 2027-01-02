#include "render.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <memory>
#include <span>

#include <esp_heap_caps.h>

#include "dirty_regions.hpp"
#include "task.hpp"

using namespace espp;

static espp::Logger logger({.tag = "render", .level = espp::Logger::Verbosity::WARN});
static std::unique_ptr<espp::Task> video_task;

static constexpr int display_width = EspBox::lcd_width();
static constexpr int display_height = EspBox::lcd_height();

// The picture is drawn in strips, in the fast internal memory. While one is on its way to the
// display the next one is drawn into the other buffer.
static constexpr int strip_height = 40;
static constexpr size_t strip_pixels = display_width * strip_height;
static std::array<uint16_t *, 2> strip_buffers{};

// finds what has changed since the last picture, so that only that is sent
static std::unique_ptr<espp::DirtyRegions> dirty_regions;

// one is filled for the next picture while the other one is drawn
static std::array<Scene, 2> scenes;
static QueueHandle_t free_scenes = nullptr;
static QueueHandle_t full_scenes = nullptr;

/// A filled circle: how far each of its columns goes up and down from the middle
class Disc {
public:
  static constexpr int max_radius = max_disc_radius;

  void set_radius(int radius) {
    radius_ = std::clamp(radius, 0, max_radius);
    for (int x = -radius_; x < radius_; x++) {
      heights_[x + radius_] = static_cast<uint8_t>(std::sqrt(radius_ * radius_ - x * x));
    }
  }

  /// Draws what there is of it in the strip that begins at line top
  void draw(int cx, int cy, uint16_t color, int top, uint16_t *strip) const {
    const int bottom = std::min(top + strip_height, display_height);
    if (cy + radius_ <= top || cy - radius_ >= bottom) {
      return;
    }
    const int x0 = std::max(cx - radius_, 0);
    const int x1 = std::min(cx + radius_, display_width);
    for (int x = x0; x < x1; x++) {
      const int height = heights_[x - cx + radius_];
      const int y0 = std::max(cy - height, top);
      const int y1 = std::min(cy + height, bottom);
      for (int y = y0; y < y1; y++) {
        strip[(y - top) * display_width + x] = color;
      }
    }
  }

private:
  int radius_{0};
  std::array<uint8_t, 2 * max_radius> heights_{};
};
static Disc dot;
static Disc ball;

static bool video_task_callback(std::mutex &m, std::condition_variable &cv, bool &task_notified) {
  Scene *scene = nullptr;
  if (xQueueReceive(full_scenes, &scene, portMAX_DELAY) != pdTRUE) {
    return false;
  }

  static auto &box = EspBox::get();
  static const uint16_t white = lv_color_to_u16(lv_color_make(255, 255, 255));
  static size_t next_buffer = 0; // goes on from one picture to the next
  for (size_t strip = 0; strip < dirty_regions->strips(); strip++) {
    uint16_t *buffer = strip_buffers[next_buffer];
    const int top = static_cast<int>(strip) * strip_height;
    memset(buffer, 0, strip_pixels * sizeof(uint16_t));
    ball.draw(scene->ball_x, scene->ball_y, white, top, buffer);
    for (const auto &d : scene->dots) {
      dot.draw(d.x, d.y, d.color, top, buffer);
    }
    const auto regions = dirty_regions->take(strip, std::span(buffer, strip_pixels));
    for (const auto &region : regions) {
      // this waits for what was sent before, and returns while this is still on its way
      box.write_lcd_lines(region.x, region.y, region.x + region.width - 1,
                          region.y + region.height - 1, region.bytes(), 0);
    }
    // so this buffer is free again only if nothing of it is sent
    if (!regions.empty()) {
      next_buffer ^= 1;
    }
  }

  xQueueSend(free_scenes, &scene, portMAX_DELAY);
  return false;
}

bool initialize_render(size_t num_dots, int dot_radius, int ball_radius) {
  if (video_task) {
    logger.error("render is already initialized!");
    return false;
  }
  if (std::max(dot_radius, ball_radius) > max_disc_radius) {
    logger.error("the particles and the ball can have a radius of {} pixels at most!",
                 max_disc_radius);
    return false;
  }

  for (auto &buffer : strip_buffers) {
    buffer = static_cast<uint16_t *>(heap_caps_aligned_alloc(16, strip_pixels * sizeof(uint16_t),
                                                             MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL));
    if (!buffer) {
      logger.error("no memory for the strips!");
      return false;
    }
  }
  dirty_regions = std::make_unique<espp::DirtyRegions>(espp::DirtyRegions::Config{
      .width = display_width,
      .height = display_height,
      .strip_height = strip_height,
      .swap_bytes = true,
  });
  dot.set_radius(dot_radius);
  ball.set_radius(ball_radius);

  free_scenes = xQueueCreate(scenes.size(), sizeof(Scene *));
  full_scenes = xQueueCreate(scenes.size(), sizeof(Scene *));
  if (!free_scenes || !full_scenes || !dirty_regions->is_valid()) {
    logger.error("could not initialize render!");
    return false;
  }
  for (auto &scene : scenes) {
    scene.dots.resize(num_dots);
    Scene *pointer = &scene;
    xQueueSend(free_scenes, &pointer, 0);
  }

  using namespace std::placeholders;
  video_task = espp::Task::make_unique({
      .callback = std::bind(video_task_callback, _1, _2, _3),
      .task_config =
          {.name = "video task", .stack_size_bytes = 6 * 1024, .priority = 20, .core_id = 0},
  });
  return video_task->start();
}

Scene &next_scene() {
  Scene *scene = nullptr;
  xQueueReceive(free_scenes, &scene, portMAX_DELAY);
  return *scene;
}

void push_scene(Scene &scene) {
  Scene *pointer = &scene;
  xQueueSend(full_scenes, &pointer, portMAX_DELAY);
}
