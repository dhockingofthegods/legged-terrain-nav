#include "terrain_elevation_mapping/terrain_map.hpp"

#include <algorithm>
#include <stdexcept>

namespace terrain_elevation_mapping {

std::vector<std::string> TerrainMap::defaultLayerNames() {
  return {
      "elevation",
      "ceiling_elevation",
      "variance",
      "normal_x",
      "normal_y",
      "normal_z",
      "slope",
      "roughness",
      "step_height",
      "cliff_margin",
      "traversability_base",
      "foothold_score",
      "upper_hit_count",
      "ray_clear_count",
  };
}

TerrainMap::TerrainMap(double length_x_m, double length_y_m, double resolution_m,
                       const std::vector<std::string>& layers) {
  resize(length_x_m, length_y_m, resolution_m);
  for (const auto& name : layers) {
    const float init_val =
        (name == "upper_hit_count" || name == "ray_clear_count") ? 0.0F : kNaN;
    addLayer(name, init_val);
  }
}

void TerrainMap::resize(double length_x_m, double length_y_m, double resolution_m) {
  if (resolution_m <= 0.0 || length_x_m <= 0.0 || length_y_m <= 0.0) {
    throw std::invalid_argument("TerrainMap dimensions and resolution must be positive");
  }
  resolution_ = resolution_m;
  size_x_ = std::max(1, static_cast<int>(std::round(length_x_m / resolution_)));
  size_y_ = std::max(1, static_cast<int>(std::round(length_y_m / resolution_)));
  length_x_ = size_x_ * resolution_;
  length_y_ = size_y_ * resolution_;
  start_idx_x_ = 0;
  start_idx_y_ = 0;
  for (std::size_t i = 0; i < layers_.size(); ++i) {
    layers_[i].resize(size_y_, size_x_);
    layers_[i].setConstant(default_values_[i]);
  }
}

std::size_t TerrainMap::addLayer(const std::string& name, float default_value) {
  auto it = layer_map_.find(name);
  if (it != layer_map_.end()) {
    return it->second;
  }
  const std::size_t idx = layers_.size();
  layer_names_.push_back(name);
  layer_map_[name] = idx;
  default_values_.push_back(default_value);
  layers_.emplace_back(size_y_, size_x_);
  layers_.back().setConstant(default_value);
  return idx;
}

bool TerrainMap::hasLayer(const std::string& name) const {
  return layer_map_.find(name) != layer_map_.end();
}

std::size_t TerrainMap::layerIndex(const std::string& name) const {
  auto it = layer_map_.find(name);
  if (it == layer_map_.end()) {
    throw std::out_of_range("TerrainMap layer not found: " + name);
  }
  return it->second;
}

void TerrainMap::clearAll(float value) {
  for (std::size_t i = 0; i < layers_.size(); ++i) {
    if (layer_names_[i] == "upper_hit_count" || layer_names_[i] == "ray_clear_count") {
      layers_[i].setConstant(0.0F);
    } else {
      layers_[i].setConstant(value);
    }
  }
}

void TerrainMap::clearLayer(std::size_t layer_idx, float value) {
  layers_[layer_idx].setConstant(value);
}

void TerrainMap::clearLayer(const std::string& name, float value) {
  clearLayer(layerIndex(name), value);
}

void TerrainMap::clearStripX(int gx_start, int gx_count) {
  for (int dx = 0; dx < gx_count; ++dx) {
    const int bx = toBufferX(gx_start + dx);
    for (std::size_t l = 0; l < layers_.size(); ++l) {
      layers_[l].col(bx).setConstant(default_values_[l]);
    }
  }
}

void TerrainMap::clearStripY(int gy_start, int gy_count) {
  for (int dy = 0; dy < gy_count; ++dy) {
    const int by = toBufferY(gy_start + dy);
    for (std::size_t l = 0; l < layers_.size(); ++l) {
      layers_[l].row(by).setConstant(default_values_[l]);
    }
  }
}

void TerrainMap::move(double new_center_x, double new_center_y) {
  const long long dx_cells = std::llround((new_center_x - center_x_) / resolution_);
  const long long dy_cells = std::llround((new_center_y - center_y_) / resolution_);
  if (dx_cells == 0 && dy_cells == 0) {
    return;
  }

  center_x_ += static_cast<double>(dx_cells) * resolution_;
  center_y_ += static_cast<double>(dy_cells) * resolution_;

  if (std::abs(dx_cells) >= size_x_ || std::abs(dy_cells) >= size_y_) {
    start_idx_x_ = 0;
    start_idx_y_ = 0;
    for (std::size_t l = 0; l < layers_.size(); ++l) {
      layers_[l].setConstant(default_values_[l]);
    }
    return;
  }

  const int dx = static_cast<int>(dx_cells);
  const int dy = static_cast<int>(dy_cells);

  if (dx != 0) {
    start_idx_x_ = ((start_idx_x_ + dx) % size_x_ + size_x_) % size_x_;
    if (dx > 0) {
      clearStripX(size_x_ - dx, dx);
    } else {
      clearStripX(0, -dx);
    }
  }

  if (dy != 0) {
    start_idx_y_ = ((start_idx_y_ + dy) % size_y_ + size_y_) % size_y_;
    if (dy > 0) {
      clearStripY(size_y_ - dy, dy);
    } else {
      clearStripY(0, -dy);
    }
  }
}

void TerrainMap::shiftElevation(float dz_m) {
  if (std::abs(dz_m) < 1.0e-7F) {
    return;
  }
  const char* kShiftLayers[] = {"elevation", "ceiling_elevation"};
  for (const char* name : kShiftLayers) {
    if (!hasLayer(name)) {
      continue;
    }
    auto& mat = layers_[layerIndex(name)];
    for (int r = 0; r < size_y_; ++r) {
      for (int c = 0; c < size_x_; ++c) {
        float& val = mat(r, c);
        if (std::isfinite(val)) {
          val += dz_m;
        }
      }
    }
  }
}

bool TerrainMap::isInside(double world_x, double world_y) const {
  const double half_x = 0.5 * length_x_;
  const double half_y = 0.5 * length_y_;
  return (world_x >= center_x_ - half_x && world_x < center_x_ + half_x &&
          world_y >= center_y_ - half_y && world_y < center_y_ + half_y);
}

bool TerrainMap::worldToGrid(double world_x, double world_y, int& gx, int& gy) const {
  const double min_x = center_x_ - 0.5 * length_x_;
  const double min_y = center_y_ - 0.5 * length_y_;
  gx = static_cast<int>(std::floor((world_x - min_x) / resolution_));
  gy = static_cast<int>(std::floor((world_y - min_y) / resolution_));
  return gx >= 0 && gx < size_x_ && gy >= 0 && gy < size_y_;
}

void TerrainMap::gridToWorld(int gx, int gy, double& world_x, double& world_y) const {
  const double min_x = center_x_ - 0.5 * length_x_;
  const double min_y = center_y_ - 0.5 * length_y_;
  world_x = min_x + (static_cast<double>(gx) + 0.5) * resolution_;
  world_y = min_y + (static_cast<double>(gy) + 0.5) * resolution_;
}

float TerrainMap::at(const std::string& layer, int gx, int gy) const {
  return at(layerIndex(layer), gx, gy);
}

void TerrainMap::setAt(const std::string& layer, int gx, int gy, float val) {
  at(layerIndex(layer), gx, gy) = val;
}

float TerrainMap::sampleNearestWorld(std::size_t layer_idx, double world_x, double world_y) const {
  int gx = 0;
  int gy = 0;
  if (!worldToGrid(world_x, world_y, gx, gy)) {
    return kNaN;
  }
  return at(layer_idx, gx, gy);
}

float TerrainMap::sampleNearestWorld(const std::string& layer, double world_x,
                                     double world_y) const {
  return sampleNearestWorld(layerIndex(layer), world_x, world_y);
}

float TerrainMap::sampleBilinearWorld(std::size_t layer_idx, double world_x, double world_y) const {
  const double min_x = center_x_ - 0.5 * length_x_;
  const double min_y = center_y_ - 0.5 * length_y_;
  const double fx = (world_x - min_x) / resolution_ - 0.5;
  const double fy = (world_y - min_y) / resolution_ - 0.5;
  const int gx0 = static_cast<int>(std::floor(fx));
  const int gy0 = static_cast<int>(std::floor(fy));

  if (gx0 < 0 || gy0 < 0 || gx0 + 1 >= size_x_ || gy0 + 1 >= size_y_) {
    return sampleNearestWorld(layer_idx, world_x, world_y);
  }

  const float v00 = at(layer_idx, gx0, gy0);
  const float v10 = at(layer_idx, gx0 + 1, gy0);
  const float v01 = at(layer_idx, gx0, gy0 + 1);
  const float v11 = at(layer_idx, gx0 + 1, gy0 + 1);

  if (!std::isfinite(v00) || !std::isfinite(v10) || !std::isfinite(v01) || !std::isfinite(v11)) {
    return sampleNearestWorld(layer_idx, world_x, world_y);
  }

  const float tx = static_cast<float>(fx - gx0);
  const float ty = static_cast<float>(fy - gy0);
  const float v0 = v00 + tx * (v10 - v00);
  const float v1 = v01 + tx * (v11 - v01);
  return v0 + ty * (v1 - v0);
}

float TerrainMap::sampleBilinearWorld(const std::string& layer, double world_x,
                                      double world_y) const {
  return sampleBilinearWorld(layerIndex(layer), world_x, world_y);
}

void TerrainMap::copyLayerRowMajor(std::size_t layer_idx, std::vector<float>& out) const {
  out.resize(static_cast<std::size_t>(size_x_) * static_cast<std::size_t>(size_y_));
  const auto& mat = layers_[layer_idx];
  for (int gy = 0; gy < size_y_; ++gy) {
    const int by = toBufferY(gy);
    float* dst = out.data() + static_cast<std::size_t>(gy) * static_cast<std::size_t>(size_x_);
    if (start_idx_x_ == 0) {
      std::copy_n(&mat(by, 0), size_x_, dst);
    } else {
      const int first_chunk = size_x_ - start_idx_x_;
      std::copy_n(&mat(by, start_idx_x_), first_chunk, dst);
      std::copy_n(&mat(by, 0), start_idx_x_, dst + first_chunk);
    }
  }
}

void TerrainMap::setLayerRowMajor(std::size_t layer_idx, const float* data) {
  auto& mat = layers_[layer_idx];
  for (int gy = 0; gy < size_y_; ++gy) {
    const int by = toBufferY(gy);
    const float* src = data + static_cast<std::size_t>(gy) * static_cast<std::size_t>(size_x_);
    if (start_idx_x_ == 0) {
      std::copy_n(src, size_x_, &mat(by, 0));
    } else {
      const int first_chunk = size_x_ - start_idx_x_;
      std::copy_n(src, first_chunk, &mat(by, start_idx_x_));
      std::copy_n(src + first_chunk, start_idx_x_, &mat(by, 0));
    }
  }
}

}  // namespace terrain_elevation_mapping
