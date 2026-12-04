#pragma once

#include <Eigen/Core>
#include <cmath>
#include <cstddef>
#include <limits>
#include <string>
#include <unordered_map>
#include <vector>

namespace terrain_elevation_mapping {

using GridMatrix = Eigen::Array<float, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>;

/// Robot-centric 2.5D multi-layer grid with O(W+H) circular-buffer shifting.
class TerrainMap {
 public:
  static constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();

  TerrainMap() = default;
  TerrainMap(double length_x_m, double length_y_m, double resolution_m,
             const std::vector<std::string>& layers = defaultLayerNames());

  static std::vector<std::string> defaultLayerNames();

  void resize(double length_x_m, double length_y_m, double resolution_m);
  std::size_t addLayer(const std::string& name, float default_value = kNaN);
  bool hasLayer(const std::string& name) const;
  std::size_t layerIndex(const std::string& name) const;

  void clearAll(float value = kNaN);
  void clearLayer(std::size_t layer_idx, float value = kNaN);
  void clearLayer(const std::string& name, float value = kNaN);

  /// Shifts the map center snapped to grid resolution without resampling existing data.
  void move(double new_center_x, double new_center_y);

  /// Applies vertical Z-drift shift to all finite cells in "elevation" and "ceiling_elevation".
  void shiftElevation(float dz_m);

  int sizeX() const { return size_x_; }
  int sizeY() const { return size_y_; }
  double resolution() const { return resolution_; }
  double lengthX() const { return length_x_; }
  double lengthY() const { return length_y_; }
  double centerX() const { return center_x_; }
  double centerY() const { return center_y_; }
  const std::vector<std::string>& layerNames() const { return layer_names_; }

  bool isInside(double world_x, double world_y) const;
  bool worldToGrid(double world_x, double world_y, int& gx, int& gy) const;
  void gridToWorld(int gx, int gy, double& world_x, double& world_y) const;

  inline int toBufferX(int gx) const {
    int bx = start_idx_x_ + gx;
    if (bx >= size_x_) bx -= size_x_;
    return bx;
  }

  inline int toBufferY(int gy) const {
    int by = start_idx_y_ + gy;
    if (by >= size_y_) by -= size_y_;
    return by;
  }

  inline float& at(std::size_t layer_idx, int gx, int gy) {
    return layers_[layer_idx](toBufferY(gy), toBufferX(gx));
  }

  inline float at(std::size_t layer_idx, int gx, int gy) const {
    return layers_[layer_idx](toBufferY(gy), toBufferX(gx));
  }

  float at(const std::string& layer, int gx, int gy) const;
  void setAt(const std::string& layer, int gx, int gy, float val);

  float sampleNearestWorld(std::size_t layer_idx, double world_x, double world_y) const;
  float sampleNearestWorld(const std::string& layer, double world_x, double world_y) const;
  float sampleBilinearWorld(std::size_t layer_idx, double world_x, double world_y) const;
  float sampleBilinearWorld(const std::string& layer, double world_x, double world_y) const;

  /// Copies a layer into a contiguous logical row-major array [gy * size_x + gx].
  void copyLayerRowMajor(std::size_t layer_idx, std::vector<float>& out) const;
  void setLayerRowMajor(std::size_t layer_idx, const float* data);

 private:
  void clearStripX(int gx_start, int gx_count);
  void clearStripY(int gy_start, int gy_count);

  double length_x_{8.0};
  double length_y_{8.0};
  double resolution_{0.04};
  int size_x_{0};
  int size_y_{0};
  double center_x_{0.0};
  double center_y_{0.0};
  int start_idx_x_{0};
  int start_idx_y_{0};

  std::vector<std::string> layer_names_;
  std::unordered_map<std::string, std::size_t> layer_map_;
  std::vector<GridMatrix> layers_;
  std::vector<float> default_values_;
};

}  // namespace terrain_elevation_mapping
