#include "terrain_elevation_mapping/grid_map_converter.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>

#include <sensor_msgs/point_cloud2_iterator.hpp>

#ifdef HAVE_GRID_MAP
#include <grid_map_core/GridMap.hpp>
#include <grid_map_ros/GridMapRosConverter.hpp>
#endif

namespace terrain_elevation_mapping {

terrain_nav_msgs::msg::TerrainGrid toTerrainGridMsg(
    const TerrainMap& map,
    const std::string& frame_id,
    const rclcpp::Time& stamp,
    const std::vector<std::string>& export_layers) {
  terrain_nav_msgs::msg::TerrainGrid msg;
  msg.header.frame_id = frame_id;
  msg.header.stamp = stamp;
  msg.resolution = static_cast<float>(map.resolution());
  msg.width = static_cast<uint32_t>(map.sizeX());
  msg.height = static_cast<uint32_t>(map.sizeY());
  msg.origin_x = map.centerX();
  msg.origin_y = map.centerY();

  std::vector<std::string> valid_layers;
  valid_layers.reserve(export_layers.size());
  for (const auto& name : export_layers) {
    if (map.hasLayer(name)) {
      valid_layers.push_back(name);
    }
  }
  msg.layer_names = valid_layers;

  const std::size_t cell_count =
      static_cast<std::size_t>(msg.width) * static_cast<std::size_t>(msg.height);
  msg.data.resize(valid_layers.size() * cell_count);

  std::vector<float> buf;
  for (std::size_t li = 0; li < valid_layers.size(); ++li) {
    map.copyLayerRowMajor(map.layerIndex(valid_layers[li]), buf);
    std::copy(buf.begin(), buf.end(), msg.data.begin() + static_cast<std::ptrdiff_t>(li * cell_count));
  }
  return msg;
}

std::shared_ptr<TerrainMap> fromTerrainGridMsg(const terrain_nav_msgs::msg::TerrainGrid& msg) {
  if (msg.width == 0 || msg.height == 0 || msg.resolution <= 0.0F) {
    return nullptr;
  }
  auto map = std::make_shared<TerrainMap>(
      static_cast<double>(msg.width) * static_cast<double>(msg.resolution),
      static_cast<double>(msg.height) * static_cast<double>(msg.resolution),
      static_cast<double>(msg.resolution),
      msg.layer_names);
  map->move(msg.origin_x, msg.origin_y);

  const std::size_t cell_count =
      static_cast<std::size_t>(msg.width) * static_cast<std::size_t>(msg.height);
  if (msg.data.size() < msg.layer_names.size() * cell_count) {
    return nullptr;
  }

  for (std::size_t li = 0; li < msg.layer_names.size(); ++li) {
    map->setLayerRowMajor(map->layerIndex(msg.layer_names[li]),
                          msg.data.data() + li * cell_count);
  }
  return map;
}

nav_msgs::msg::OccupancyGrid toOccupancyGridMsg(const TerrainMap& map,
                                                const std::string& frame_id,
                                                const rclcpp::Time& stamp,
                                                double cost_gamma) {
  nav_msgs::msg::OccupancyGrid grid;
  grid.header.frame_id = frame_id;
  grid.header.stamp = stamp;
  grid.info.resolution = static_cast<float>(map.resolution());
  grid.info.width = static_cast<uint32_t>(map.sizeX());
  grid.info.height = static_cast<uint32_t>(map.sizeY());
  grid.info.origin.position.x = map.centerX() - 0.5 * map.lengthX();
  grid.info.origin.position.y = map.centerY() - 0.5 * map.lengthY();
  grid.info.origin.position.z = 0.0;
  grid.info.origin.orientation.w = 1.0;

  const std::size_t n_cells =
      static_cast<std::size_t>(map.sizeX()) * static_cast<std::size_t>(map.sizeY());
  grid.data.assign(n_cells, -1);

  if (!map.hasLayer("traversability_base")) {
    return grid;
  }
  const std::size_t idx_trav = map.layerIndex("traversability_base");
  for (int gy = 0; gy < map.sizeY(); ++gy) {
    for (int gx = 0; gx < map.sizeX(); ++gx) {
      const float t = map.at(idx_trav, gx, gy);
      const std::size_t out_idx =
          static_cast<std::size_t>(gy) * static_cast<std::size_t>(map.sizeX()) +
          static_cast<std::size_t>(gx);
      if (!std::isfinite(t)) {
        grid.data[out_idx] = -1;
      } else if (t <= 0.0F) {
        grid.data[out_idx] = 100;
      } else {
        const double cost = 99.0 * std::pow(1.0 - std::clamp(static_cast<double>(t), 0.0, 1.0), cost_gamma);
        grid.data[out_idx] = static_cast<int8_t>(std::clamp(std::llround(cost), 0LL, 99LL));
      }
    }
  }
  return grid;
}

sensor_msgs::msg::PointCloud2 toColoredPointCloudMsg(const TerrainMap& map,
                                                     const std::string& frame_id,
                                                     const rclcpp::Time& stamp) {
  sensor_msgs::msg::PointCloud2 cloud;
  cloud.header.frame_id = frame_id;
  cloud.header.stamp = stamp;

  const std::size_t idx_elev = map.layerIndex("elevation");
  const bool has_trav = map.hasLayer("traversability_base");
  const std::size_t idx_trav = has_trav ? map.layerIndex("traversability_base") : 0;

  std::size_t valid_count = 0;
  for (int gy = 0; gy < map.sizeY(); ++gy) {
    for (int gx = 0; gx < map.sizeX(); ++gx) {
      if (std::isfinite(map.at(idx_elev, gx, gy))) {
        ++valid_count;
      }
    }
  }

  sensor_msgs::PointCloud2Modifier modifier(cloud);
  modifier.setPointCloud2FieldsByString(2, "xyz", "rgb");
  modifier.resize(valid_count);

  sensor_msgs::PointCloud2Iterator<float> iter_x(cloud, "x");
  sensor_msgs::PointCloud2Iterator<float> iter_y(cloud, "y");
  sensor_msgs::PointCloud2Iterator<float> iter_z(cloud, "z");
  sensor_msgs::PointCloud2Iterator<uint8_t> iter_rgb(cloud, "rgb");

  for (int gy = 0; gy < map.sizeY(); ++gy) {
    for (int gx = 0; gx < map.sizeX(); ++gx) {
      const float z = map.at(idx_elev, gx, gy);
      if (!std::isfinite(z)) {
        continue;
      }
      double wx = 0.0, wy = 0.0;
      map.gridToWorld(gx, gy, wx, wy);
      *iter_x = static_cast<float>(wx);
      *iter_y = static_cast<float>(wy);
      *iter_z = z;

      float t = has_trav ? map.at(idx_trav, gx, gy) : 0.5F;
      if (!std::isfinite(t)) {
        t = 0.5F;
      }
      t = std::clamp(t, 0.0F, 1.0F);
      const uint8_t r = static_cast<uint8_t>(std::round((1.0F - t) * 255.0F));
      const uint8_t g = static_cast<uint8_t>(std::round(t * 220.0F));
      const uint8_t b = 40;
      iter_rgb[0] = b;
      iter_rgb[1] = g;
      iter_rgb[2] = r;

      ++iter_x;
      ++iter_y;
      ++iter_z;
      ++iter_rgb;
    }
  }
  return cloud;
}

#ifdef HAVE_GRID_MAP
grid_map_msgs::msg::GridMap toGridMapMsg(const TerrainMap& map,
                                          const std::string& frame_id,
                                          const rclcpp::Time& stamp) {
  grid_map::GridMap gm(map.layerNames());
  gm.setFrameId(frame_id);
  gm.setTimestamp(stamp.nanoseconds());
  gm.setGeometry(grid_map::Length(map.lengthX(), map.lengthY()),
                 map.resolution(),
                 grid_map::Position(map.centerX(), map.centerY()));

  std::vector<float> buf;
  for (const auto& name : map.layerNames()) {
    map.copyLayerRowMajor(map.layerIndex(name), buf);
    auto& mat = gm[name];
    for (int gy = 0; gy < map.sizeY(); ++gy) {
      for (int gx = 0; gx < map.sizeX(); ++gx) {
        // grid_map convention: row 0 is +x max, col 0 is +y max
        mat(map.sizeX() - 1 - gx, map.sizeY() - 1 - gy) =
            buf[static_cast<std::size_t>(gy) * static_cast<std::size_t>(map.sizeX()) +
                static_cast<std::size_t>(gx)];
      }
    }
  }
  auto msg_ptr = grid_map::GridMapRosConverter::toMessage(gm);
  return *msg_ptr;
}
#endif

}  // namespace terrain_elevation_mapping
