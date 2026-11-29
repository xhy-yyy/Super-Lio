
#ifndef VOXEL_GRID_CLOSEST_H
#define VOXEL_GRID_CLOSEST_H


#include <pcl/point_cloud.h>
#include <Eigen/Core>

#include "tsl/robin_hood.h"


namespace LI2Sup {


template<typename PointType>
class VoxelGridClosest {
private:
  using Point = PointType;
  using PointCloud = pcl::PointCloud<Point>;
  using CloudPtr = typename PointCloud::Ptr;

  CloudPtr cloud_;
  float voxel_size_ = 0.5f;
  float inv_voxel_size_ = 2.0f;
  robin_hood::unordered_flat_map<std::size_t, std::size_t> voxel_map_;

  std::vector<Point, Eigen::aligned_allocator<Point>> points_;
  std::vector<float> dist2_;
  struct Centroid {
    Eigen::Vector4d sum;
    unsigned count;
  };
  std::vector<Centroid, Eigen::aligned_allocator<Centroid>> centroids_;
  bool use_centroid_ = false;
  const Eigen::Vector3i offset_ = Eigen::Vector3i(1000, 1000, 1000);

public:
  VoxelGridClosest() {
    dist2_.reserve(10000);
    points_.reserve(10000);
    voxel_map_.reserve(10000);
  }

  void setLeafSize(float lx) {
    voxel_size_ = lx;
    inv_voxel_size_ = 1.0f / lx;
  }

  void setInputCloud(const CloudPtr& cloud) {
    cloud_ = cloud;
  }

  void setUseCentroid(bool enabled) {
    use_centroid_ = enabled;
  }

  void filter(CloudPtr& output) {
    voxel_map_.clear();
    dist2_.clear();
    points_.clear();
    centroids_.clear();

    for (const auto& pt : cloud_->points) {
      const Eigen::Vector3f pf = pt.getVector3fMap();
      const Eigen::Array3f grid = (pf * inv_voxel_size_).array();
      Eigen::Vector3i idx = use_centroid_ ? Eigen::Vector3i(grid.floor().cast<int>())
                                         : Eigen::Vector3i(grid.round().cast<int>());
      const float d2 = use_centroid_ ? 0.0f : (pf - voxel_size_ * idx.cast<float>()).squaredNorm();

      idx += offset_; // Avoid negative indices
      const std::size_t key = ((std::size_t(idx[2])) << 30) | 
                              ((std::size_t(idx[1])) << 15) | 
                              ( std::size_t(idx[0]));

      auto it = voxel_map_.find(key);
      if (it == voxel_map_.end()) {
        voxel_map_.emplace(key, points_.size());
        points_.push_back(pt);
        if (use_centroid_) {
          centroids_.push_back({Eigen::Vector4d(pt.x, pt.y, pt.z, pt.intensity), 1});
        } else {
          dist2_.push_back(d2);
        }
      } else if (use_centroid_) {
        auto& centroid = centroids_[it->second];
        centroid.sum += Eigen::Vector4d(pt.x, pt.y, pt.z, pt.intensity);
        ++centroid.count;
      } else if (d2 < dist2_[it->second]) {
        points_[it->second] = pt;
        dist2_[it->second] = d2;
      }
    }

    if (use_centroid_) {
      for (std::size_t i = 0; i < points_.size(); ++i) {
        const Eigen::Vector4d mean = centroids_[i].sum / centroids_[i].count;
        points_[i].getVector3fMap() = mean.head<3>().cast<float>();
        points_[i].intensity = static_cast<float>(mean.w());
      }
    }

    output->points.swap(points_);
    output->width = output->points.size();
    output->height = 1;
    output->is_dense = true;
    output->header = cloud_->header;
  }
};

}
#endif // VOXEL_GRID_CLOSEST_H
