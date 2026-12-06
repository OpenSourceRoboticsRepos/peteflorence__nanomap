// Replication stub: the NanoMap core only needs pcl::PointCloud<pcl::PointXYZ>.
// The real header comes from ROS (pcl_conversions); NanoMap's own README says the
// core has no ROS dependency, so this stub replaces it for a ROS-free build.
#pragma once
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
// The ROS header used to drag these in transitively; upstream sources rely on it
// (pose_manager.h uses std::deque without including <deque>).
#include <deque>
#include <memory>
#include <vector>
#include <limits>
