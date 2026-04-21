/*********************************************************************
 *
 * Software License Agreement (BSD License)
 *
 *  Copyright (c) 2016,
 *  TU Dortmund - Institute of Control Theory and Systems Engineering.
 *  All rights reserved.
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions
 *  are met:
 *
 *   * Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 *   * Redistributions in binary form must reproduce the above
 *     copyright notice, this list of conditions and the following
 *     disclaimer in the documentation and/or other materials provided
 *     with the distribution.
 *   * Neither the name of the institute nor the names of its
 *     contributors may be used to endorse or promote products derived
 *     from this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 *  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 *  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 *  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 *  COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 *  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 *  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 *  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 *  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 *  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 *  ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *  POSSIBILITY OF SUCH DAMAGE.
 *
 * Author: Christoph Rösmann, Otniel Rinaldo
 *********************************************************************/

#include <costmap_converter/costmap_to_polygons.h>
#include <costmap_converter/misc.h>
#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(costmap_converter::CostmapToPolygonsDBSMCCH, costmap_converter::BaseCostmapToPolygons)

namespace
{

/**
 * @brief Douglas-Peucker Algorithm for fitting lines into ordered set of points
 *
 * Douglas-Peucker Algorithm, see https://en.wikipedia.org/wiki/Ramer%E2%80%93Douglas%E2%80%93Peucker_algorithm
 *
 * @param begin iterator pointing to the begin of the range of points
 * @param end interator pointing to the end of the range of points
 * @param epsilon distance criteria for removing points if it is closer to the line segment than this
 * @param result the simplified polygon
 */
std::vector<geometry_msgs::msg::Point32> douglasPeucker(std::vector<geometry_msgs::msg::Point32>::iterator begin,
  std::vector<geometry_msgs::msg::Point32>::iterator end, double epsilon)
{
  if (std::distance(begin, end) <= 2)
  {
    return std::vector<geometry_msgs::msg::Point32>(begin, end);
  }

  // Find the point with the maximum distance from the line [begin, end)
  double dmax = std::numeric_limits<double>::lowest();
  std::vector<geometry_msgs::msg::Point32>::iterator max_dist_it;
  std::vector<geometry_msgs::msg::Point32>::iterator last = std::prev(end);
  for (auto it = std::next(begin); it != last; ++it)
  {
    double d = costmap_converter::computeSquaredDistanceToLineSegment(*it, *begin, *last);
    if (d > dmax)
    {
      max_dist_it = it;
      dmax = d;
    }
  }

  if (dmax < epsilon * epsilon)
  { // termination criterion reached, line is good enough
    std::vector<geometry_msgs::msg::Point32> result;
    result.push_back(*begin);
    result.push_back(*last);
    return result;
  }

  // Recursive calls for the two splitted parts
  auto firstLineSimplified = douglasPeucker(begin, std::next(max_dist_it), epsilon);
  auto secondLineSimplified = douglasPeucker(max_dist_it, end, epsilon);

  // Combine the two lines into one line and return the merged line.
  // Note that we have to skip the first point of the second line, as it is duplicated above.
  firstLineSimplified.insert(firstLineSimplified.end(),
    std::make_move_iterator(std::next(secondLineSimplified.begin())),
    std::make_move_iterator(secondLineSimplified.end()));
  return firstLineSimplified;
}

} // end namespace

namespace costmap_converter
{

CostmapToPolygonsDBSMCCH::CostmapToPolygonsDBSMCCH() : BaseCostmapToPolygons()
{
  costmap_ = NULL;
  // dynamic_recfg_ = NULL;
  neighbor_size_x_ = neighbor_size_y_ = -1;
  offset_x_ = offset_y_ = 0.;
  global_frame_id_ = "map"; // Default frame ID
  obstacle_marker_pub_ = nullptr;
  dbscan_obstacle_marker_pub_ = nullptr;
  polygon_marker_pub_ = nullptr;
}

CostmapToPolygonsDBSMCCH::~CostmapToPolygonsDBSMCCH()
{
//  if (dynamic_recfg_ != NULL)
//    delete dynamic_recfg_;
}

void CostmapToPolygonsDBSMCCH::initialize(rclcpp_lifecycle::LifecycleNode::SharedPtr nh)
{
    BaseCostmapToPolygons::initialize(nh);

    costmap_ = NULL;

    // Parameters (declare if missing, then read)
    if (!nh->has_parameter("cluster_max_distance")) {
      nh->declare_parameter<double>("cluster_max_distance", 1.0);
    }
    if (!nh->has_parameter("cluster_min_pts")) {
      nh->declare_parameter<int>("cluster_min_pts", 3);
    }
    if (!nh->has_parameter("cluster_max_pts")) {
      nh->declare_parameter<int>("cluster_max_pts", 30);
    }
    if (!nh->has_parameter("convex_hull_min_pt_separation")) {
      nh->declare_parameter<double>("convex_hull_min_pt_separation", 0.1);
    }
    if (!nh->has_parameter("global_frame")) {
      nh->declare_parameter<std::string>("global_frame", "map");
    }

    nh->get_parameter("cluster_max_distance", parameter_.max_distance_);
    nh->get_parameter("cluster_min_pts", parameter_.min_pts_);
    nh->get_parameter("cluster_max_pts", parameter_.max_pts_);
    nh->get_parameter("convex_hull_min_pt_separation", parameter_.min_keypoint_separation_);
    nh->get_parameter("global_frame", global_frame_id_);
    
    // Log the loaded parameters for debugging
    RCLCPP_INFO(getLogger(), "CostmapToPolygonsDBSMCCH parameters loaded: "
                              "cluster_max_distance=%.2f, cluster_min_pts=%d, cluster_max_pts=%d, "
                              "convex_hull_min_pt_separation=%.2f, global_frame=%s",
                              parameter_.max_distance_, parameter_.min_pts_, parameter_.max_pts_,
                              parameter_.min_keypoint_separation_, global_frame_id_.c_str());

    parameter_buffered_ = parameter_;
    // create publisher for visualization of the obstacles
    obstacle_marker_pub_ = nh->create_publisher<visualization_msgs::msg::Marker>("update_costmap_markers", 1);
    dbscan_obstacle_marker_pub_ = nh->create_publisher<visualization_msgs::msg::Marker>("dbscan_obstacles", 1);
    polygon_marker_pub_ = nh->create_publisher<visualization_msgs::msg::MarkerArray>("polygon_obstacles", 1);
    // publish converted obstacles continuously from the converter itself (not in TEB)
    obstacles_pub_ = nh->create_publisher<costmap_converter_msgs::msg::ObstacleArrayMsg>(
      "teb_costmap_obstacles", rclcpp::QoS(1).best_effort());

    // setup dynamic reconfigure
//    dynamic_recfg_ = new dynamic_reconfigure::Server<CostmapToPolygonsDBSMCCHConfig>(nh);
//    dynamic_reconfigure::Server<CostmapToPolygonsDBSMCCHConfig>::CallbackType cb = boost::bind(&CostmapToPolygonsDBSMCCH::reconfigureCB, this, _1, _2);
//    dynamic_recfg_->setCallback(cb);
}


void CostmapToPolygonsDBSMCCH::compute()
{
    std::vector< std::vector<KeyPoint> > clusters;
    dbScan(clusters);

    // Create new polygon container
    PolygonContainerPtr polygons(new std::vector<geometry_msgs::msg::Polygon>());


    // add convex hulls to polygon container
    for (std::size_t i = 1; i <clusters.size(); ++i) // skip first cluster, since it is just noise
    {
      polygons->push_back( geometry_msgs::msg::Polygon() );
      convexHull2(clusters[i], polygons->back() );
    }

    // add our non-cluster points to the polygon container (as single points)
    if (!clusters.empty())
    {
      for (std::size_t i=0; i < clusters.front().size(); ++i)
      {
        polygons->push_back( geometry_msgs::msg::Polygon() );
        convertPointToPolygon(clusters.front()[i], polygons->back());
      }
    }

    // replace shared polygon container
    updatePolygonContainer(polygons);

    // Publish ObstacleArrayMsg converted from polygons (for TEB planner)
    if (obstacles_pub_) {
      costmap_converter_msgs::msg::ObstacleArrayMsg msg;
      msg.header.stamp = this->now();
      msg.header.frame_id = global_frame_id_;
      msg.obstacles.reserve(polygons->size());
      for (const auto & poly : *polygons) {
        costmap_converter_msgs::msg::ObstacleMsg obst;
        obst.polygon = poly;
        msg.obstacles.push_back(obst);
      }
      obstacles_pub_->publish(msg);
    }
    
    // Publish MarkerArray for visualization in RViz (each obstacle as a separate Marker)
    if (polygon_marker_pub_) {
      visualization_msgs::msg::MarkerArray marker_array;
      marker_array.markers.reserve(polygons->size());
      
      for (size_t i = 0; i < polygons->size(); ++i) {
        const auto & poly = (*polygons)[i];
        visualization_msgs::msg::Marker marker;
        marker.header.stamp = this->now();
        marker.header.frame_id = global_frame_id_;
        marker.ns = "polygon_obstacles";
        marker.id = static_cast<int>(i);
        marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
        marker.action = visualization_msgs::msg::Marker::ADD;
        marker.lifetime = rclcpp::Duration(0, 10000000); // 10 seconds
        marker.pose.orientation.w = 1.0;
        
        // 设置Marker的尺寸（线的宽度）
        marker.scale.x = 0.05; // 线宽
        marker.scale.y = 0.0;
        marker.scale.z = 0.0;
        
    // 设置Marker的颜色和透明度 (RGBA, 取值范围 0~1)
        marker.color.r = 1.0;  // 红色
        marker.color.g = 0.0;
        marker.color.b = 0.0;
        marker.color.a = 1.0;  // 不透明
        
        // 添加多边形顶点（闭合多边形，添加第一个点到最后）
        marker.points.reserve(poly.points.size() + 1);
        for (const auto & point : poly.points) {
            geometry_msgs::msg::Point pt;
            pt.x = point.x;
            pt.y = point.y;
            pt.z = 0.0;
          marker.points.push_back(pt);
        }
        // 如果多边形未闭合，添加第一个点以闭合
        if (!poly.points.empty() && 
            (marker.points.front().x != marker.points.back().x || 
             marker.points.front().y != marker.points.back().y)) {
          marker.points.push_back(marker.points.front());
        }
        
        marker_array.markers.push_back(marker);
      }
      
      polygon_marker_pub_->publish(marker_array);
    }
    

}

void CostmapToPolygonsDBSMCCH::setCostmap2D(nav2_costmap_2d::Costmap2D *costmap)
{
    if (!costmap)
      return;

    costmap_ = costmap;
    
    // 调试信息：记录 costmap 对象指针和初始原点值
    // RCLCPP_INFO(getLogger(), 
    //   "setCostmap2D: costmap ptr=%p, initial origin=(%.2f, %.2f), size=(%zu, %zu), resolution=%.3f",
    //   static_cast<void*>(costmap_), costmap_->getOriginX(), costmap_->getOriginY(),
    //   costmap_->getSizeInCellsX(), costmap_->getSizeInCellsY(),
    //   costmap_->getResolution());

    updateCostmap2D();
}

void CostmapToPolygonsDBSMCCH::updateCostmap2D()
{
      occupied_cells_.clear();

      if (!costmap_->getMutex())
      {
        RCLCPP_ERROR(getLogger(), "Cannot update costmap since the mutex pointer is null");
        return;
      }

      // TODO: currently dynamic reconigure is not supported in ros2
      { // get a copy of our parameters from dynamic reconfigure
        std::lock_guard<std::mutex> lock(parameter_mutex_);
        parameter_ = parameter_buffered_;
      }

      std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*costmap_->getMutex());

      // allocate neighbor lookup
      int cells_x = int(costmap_->getSizeInMetersX() / parameter_.max_distance_) + 1;
      int cells_y = int(costmap_->getSizeInMetersY() / parameter_.max_distance_) + 1;

      if (cells_x != neighbor_size_x_ || cells_y != neighbor_size_y_) {
        neighbor_size_x_ = cells_x;
        neighbor_size_y_ = cells_y;
        neighbor_lookup_.resize(neighbor_size_x_ * neighbor_size_y_);
      }
      
      // 关键修复：在清空 occupied_cells_ 之前，先更新 offset
      // 这样确保所有新添加的点都使用相同的 offset
      offset_x_ = costmap_->getOriginX();
      offset_y_ = costmap_->getOriginY();
      
      // 调试信息：记录 costmap 对象信息和原点值
      // RCLCPP_WARN_THROTTLE(getLogger(), *getClock(), 5000,
      //   "updateCostmap2D: costmap ptr=%p, origin=(%.2f, %.2f), size=(%zu, %zu), resolution=%.3f",
      //   static_cast<void*>(costmap_), offset_x_, offset_y_, 
      //   costmap_->getSizeInCellsX(), costmap_->getSizeInCellsY(),
      //   costmap_->getResolution());
      
      // 清空邻居查找表
      for (auto& n : neighbor_lookup_)
        n.clear();

      // get indices of obstacle cells
      // 注意：mapToWorld() 返回的坐标是相对于 global_frame（map）的世界坐标
      // 这对于最终的障碍物多边形是正确的，但 pointToNeighborCells() 使用 offset_x_/offset_y_
      // 来计算邻居查找索引，这应该也是正确的，因为 offset 是 costmap 的原点
      
      // 获取costmap分辨率，用于fallback计算
      double resolution = costmap_->getResolution();
      bool use_fallback = false;
      size_t fallback_count = 0;
      
      // 竞态条件修复：在循环开始时记录原点值，并在循环中验证一致性
      // 如果原点在循环过程中被更新（虽然不太可能，因为我们持有锁），
      // 我们可以检测到并处理这种情况
      double initial_origin_x = offset_x_;
      double initial_origin_y = offset_y_;
      
      // 关键修复：检测 mapToWorld() 是否使用了错误的内部 origin 值
      // 如果检测到一次不匹配，对所有后续点都使用手动计算
      bool mapToWorld_broken = false;
      
      // 预先测试 mapToWorld() 是否正常工作（使用第一个障碍物点）
      // 这样可以提前发现问题，避免处理大量错误数据
      bool mapToWorld_tested = false;
      
      for(std::size_t i = 0; i < costmap_->getSizeInCellsX(); i++)
      {
        for(std::size_t j = 0; j < costmap_->getSizeInCellsY(); j++)
        {
          int value = costmap_->getCost(i,j);
          if(value >= nav2_costmap_2d::LETHAL_OBSTACLE)
          {
            // 验证原点是否在循环过程中被更新（竞态条件检测）
            double current_origin_x = costmap_->getOriginX();
            double current_origin_y = costmap_->getOriginY();
            bool origin_changed = (std::abs(current_origin_x - initial_origin_x) > 0.01 ||
                                   std::abs(current_origin_y - initial_origin_y) > 0.01);
            
            double x, y;
            
            // 如果已经检测到 mapToWorld() 有问题，直接使用手动计算
            if (mapToWorld_broken || origin_changed)
            {
              // 直接使用手动计算避免坐标错误
              x = current_origin_x + (static_cast<double>(i) + 0.5) * resolution;
              y = current_origin_y + (static_cast<double>(j) + 0.5) * resolution;
              use_fallback = true;
              fallback_count++;
              
              if (fallback_count == 1)
              {
                if (origin_changed)
                {
                  RCLCPP_WARN_THROTTLE(getLogger(), *getClock(), 5000,
                    "Costmap origin changed during conversion (race condition detected). "
                    "Initial origin: (%.2f, %.2f), Current origin: (%.2f, %.2f). "
                    "Using manual calculation to avoid coordinate errors.",
                    initial_origin_x, initial_origin_y, current_origin_x, current_origin_y);
                }
                // else
                // {
                //   RCLCPP_WARN_THROTTLE(getLogger(), *getClock(), 5000,
                //     "mapToWorld() is broken, using manual calculation for all coordinates. "
                //     "Current origin: (%.2f, %.2f)",
                //     current_origin_x, current_origin_y);
                // }
              }
            }
            else
            {
              // 尝试使用 mapToWorld()，但验证返回值
              costmap_->mapToWorld((unsigned int)i, (unsigned int)j, x, y);
              
              // 关键修复：验证 mapToWorld() 返回的坐标是否合理
              // 如果 mapToWorld() 使用的内部 origin 与 getOriginX() 不一致，
              // 会导致所有坐标都偏移到原点附近
              // 计算期望的坐标值（基于 getOriginX/Y 返回的正确值）
              double expected_x = current_origin_x + (static_cast<double>(i) + 0.5) * resolution;
              double expected_y = current_origin_y + (static_cast<double>(j) + 0.5) * resolution;
              
              // 如果 mapToWorld() 返回的坐标与期望值差异很大，说明内部 origin 值错误
              // 阈值设为 0.5m，因为即使有小的浮点误差，也不应该超过这个值
              double diff_x = std::abs(x - expected_x);
              double diff_y = std::abs(y - expected_y);
              bool coordinate_mismatch = (diff_x > 0.5 || diff_y > 0.5);
              
              // 第一次测试时，如果检测到不匹配，立即标记为 broken
              if (!mapToWorld_tested)
              {
                mapToWorld_tested = true;
                if (coordinate_mismatch)
                {
                  mapToWorld_broken = true;
                  RCLCPP_ERROR_THROTTLE(getLogger(), *getClock(), 5000,
                    "CRITICAL: mapToWorld() test failed on first obstacle! "
                    "costmap ptr=%p, cell=(%zu, %zu), "
                    "mapToWorld returned (%.2f, %.2f) but expected (%.2f, %.2f) "
                    "based on getOriginX/Y (%.2f, %.2f). "
                    "Difference: (%.2f, %.2f). "
                    "This indicates costmap internal origin_x_/origin_y_ are WRONG. "
                    "Using manual calculation for ALL coordinates.",
                    static_cast<void*>(costmap_), i, j,
                    x, y, expected_x, expected_y, current_origin_x, current_origin_y,
                    diff_x, diff_y);
                }
                // else
                // {
                //   RCLCPP_WARN_THROTTLE(getLogger(), *getClock(), 5000,
                //     "mapToWorld() test passed: cell=(%zu, %zu), "
                //     "returned (%.2f, %.2f), expected (%.2f, %.2f), diff=(%.3f, %.3f)",
                //     i, j, x, y, expected_x, expected_y, diff_x, diff_y);
                // }
              }
              
              if (coordinate_mismatch || mapToWorld_broken)
              {
                // mapToWorld() 内部使用的 origin_x_/origin_y_ 与 getOriginX()/getOriginY() 不一致
                // 这通常意味着 costmap 对象内部的 origin 值被错误地设置或未更新
                // 标记为 broken，后续所有点都使用手动计算
                if (!mapToWorld_broken)
                {
                  mapToWorld_broken = true;
                }
                use_fallback = true;
                fallback_count++;
                
                if (fallback_count <= 3)  // 只记录前几次
                {
                  RCLCPP_WARN_THROTTLE(getLogger(), *getClock(), 2000,
                    "mapToWorld() coordinate mismatch: cell=(%zu, %zu), "
                    "returned (%.2f, %.2f) vs expected (%.2f, %.2f), "
                    "origin=(%.2f, %.2f), diff=(%.2f, %.2f). Using manual calculation.",
                    i, j, x, y, expected_x, expected_y, current_origin_x, current_origin_y,
                    diff_x, diff_y);
                }
                
                // 使用正确的坐标
                x = expected_x;
                y = expected_y;
              }
            }
            
            // 检测坐标转换是否失败：如果坐标接近原点(0,0)，但costmap原点不是原点
            // 这通常意味着mapToWorld()内部使用了错误的原点值（可能是0或旧值）
            // 此时应该使用fallback：手动计算相对于map原点的坐标
            bool near_origin = (std::abs(x) < 0.1 && std::abs(y) < 0.1);
            bool origin_not_zero = (std::abs(current_origin_x) > 0.1 || std::abs(current_origin_y) > 0.1);
            
            if (near_origin && origin_not_zero && !origin_changed)
            {
              // 坐标转换失败，使用fallback：手动计算相对于map原点的坐标
              // 公式：world_x = costmap_origin_x + (cell_x + 0.5) * resolution
              // 使用我们刚刚从getOriginX/Y获取的offset值，而不是mapToWorld()内部可能错误的origin值
              double fallback_x = offset_x_ + (static_cast<double>(i) + 0.5) * resolution;
              double fallback_y = offset_y_ + (static_cast<double>(j) + 0.5) * resolution;
              
              use_fallback = true;
              fallback_count++;
              
              if (fallback_count == 1)  // 只记录第一次fallback
              {
                RCLCPP_WARN_THROTTLE(getLogger(), *getClock(), 5000,
                  "Coordinate transformation failed! Using fallback calculation. "
                  "mapToWorld returned (%.2f, %.2f) but costmap origin is (%.2f, %.2f). "
                  "Using manual calculation: (%.2f, %.2f) for cell (%zu, %zu)",
                  x, y, offset_x_, offset_y_, fallback_x, fallback_y, i, j);
              }
              
              x = fallback_x;
              y = fallback_y;
            }
            else if (near_origin && occupied_cells_.size() > 10)
            {
              // 如果确实接近原点，记录警告但不使用fallback
              RCLCPP_WARN_THROTTLE(getLogger(), *getClock(), 5000,
                "Warning: Many obstacles near origin (%.2f, %.2f). Costmap origin: (%.2f, %.2f). "
                "This may indicate a coordinate transformation issue.",
                x, y, offset_x_, offset_y_);
            }
            
            addPoint(x, y);
          }
        }
      }
      
      // 如果使用了fallback，记录统计信息
      if (use_fallback)
      {
        RCLCPP_WARN_THROTTLE(getLogger(), *getClock(), 5000,
          "Used fallback coordinate calculation for %zu obstacles. "
          "This indicates mapToWorld() may be using incorrect origin values.",
          fallback_count);
      }
      
      // 调试信息：记录第一个和最后一个障碍物的坐标
      // if (!occupied_cells_.empty())
      // {
      //   RCLCPP_WARN_THROTTLE(getLogger(), *getClock(), 2000,
      //     "Costmap converter: %zu obstacles found. First: (%.2f, %.2f), Last: (%.2f, %.2f). "
      //     "Costmap origin: (%.2f, %.2f), Size: %.2fx%.2f m",
      //     occupied_cells_.size(),
      //     occupied_cells_.front().x, occupied_cells_.front().y,
      //     occupied_cells_.back().x, occupied_cells_.back().y,
      //     offset_x_, offset_y_,
      //     costmap_->getSizeInMetersX(), costmap_->getSizeInMetersY());
      // }
      // auto marker = std::make_shared<visualization_msgs::msg::Marker>();
      // marker->header.stamp = this->now(); // 使用节点的时间
      // marker->header.frame_id = "odom";   // 非常重要！设置为您代价地图的坐标系，例如 "map" 或 "odom"

      // marker->ns = "costmap_obstacles";
      // marker->id = 0; // 因为只发布一个Marker，所以ID固定为0
      // marker->type = visualization_msgs::msg::Marker::POINTS;
      // marker->action = visualization_msgs::msg::Marker::ADD;

      // // 设置Marker的尺寸（点的宽度和高度）
      // marker->scale.x = 0.05; // 点的宽度
      // marker->scale.y = 0.05; // 点的高度
      // marker->scale.z = 0.0;  // 对于二维点，z尺度设为0

      // // 设置Marker的颜色和透明度 (RGBA, 取值范围 0~1)
      // marker->color.r = 1.0;  // 红色
      // marker->color.g = 0.0;
      // marker->color.b = 0.0;
      // marker->color.a = 1.0;  // 不透明
      // marker->points.resize(occupied_cells_.size());
      // for (size_t i = 0; i < occupied_cells_.size(); ++i) {
      //   occupied_cells_[i].toPointMsg(marker->points[i]); // 将KeyPoint转换为Point消息
      // }
      // obstacle_marker_pub_->publish(*marker);
}

void CostmapToPolygonsDBSMCCH::dbScan(std::vector< std::vector<KeyPoint> >& clusters)
{
  std::vector<bool> visited(occupied_cells_.size(), false);

  clusters.clear();

  //DB Scan Algorithm
  int cluster_id = 0; // current cluster_id
  clusters.push_back(std::vector<KeyPoint>());
  for(int i = 0; i< (int)occupied_cells_.size(); i++)
  {
    if(!visited[i]) //keypoint has not been visited before
    {
      visited[i] = true; // mark as visited
      std::vector<int> neighbors;
      regionQuery(i, neighbors); //Find neighbors around the keypoint
      if((int)neighbors.size() < parameter_.min_pts_) //If not enough neighbors are found, mark as noise
      {
        clusters[0].push_back(occupied_cells_[i]);
      }
      else
      {
        ++cluster_id; // increment current cluster_id
        clusters.push_back(std::vector<KeyPoint>());

        // Expand the cluster
        clusters[cluster_id].push_back(occupied_cells_[i]);
        for(int j = 0; j<(int)neighbors.size(); j++)
        {
          if ((int)clusters[cluster_id].size() == parameter_.max_pts_)
            break;

          if(!visited[neighbors[j]]) //keypoint has not been visited before
          {
            visited[neighbors[j]] = true;  // mark as visited
            std::vector<int> further_neighbors;
            regionQuery(neighbors[j], further_neighbors); //Find more neighbors around the new keypoint
//             if(further_neighbors.size() < min_pts_)
//             {
//               clusters[0].push_back(occupied_cells[neighbors[j]]);
//             }
//             else
            if ((int)further_neighbors.size() >= parameter_.min_pts_)
            {
              // neighbors found
              neighbors.insert(neighbors.end(), further_neighbors.begin(), further_neighbors.end());  //Add these newfound P' neighbour to P neighbour vector "nb_indeces"
              clusters[cluster_id].push_back(occupied_cells_[neighbors[j]]);
            }
          }
        }
      }
    }
  }
  // auto marker = std::make_shared<visualization_msgs::msg::Marker>();
  // marker->header.stamp = this->now(); // 使用节点的时间
  // marker->header.frame_id = "odom";   // 非常重要！设置为您代价地图的坐标系，例如 "map" 或 "odom"
  // marker->ns = "dbscan_obstacles";
  // marker->id = 0; // 因为只发布一个Marker，所以ID固定为0
  // marker->type = visualization_msgs::msg::Marker::POINTS;
  // marker->action = visualization_msgs::msg::Marker::ADD;
  // // 设置Marker的尺寸（点的宽度和高度）
  // marker->scale.x = 0.1; // 点的宽度
  // marker->scale.y = 0.1; // 点的高度
  // marker->scale.z = 0.0;  // 对于二维点，z尺度设为0
  // // 设置Marker的颜色和透明度 (RGBA, 取值范围 0~1)
  // marker->color.r = 0.0;  // 红色
  // marker->color.g = 1.0;
  // marker->color.b = 0.0;
  // marker->color.a = 1.0;  // 不透明
  // int total_points = 0;
  // for (const auto& cluster : clusters) {
  //   total_points += cluster.size();
  // }
  // marker->points.resize(total_points);
  // int index = 0;
  // for (const auto& cluster : clusters) {
  //   for (const auto& point : cluster) {
  //     point.toPointMsg(marker->points[index++]); // 将KeyPoint转换为Point消息
  //   }
  // }
  // dbscan_obstacle_marker_pub_->publish(*marker);
    
}

void CostmapToPolygonsDBSMCCH::regionQuery(int curr_index, std::vector<int>& neighbors)
{
    neighbors.clear();

    double dist_sqr_threshold = parameter_.max_distance_ * parameter_.max_distance_;
    const KeyPoint& kp = occupied_cells_[curr_index];
    int cx, cy;
    pointToNeighborCells(kp, cx,cy);

    // loop over the neighboring cells for looking up the points
    const int offsets[9][2] = {{-1, -1}, {0, -1}, {1, -1},
                               {-1,  0}, {0,  0}, {1,  0},
                               {-1,  1}, {0,  1}, {1,  1}};
    for (int i = 0; i < 9; ++i)
    {
      int idx = neighborCellsToIndex(cx + offsets[i][0], cy + offsets[i][1]);
      if (idx < 0 || idx >= int(neighbor_lookup_.size()))
        continue;
      const std::vector<int>& pointIndicesToCheck = neighbor_lookup_[idx];
      for (int point_idx : pointIndicesToCheck) {
        if (point_idx == curr_index) // point is not a neighbor to itself
          continue;
        const KeyPoint& other = occupied_cells_[point_idx];
        double dx = other.x - kp.x;
        double dy = other.y - kp.y;
        double dist_sqr = dx*dx + dy*dy;
        if (dist_sqr <= dist_sqr_threshold)
          neighbors.push_back(point_idx);
      }
    }
}

bool isXCoordinateSmaller(const CostmapToPolygonsDBSMCCH::KeyPoint& p1, const CostmapToPolygonsDBSMCCH::KeyPoint& p2)
{
  return p1.x < p2.x || (p1.x == p2.x && p1.y < p2.y);
}

void CostmapToPolygonsDBSMCCH::convexHull(std::vector<KeyPoint>& cluster, geometry_msgs::msg::Polygon& polygon)
{
    //Monotone Chain ConvexHull Algorithm source from http://www.algorithmist.com/index.php/Monotone_Chain_Convex_Hull

    int k = 0;
    int n = cluster.size();

    // sort points according to x coordinate (TODO. is it already sorted due to the map representation?)
    std::sort(cluster.begin(), cluster.end(), isXCoordinateSmaller);

    polygon.points.resize(2*n);

    // lower hull
    for (int i = 0; i < n; ++i)
    {
      while (k >= 2 && cross(polygon.points[k-2], polygon.points[k-1], cluster[i]) <= 0)
      {
        --k;
      }
      cluster[i].toPointMsg(polygon.points[k]);
      ++k;
    }

    // upper hull
    for (int i = n-2, t = k+1; i >= 0; --i)
    {
      while (k >= t && cross(polygon.points[k-2], polygon.points[k-1], cluster[i]) <= 0)
      {
        --k;
      }
      cluster[i].toPointMsg(polygon.points[k]);
      ++k;
    }


    polygon.points.resize(k); // original
    // TEST we skip the last point, since in our definition the polygon vertices do not contain the start/end vertex twice.
//     polygon.points.resize(k-1); // TODO remove last point from the algorithm above to reduce computational cost

    simplifyPolygon(polygon);
}



void CostmapToPolygonsDBSMCCH::convexHull2(std::vector<KeyPoint>& cluster, geometry_msgs::msg::Polygon& polygon)
{
    std::vector<KeyPoint>& P = cluster;
    std::vector<geometry_msgs::msg::Point32>& points = polygon.points;

    // Sort P by x and y
    std::sort(P.begin(), P.end(), isXCoordinateSmaller);

    // the output array H[] will be used as the stack
    int i;                 // array scan index

    // Get the indices of points with min x-coord and min|max y-coord
    int minmin = 0, minmax;
    double xmin = P[0].x;
    for (i = 1; i < (int)P.size(); i++)
        if (P[i].x != xmin) break;
    minmax = i - 1;
    if (minmax == (int)P.size() - 1)
    {   // degenerate case: all x-coords == xmin
        points.push_back(geometry_msgs::msg::Point32());
        P[minmin].toPointMsg(points.back());
        if (P[minmax].y != P[minmin].y) // a  nontrivial segment
        {
            points.push_back(geometry_msgs::msg::Point32());
            P[minmax].toPointMsg(points.back());
        }
        // add polygon endpoint
        points.push_back(geometry_msgs::msg::Point32());
        P[minmin].toPointMsg(points.back());
        return;
    }

    // Get the indices of points with max x-coord and min|max y-coord
    int maxmin, maxmax = (int)P.size() - 1;
    double xmax = P.back().x;
    for (i = P.size() - 2; i >= 0; i--)
        if (P[i].x != xmax) break;
    maxmin = i+1;

    // Compute the lower hull on the stack H
    // push  minmin point onto stack
    points.push_back(geometry_msgs::msg::Point32());
    P[minmin].toPointMsg(points.back());
    i = minmax;
    while (++i <= maxmin)
    {
        // the lower line joins P[minmin]  with P[maxmin]
        if (cross(P[minmin], P[maxmin], P[i]) >= 0 && i < maxmin)
            continue;           // ignore P[i] above or on the lower line

        while (points.size() > 1)         // there are at least 2 points on the stack
        {
            // test if  P[i] is left of the line at the stack top
            if (cross(points[points.size() - 2], points.back(), P[i]) > 0)
                break;         // P[i] is a new hull  vertex
            points.pop_back();         // pop top point off  stack
        }
        // push P[i] onto stack
        points.push_back(geometry_msgs::msg::Point32());
        P[i].toPointMsg(points.back());
    }

    // Next, compute the upper hull on the stack H above  the bottom hull
    if (maxmax != maxmin)      // if  distinct xmax points
    {
         // push maxmax point onto stack
         points.push_back(geometry_msgs::msg::Point32());
         P[maxmax].toPointMsg(points.back());
    }
    int bot = (int)points.size();                  // the bottom point of the upper hull stack
    i = maxmin;
    while (--i >= minmax)
    {
        // the upper line joins P[maxmax]  with P[minmax]
        if (cross( P[maxmax], P[minmax], P[i])  >= 0 && i > minmax)
            continue;           // ignore P[i] below or on the upper line

        while ((int)points.size() > bot)     // at least 2 points on the upper stack
        {
            // test if  P[i] is left of the line at the stack top
            if (cross(points[points.size() - 2], points.back(), P[i]) > 0)
                break;         // P[i] is a new hull  vertex
            points.pop_back();         // pop top point off stack
        }
        // push P[i] onto stack
        points.push_back(geometry_msgs::msg::Point32());
        P[i].toPointMsg(points.back());
    }
    if (minmax != minmin)
    {
        // push  joining endpoint onto stack
        points.push_back(geometry_msgs::msg::Point32());
        P[minmin].toPointMsg(points.back());
    }

    simplifyPolygon(polygon);
}

void CostmapToPolygonsDBSMCCH::simplifyPolygon(geometry_msgs::msg::Polygon& polygon)
{
  size_t triangleThreshold = 3;
  // check if first and last point are the same. If yes, a triangle has 4 points
  if (polygon.points.size() > 1
      && std::abs(polygon.points.front().x - polygon.points.back().x) < 1e-5
      && std::abs(polygon.points.front().y - polygon.points.back().y) < 1e-5)
  {
    triangleThreshold = 4;
  }
  if (polygon.points.size() <= triangleThreshold) // nothing to do for triangles or lines
    return;
  // TODO Reason about better start conditions for splitting lines, e.g., by
  // https://en.wikipedia.org/wiki/Rotating_calipers
  polygon.points = douglasPeucker(polygon.points.begin(), polygon.points.end(), parameter_.min_keypoint_separation_);;
}

void CostmapToPolygonsDBSMCCH::updatePolygonContainer(PolygonContainerPtr polygons)
{
  std::lock_guard<std::mutex> lock(mutex_);
  polygons_ = polygons;
}


PolygonContainerConstPtr CostmapToPolygonsDBSMCCH::getPolygons()
{
  std::lock_guard<std::mutex> lock(mutex_);
  PolygonContainerConstPtr polygons = polygons_;
  return polygons;
}

//void CostmapToPolygonsDBSMCCH::reconfigureCB(CostmapToPolygonsDBSMCCHConfig& config, uint32_t level)
//{
  //boost::mutex::scoped_lock lock(parameter_mutex_);
  //parameter_buffered_.max_distance_ = config.cluster_max_distance;
  //parameter_buffered_.min_pts_ = config.cluster_min_pts;
  //parameter_buffered_.max_pts_ = config.cluster_max_pts;
  //parameter_buffered_.min_keypoint_separation_ = config.convex_hull_min_pt_separation;
//}

}//end namespace costmap_converter


