
#include <egocircle/ego_circle.h>
#include <map>
#include <vector>
#include <cmath>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2/LinearMath/Matrix3x3.h>

#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/transform_listener.h>
#include <message_filters/subscriber.hpp>
#include <tf2_ros/message_filter.h>
#include <nav_msgs/msg/odometry.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/filters/filter.h>
#include <tf2_sensor_msgs/tf2_sensor_msgs.hpp>
#include <deque>
#include <sensor_msgs/msg/laser_scan.hpp>

#include <type_traits>
#include <random>

namespace ego_circle
{
  
  void EgoCircularCell::insertPoint(EgoCircularPoint point, bool clearing)
  {
    float key = point.getKey();
    
    RCLCPP_DEBUG_STREAM(rclcpp::get_logger("DEFAULT_LOGGER"), "Inserting point [" << point.x << "," << point.y << "] depth_sq: " << key << ", clearing: " << clearing << ", cur_min: " << current_min_ << ", MAX_DEPTH_SQ: " << MAX_DEPTH_SQ);
    
    if(clearing && !border_)
    {
      if(key >= MAX_DEPTH_SQ)
      {
        reset();
      }
      else
      {
        if(points_.size() == 0)
        {
          points_.push_back(point);
          current_min_ = key;
        }
        else if(key < current_min_)
        {
          current_min_ = key;
          points_[0] = point;
        }
      }
      cleared_ = true;
    }
    else
    {
      if(cleared_)
      {
        if(key > current_min_)
        {
          points_.push_back(point);
        }
      }
      else
      {
        if(key < current_min_)
        {
          current_min_ = key;
        }
        if(key < MAX_DEPTH_SQ)
        {
          points_.push_back(point);
        }
      }
    }
    
    
  }
  
  void EgoCircularCell::reset()
  {
    points_.clear();
    current_min_ = MAX_DEPTH_SQ;
    cleared_ = false;
  }
  
  void EgoCircularCell::reset(float max_depth_sq)
  {
    MAX_DEPTH_SQ = max_depth_sq;
    reset();
  }
  
  void EgoCircularCell::applyTransform(SE2Transform transform)
  {
    for(auto& point : points_)
    {
      ego_circle::applyTransform(point, transform);
    }
  }
  
  void EgoCircularCell::printPoints() const
  {
    for(const auto& point : points_)
    {
      EgoCircularPoint p = point;
      RCLCPP_INFO_STREAM(rclcpp::get_logger("DEFAULT_LOGGER"), "\t\t[" << p.x << "," << p.y << "]");
    }
  }
  
  void EgoCircle::insertPoints(std::vector<EgoCircularCell>& cells, std::vector<EgoCircularPoint> points, bool clearing)
  {
    for(auto point : points)
    {
      insertPoint(cells, point, clearing);
    }
  }
  
  void EgoCircle::insertPoints(std::vector<EgoCircularPoint> points, bool clearing)
  {
    insertPoints(cells_, points, clearing);
  }
  
  void EgoCircle::insertPoints(EgoCircle& other)
  {
    for(auto point : other)
    {
      insertPoint(cells_, point, false);
    }
  }
  
  void EgoCircle::insertPoints(const sensor_msgs::msg::LaserScan& scan)
  {
    int start_ind = getIndex(scan.angle_min);
    int end_ind = getIndex(scan.angle_max);
    
    cells_[start_ind].border_ = true;
    cells_[end_ind].border_ = true;
    
    LaserScanWrapper it_scan(scan);
    
    for(auto pnt : it_scan)
    {
      if(pnt.r==pnt.r)
      {
        insertPoint(cells_, pnt, clearing_enabled_);
      }
    }
  }
  
  void EgoCircle::insertPoints(PCLPointCloud points)
  {
    for(auto point : points)
    {
      EgoCircularPoint ec_pnt(point.x, point.y);
      insertPoint(cells_, ec_pnt, clearing_enabled_);
    }
  }
  
  
  void EgoCircle::applyTransform(geometry_msgs::msg::TransformStamped transform)
  {
    rclcpp::Time start = rclcpp::Clock(RCL_SYSTEM_TIME).now();
    SE2Transform trans(transform);
    
    for(EgoCircularCell& cell : cells_)
    {
      cell.applyTransform(trans);
    }
    
    rclcpp::Time end = rclcpp::Clock(RCL_SYSTEM_TIME).now();
    
    RCLCPP_DEBUG_STREAM(rclcpp::get_logger("timing"), "Applying transform took " <<  (end - start).seconds() * 1e3 << "ms");
    
  }
  
  std::vector<float> EgoCircle::getDepths()
  {
    std::vector<float> depths(cells_.size());
    for(int i = 0; i < cells_.size(); i++)
    {
      const auto& cell = cells_[i];
      float depth = max_depth_;
      if(cell.points_.size() > 0)
      {
        depth = std::sqrt(cell.current_min_);
      }
      depths[i] = depth;
    }
    return depths;
  }
  
  int EgoCircle::getN(float depth)
  {
    return converter_.getN(depth);
  }
  
  std::vector<float> EgoCircle::inflateDepths(const std::vector<float>& depths)
  {
    std::vector<float> inflated_depths = depths; //(depths.size());
    
    std::vector<int> ns(depths.size());
    for(int i = 0; i < depths.size(); i++)
    {
      ns[i] = getN(depths[i]);
    }
    int n;
    for(int i = 0; i < depths.size(); i++)
    {
      n = ns[i];
      
      for(int j = i - n; j < i + n; j++)
      {
        int ind = (j <0) ? depths.size() + j : ((j >= depths.size()) ? j - depths.size() : j );
        inflated_depths[ind] = std::min(depths[i] -inscribed_radius_,inflated_depths[ind]);
      }
      
    }
    
    return inflated_depths;
  }
  
  void EgoCircle::printPoints() const
  {
    int id = 0;
    for(const EgoCircularCell& cell : cells_)
    {
      RCLCPP_INFO_STREAM(rclcpp::get_logger("DEFAULT_LOGGER"), "\tCell #" << id << ":");
      cell.printPoints();
      id++;
    }
  }
  
  void EgoCircle::countPoints() const
  {
    int num_points = 0;
    
    for(auto cell : cells_)
    {
      for(auto point : cell)
      {
        num_points++;
      }
    }
    
    RCLCPP_INFO_STREAM(rclcpp::get_logger("DEFAULT_LOGGER"), "Counted " << num_points << " points");
    
  }
  
  
  
  EgoCircle::iterator EgoCircle::begin()
  {
    for(int i = 0; i < cells_.size(); i++)
    {
      if(cells_[i].points_.size() > 0)
      {
        return EgoCircle::iterator(*this,i,cells_[i].points_.begin());
      }
    }
    return end();
  }
  
  EgoCircle::iterator EgoCircle::end()
  {
    return EgoCircle::iterator(*this,cells_.size()-1,cells_.back().points_.end());
  }
  
  void EgoCircle::reset()
  {
    for(EgoCircularCell& cell : cells_)
    {
      cell.reset();
    }
  }
  
  void EgoCircle::reset(float max_depth)
  {
    max_depth_ = max_depth;
    float max_depth_sq = max_depth*max_depth;
    
    for(EgoCircularCell& cell : cells_)
    {
      cell.reset(max_depth_sq);
    }
  }
  
  std_msgs::msg::ColorRGBA getConfidenceColor(float confidence, float max_conf)
  {
    
    confidence = std::min(confidence, max_conf);
    
    float fH = (1.0 - (confidence / max_conf)) * 240;
    float fS = 1.0;
    float fV = .5;
    
    float fC = fV * fS; // Chroma
    float fHPrime = fmod(fH / 60.0, 6);
    float fX = fC * (1 - fabs(fmod(fHPrime, 2) - 1));
    float fM = fV - fC;
    
    float fB, fR, fG;
    
    if(0 <= fHPrime && fHPrime < 1) {
      fR = fC;
      fG = fX;
      fB = 0;
    } else if(1 <= fHPrime && fHPrime < 2) {
      fR = fX;
      fG = fC;
      fB = 0;
    } else if(2 <= fHPrime && fHPrime < 3) {
      fR = 0;
      fG = fC;
      fB = fX;
    } else if(3 <= fHPrime && fHPrime < 4) {
      fR = 0;
      fG = fX;
      fB = fC;
    } else if(4 <= fHPrime && fHPrime < 5) {
      fR = fX;
      fG = 0;
      fB = fC;
    } else if(5 <= fHPrime && fHPrime < 6) {
      fR = fC;
      fG = 0;
      fB = fX;
    } else {
      fR = 0;
      fG = 0;
      fB = 0;
    }
    
    fR += fM;
    fG += fM;
    fB += fM;
    
    std_msgs::msg::ColorRGBA color;
    color.a = 1.0;
    color.r = fR;
    color.b = fB;
    color.g = fG;
    
    return color;
  }
  
  
  
  EgoCircleROS::EgoCircleROS(rclcpp::Node::SharedPtr node):
    // node_(nh),
    // tf_buffer_(node_->get_clock()),
    // tf_listener_(tf_buffer_),
    ego_circle_(512),
    old_ego_circle_(512)
  {
    node_ = node;
    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(node_->get_clock());
    auto timer_interface = std::make_shared<tf2_ros::CreateTimerROS>(node_->get_node_base_interface(),
                                                                      node_->get_node_timers_interface());
    tf_buffer_->setCreateTimerInterface(timer_interface);
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
  }
  
  bool EgoCircleROS::init()
  {
    int odom_queue_size = 5;
    std::string odom_topic = "odom";
    std::string pointcloud_topic = "pointcloud";
    std::string laserscan_topic = "scan";
    std::string base_frame_id = "base_link";
    std::string odom_frame_id = "odom";

    base_frame_id_ = node_->declare_parameter("base_frame_id", base_frame_id);
    odom_frame_id_ = node_->declare_parameter("odom_frame_id", odom_frame_id);
    max_depth_ = node_->declare_parameter("max_depth", 5.0);

    pc_tf_filter_ = std::make_shared<PC_TF_Filter>(pc_subscriber_, *tf_buffer_, odom_frame_id_, odom_queue_size, node_); //NOTE: this is the correct form for any message but an odometry message
    pc_tf_filter_->registerCallback(std::bind(&EgoCircleROS::pointcloudCB, this, std::placeholders::_1));

    pc_tf_filter_->setTolerance(rclcpp::Duration(0, 10000000));
    
    ego_circle_.clearing_enabled_ = true;

    ls_tf_filter_ = std::make_shared<LS_TF_Filter>(ls_subscriber_, *tf_buffer_, odom_frame_id_, odom_queue_size, node_); //NOTE: this is the correct form for any message but an odometry message
    ls_tf_filter_->registerCallback(std::bind(&EgoCircleROS::laserscanCB, this, std::placeholders::_1));
    ls_tf_filter_->setTolerance(rclcpp::Duration(0, 10000000));
    
    ls_subscriber_.subscribe(node_, laserscan_topic);
    
    pc_subscriber_.subscribe(node_, pointcloud_topic);
    
    vis_pub_ = node_->create_publisher<visualization_msgs::msg::Marker>("vis",5);
    scan_pub_ = node_->create_publisher<sensor_msgs::msg::LaserScan>("point_scan",5);
    inflated_scan_pub_ = node_->create_publisher<sensor_msgs::msg::LaserScan>("inflated_point_scan",5);

    parameter_event_handler_ = std::make_shared<rclcpp::ParameterEventHandler>(node_);

    parameter_event_handler_->add_parameter_callback("max_depth",
            std::bind(&EgoCircleROS::reconfigureCB, this, std::placeholders::_1));

    // Funny: init always succeeds unless it crashes
    return true;
  }
  
  void EgoCircleROS::reconfigureCB(const rclcpp::Parameter& param)
  {
    max_depth_ = param.as_double();
    RCLCPP_INFO_STREAM(node_->get_logger(), "ReconfigureCB: MaxDepth=" << max_depth_);
  }
  
  void EgoCircleROS::publishPoints()
  {
    if(vis_pub_->get_subscription_count()>0)
    {
      visualization_msgs::msg::Marker msg = getVisualizationMsg();
      vis_pub_->publish(msg);
    }
    
  }
  
  void EgoCircleROS::odomCB(const nav_msgs::msg::Odometry::ConstSharedPtr& odom_msg)
  {
    std_msgs::msg::Header header = odom_msg->header;
    header.frame_id = odom_msg->child_frame_id;
    
    update(header);
  }
  
  void EgoCircleROS::prep()
  {
    RCLCPP_DEBUG_STREAM(node_->get_logger(), "pre-swap: ego_circle_.max_depth_: " << ego_circle_.max_depth_ << ", old_ego_circle_.max_depth_: " << old_ego_circle_.max_depth_);
    swap(ego_circle_, old_ego_circle_);
    RCLCPP_DEBUG_STREAM(node_->get_logger(), "post-swap: ego_circle_.max_depth_: " << ego_circle_.max_depth_ << ", old_ego_circle_.max_depth_: " << old_ego_circle_.max_depth_);
    
    {
      if(ego_circle_.max_depth_ == max_depth_)
      {
        ego_circle_.reset();
      }
      else
      {
        RCLCPP_INFO_STREAM(node_->get_logger(), "Setting new egocircle max depth to " << max_depth_);
        ego_circle_.reset(max_depth_);
      }
      
    }
    
    RCLCPP_DEBUG_STREAM(node_->get_logger(), "post-reset: ego_circle_.max_depth_: " << ego_circle_.max_depth_ << ", old_ego_circle_.max_depth_: " << old_ego_circle_.max_depth_);
    
    
  }
  
  void EgoCircleROS::pointcloudCB(const sensor_msgs::msg::PointCloud2::ConstSharedPtr& pointcloud_msg)
  {
    rclcpp::Time starttime = rclcpp::Clock(RCL_SYSTEM_TIME).now();
    
    prep();
    
    std_msgs::msg::Header header = pointcloud_msg->header;
    header.frame_id = base_frame_id_;
    
    try 
    {
      geometry_msgs::msg::TransformStamped transformStamped;
      transformStamped = tf_buffer_->lookupTransform(base_frame_id_, header.stamp, pointcloud_msg->header.frame_id, header.stamp,
                                                    odom_frame_id_); 
      
      sensor_msgs::msg::PointCloud2 transformed_cloud;
      
      tf2::doTransform(*pointcloud_msg, transformed_cloud, transformStamped);
      
      PCLPointCloud::Ptr cloud (new PCLPointCloud);
      
      pcl::fromROSMsg(transformed_cloud, *cloud);
      
      PCLPointCloud::Ptr new_cloud(new PCLPointCloud);
      std::vector<int> mapping;
      pcl::removeNaNFromPointCloud(*cloud, *new_cloud, mapping);
      
      
      
      ego_circle_.insertPoints(*new_cloud);
    }
    catch (tf2::TransformException &ex) 
    {
      RCLCPP_WARN_STREAM(rclcpp::get_logger("DEFAULT_LOGGER"), "Problem finding transform:\n" <<ex.what());
    }
    
    update(header);
    
    RCLCPP_DEBUG_STREAM(rclcpp::get_logger("timing"), "Point insertion and update took " <<  (rclcpp::Clock(RCL_SYSTEM_TIME).now() - starttime).seconds() * 1e3 << "ms");
    
    
  }
  
  
  void EgoCircleROS::laserscanCB(const sensor_msgs::msg::LaserScan::ConstSharedPtr& scan)
  {
    if(scan)
    {
      rclcpp::Time starttime = rclcpp::Clock(RCL_SYSTEM_TIME).now();
      
      prep();
      
      std_msgs::msg::Header header = scan->header;
      RCLCPP_DEBUG_STREAM(rclcpp::get_logger("DEFAULT_LOGGER"), "Now adding laser scan");
      
      RCLCPP_DEBUG_STREAM(rclcpp::get_logger("DEFAULT_LOGGER"), "ego_circle_.max_depth_: " << ego_circle_.max_depth_ << ", old_ego_circle_.max_depth_: " << old_ego_circle_.max_depth_);
      
      ego_circle_.insertPoints(*scan);
      
      update(header);
      
      RCLCPP_DEBUG_STREAM(rclcpp::get_logger("timing"), "Point insertion and update took " <<  (rclcpp::Clock(RCL_SYSTEM_TIME).now() - starttime).seconds() * 1e3 << "ms");
      
    }
    else
    {
      RCLCPP_WARN(rclcpp::get_logger("DEFAULT_LOGGER"), "Attempting to insert points from empty LaserScan message!");
    }
  }
  
  visualization_msgs::msg::Marker EgoCircleROS::getVisualizationMsg()
  {
    float scale = .02;
    
    visualization_msgs::msg::Marker marker;
    marker.header = old_header_;
    marker.type = visualization_msgs::msg::Marker::POINTS;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.ns = "all";
    marker.scale.x = scale;
    marker.scale.y = scale;
    marker.scale.z = scale;
    
    int num_cells = ego_circle_.cells_.size();
    
    
    for( EgoCircle::iterator it = ego_circle_.begin(); it != ego_circle_.end(); ++it)
    {
      EgoCircularPoint point = *it;
      geometry_msgs::msg::Point point_msg;
      point_msg.x = point.x;
      point_msg.y = point.y;
      point_msg.z = 0;
      
      int cell_id = it.getCell();
      std_msgs::msg::ColorRGBA color = getConfidenceColor(cell_id, num_cells);
      
      marker.points.push_back(point_msg);
      marker.colors.push_back(color);
    }
    
    rclcpp::Clock clock;
    RCLCPP_INFO_STREAM_THROTTLE(node_->get_logger(), clock, 1, "Total # points= " << marker.points.size());
    RCLCPP_DEBUG_STREAM(node_->get_logger(), "Publishing " << marker.points.size() << " points");
    
    return marker;
  }
  
  void EgoCircleROS::publishDepthScans()
  {
    bool publish_scans = scan_pub_->get_subscription_count()>0;
    bool publish_inflated_scans = inflated_scan_pub_->get_subscription_count()>0;
    
    if(publish_scans || publish_inflated_scans)
    {
      std::vector<float> depths = ego_circle_.getDepths();
      
      sensor_msgs::msg::LaserScan scan;
      scan.header = old_header_;
      scan.angle_min= -std::acos(-1);
      scan.angle_max= std::acos(-1);
      scan.angle_increment = 1/ego_circle_.indexer_.scale;
      scan.ranges = depths;
      scan.range_min = 0;
      scan.range_max = ego_circle_.max_depth_ + OFFSET;  //TODO: make this .01 and see if still visible. Or even get rid of the increase so that only actual points are shown; maybe make it a parameter
      
      if(publish_scans)
      {
        scan_pub_->publish(scan);
      }
      
      if(publish_inflated_scans)
      {
        scan.ranges = ego_circle_.inflateDepths(depths);
        
        inflated_scan_pub_->publish(scan);
      }
    }
  }
  
  bool EgoCircleROS::update(std_msgs::msg::Header new_header)
  {
    bool success = true;
    
    if(old_header_.stamp.sec > 0)
    {
      success = update(old_header_, new_header);
    }
    
    old_header_ = new_header;
    
    if(success)
    {
      publishPoints();
      publishDepthScans();
    }
    return success;
  }
  
  
  bool EgoCircleROS::update(std_msgs::msg::Header old_header, std_msgs::msg::Header new_header)
  {
    try
    {
      RCLCPP_DEBUG(rclcpp::get_logger("DEFAULT_LOGGER"), "Getting Transformation details");
      geometry_msgs::msg::TransformStamped trans = tf_buffer_->lookupTransform(new_header.frame_id, new_header.stamp,
                                                                         old_header.frame_id, old_header.stamp,
                                                                         odom_frame_id_); 
      old_ego_circle_.applyTransform(trans);
      RCLCPP_DEBUG_STREAM(rclcpp::get_logger("DEFAULT_LOGGER"), "Now inserting transformed old points into new egocircle");
      ego_circle_.insertPoints(old_ego_circle_);
    }
    catch (tf2::TransformException &ex) 
    {
      RCLCPP_WARN_STREAM(rclcpp::get_logger("DEFAULT_LOGGER"), "Problem finding transform:\n" <<ex.what());
      return false;
    }
    return true;
  }
  
  
  std::vector<EgoCircularPoint> makePoints(int num)
  {
    std::random_device rd;
    std::mt19937 gen(rd());
    
    RCLCPP_INFO_STREAM(rclcpp::get_logger("DEFAULT_LOGGER"), "Making " << num << " points");
    std::vector<EgoCircularPoint> points;
    
    for(int i = 0; i < num; i++)
    {
      float d = std::generate_canonical<double,10>(gen);
      float angle = 6.0 /num * i;
      float x = std::sin(angle)*d;
      float y = std::cos(angle)*d;
      EgoCircularPoint point(x,y);
      points.push_back(point);
    }
    return points;
  }
  
}

