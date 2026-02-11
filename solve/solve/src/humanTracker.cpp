#include <rclcpp/rclcpp.hpp>
#include <navigation/navigation.hpp>

#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2/exceptions.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <sensor_msgs/msg/laser_scan.hpp>

#include <nav_msgs/msg/occupancy_grid.hpp>
#include <mutex>
#include <optional>

#include <atomic>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <thread>
#include <string>
#include <vector>

using namespace std::chrono_literals;

static geometry_msgs::msg::Pose::SharedPtr make_pose(double x, double y, double yaw_rad)
{
  auto p = std::make_shared<geometry_msgs::msg::Pose>();
  p->position.x = x;
  p->position.y = y;
  p->position.z = 0.0;

  tf2::Quaternion q;
  q.setRPY(0.0, 0.0, yaw_rad);
  p->orientation = tf2::toMsg(q);
  return p;
}

static std::chrono::nanoseconds secs_to_ns(double s)
{
  if (s <= 0.0) return 0ns;
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::duration<double>(s)
  );
}

static double yaw_to_face(double from_x, double from_y, double to_x, double to_y)
{
  return std::atan2(to_y - from_y, to_x - from_x);
}

struct Pt2 {
  double x;
  double y;
};

struct ClusterCandidate {
  Pt2 base;  // base_link frame center
  Pt2 map;   // map frame center
};

static inline double sq(double v) { return v * v; }

static inline double dist2(const Pt2 &a, const Pt2 &b)
{
  return sq(a.x - b.x) + sq(a.y - b.y);
}

static Pt2 cluster_center(const std::vector<Pt2> &pts, const std::vector<int> &idxs)
{
  double sx = 0.0;
  double sy = 0.0;
  for (int i : idxs) {
    sx += pts[i].x;
    sy += pts[i].y;
  }
  const double inv = 1.0 / std::max(1, static_cast<int>(idxs.size()));
  return Pt2{sx * inv, sy * inv};
}

static int count_within_radius(const std::vector<Pt2> &pts, const Pt2 &c, double r)
{
  const double r2 = r * r;
  int cnt = 0;
  for (auto &p : pts) {
    if (dist2(p, c) <= r2) cnt++;
  }
  return cnt;
}

static std::vector<std::vector<int>> build_clusters(const std::vector<Pt2> &pts, double r)
{
  std::vector<std::vector<int>> clusters;
  const double r2 = r * r;
  const int N = static_cast<int>(pts.size());
  std::vector<char> vis(N, 0);

  for (int i = 0; i < N; i++) {
    if (vis[i]) continue;
    vis[i] = 1;

    std::vector<int> q{ i };
    std::vector<int> comp{ i };

    for (size_t qi = 0; qi < q.size(); qi++) {
      const int u = q[qi];
      for (int v = 0; v < N; v++) {
        if (vis[v]) continue;
        if (dist2(pts[u], pts[v]) <= r2) {
          vis[v] = 1;
          q.push_back(v);
          comp.push_back(v);
        }
      }
    }
    clusters.push_back(std::move(comp));
  }
  return clusters;
}

struct Waypoint {
  std::string name;
  double x = 0.0;
  double y = 0.0;
  double yaw = 0.0;
  bool do_spin = false;
  double spin_rad = 0.0;
};

class HumanTrackerNav : public rclcpp::Node
{
public:
  HumanTrackerNav()
  : Node("human_tracker_nav"),
    nav_(std::make_shared<Navigator>(true /*debug*/, false /*verbose*/)),
    tf_buffer_(this->get_clock()),
    tf_listener_(tf_buffer_)
  {
    // --------------------
    // Parameters
    // --------------------

    // Nav2 init pose (tb4_warehouse defaults)
    init_x_   = this->declare_parameter<double>("init_x",   2.12);
    init_y_   = this->declare_parameter<double>("init_y",  -21.3);
    init_yaw_ = this->declare_parameter<double>("init_yaw", 1.57);

    // Humans (your values)
    h1_x_ = this->declare_parameter<double>("human1_x",  1.1122372);
    h1_y_ = this->declare_parameter<double>("human1_y", -0.9114883);

    h2_x_ = this->declare_parameter<double>("human2_x", -12.1056505);
    h2_y_ = this->declare_parameter<double>("human2_y",  15.1864386);

    h1_orig_x_ = h1_x_;
    h1_orig_y_ = h1_y_;
    h2_orig_x_ = h2_x_;
    h2_orig_y_ = h2_y_;

    // Standoff settings (0 by default so we do not shift user-provided human coordinates)
    standoff_dist_ = this->declare_parameter<double>("standoff_dist", 0.0);

    // Timing / retries
    goal_timeout_s_ = this->declare_parameter<double>("goal_timeout_s", 180.0);
    retry_count_    = this->declare_parameter<int>("retry_count", 2);
    retry_wait_s_   = this->declare_parameter<double>("retry_wait_s", 1.0);

    // Optional: “mark found” when we reach standoff (since you said no detection here)
    assume_found_on_reach_ = this->declare_parameter<bool>("assume_found_on_reach", false);

    // Optional spin for “look around”
    spin_at_humans_ = this->declare_parameter<bool>("spin_at_humans", true);
    spin_rad_       = this->declare_parameter<double>("spin_rad", 6.28);

    // Costmap topic to cache (global OR local; pick what exists in your system)
    // Common ones:
    //   /global_costmap/costmap
    //   /local_costmap/costmap
    costmap_topic_ = this->declare_parameter<std::string>("costmap_topic", "/global_costmap/costmap");

    // LaserScan params
    scan_topic_ = this->declare_parameter<std::string>("scan_topic", scan_topic_);
    scan_min_valid_m_ = this->declare_parameter<double>("scan_min_valid_m", scan_min_valid_m_);
    scan_max_valid_m_ = this->declare_parameter<double>("scan_max_valid_m", scan_max_valid_m_);

    // Detection params
    max_range_m_     = this->declare_parameter<double>("det_max_range_m", max_range_m_);
    cluster_r_m_     = this->declare_parameter<double>("det_cluster_r_m", cluster_r_m_);
    exclusion_r_m_   = this->declare_parameter<double>("det_exclusion_r_m", exclusion_r_m_);
    min_cluster_pts_ = this->declare_parameter<int>("det_min_cluster_pts", min_cluster_pts_);
    max_cluster_pts_ = this->declare_parameter<int>("det_max_cluster_pts", max_cluster_pts_);
    cluster_clear_r_m_ = this->declare_parameter<double>("det_cluster_clear_r_m", cluster_clear_r_m_);

    occ_thresh_      = this->declare_parameter<int>("det_occ_thresh", occ_thresh_);
    occ_check_r_m_   = this->declare_parameter<double>("det_occ_check_r_m", occ_check_r_m_);
    free_space_max_cost_ = this->declare_parameter<int>("det_free_space_max_cost", free_space_max_cost_);
    human_separation_m_  = this->declare_parameter<double>("det_human_separation_m", human_separation_m_);
    moved_thresh_m_      = this->declare_parameter<double>("det_moved_thresh_m", moved_thresh_m_);

    confirm_k_       = this->declare_parameter<int>("det_confirm_k", confirm_k_);
    confirm_window_  = this->declare_parameter<int>("det_confirm_window", confirm_window_);
    detection_start_mode_ = this->declare_parameter<std::string>("det_start_mode", detection_start_mode_);

    // --------------------
    // Subscribers
    // --------------------
    costmap_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
      costmap_topic_,
      rclcpp::QoS(1).reliable().durability_volatile(),
      std::bind(&HumanTrackerNav::on_costmap, this, std::placeholders::_1)
    );

    scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
      scan_topic_,
      rclcpp::QoS(rclcpp::SensorDataQoS()),
      std::bind(&HumanTrackerNav::on_scan, this, std::placeholders::_1)
    );
    RCLCPP_INFO(get_logger(), "Subscribed to scan: %s", scan_topic_.c_str());

    // --------------------
    // Exploration sweep points
    // --------------------
    const std::vector<std::pair<double,double>> explore_points = {
      {-12.76,  8.277}, {-12.76, 22.86}, {11.6, 22.16}, {11.0, 13.0},
      {-7.13164,12.5686}, {-7.77751,1.69388}, {-12.134,-22.6525},
      {-4.9056,-22.9809}, {-4.97128,5.36432}, {3.43726,5.92371},
      {2.21126,-23.4201}, {13.0259,-23.2668}, {13.1089,-17.6744},
      {11.4964,-11.7551}, {11.3242,1.54758},
    };

    for (size_t i = 0; i < explore_points.size(); ++i) {
      Waypoint w;
      w.name = "Explore " + std::to_string(i + 1);
      w.x = explore_points[i].first;
      w.y = explore_points[i].second;
      w.yaw = 0.0;        // we’ll set yaw dynamically
      w.do_spin = true;
      w.spin_rad = 3.14;  // half-turn quick scan
      explore_waypoints_.push_back(w);
    }

    RCLCPP_INFO(get_logger(), "Costmap caching enabled. Subscribed to: %s", costmap_topic_.c_str());
    detection_thread_ = std::thread([this]() { detection_loop(); });
  }

  ~HumanTrackerNav()
  {
    stop_threads_.store(true);
    if (detection_thread_.joinable()) detection_thread_.join();
  }

  void set_detection_active(bool on)
  {
    std::lock_guard<std::mutex> lock(detection_mtx_);
    detection_active_.store(on, std::memory_order_relaxed);
    if (!on) {
      human_confirmed_.store(false, std::memory_order_relaxed);
      confirm_buf_.clear();
    }
  }

  void run()
  {
    // Skip navigator initialization for detection-only mode
    // RCLCPP_INFO(get_logger(), "Setting initial pose: x=%.2f y=%.2f yaw=%.2f",
    //             init_x_, init_y_, init_yaw_);
    // nav_->SetInitialPose(make_pose(init_x_, init_y_, init_yaw_));
    //
    // RCLCPP_INFO(get_logger(), "Waiting for Nav2 active...");
    // nav_->WaitUntilNav2Active();
    // RCLCPP_INFO(get_logger(), "Nav2 active.");

    if (!wait_for_first_scan(5.0)) {
      RCLCPP_WARN(get_logger(), "No LaserScan received after 5s on %s", scan_topic_.c_str());
    }
    if (!wait_for_first_costmap(5.0)) {
      RCLCPP_WARN(get_logger(), "No costmap received after 5s on %s", costmap_topic_.c_str());
    }

    // Decide when detection should start
    const bool start_on_boot = (detection_start_mode_ == "boot");
    const bool start_after_humans = (detection_start_mode_ == "after_humans");
    if (start_on_boot) {
      set_detection_active(true);
      RCLCPP_INFO(get_logger(), "Detection active immediately (det_start_mode=boot).");
    } else {
      set_detection_active(false);
      RCLCPP_INFO(get_logger(), "Detection paused (det_start_mode=%s); will activate later if requested.",
                  detection_start_mode_.c_str());
    }

    // (Optional) quick check: do we have a costmap yet?
    {
      nav_msgs::msg::OccupancyGrid cm;
      if (get_costmap_copy(cm)) {
        RCLCPP_INFO(get_logger(), "Got initial costmap: %ux%u res=%.3f origin=(%.2f,%.2f)",
                    cm.info.width, cm.info.height, cm.info.resolution,
                    cm.info.origin.position.x, cm.info.origin.position.y);
      } else {
        RCLCPP_WARN(get_logger(), "No costmap received yet. (This is OK if it comes later.)");
      }
    }

    // Build standoff goals (face the human)
    const auto h1_goal = make_standoff_goal("Human1", h1_x_, h1_y_);
    const auto h2_goal = make_standoff_goal("Human2", h2_x_, h2_y_);

    // Step 1: go check human1 region
    go_to_waypoint(h1_goal);
    human1_checked_ = true;
    if (assume_found_on_reach_) human1_found_ = true;
    if (spin_at_humans_) spin_in_place(spin_rad_);
    
    const double min_r = compute_min_range_m();
    RCLCPP_INFO(get_logger(), "Human1 min range after spin: %.3f m (th=0.50)", min_r);

    if (!human1_move_known_) {
      if (min_r < 0.5) {
        RCLCPP_WARN(get_logger(), "Human 1 has been found in original location");
        human1_found_ = true;
        human1_move_known_ = true;
        human1_moved_ = false;
        geometry_msgs::msg::Point p;
        p.x = h1_orig_x_;
        p.y = h1_orig_y_;
        p.z = 0.0;
        human1_map_pos_ = p;
      }
      else{
        RCLCPP_WARN(get_logger(), "Human 1 has moved from original location");
        human1_found_ = false;
        human1_move_known_ = true;
        human1_moved_ = true;
        human1_map_pos_.reset();
      }
    }

    // Step 2: go check human2 region
    go_to_waypoint(h2_goal);
    human2_checked_ = true;
    if (assume_found_on_reach_) human2_found_ = true;
    if (spin_at_humans_) spin_in_place(spin_rad_);

    const double min_r2 = compute_min_range_m();
    RCLCPP_INFO(get_logger(), "Human2 min range after spin: %.3f m (th=0.50)", min_r2);
    if (!human2_move_known_) {
      if (min_r2 < 0.6) {
        RCLCPP_WARN(get_logger(), "Human 2 has been found in original location");
        human2_found_ = true;
        human2_move_known_ = true;
        human2_moved_ = false;
        geometry_msgs::msg::Point p;
        p.x = h2_orig_x_;
        p.y = h2_orig_y_;
        p.z = 0.0;
        human2_map_pos_ = p;
      }
      else{
        RCLCPP_WARN(get_logger(), "Human 2 has moved from original location");
        human2_found_ = false;
        human2_move_known_ = true;
        human2_moved_ = true;
        human2_map_pos_.reset();
      }
    }

    if (start_after_humans) {
      set_detection_active(true);
      RCLCPP_INFO(get_logger(), "Detection activated after human regions checked.");
    }

    // Explore sweep
    for (auto &wp : explore_waypoints_) {
      if (!rclcpp::ok()) break;

      wp.yaw = 0.0;
      go_to_waypoint(wp);
      if (detection_active_.load(std::memory_order_relaxed) &&
          human_confirmed_.load(std::memory_order_relaxed)) {
        RCLCPP_WARN(get_logger(), "Exploration interrupted: human detected.");
        break;
      }

      if (wp.do_spin && wp.spin_rad > 0.01) {
        spin_in_place(wp.spin_rad);
      }
    }

    log_status();
    RCLCPP_INFO(get_logger(), "Mission complete. Exiting.");
    rclcpp::shutdown();
  }

  std::shared_ptr<Navigator> get_nav_node() const { return nav_; }

private:
  // =========================
  // Costmap cache + helpers
  // =========================

  void on_costmap(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
  {
    bool first = false;
    {
      std::lock_guard<std::mutex> lock(costmap_mtx_);
      first = !have_costmap_;
      costmap_cache_ = *msg;   // copy into cache
      have_costmap_ = true;
    }
    {
      std::lock_guard<std::mutex> lk(map_mtx_);
      map_ = std::make_shared<nav_msgs::msg::OccupancyGrid>(*msg);
    }
    if (first) {
      RCLCPP_INFO(get_logger(), "Received first costmap (%ux%u, res=%.3f)",
                  msg->info.width, msg->info.height, msg->info.resolution);
    }
  }

  bool get_costmap_copy(nav_msgs::msg::OccupancyGrid &out) const
  {
    std::lock_guard<std::mutex> lock(costmap_mtx_);
    if (!have_costmap_ || !costmap_cache_.has_value()) return false;
    out = *costmap_cache_;
    return true;
  }

  bool get_map_copy(nav_msgs::msg::OccupancyGrid &out) const
  {
    std::lock_guard<std::mutex> lk(map_mtx_);
    if (!map_) return false;
    out = *map_;
    return true;
  }

  static bool world_to_map_cell(const nav_msgs::msg::OccupancyGrid &g,
                                double wx, double wy, int &mx, int &my)
  {
    const double ox = g.info.origin.position.x;
    const double oy = g.info.origin.position.y;
    const double res = g.info.resolution;

    mx = static_cast<int>(std::floor((wx - ox) / res));
    my = static_cast<int>(std::floor((wy - oy) / res));

    if (mx < 0 || my < 0) return false;
    if (mx >= static_cast<int>(g.info.width) || my >= static_cast<int>(g.info.height)) return false;
    return true;
  }

  static int8_t cost_at_world(const nav_msgs::msg::OccupancyGrid &g, double wx, double wy)
  {
    int mx, my;
    if (!world_to_map_cell(g, wx, wy, mx, my)) return -1; // out of bounds / unknown to us
    const int idx = my * static_cast<int>(g.info.width) + mx;
    return g.data[idx];
  }

  static inline double dist2(const geometry_msgs::msg::Point &a,
                             const geometry_msgs::msg::Point &b)
  {
    return sq(a.x - b.x) + sq(a.y - b.y);
  }

  // Example usage later (when you have a point in map frame):
  //   nav_msgs::msg::OccupancyGrid cm;
  //   if (get_costmap_copy(cm)) {
  //     int8_t c = cost_at_world(cm, hit_x_map, hit_y_map);
  //     if (c == 0) { /* map says free */ }
  //     else if (c > 0) { /* map/costmap says occupied */ }
  //   }

  // =========================
  // LaserScan cache + helpers
  // =========================
  void on_scan(const sensor_msgs::msg::LaserScan::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(scan_mtx_);
    const bool first = !have_scan_;
    scan_cache_ = *msg;
    have_scan_ = true;
    if (first) {
      RCLCPP_INFO(get_logger(), "Received first LaserScan: %zu ranges (topic: %s)",
                  msg->ranges.size(), scan_topic_.c_str());
    }
  }

  bool get_scan_copy(sensor_msgs::msg::LaserScan &out) const
  {
    std::lock_guard<std::mutex> lock(scan_mtx_);
    if (!have_scan_ || !scan_cache_.has_value()) return false;
    out = *scan_cache_;
    return true;
  }

  // Returns +inf if no valid reading exists
  double compute_min_range_m() const
  {
    sensor_msgs::msg::LaserScan scan;
    if (!get_scan_copy(scan)) {
      RCLCPP_WARN(get_logger(), "No LaserScan received yet; returning +inf");
      return std::numeric_limits<double>::infinity();
    }

    const double rmin = std::max<double>(scan.range_min, scan_min_valid_m_);
    const double rmax = std::min<double>(scan.range_max, scan_max_valid_m_);

    double best = std::numeric_limits<double>::infinity();

    for (const float rf : scan.ranges) {
      const double r = static_cast<double>(rf);
      if (!std::isfinite(r)) continue;
      if (r < rmin || r > rmax) continue;
      if (r < best) best = r;
    }

    return best;
  }

  bool wait_for_first_scan(double timeout_s) const
  {
    const bool use_timeout = (timeout_s > 0.0);
    const double start = this->now().seconds();
    while (rclcpp::ok()) {
      {
        std::lock_guard<std::mutex> lock(scan_mtx_);
        if (have_scan_) return true;
      }
      if (use_timeout && (this->now().seconds() - start) >= timeout_s) break;
      rclcpp::sleep_for(100ms);
    }
    return false;
  }

  bool wait_for_first_costmap(double timeout_s) const
  {
    const bool use_timeout = (timeout_s > 0.0);
    const double start = this->now().seconds();
    while (rclcpp::ok()) {
      {
        std::lock_guard<std::mutex> lock(costmap_mtx_);
        if (have_costmap_) return true;
      }
      if (use_timeout && (this->now().seconds() - start) >= timeout_s) break;
      rclcpp::sleep_for(100ms);
    }
    return false;
  }

  // =========================
  // Detection helpers
  // =========================
  bool is_free_space(const nav_msgs::msg::OccupancyGrid &map, double mx, double my) const
  {
    const int8_t occ = cost_at_world(map, mx, my);
    if (occ < 0) return false;           // out of bounds / unknown -> not free
    return occ <= free_space_max_cost_;
  }

  bool is_near_occupied_map(const nav_msgs::msg::OccupancyGrid &map, double mx, double my) const
  {
    const auto &info = map.info;
    const double res = info.resolution;
    const int W = static_cast<int>(info.width);
    const int H = static_cast<int>(info.height);
    const double ox = info.origin.position.x;
    const double oy = info.origin.position.y;

    const int cx = static_cast<int>(std::floor((mx - ox) / res));
    const int cy = static_cast<int>(std::floor((my - oy) / res));
    const int rad = static_cast<int>(std::ceil(occ_check_r_m_ / res));

    auto inb = [&](int x, int y) { return x >= 0 && y >= 0 && x < W && y < H; };

    // Count high-occupancy cells in check radius
    int high_occ_count = 0;
    for (int dy = -rad; dy <= rad; dy++) {
      for (int dx = -rad; dx <= rad; dx++) {
        const int x = cx + dx;
        const int y = cy + dy;
        if (!inb(x, y)) continue;

        // circular mask
        const double cxm = (static_cast<double>(x) + 0.5) * res + ox;
        const double cym = (static_cast<double>(y) + 0.5) * res + oy;
        if (sq(cxm - mx) + sq(cym - my) > sq(occ_check_r_m_)) continue;

        const int idx = y * W + x;
        const int8_t occ = map.data[idx];
        if (occ >= occ_thresh_) {
          high_occ_count++;
        }
      }
    }
    
    // Reject only if > 3 high-occupancy cells found (not just 1-2 noise hits)
    return high_occ_count > 3;
  }

  bool is_near_occupied_map(double mx, double my) const
  {
    nav_msgs::msg::OccupancyGrid map;
    if (!get_map_copy(map)) return false;
    return is_near_occupied_map(map, mx, my);
  }

  std::optional<ClusterCandidate> find_best_cluster(
    const sensor_msgs::msg::LaserScan &msg,
    const nav_msgs::msg::OccupancyGrid &map,
    const rclcpp::Time &stamp,
    const std::vector<geometry_msgs::msg::Point> &exclude_near)
  {
    std::vector<Pt2> pts_base;
    std::vector<Pt2> pts_map;
    pts_base.reserve(msg.ranges.size());
    pts_map.reserve(msg.ranges.size());

    const double maxr2 = sq(max_range_m_);
    const double rmin = std::max<double>(msg.range_min, scan_min_valid_m_);
    const double rmax = std::min<double>(std::min<double>(msg.range_max, scan_max_valid_m_), max_range_m_);

    int total_points = 0, valid_range = 0, valid_map = 0;
    for (size_t i = 0; i < msg.ranges.size(); i++) {
      const double r = static_cast<double>(msg.ranges[i]);
      total_points++;
      if (!std::isfinite(r)) continue;
      if (r < rmin || r > rmax) continue;
      valid_range++;

      const double a = msg.angle_min + static_cast<double>(i) * msg.angle_increment;
      Pt2 p_base{ r * std::cos(a), r * std::sin(a) };
      if (sq(p_base.x) + sq(p_base.y) > maxr2) continue;

      geometry_msgs::msg::PointStamped pb;
      pb.header.frame_id = "base_link";
      pb.header.stamp = stamp;
      pb.point.x = p_base.x;
      pb.point.y = p_base.y;
      pb.point.z = 0.0;

      try {
        auto pm = tf_buffer_.transform(pb, "map", tf2::durationFromSec(0.05));
        // Relax map filtering: allow low occupancy (humans not on map)
        // Only reject if clearly occupied (>= 70)
        const int8_t cost = cost_at_world(map, pm.point.x, pm.point.y);
        if (cost < 0) continue;  // unknown/out of bounds
        if (cost >= occ_thresh_) continue;  // solid obstacle (70+)
        if (is_near_occupied_map(map, pm.point.x, pm.point.y)) continue;

        valid_map++;
        pts_base.push_back(p_base);
        pts_map.push_back(Pt2{pm.point.x, pm.point.y});
      } catch (const tf2::TransformException &) {
        continue; // stay conservative if TF fails
      }
    }
    

    auto clusters = build_clusters(pts_base, cluster_r_m_);
    
    std::optional<ClusterCandidate> best;
    double best_r2 = std::numeric_limits<double>::infinity();

    for (auto &idxs : clusters) {
      const int sz = static_cast<int>(idxs.size());
      if (sz < min_cluster_pts_ || sz > max_cluster_pts_) continue;

      Pt2 c_base = cluster_center(pts_base, idxs);
      Pt2 c_map  = cluster_center(pts_map, idxs);

      bool skip_cluster = false;
      for (const auto &ex : exclude_near) {
        Pt2 exclude_pt{ex.x, ex.y};
        if (::dist2(exclude_pt, c_map) <= sq(human_separation_m_)) {
          skip_cluster = true;
          break;
        }
      }
      if (skip_cluster) continue;

      if (is_near_occupied_map(map, c_map.x, c_map.y)) continue;

      double r2 = sq(c_base.x) + sq(c_base.y);
      if (r2 < best_r2) {
        best_r2 = r2;
        best = ClusterCandidate{c_base, c_map};
      }
    }

    return best;
  }

  bool update_confirm_buffer(bool hit, const std::optional<geometry_msgs::msg::PointStamped> &map_pt)
  {
    std::lock_guard<std::mutex> lock(detection_mtx_);
    if (static_cast<int>(confirm_buf_.size()) >= confirm_window_) {
      confirm_buf_.erase(confirm_buf_.begin());
    }
    confirm_buf_.push_back(hit);
    if (hit && map_pt) last_candidate_map_ = *map_pt;

    int hits = 0;
    for (bool b : confirm_buf_) {
      if (b) ++hits;
    }
    return hits >= confirm_k_;
  }

  std::vector<geometry_msgs::msg::Point> current_exclusions() const
  {
    std::lock_guard<std::mutex> lock(detection_mtx_);
    std::vector<geometry_msgs::msg::Point> pts;
    if (human1_map_pos_) pts.push_back(*human1_map_pos_);
    if (human2_map_pos_) pts.push_back(*human2_map_pos_);
    return pts;
  }

  bool is_moved_from_original(double ox, double oy, const geometry_msgs::msg::Point &p) const
  {
    return sq(p.x - ox) + sq(p.y - oy) > sq(moved_thresh_m_);
  }

  void handle_confirmed_detection(const geometry_msgs::msg::PointStamped &pt_map)
  {
    bool log_h1 = false;
    bool log_h2 = false;
    bool moved_flag = false;
    bool skip_log = false;

    {
      std::lock_guard<std::mutex> lock(detection_mtx_);
      last_candidate_map_ = pt_map;

      const bool near_h1 = human1_map_pos_.has_value() &&
                           dist2(*human1_map_pos_, pt_map.point) <= sq(human_separation_m_);
      const bool near_h2 = human2_map_pos_.has_value() &&
                           dist2(*human2_map_pos_, pt_map.point) <= sq(human_separation_m_);

      if (!human1_map_pos_) {
        human1_found_ = true;
        human1_map_pos_ = pt_map.point;
        human1_moved_ = is_moved_from_original(h1_orig_x_, h1_orig_y_, pt_map.point);
        human1_move_known_ = true;
        moved_flag = human1_moved_;
        h1_x_ = pt_map.point.x;
        h1_y_ = pt_map.point.y;
        log_h1 = true;
      } else if (!human2_found_ && !near_h1) {
        human2_found_ = true;
        human2_map_pos_ = pt_map.point;
        human2_moved_ = is_moved_from_original(h2_orig_x_, h2_orig_y_, pt_map.point);
        human2_move_known_ = true;
        moved_flag = human2_moved_;
        h2_x_ = pt_map.point.x;
        h2_y_ = pt_map.point.y;
        log_h2 = true;
      } else if (near_h1 || near_h2) {
        skip_log = true; // already accounted for
      } else {
        skip_log = true;
      }
    }

    if (skip_log) return;

    if (log_h1) {
      RCLCPP_WARN(get_logger(), "Confirmed Human1 at (%.2f, %.2f)%s",
                  pt_map.point.x, pt_map.point.y,
                  moved_flag ? " (moved)" : " (original spot)");
    } else if (log_h2) {
      RCLCPP_WARN(get_logger(), "Confirmed Human2 at (%.2f, %.2f)%s",
                  pt_map.point.x, pt_map.point.y,
                  moved_flag ? " (moved)" : " (original spot)");
    }
  }

  void detection_loop()
  {
    rclcpp::Rate rate(10.0);
    while (rclcpp::ok() && !stop_threads_.load()) {
      if (!detection_active_.load(std::memory_order_relaxed)) {
        human_confirmed_.store(false, std::memory_order_relaxed);
        rate.sleep();
        continue;
      }

      sensor_msgs::msg::LaserScan scan;
      if (!get_scan_copy(scan)) {
        rate.sleep();
        continue;
      }

      nav_msgs::msg::OccupancyGrid map;
      if (!get_map_copy(map)) {
        RCLCPP_WARN_THROTTLE(get_logger(), *this->get_clock(), 3000,
                             "No costmap/costmap available; skipping detection until one arrives.");
        rate.sleep();
        continue;
      }

      const auto exclude = current_exclusions();
      auto best_cluster = find_best_cluster(scan, map, scan.header.stamp, exclude);
      std::optional<geometry_msgs::msg::PointStamped> candidate_map;

      if (best_cluster) {
        geometry_msgs::msg::PointStamped pm;
        pm.header.frame_id = "map";
        pm.header.stamp = scan.header.stamp;
        pm.point.x = best_cluster->map.x;
        pm.point.y = best_cluster->map.y;
        pm.point.z = 0.0;
        candidate_map = pm;
      }

      bool stable = false;
      if (candidate_map) {
        Pt2 cur{candidate_map->point.x, candidate_map->point.y};

        if (!last_candidate_map_xy_) {
          last_candidate_map_xy_ = cur;
          stable_hits_ = 1;
        } else {
          double d2 = ::dist2(*last_candidate_map_xy_, cur);
          if (d2 <= sq(stable_eps_m_)) {
            stable_hits_++;
          } else {
            stable_hits_ = 1;
            last_candidate_map_xy_ = cur;
          }
        }
        stable = (stable_hits_ >= stable_need_);
      } else {
        stable_hits_ = 0;
        last_candidate_map_xy_.reset();
      }

      const bool hit = candidate_map.has_value() && stable;
      const bool confirmed = update_confirm_buffer(hit, candidate_map);
      human_confirmed_.store(confirmed, std::memory_order_relaxed);

      if (confirmed && candidate_map) {
        handle_confirmed_detection(*candidate_map);
      }

      rate.sleep();
    }
  }

  // =========================
  // Navigation logic (your original)
  // =========================

  Waypoint make_standoff_goal(const std::string &name, double hx, double hy)
  {
    double gx = hx;
    double gy = hy;
    if (standoff_dist_ > 0.0) {
      gx += standoff_dist_; // optional standoff; default is 0 so positions are unchanged
    }
    double yaw = yaw_to_face(gx, gy, hx, hy);

    Waypoint w;
    w.name = name + " standoff";
    w.x = gx;
    w.y = gy;
    w.yaw = yaw;
    w.do_spin = false;
    w.spin_rad = 0.0;
    return w;
  }

  bool go_to_waypoint(const Waypoint &wp)
  {
    RCLCPP_INFO(get_logger(), "\n=== NAV: %s ===", wp.name.c_str());
    RCLCPP_INFO(get_logger(), "Goal: (%.3f, %.3f, yaw=%.3f)", wp.x, wp.y, wp.yaw);

    for (int attempt = 1; rclcpp::ok() && attempt <= (retry_count_ + 1); ++attempt) {
      RCLCPP_INFO(get_logger(), "Attempt %d/%d", attempt, retry_count_ + 1);

      if (!nav_->GoToPose(make_pose(wp.x, wp.y, wp.yaw))) {
        RCLCPP_WARN(get_logger(), "GoToPose rejected immediately.");
        rclcpp::sleep_for(secs_to_ns(retry_wait_s_));
        continue;
      }

      const auto start = this->now();

      while (rclcpp::ok() && !nav_->IsTaskComplete()) {
        const double dt = (this->now() - start).seconds();
        if (goal_timeout_s_ > 0.0 && dt > goal_timeout_s_) {
          RCLCPP_ERROR(get_logger(), "Timeout (%.1fs). Canceling task...", dt);
          nav_->CancelTask();
          break;
        }
        if (detection_active_.load(std::memory_order_relaxed) &&
            human_confirmed_.load(std::memory_order_relaxed)) {
          RCLCPP_WARN(get_logger(), "Human detected; canceling nav task to inspect.");
          nav_->CancelTask();
          break;
        }
        rclcpp::sleep_for(100ms);
      }

      const bool detection_tripped = human_confirmed_.load(std::memory_order_relaxed);
      const auto result = nav_->GetResult();
      if (detection_tripped) {
        RCLCPP_WARN(get_logger(), "Navigation interrupted by human detection.");
        return true;
      } else if (result == rclcpp_action::ResultCode::SUCCEEDED) {
        RCLCPP_INFO(get_logger(), "SUCCEEDED: %s", wp.name.c_str());
        return true;
      } else if (result == rclcpp_action::ResultCode::ABORTED) {
        RCLCPP_ERROR(get_logger(), "ABORTED: %s", wp.name.c_str());
      } else if (result == rclcpp_action::ResultCode::CANCELED) {
        RCLCPP_WARN(get_logger(), "CANCELED: %s", wp.name.c_str());
      } else {
        RCLCPP_WARN(get_logger(), "UNKNOWN RESULT (%d): %s", (int)result, wp.name.c_str());
      }

      rclcpp::sleep_for(secs_to_ns(retry_wait_s_));
    }

    RCLCPP_ERROR(get_logger(), "FAILED after retries: %s", wp.name.c_str());
    return false;
  }

  void spin_in_place(double radians)
  {
    if (radians <= 0.01) return;
    RCLCPP_INFO(get_logger(), "Spin %.2f rad...", radians);

    nav_->Spin(radians);
    while (rclcpp::ok() && !nav_->IsTaskComplete()) {
      rclcpp::sleep_for(50ms);
    }

    const auto res = nav_->GetResult();
    if (res == rclcpp_action::ResultCode::SUCCEEDED) {
      RCLCPP_INFO(get_logger(), "Spin SUCCEEDED.");
    } else {
      RCLCPP_WARN(get_logger(), "Spin finished with code=%d", (int)res);
    }
  }

  void log_status()
  {
    RCLCPP_INFO(get_logger(), "\n=== STATUS ===");
    RCLCPP_INFO(get_logger(), "Human1 checked: %s | found: %s | moved: %s",
                human1_checked_ ? "YES" : "NO",
                human1_found_ ? "YES" : "NO",
                human1_move_known_ ? (human1_moved_ ? "YES" : "NO") : "UNKNOWN");
    if (human1_map_pos_) {
      RCLCPP_INFO(get_logger(), "  Human1 detected (map): (%.2f, %.2f)",
                  human1_map_pos_->x, human1_map_pos_->y);
    }
    RCLCPP_INFO(get_logger(), "  Human1 original: (%.2f, %.2f)", h1_orig_x_, h1_orig_y_);
    RCLCPP_INFO(get_logger(), "  Human1 current:  (%.2f, %.2f)", h1_x_, h1_y_);

    RCLCPP_INFO(get_logger(), "Human2 checked: %s | found: %s | moved: %s",
                human2_checked_ ? "YES" : "NO",
                human2_found_ ? "YES" : "NO",
                human2_move_known_ ? (human2_moved_ ? "YES" : "NO") : "UNKNOWN");
    if (human2_map_pos_) {
      RCLCPP_INFO(get_logger(), "  Human2 detected (map): (%.2f, %.2f)",
                  human2_map_pos_->x, human2_map_pos_->y);
    }
    RCLCPP_INFO(get_logger(), "  Human2 original: (%.2f, %.2f)", h2_orig_x_, h2_orig_y_);
    RCLCPP_INFO(get_logger(), "  Human2 current:  (%.2f, %.2f)", h2_x_, h2_y_);

    if (last_candidate_map_) {
      RCLCPP_INFO(get_logger(), "Last detected human-like cluster (map frame): (%.2f, %.2f)",
                  last_candidate_map_->point.x, last_candidate_map_->point.y);
    } else {
      RCLCPP_INFO(get_logger(), "No confirmed human-like cluster recorded.");
    }
  }

private:
  std::shared_ptr<Navigator> nav_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;

  // Params
  double init_x_{2.12}, init_y_{-21.3}, init_yaw_{1.57};
  double h1_x_{1.0}, h1_y_{-0.91};
  double h2_x_{-12.12}, h2_y_{15.00};
  double h1_orig_x_{1.0}, h1_orig_y_{-0.91};
  double h2_orig_x_{-12.12}, h2_orig_y_{15.00};

  double standoff_dist_{0.7};

  double goal_timeout_s_{180.0};
  int retry_count_{2};
  double retry_wait_s_{1.0};

  bool assume_found_on_reach_{false};

  bool spin_at_humans_{true};
  double spin_rad_{6.28};

  // State tracking
  bool human1_checked_{false};
  bool human2_checked_{false};
  bool human1_found_{false};
  bool human2_found_{false};
  bool human1_moved_{false};
  bool human2_moved_{false};
  bool human1_move_known_{false};
  bool human2_move_known_{false};
  std::optional<geometry_msgs::msg::Point> human1_map_pos_;
  std::optional<geometry_msgs::msg::Point> human2_map_pos_;

  std::vector<Waypoint> explore_waypoints_;

  // Costmap subscription + cache
  std::string costmap_topic_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr costmap_sub_;
  mutable std::mutex costmap_mtx_;
  std::optional<nav_msgs::msg::OccupancyGrid> costmap_cache_;
  bool have_costmap_{false};

  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  mutable std::mutex scan_mtx_;
  std::optional<sensor_msgs::msg::LaserScan> scan_cache_;
  bool have_scan_{false};

  std::string scan_topic_{"/scan"};

  // Filtering params (tweak later)
  double scan_min_valid_m_{0.1};     // ignore super-close points (robot body/noise)
  double scan_max_valid_m_{10.0};     // cap; will also use msg->range_max

  // Detection params
  double max_range_m_{4.0};    // only consider points within 4m of robot
  double cluster_r_m_{0.3};    // tighter: points within 0.3m belong together (small humans)
  double exclusion_r_m_{0.8};  // “empty ring” radius
  int min_cluster_pts_{1};     // require at least 4 points (filter single hits)
  int max_cluster_pts_{15};    // allow reasonable human clusters
  double cluster_clear_r_m_{0.4}; // stricter: max 2-3 hits in tight circle

  int occ_thresh_{70};         // more aggressive: occupancy >= 70 treated as solid obstacle
  double occ_check_r_m_{0.5};  // larger check radius around cluster
  int free_space_max_cost_{50}; // relax map check: humans may have low cost < 50
  double human_separation_m_{1.2};
  double moved_thresh_m_{0.75};

  int confirm_k_{8};           // require 8/10 stable detections (lower bar for tiny clusters)
  int confirm_window_{10};
  std::vector<bool> confirm_buf_;
  std::optional<geometry_msgs::msg::PointStamped> last_candidate_map_;
  std::string detection_start_mode_{"after_humans"}; // "boot" or "after_humans"
  std::optional<Pt2> last_candidate_map_xy_;
  int stable_hits_{0};
  double stable_eps_m_{0.25};  // stability threshold (0.25m movement allowed)
  int stable_need_{3};         // need 3 consecutive stable frames (faster confirmation)

  std::atomic<bool> human_confirmed_{false};
  std::atomic<bool> stop_threads_{false};
  std::thread detection_thread_;
  mutable std::mutex detection_mtx_;
  std::atomic<bool> detection_active_{false};

  // shared map
  mutable std::mutex map_mtx_;
  nav_msgs::msg::OccupancyGrid::SharedPtr map_;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<HumanTrackerNav>();

  // Spin this node so scan/costmap callbacks run; Navigator spins itself internally.
  rclcpp::executors::MultiThreadedExecutor exec;
  exec.add_node(node);
  std::thread spin_thread([&exec]() { exec.spin(); });

  node->run();

  exec.cancel();
  if (spin_thread.joinable()) spin_thread.join();
  return 0;
}
