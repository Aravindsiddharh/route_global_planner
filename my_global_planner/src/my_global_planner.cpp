// my_global_planner_plugin.cpp
// Nav2 GlobalPlanner plugin version of your original MyGlobalPlanner.

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <nav_msgs/msg/path.hpp>

#include <nav2_core/global_planner.hpp>
#include <pluginlib/class_list_macros.hpp>

#include <unordered_map>
#include <unordered_set>
#include <vector>
#include <queue>
#include <string>
#include <limits>
#include <cmath>
#include <utility>
#include <optional>
#include <algorithm>

namespace my_global_planner
{

using visualization_msgs::msg::MarkerArray;
using visualization_msgs::msg::Marker;
using geometry_msgs::msg::PoseStamped;
using nav_msgs::msg::Path;

class Graph {
public:
  std::unordered_map<std::string, std::pair<double,double>> pos;
  std::unordered_map<std::string, std::vector<std::pair<std::string,double>>> adj;

  Graph() = default;
  Graph(const Graph& other) = default;

  void clear() {
    pos.clear();
    adj.clear();
  }

  bool has_node(const std::string& id) const {
    return pos.find(id) != pos.end();
  }

  void add_node(const std::string& id, const std::pair<double,double>& p) {
    pos[id] = p;
    (void)adj[id];
  }

  void add_edge(const std::string& a, const std::string& b, double w) {
    (void)adj[a];
    (void)adj[b];
    adj[a].push_back({b, w});
    adj[b].push_back({a, w});
  }

  size_t number_of_nodes() const { return pos.size(); }
  size_t number_of_edges() const {
    size_t sum = 0;
    for (auto const & kv : adj) sum += kv.second.size();
    return sum / 2;
  }

  std::vector<std::string> shortest_path(const std::string& src, const std::string& dst) const {
    struct QN { double d; std::string id; };
    struct Cmp { bool operator()(const QN& a, const QN& b) const { return a.d > b.d; } };
    std::priority_queue<QN, std::vector<QN>, Cmp> pq;

    std::unordered_map<std::string, double> dist;
    std::unordered_map<std::string, std::string> prev;

    for (auto const & kv : pos) dist[kv.first] = std::numeric_limits<double>::infinity();

    if (!has_node(src) || !has_node(dst)) return {};

    dist[src] = 0.0;
    pq.push({0.0, src});

    while (!pq.empty()) {
      auto top = pq.top(); pq.pop();
      double d = top.d;
      std::string u = top.id;
      if (d > dist[u]) continue;
      if (u == dst) break;

      auto it = adj.find(u);
      if (it == adj.end()) continue;
      for (const auto & vw : it->second) {
        const auto & v = vw.first;
        double w = vw.second;
        double nd = d + w;
        if (nd < dist[v]) {
          dist[v] = nd;
          prev[v] = u;
          pq.push({nd, v});
        }
      }
    }

    if (!std::isfinite(dist[dst])) return {};

    std::vector<std::string> path;
    for (std::string at = dst; ; ) {
      path.push_back(at);
      auto it = prev.find(at);
      if (it == prev.end()) break;
      at = it->second;
    }
    std::reverse(path.begin(), path.end());
    return path;
  }
};

class MyGlobalPlanner : public nav2_core::GlobalPlanner
{
public:
  MyGlobalPlanner() = default;

  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf, //unused here, keep for interface
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
  {
    (void)tf;
    (void)costmap_ros;
    node_ = parent.lock();
    name_ = name; 
    if (!node_) {
      throw std::runtime_error("MyGlobalPlanner: failed to lock parent node in configure()");
    }

    name_ = std::move(name);

    // parameter with fallback default
    node_->declare_parameter(name_ + ".node_match_threshold", 0.30);
    node_->get_parameter(name_ + ".node_match_threshold", node_match_threshold);

    // Subscribe to /route_graph to build/update the graph
    route_sub_ = node_->create_subscription<MarkerArray>(
      "/robot1/route_graph", rclcpp::SensorDataQoS(),
      std::bind(&MyGlobalPlanner::marker_array_callback, this, std::placeholders::_1));

    RCLCPP_INFO(node_->get_logger(), "MyGlobalPlanner configured (node_match_threshold=%.3f)", node_match_threshold);
  }

  void cleanup() override {
    // clear data and reset subscription
    nodes.clear();
    edges.clear();
    G.clear();
    route_sub_.reset();
  }

  void activate() override {
    RCLCPP_INFO(node_->get_logger(), "MyGlobalPlanner activated");
  }

  void deactivate() override {
    RCLCPP_INFO(node_->get_logger(), "MyGlobalPlanner deactivated");
  }

  nav_msgs::msg::Path createPlan(
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal) override
  {
    // Convert inputs to simple 2D points
    std::pair<double,double> start_pt{start.pose.position.x, start.pose.position.y};
    std::pair<double,double> goal_pt{goal.pose.position.x, goal.pose.position.y};

    if (nodes.empty()) {
      RCLCPP_WARN(node_->get_logger(), "No graph nodes available; cannot plan");
      // return empty path but set headers for consistency
      nav_msgs::msg::Path empty_path;
      empty_path.header.stamp = node_->now();
      empty_path.header.frame_id = start.header.frame_id;
      return empty_path;
    }

    Graph temp_graph = G; // copy for temporary nodes

    // --- Start handling (match node or project) ---
    std::string start_id = find_closest_node(start_pt);
    bool start_is_temp = false;
    std::pair<double,double> start_proj{0.0, 0.0};
    std::pair<std::string,std::string> start_edge;

    if (start_id.empty()) {
      auto [edge, proj, dist] = find_nearest_edge(start_pt);
      if (edge.first.empty() && edge.second.empty()) {
        RCLCPP_WARN(node_->get_logger(), "No start node/edge found near start pose");
        nav_msgs::msg::Path p; p.header.stamp = node_->now(); p.header.frame_id = start.header.frame_id; return p;
      }
      if (dist > 2.0) {
        RCLCPP_WARN(node_->get_logger(), "Start pose too far from graph (%.3f m)", dist);
        nav_msgs::msg::Path p; p.header.stamp = node_->now(); p.header.frame_id = start.header.frame_id; return p;
      }
      auto chosen = choose_endpoint_for_projection(proj, edge, std::optional<std::pair<double,double>>(goal_pt));
      start_id = "temp_start";
      start_is_temp = true;
      start_proj = proj;
      start_edge = edge;

      temp_graph.add_node(start_id, proj);
      double w = euclidean_distance(proj, nodes.at(chosen.first));
       temp_graph.add_edge(start_id, chosen.first, w);
      // Connect to **both edge endpoints**
      temp_graph.add_edge(start_id, edge.first, euclidean_distance(proj, nodes.at(edge.first)));
      temp_graph.add_edge(start_id, edge.second, euclidean_distance(proj, nodes.at(edge.second)));

      RCLCPP_INFO(node_->get_logger(), "Connecting temp_start to %s and %s", edge.first.c_str(), edge.second.c_str());
      //RCLCPP_INFO(node_->get_logger(), "Start projected and connected to node %s", chosen.first.c_str());
     // RCLCPP_INFO(node_->get_logger(), "Connecting temp_goal to %s with distance %.3f", chosen.first.c_str(), w);
    }

    // --- Goal handling ---
    std::string goal_node = find_closest_node(goal_pt);
    bool goal_is_temp = false;
    std::pair<double,double> goal_proj{0.0, 0.0};
    std::pair<std::string,std::string> goal_edge;

    if (goal_node.empty()) {
      auto [edge, proj, dist] = find_nearest_edge(goal_pt);
      if (edge.first.empty() && edge.second.empty()) {
        RCLCPP_WARN(node_->get_logger(), "No goal node/edge found near goal pose");
        nav_msgs::msg::Path p; p.header.stamp = node_->now(); p.header.frame_id = start.header.frame_id; return p;
      }
      if (dist > 2.0) {
        RCLCPP_WARN(node_->get_logger(), "Goal pose too far from graph (%.3f m)", dist);
        nav_msgs::msg::Path p; p.header.stamp = node_->now(); p.header.frame_id = start.header.frame_id; return p;
      }
      auto chosen = choose_endpoint_for_projection(proj, edge, std::optional<std::pair<double,double>>(start_pt));
      goal_node = "temp_goal";
      goal_is_temp = true;
      goal_proj = proj;
      goal_edge = edge;

      temp_graph.add_node(goal_node, proj);
      double w = euclidean_distance(proj, nodes.at(chosen.first));
      temp_graph.add_edge(goal_node, chosen.first, w);

      // Connect to **both edge endpoints**
      temp_graph.add_edge(goal_node, edge.first, euclidean_distance(proj, nodes.at(edge.first)));
      temp_graph.add_edge(goal_node, edge.second, euclidean_distance(proj, nodes.at(edge.second)));

      RCLCPP_INFO(node_->get_logger(), "Connecting temp_goal to %s and %s", edge.first.c_str(), edge.second.c_str());


      //RCLCPP_INFO(node_->get_logger(), "Goal projected and connected to node %s", chosen.first.c_str());
    }

    // Special-case: both on same edge -> return direct segment along that edge
    if (start_is_temp && goal_is_temp &&
        !start_edge.first.empty() && !goal_edge.first.empty() &&
        start_edge == goal_edge)
    {
      auto [same, start_before_goal] = same_edge_and_ordered(start_edge, start_proj, goal_proj);
      if (same) {
        RCLCPP_INFO(node_->get_logger(), "Start and goal project to same edge - returning direct segment");
        Path path_msg;
        path_msg.header.stamp = node_->now();
        path_msg.header.frame_id = start.header.frame_id;

        // actual start pose first
        PoseStamped sp = start;
        sp.header = path_msg.header;
        path_msg.poses.push_back(sp);

        const auto& n1 = start_edge.first;
        const auto& n2 = start_edge.second;
        const auto& p1 = nodes.at(n1);
        const auto& p2 = nodes.at(n2);

        auto t_along_point = [&](const std::pair<double,double>& p) -> double {
          double sx = p1.first, sy = p1.second;
          double ex = p2.first, ey = p2.second;
          double dx = ex - sx, dy = ey - sy;
          double denom = dx*dx + dy*dy;
          if (denom == 0.0) return 0.0;
          return ((p.first - sx)*dx + (p.second - sy)*dy) / denom;
        };

        double t_s = t_along_point(start_proj);
        double t_g = t_along_point(goal_proj);

        std::vector<std::pair<double,double>> ordered_samples;
        if (start_before_goal) {
          ordered_samples.push_back(start_proj);
          if (0.0 >= t_s && 0.0 <= t_g) ordered_samples.push_back(p1);
          if (1.0 >= t_s && 1.0 <= t_g) ordered_samples.push_back(p2);
          ordered_samples.push_back(goal_proj);
        } else {
          ordered_samples.push_back(start_proj);
          if (1.0 >= t_g && 1.0 <= t_s) ordered_samples.push_back(p2);
          if (0.0 >= t_g && 0.0 <= t_s) ordered_samples.push_back(p1);
          ordered_samples.push_back(goal_proj);
        }

        for (const auto & sample : ordered_samples) {
          PoseStamped ps;
          ps.header = path_msg.header;
          ps.pose.position.x = sample.first;
          ps.pose.position.y = sample.second;
          ps.pose.orientation.w = 1.0;
          path_msg.poses.push_back(ps);
        }

        // append final actual goal pose
        PoseStamped gp = goal;
        gp.header = path_msg.header;
        path_msg.poses.push_back(gp);

        return path_msg;
      }
    }

    // Normal Dijkstra on temp_graph
    auto path_nodes = temp_graph.shortest_path(start_id, goal_node);
    if (path_nodes.empty()) {
      RCLCPP_WARN(node_->get_logger(), "No path found between start and goal nodes");
      nav_msgs::msg::Path p; p.header.stamp = node_->now(); p.header.frame_id = start.header.frame_id; return p;
    }
    // --- debug print ---
    RCLCPP_INFO(node_->get_logger(), "Shortest path nodes (%zu):", path_nodes.size());
    for (const auto & n : path_nodes) {
      RCLCPP_INFO(node_->get_logger(), "  %s", n.c_str());
    }

    return publish_path_and_return(path_nodes, temp_graph, start, goal, 0.05);
  }

private:
  // ----- internal storage -----
  rclcpp_lifecycle::LifecycleNode::SharedPtr node_;
  std::string name_;
  double node_match_threshold = 0.30;

  std::unordered_map<std::string, std::pair<double,double>> nodes;  // node_id -> (x,y)
  std::vector<std::pair<std::string,std::string>> edges;            // (start_id, end_id)
  Graph G;

  rclcpp::Subscription<MarkerArray>::SharedPtr route_sub_;

  // ----- helpers -----
  static double euclidean_distance(const std::pair<double,double>& a,
                                   const std::pair<double,double>& b) {
    double dx = a.first - b.first;
    double dy = a.second - b.second;
    return std::sqrt(dx*dx + dy*dy);
  }

  static std::pair<double, std::pair<double,double>>
  point_line_segment_distance(const std::pair<double,double>& p,
                              const std::pair<double,double>& s,
                              const std::pair<double,double>& e) {
    double px = p.first, py = p.second;
    double x1 = s.first, y1 = s.second;
    double x2 = e.first, y2 = e.second;

    double dx = x2 - x1;
    double dy = y2 - y1;
    if (dx == 0.0 && dy == 0.0) {
      return { euclidean_distance(p, s), s };
    }

    double t = ((px - x1)*dx + (py - y1)*dy) / (dx*dx + dy*dy);
    if (t < 0.0) t = 0.0;
    else if (t > 1.0) t = 1.0;
    double proj_x = x1 + t*dx;
    double proj_y = y1 + t*dy;
    double d = euclidean_distance(p, {proj_x, proj_y});
    return { d, {proj_x, proj_y} };
  }

  std::pair<std::string,std::string>
  choose_endpoint_for_projection(const std::pair<double,double>& proj_point,
                                 const std::pair<std::string,std::string>& edge,
                                 const std::optional<std::pair<double,double>>& prefer_point) {
    const auto& n1 = edge.first;
    const auto& n2 = edge.second;
    const auto& p1 = nodes.at(n1);
    const auto& p2 = nodes.at(n2);

    double d1 = 0.0, d2 = 0.0;
    if (prefer_point.has_value()) {
      d1 = euclidean_distance(p1, *prefer_point);
      d2 = euclidean_distance(p2, *prefer_point);
    } else {
      d1 = euclidean_distance(p1, proj_point);
      d2 = euclidean_distance(p2, proj_point);
    }
    if (d1 <= d2) return {n1, n2};
    return {n2, n1};
  }

  std::pair<bool,bool>
  same_edge_and_ordered(const std::pair<std::string,std::string>& edge,
                        const std::pair<double,double>& proj_a,
                        const std::pair<double,double>& proj_b) {
    const auto& n1 = edge.first;
    const auto& n2 = edge.second;
    const auto& s = nodes.at(n1);
    const auto& e = nodes.at(n2);

    auto t_along = [&](const std::pair<double,double>& p) -> double {
      double sx = s.first, sy = s.second;
      double ex = e.first, ey = e.second;
      double dx = ex - sx;
      double dy = ey - sy;
      double denom = dx*dx + dy*dy;
      if (denom == 0.0) return 0.0;
      return ((p.first - sx)*dx + (p.second - sy)*dy) / denom;
    };

    double t_a = t_along(proj_a);
    double t_b = t_along(proj_b);
    if (0.0 <= t_a && t_a <= 1.0 && 0.0 <= t_b && t_b <= 1.0) {
      return {true, (t_a <= t_b)};
    }
    return {false, false};
  }

  static std::vector<std::pair<double,double>>
  densify_edge(const std::pair<double,double>& p1,
               const std::pair<double,double>& p2,
               double step = 0.05) {
    double dist = std::hypot(p2.first - p1.first, p2.second - p1.second);
    int n_points = std::max(2, static_cast<int>(dist / step));
    std::vector<std::pair<double,double>> out;
    out.reserve(n_points);
    for (int i = 0; i < n_points - 1; ++i) {
      double t = static_cast<double>(i) / static_cast<double>(n_points - 1);
      double x = p1.first + (p2.first - p1.first) * t;
      double y = p1.second + (p2.second - p1.second) * t;
      out.emplace_back(x, y);
    }
    out.push_back(p2);
    return out;
  }

  std::string find_closest_node(const std::pair<double,double>& point) {
    std::string closest_node;
    double min_dist = std::numeric_limits<double>::infinity();

    for (const auto & kv : nodes) {
      double d = euclidean_distance(point, kv.second);
      if (d < min_dist) {
        min_dist = d;
        closest_node = kv.first;
      }
    }
    if (min_dist < node_match_threshold) {
      RCLCPP_DEBUG(node_->get_logger(), "Point (%.3f, %.3f) matched to node %s at dist %.3f",
                   point.first, point.second, closest_node.c_str(), min_dist);
      return closest_node;
    }
    RCLCPP_DEBUG(node_->get_logger(), "Point (%.3f, %.3f) not matched to any node (min dist %.3f)",
                 point.first, point.second, min_dist);
    return std::string();
  }

  std::tuple<std::pair<std::string,std::string>, std::pair<double,double>, double>
  find_nearest_edge(const std::pair<double,double>& point) {
    double min_dist = std::numeric_limits<double>::infinity();
    std::pair<std::string,std::string> nearest_edge;
    std::pair<double,double> proj_point{0.0, 0.0};
    for (const auto & e : edges) {
      const auto& s = nodes.at(e.first);
      const auto& t = nodes.at(e.second);
      auto pr = point_line_segment_distance(point, s, t);
      double d = pr.first;
      const auto & proj = pr.second;
      if (d < min_dist) {
        min_dist = d;
        nearest_edge = e;
        proj_point = proj;
      }
    }
    RCLCPP_DEBUG(node_->get_logger(), "Nearest edge to (%.3f, %.3f) is (%s,%s) at dist %.3f",
                 point.first, point.second,
                 nearest_edge.first.c_str(), nearest_edge.second.c_str(), min_dist);
    return {nearest_edge, proj_point, min_dist};
  }

  void build_graph() {
    G.clear();
    for (const auto & kv : nodes) {
      G.add_node(kv.first, kv.second);
    }
    for (const auto & e : edges) {
      const auto & p1 = nodes.at(e.first);
      const auto & p2 = nodes.at(e.second);
      // double dx = std::fabs(p1.first - p2.first);
      // double dy = std::fabs(p1.second - p2.second);
      double dist = euclidean_distance(p1, p2);
      //if (dx > 0.01 && dy > 0.01) dist *= 1.5;
      G.add_edge(e.first, e.second, dist);
    }
    RCLCPP_INFO(node_->get_logger(), "Graph built with %zu nodes and %zu edges",
                G.number_of_nodes(), G.number_of_edges());
  }

  // route_graph MarkerArray callback (keeps node/edge parsing like original)
  void marker_array_callback(const MarkerArray::SharedPtr msg) {
    RCLCPP_INFO(node_->get_logger(), "Received route graph MarkerArray with %zu markers", msg->markers.size());
    nodes.clear();
    edges.clear();

    for (const auto & marker : msg->markers) {
      if (marker.type == Marker::SPHERE) {
        std::string id = std::to_string(marker.id);
        nodes[id] = {marker.pose.position.x, marker.pose.position.y};
      } else if (marker.type == Marker::LINE_LIST || marker.type == Marker::LINE_STRIP) {
        const auto & pts = marker.points;
        for (size_t i = 0; i + 1 < pts.size(); i += 2) {
          std::pair<double,double> start_pt{pts[i].x, pts[i].y};
          std::pair<double,double> end_pt{pts[i+1].x, pts[i+1].y};

          std::string start_id = find_closest_node(start_pt);
          std::string end_id   = find_closest_node(end_pt);

          if (!start_id.empty() && !end_id.empty()) {
            edges.emplace_back(start_id, end_id);
          }
        }
      }
    }

    RCLCPP_INFO(node_->get_logger(), "Parsed %zu nodes and %zu edges from MarkerArray",
                nodes.size(), edges.size());
    build_graph();
  }

  nav_msgs::msg::Path publish_path_and_return(const std::vector<std::string>& path_nodes,
                                              const Graph& graph,
                                              const geometry_msgs::msg::PoseStamped & start,
                                              const geometry_msgs::msg::PoseStamped & goal,
                                              double step = 0.05)
  {
    nav_msgs::msg::Path path_msg;
    path_msg.header.frame_id = start.header.frame_id;
    path_msg.header.stamp = node_->now();

    // actual start pose
    PoseStamped start_ps = start;
    start_ps.header = path_msg.header;
    path_msg.poses.push_back(start_ps);

    auto get_node_pos = [&](const std::string& id) -> std::optional<std::pair<double,double>> {
      auto it_local = nodes.find(id);
      if (it_local != nodes.end()) return it_local->second;
      auto it_g = graph.pos.find(id);
      if (it_g != graph.pos.end()) return it_g->second;
      RCLCPP_WARN(node_->get_logger(), "No position for node %s, skipping", id.c_str());
      return std::nullopt;
    };

    std::vector<std::pair<double,double>> densified_points;
    for (size_t i = 0; i + 1 < path_nodes.size(); ++i) {
      auto p1 = get_node_pos(path_nodes[i]);
      auto p2 = get_node_pos(path_nodes[i+1]);
      if (!p1.has_value() || !p2.has_value()) continue;
      auto seg = densify_edge(*p1, *p2, step);
      if (!seg.empty()) {
        seg.pop_back();
        densified_points.insert(densified_points.end(), seg.begin(), seg.end());
      }
    }
    if (!path_nodes.empty()) {
      auto final_pos = get_node_pos(path_nodes.back());
      if (final_pos.has_value()) densified_points.push_back(*final_pos);
    }

    for (const auto & xy : densified_points) {
      PoseStamped ps;
      ps.header = path_msg.header;
      ps.pose.position.x = xy.first;
      ps.pose.position.y = xy.second;
      ps.pose.orientation.w = 1.0;
      path_msg.poses.push_back(ps);
    }

    // final actual goal pose
    PoseStamped goal_ps = goal;
    goal_ps.header = path_msg.header;
    path_msg.poses.push_back(goal_ps);

    RCLCPP_INFO(node_->get_logger(), "Created densified path with %zu poses", path_msg.poses.size());
    return path_msg;
  }
};

} // namespace my_global_planner

PLUGINLIB_EXPORT_CLASS(my_global_planner::MyGlobalPlanner, nav2_core::GlobalPlanner)


