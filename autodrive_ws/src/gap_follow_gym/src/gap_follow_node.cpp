#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include <vector>
#include <algorithm>
#include <cmath>
#include <memory>

#include "ackermann_msgs/msg/ackermann_drive_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

class GapFollowNode : public rclcpp::Node {
public:
  GapFollowNode() : Node("gap_follow_gym") {
    declare_parameter<double>("frontal_half_angle_deg", 70.0);
    declare_parameter<double>("max_processed_range", 10.0);
    declare_parameter<double>("bubble_radius_m", 0.25);
    declare_parameter<double>("gap_threshold", 1.2);
    declare_parameter<double>("straight_threshold_rad", 0.1745329252);
    declare_parameter<double>("straight_speed", 3.0);
    declare_parameter<bool>("overtaking_enabled", false);
    declare_parameter<double>("role_speed_limit", 5.0);
    declare_parameter<double>("v67_corner_target", 5.0);
    declare_parameter<double>("v68_lateral_accel", 4.0);
    declare_parameter<double>("turning_speed", 2.0);
    declare_parameter<double>("medium_turn_speed", 1.2);
    declare_parameter<double>("sharp_turn_speed", 0.8);
    declare_parameter<double>("max_steering_rad", 0.35);
    declare_parameter<double>("gap_retention_ratio", 0.9);
    declare_parameter<double>("wall_heading_gain", 0.85);
    declare_parameter<double>("wall_lookahead", 1.3);
    declare_parameter<double>("wall_deadband", 0.03);
    declare_parameter<double>("wall_max_correction_deg", 15.0);
    declare_parameter<double>("wall_smoothing_time", 0.1);
    declare_parameter<double>("guard_horizon", 3.0);
    declare_parameter<double>("guard_step", 0.05);
    declare_parameter<double>("guard_wheelbase", 0.3302);
    declare_parameter<double>("guard_vehicle_width", 0.31);
    declare_parameter<double>("guard_lidar_offset", 0.17145);
    declare_parameter<double>("guard_front_length", 0.46145);
    declare_parameter<double>("guard_rear_length", 0.11855);
    declare_parameter<double>("guard_safety_margin", 0.06);
    declare_parameter<double>("guard_stop_margin", 0.15);
    declare_parameter<double>("guard_braking", 2.0);
    declare_parameter<double>("guard_reaction_time", 0.20);
    declare_parameter<double>("guard_steering_adjust", 0.08);

    declare_parameter<double>("center_min_width", 0.65);
    declare_parameter<double>("center_obstacle_check", 1.3);
    declare_parameter<double>("center_obstacle_margin", 0.27);
    declare_parameter<double>("center_parallel_deg", 12.0);

    declare_parameter<double>("map_guard_margin", 0.04);
    declare_parameter<double>("map_guard_anticipation", 1.5);
    declare_parameter<double>("map_guard_avoid_speed", 0.75);
    declare_parameter<double>("map_guard_occupied_threshold", 50.0);

    map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
        "/map",
        rclcpp::QoS(1).reliable().transient_local(),
        [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg) {
          track_map_ = msg;
        });

    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        "/ego_racecar/odom",
        rclcpp::SensorDataQoS(),
        [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) {
          track_odom_ = msg;
        });

    declare_parameter<double>("gap_recovery_speed", 0.45);
    declare_parameter<double>("gap_recovery_clearance", 0.55);

    declare_parameter<double>("speed_acceleration", 1.5);

    declare_parameter<double>("lateral_extra_margin", 0.10);
    declare_parameter<double>("lateral_prediction_horizon", 1.5);
    declare_parameter<double>("lateral_adjust_speed", 1.2);

    declare_parameter<double>(
        "adaptive_avoid_max_speed", 1.20);

    declare_parameter<double>(
        "corner_assist_max_speed", 1.20);

    drive_pub_ = create_publisher<ackermann_msgs::msg::AckermannDriveStamped>("/drive", 1);
    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
      "/scan", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::LaserScan::ConstSharedPtr scan) {
        auto param = [this](const char * name) {
          return get_parameter(name).as_double();
        };

        const double front_limit =
            param("frontal_half_angle_deg") *
            std::acos(-1.0) / 180.0;
        ackermann_msgs::msg::AckermannDriveStamped command;
        command.header.stamp = now();
        bool front_blocked = false;
        double front_clearance = scan->range_max;
        bool have_front_reading = false;
        bool found = false;
        double nearest_distance = scan->range_max;
        double nearest_angle = 0.0;

        for (std::size_t i = 0; i < scan->ranges.size(); ++i) {
          const double angle = scan->angle_min
                             + static_cast<double>(i) * scan->angle_increment;
          const double distance = scan->ranges[i];
          if (std::abs(angle) <= 15.0 * std::acos(-1.0) / 180.0
              && std::isfinite(distance)
              && distance >= scan->range_min && distance <= scan->range_max) {
            front_clearance = std::min(front_clearance, distance);
            have_front_reading = true;
          }

          if (std::abs(angle) > front_limit || !std::isfinite(distance)
              || distance < scan->range_min || distance >= scan->range_max) {
            continue;
          }

          if (std::abs(angle) <= 10.0 * std::acos(-1.0) / 180.0 && distance < 0.35) {
            front_blocked = true;
          }
          if (distance < nearest_distance) {
            found = true;
            nearest_distance = distance;
            nearest_angle = angle;
          }
        }

        if (found) {
          const double bubble_radius = param("bubble_radius_m");
          auto filtered_ranges = scan->ranges;

        for (auto & d : filtered_ranges) {
          if (std::isfinite(d) &&
              d >= scan->range_min &&
              d <= scan->range_max) {

            d = std::min(
                d,
                static_cast<float>(
                    param("max_processed_range")));
          }
        }
          const bool inside_bubble = nearest_distance <= bubble_radius;
          const double half_angle = inside_bubble
              ? std::acos(-1.0)
              : std::asin(bubble_radius / nearest_distance);
          std::size_t blocked_count = 0;

          for (std::size_t i = 0; i < filtered_ranges.size(); ++i) {
            const double angle = scan->angle_min
                               + static_cast<double>(i) * scan->angle_increment;
            if (std::abs(angle) <= front_limit
                && std::abs(angle - nearest_angle) <= half_angle) {
              filtered_ranges[i] = 0.0f;
              ++blocked_count;
            }
          }

          const double gap_min_depth = param("gap_threshold");
          std::size_t run_length = 0;
          std::size_t best_length = 0;
          std::size_t best_start = 0;
          std::size_t previous_gap_start = 0;
          std::size_t previous_gap_length = 0;
          bool run_contains_previous = false;

          for (std::size_t i = 0; i < filtered_ranges.size(); ++i) {
            const double angle = scan->angle_min
                               + static_cast<double>(i) * scan->angle_increment;
            const double depth = filtered_ranges[i];
            const bool is_open = std::abs(angle) <= front_limit
                              && std::isfinite(depth)
                              && depth >= scan->range_min
                              && depth <= scan->range_max
                              && depth > gap_min_depth;
            if (!is_open) {
              run_length = 0;
              run_contains_previous = false;
              continue;
            }

            ++run_length;
            const double half_beam = 0.5 * std::abs(scan->angle_increment);
            if (have_previous_target_ &&
                std::abs(angle - previous_target_angle_) <= half_beam) {
              run_contains_previous = true;
            }
            if (run_contains_previous) {
              previous_gap_start = i + 1 - run_length;
              previous_gap_length = run_length;
            }
            if (run_length > best_length) {
              best_length = run_length;
              best_start = i + 1 - run_length;
            }
          }

          bool kept_previous_gap = false;
          if (previous_gap_length > 0 && previous_gap_length >= param("gap_retention_ratio") * best_length) {
            best_start = previous_gap_start;
            best_length = previous_gap_length;
            kept_previous_gap = true;
          }

          const bool gap_fallback =
            best_length == 0 &&
            have_front_reading &&
            !front_blocked &&
            !scan->ranges.empty() &&
            std::isfinite(scan->angle_increment) &&
            scan->angle_increment > 0.0;

        if (best_length > 0 || gap_fallback) {

          const std::size_t planning_length =
              gap_fallback ? 1 : best_length;

          const std::size_t planning_start =
              gap_fallback ?
              static_cast<std::size_t>(
                  std::max(0L,
                      std::min(
                          static_cast<long>(
                              scan->ranges.size() - 1),
                          std::lround(
                              -scan->angle_min /
                              scan->angle_increment))))
              : best_start;
            const std::size_t center_index =
                planning_start + (planning_length - 1) / 2;
            const std::size_t margin = planning_length / 3;
            const std::size_t center_third_start =
                planning_start + margin;
            const std::size_t center_third_end =
                planning_start + planning_length - 1 - margin;

            const long forward_index = std::lround(
                -static_cast<double>(scan->angle_min) / scan->angle_increment);
            const long target_index = std::max(static_cast<long>(center_third_start),
                std::min(static_cast<long>(center_third_end), forward_index));
            const double center_angle = scan->angle_min
                + static_cast<double>(center_index) * scan->angle_increment;
            double target_angle = scan->angle_min
                + static_cast<double>(target_index) * scan->angle_increment;
            const double rad = std::acos(-1.0) / 180.0;
            // ADAPTIVE TRACK CENTERING

          const double ftg_target_angle = target_angle;

          double side_center_bias = 0.0;
          double left_wall = -1.0;
          double right_wall = -1.0;
          double wall_weight = 0.0;
          double wall_heading_deg = 0.0;

          auto clamp = [](double v, double low, double high) {
            return std::max(low, std::min(high, v));
          };

          auto fit_wall = [&](double side,
                              double &offset,
                              double &heading) -> bool {

            double sx = 0.0, sy = 0.0;
            double sxx = 0.0, sxy = 0.0, syy = 0.0;

            double xmin = 1e9;
            double xmax = -1e9;

            int n = 0;

            for (std::size_t i = 0;
                 i < scan->ranges.size(); ++i) {

              const double a = scan->angle_min +
                  static_cast<double>(i) *
                  scan->angle_increment;

              const double d = scan->ranges[i];

              if (!std::isfinite(d) ||
                  d < scan->range_min ||
                  d >= scan->range_max ||
                  side * a < 55.0 * rad ||
                  side * a > 115.0 * rad) {
                continue;
              }

              const double x = d * std::cos(a);
              const double y = d * std::sin(a);

              if (x < -0.5 || x > 1.0)
                continue;

              sx += x;
              sy += y;
              sxx += x * x;
              sxy += x * y;
              syy += y * y;

              xmin = std::min(xmin, x);
              xmax = std::max(xmax, x);

              ++n;
            }

            if (n < 8 || xmax - xmin < 0.25)
              return false;

            const double mx = sx / n;
            const double my = sy / n;

            const double vx = sxx / n - mx * mx;
            const double vy = syy / n - my * my;
            const double cov = sxy / n - mx * my;

            if (vx < 1e-5)
              return false;

            const double slope = cov / vx;

            const double residual = std::sqrt(
                std::max(0.0, vy - cov * cov / vx));

            if (residual > 0.12)
              return false;

            offset = my - slope * mx;
            heading = std::atan(slope);

            return side * offset > 0.0;
          };

          double left_offset = 0.0;
          double right_offset = 0.0;
          double left_heading = 0.0;
          double right_heading = 0.0;

          // Always measure both sides.
          const bool left_ok =
              fit_wall(1.0, left_offset, left_heading);

          const bool right_ok =
              fit_wall(-1.0, right_offset, right_heading);

          if (left_ok)
            left_wall = left_offset;

          if (right_ok)
            right_wall = -right_offset;

          if (!gap_fallback && left_ok && right_ok) {

            const double track_width =
                left_wall + right_wall;

            const double heading =
                0.5 * (left_heading + right_heading);

            wall_heading_deg = heading / rad;

            const bool valid_corridor =
                track_width >= param("center_min_width") &&
                std::abs(left_heading - right_heading) <
                    param("center_parallel_deg") * rad &&
                std::abs(heading) < 30.0 * rad;

            if (valid_corridor) {

              const double center_offset =
                  0.5 * (left_offset + right_offset);

              const double center_slope =
                  0.5 * (std::tan(left_heading) +
                         std::tan(right_heading));

              bool center_blocked = false;

              // Detect obstacles near the track centerline.
              for (std::size_t i = 0;
                   i < scan->ranges.size(); ++i) {

                const double d = scan->ranges[i];

                if (!std::isfinite(d) ||
                    d < scan->range_min ||
                    d >= scan->range_max) {
                  continue;
                }

                const double a = scan->angle_min +
                    static_cast<double>(i) *
                    scan->angle_increment;

                const double x = d * std::cos(a);
                const double y = d * std::sin(a);

                if (x <= 0.10 ||
                    x > param("center_obstacle_check")) {
                  continue;
                }

                const double expected_center =
                    center_offset + center_slope * x;

                const double left_boundary =
                    left_offset +
                    std::tan(left_heading) * x;

                const double right_boundary =
                    right_offset +
                    std::tan(right_heading) * x;

                if (y > right_boundary + 0.12 &&
                    y < left_boundary - 0.12 &&
                    std::abs(y - expected_center) <
                    param("center_obstacle_margin")) {

                  center_blocked = true;
                  break;
                }
              }

              if (!center_blocked &&
                  !front_blocked &&
                  have_front_reading) {

                const double center_error =
                    std::copysign(
                        std::max(0.0,
                            std::abs(center_offset) -
                            param("wall_deadband")),
                        center_offset);

                const double lookahead = std::max(
                    0.2, param("wall_lookahead"));

                const double correction_limit =
                    param("wall_max_correction_deg") * rad;

                const double center_command = clamp(
                    param("wall_heading_gain") * heading +
                    std::atan2(center_error, lookahead),
                    -correction_limit,
                     correction_limit);

                // Prefer the centerline when clear.
                wall_weight = 1.0;

                target_angle = center_command;

                side_center_bias =
                    target_angle - ftg_target_angle;
              }
            }
          }

          const double target_deg = target_angle * 180.0 / std::acos(-1.0);
            const double stamp = rclcpp::Time(scan->header.stamp).seconds();
            const double dt = stamp - last_target_stamp_;
            double aim_angle = target_angle;

            // Smooth only while the previous direction is inside this open gap.
            if ((kept_previous_gap || wall_weight > 0.0) &&
              dt > 0.0 && dt < 0.25) {
              const bool changing_side = target_angle * previous_target_angle_ < 0.0;
              const bool returning_to_center =
                  std::abs(target_angle) < std::abs(previous_target_angle_);
              const double smoothing_time =
                  wall_weight > 0.0 ? param("wall_smoothing_time") :
                 ((changing_side || returning_to_center) ? 0.08 : 0.20);
              const double alpha = 1.0 - std::exp(-dt / smoothing_time);
              aim_angle = previous_target_angle_
                        + alpha * (target_angle - previous_target_angle_);
            }

            last_target_stamp_ = stamp;
            previous_target_angle_ = aim_angle;
            have_previous_target_ = true;
            const double max_steering_rad = param("max_steering_rad");
            double steering = std::max(-max_steering_rad,
                std::min(max_steering_rad, aim_angle));
            const double turn_deg = std::max(std::abs(target_deg),
                std::abs(steering) * 180.0 / std::acos(-1.0));

            const double straight_speed =
              param("straight_speed");

          const double turning_speed =
              param("turning_speed");

          const double medium_speed =
              param("medium_turn_speed");

          const double sharp_speed =
              param("sharp_turn_speed");

          const double threshold = std::max(
              0.01, param("straight_threshold_rad"));

          const double ratio =
              (turn_deg * rad) / threshold;

          double speed;

          if (ratio <= 1.0) {
            speed = straight_speed -
                (straight_speed - turning_speed) * ratio;
          } else if (ratio <= 2.0) {
            speed = turning_speed -
                (turning_speed - medium_speed) * (ratio - 1.0);
          } else if (ratio <= 3.0) {
            speed = medium_speed -
                (medium_speed - sharp_speed) * (ratio - 2.0);
          } else {
            speed = sharp_speed;
          }

          const double fraction = std::max(0.0, std::min(1.0,
                (front_clearance - 1.0) / 3.0));
            const double clearance_speed = 0.4 + (straight_speed - 0.4) * fraction;
            const double corner_base_speed = speed;

            speed = std::min(speed, clearance_speed);
            if (front_blocked || !have_front_reading) {
              speed = 0.0;
            }
  
          // GAP RECOVERY SPEED LIMIT

          if (gap_fallback) {
            speed = std::min(
                speed,
                std::max(0.0,
                    param("gap_recovery_speed")));
          }

          // TRACK BOUNDARY PROTECTION

          const double horizon =
              std::max(0.5, std::min(8.0, param("guard_horizon")));

          const double step =
              std::max(0.02, std::min(0.10, param("guard_step")));

          const double wheelbase =
              std::max(0.10, param("guard_wheelbase"));

          const double lidar_offset =
              param("guard_lidar_offset");

          const double guard_margin =
              std::max(0.0, param("guard_safety_margin"));

          const double half_width =
              0.5 * param("guard_vehicle_width") + guard_margin;

          const double front_length =
              param("guard_front_length") + guard_margin;

          const double rear_length =
              param("guard_rear_length") + guard_margin;

          const double stop_margin =
              std::max(0.0, param("guard_stop_margin"));

          const double braking =
              std::max(0.1, param("guard_braking"));

          const double reaction =
              std::max(0.0, param("guard_reaction_time"));


          // MAP-AWARE COLLISION CHECK

          if (!track_map_ || !track_odom_ ||
              track_map_->header.frame_id != "map" ||
              track_odom_->header.frame_id != "map" ||
              track_map_->info.resolution <= 0.0 ||
              track_map_->data.size() !=
                  static_cast<std::size_t>(
                      track_map_->info.width) *
                      track_map_->info.height ||
              std::abs(
                  rclcpp::Time(track_odom_->header.stamp).seconds()
                  - stamp) > 0.25) {

            RCLCPP_WARN_THROTTLE(
                get_logger(), *get_clock(), 1000,
                "MAP_GUARD | Waiting for valid map/odom");

            command.drive.speed = 0.0;
            have_previous_target_ = false;
            previous_speed_command_ = command.drive.speed;
            drive_pub_->publish(command);
            return;
          }

          const auto & grid = *track_map_;
          const auto & pose = track_odom_->pose.pose;
          const auto & q = pose.orientation;

          const double vehicle_yaw = std::atan2(
              2.0 * (q.w * q.z + q.x * q.y),
              1.0 - 2.0 * (q.y * q.y + q.z * q.z));

          const double vehicle_cos = std::cos(vehicle_yaw);
          const double vehicle_sin = std::sin(vehicle_yaw);

          const double actual_speed = std::abs(
              track_odom_->twist.twist.linear.x);

          const double resolution = grid.info.resolution;

          const double origin_x =
              grid.info.origin.position.x;

          const double origin_y =
              grid.info.origin.position.y;

          const auto & mq = grid.info.origin.orientation;

          const double map_yaw = std::atan2(
              2.0 * (mq.w * mq.z + mq.x * mq.y),
              1.0 - 2.0 * (mq.y * mq.y + mq.z * mq.z));

          const double mc = std::cos(map_yaw);
          const double ms = std::sin(map_yaw);

          const double rear_to_center = 0.17145;

          const double map_margin = std::max(
              0.0, param("map_guard_margin"));

          // Inflate by half the cell diagonal to avoid
          // missing cells intersecting the vehicle footprint.
          const double cell_margin =
              resolution * std::sqrt(2.0) / 2.0;

          const double map_half_length =
              0.58 / 2.0 + map_margin + cell_margin;

          const double map_half_width =
              param("guard_vehicle_width") / 2.0 +
              map_margin + cell_margin;

          const double occupied_threshold = param("map_guard_occupied_threshold");
          auto map_collision =
              [&](double rear_x,
                  double rear_y,
                  double relative_yaw, double extra_width = 0.0) -> bool {
            const double checked_half_width = map_half_width + extra_width;

            const double local_x =
                rear_x +
                rear_to_center * std::cos(relative_yaw);

            const double local_y =
                rear_y +
                rear_to_center * std::sin(relative_yaw);

            const double world_x =
                pose.position.x +
                vehicle_cos * local_x -
                vehicle_sin * local_y;

            const double world_y =
                pose.position.y +
                vehicle_sin * local_x +
                vehicle_cos * local_y;

            const double gx =
                mc * (world_x - origin_x) +
                ms * (world_y - origin_y);

            const double gy =
               -ms * (world_x - origin_x) +
                mc * (world_y - origin_y);

            const double yaw =
                vehicle_yaw + relative_yaw - map_yaw;

            const double c = std::cos(yaw);
            const double sn = std::sin(yaw);

            const double bx =
                std::abs(c) * map_half_length +
                std::abs(sn) * checked_half_width;

            const double by =
                std::abs(sn) * map_half_length +
                std::abs(c) * checked_half_width;

            const int xmin = static_cast<int>(
                std::floor((gx - bx) / resolution));

            const int xmax = static_cast<int>(
                std::floor((gx + bx) / resolution));

            const int ymin = static_cast<int>(
                std::floor((gy - by) / resolution));

            const int ymax = static_cast<int>(
                std::floor((gy + by) / resolution));

            for (int iy = ymin; iy <= ymax; ++iy) {
              for (int ix = xmin; ix <= xmax; ++ix) {

                const double dx =
                    (ix + 0.5) * resolution - gx;

                const double dy =
                    (iy + 0.5) * resolution - gy;

                const double lx = c * dx + sn * dy;
                const double ly = -sn * dx + c * dy;

                if (std::abs(lx) > map_half_length ||
                    std::abs(ly) > checked_half_width)
                  continue;

                if (ix < 0 || iy < 0 ||
                    ix >= static_cast<int>(grid.info.width) ||
                    iy >= static_cast<int>(grid.info.height))
                  return true;

                const int value = grid.data[
                    static_cast<std::size_t>(iy) *
                    grid.info.width + ix];

                // Unknown and occupied cells are unsafe.
                if (value < 0 ||
                    value >= occupied_threshold)
                  return true;
              }
            }

            return false;
          };


          struct GuardPoint {
            double x;
            double y;
          };

          std::vector<GuardPoint> obstacles;

          obstacles.reserve(scan->ranges.size());

          // Convert LiDAR readings into Cartesian coordinates.
          for (std::size_t i = 0; i < scan->ranges.size(); ++i) {

            const double d = scan->ranges[i];

            if (!std::isfinite(d) ||
                d < scan->range_min ||
                d >= scan->range_max ||
                d > horizon + 1.0) {
              continue;
            }

            const double a = scan->angle_min +
                static_cast<double>(i) * scan->angle_increment;

            obstacles.push_back({
                d * std::cos(a),
                d * std::sin(a)
            });
          }

          // V6.7: longer checks use every valid LiDAR return, not the FTG-clipped scan.
          std::vector<GuardPoint> v67_long_points;
          const double v67_sensor_horizon = std::max(0.0,
              std::min(29.0, static_cast<double>(scan->range_max) - 1.0));
          if (param("role_speed_limit") > 5.0) {
            v67_long_points.reserve(scan->ranges.size());
            for (std::size_t i=0; i<scan->ranges.size(); ++i) {
              const double d=scan->ranges[i];
              if (!std::isfinite(d) || d<scan->range_min || d>=scan->range_max) continue;
              const double a=scan->angle_min+i*scan->angle_increment;
              v67_long_points.push_back({d*std::cos(a), d*std::sin(a)});
            }
          }
          // Predict vehicle motion using a bicycle model.
          auto safe_distance = [&](
              double angle,
              double extra_side_margin = 0.0,
              double check_limit = -1.0, bool extended = false) -> double {

            const double max_limit = extended ? v67_sensor_horizon : horizon;
            const double limit = check_limit > 0.0 ?
                std::min(max_limit, check_limit) : max_limit;
            const auto & checked_points = extended ? v67_long_points : obstacles;

            const double curvature =
                std::tan(angle) / wheelbase;

            const std::size_t samples =
                static_cast<std::size_t>(
                    std::ceil(limit / step));

            for (std::size_t k = 0; k <= samples; ++k) {

              const double travel = std::min(
                  limit,
                  static_cast<double>(k) * step);

              const double side_padding =
                  extra_side_margin *
                  std::min(1.0, travel / 0.35);

              double x;
              double y;
              const double yaw = curvature * travel;

              if (std::abs(curvature) < 1e-6) {

                x = travel - lidar_offset;
                y = 0.0;

              } else {

                x = std::sin(yaw) / curvature - lidar_offset;

                y = (1.0 - std::cos(yaw)) / curvature;
              }

              const double c = std::cos(yaw);
              const double sn = std::sin(yaw);

              // Check the predicted footprint on the map.
              if (map_collision(x, y, yaw, extended ? side_padding : 0.0)) {
                return std::max(0.0, travel - step);
              }

              // Check the predicted vehicle footprint.
              for (const auto & point : checked_points) {

                const double dx = point.x - x;
                const double dy = point.y - y;
                if (extended && (std::abs(dx) > front_length+half_width+side_padding ||
                                 std::abs(dy) > front_length+half_width+side_padding)) continue;

                const double local_x = c * dx + sn * dy;
                const double local_y = -sn * dx + c * dy;

                if (local_x >= -rear_length &&
                    local_x <= front_length &&
                    std::abs(local_y) <= half_width + side_padding) {

                  return std::max(0.0, travel - step);
                }
              }
            }

            return limit;
          };


         // V6.5.1: track one moving LiDAR cluster in map coordinates.
         // Do not remove any point from the existing collision guards.
         const bool role_overtaking = get_parameter("overtaking_enabled").as_bool();
         if (role_overtaking && (v65_last_update_ < 0.0 || stamp < v65_last_update_ ||
             stamp - v65_last_update_ >= 0.10)) {
           if (stamp < v65_last_update_ || stamp-v65_last_update_ > 0.40) {
             v65_history_.clear();
             v65_track_valid_ = false;
             v65_preferred_side_ = 0;
             v65_side_until_ = -1.0;
           }
           v65_last_update_ = stamp;
           struct V65Detection { double x, y, wx, wy; };
           std::vector<V65Detection> detections;
           std::vector<GuardPoint> cluster;
           const double static_margin = 0.15;
           const int radius = static_cast<int>(
               std::ceil((static_margin + cell_margin)/resolution));
           const double occupied_threshold = param("map_guard_occupied_threshold");
           auto near_static_map = [&](double wx, double wy) {
             const double gx = mc*(wx-origin_x)+ms*(wy-origin_y);
             const double gy = -ms*(wx-origin_x)+mc*(wy-origin_y);
             const int ix = static_cast<int>(std::floor(gx/resolution));
             const int iy = static_cast<int>(std::floor(gy/resolution));
             for (int dy=-radius; dy<=radius; ++dy) {
               for (int dx=-radius; dx<=radius; ++dx) {
                 if (std::hypot(dx,dy)*resolution > static_margin+cell_margin)
                   continue;
                 const int xx=ix+dx, yy=iy+dy;
                 if (xx<0 || yy<0 || xx>=static_cast<int>(grid.info.width) ||
                     yy>=static_cast<int>(grid.info.height)) return true;
                 const int value=grid.data[static_cast<std::size_t>(yy)*grid.info.width+xx];
                 if (value<0 || value>=occupied_threshold) return true;
               }
             }
             return false;
           };
           auto finish_cluster = [&]() {
             if (cluster.size()>=4) {
               double sx=0.0, sy=0.0;
               double xmin=1e9, xmax=-1e9, ymin=1e9, ymax=-1e9;
               for (const auto &p:cluster) {
                 sx+=p.x; sy+=p.y;
                 xmin=std::min(xmin,p.x); xmax=std::max(xmax,p.x);
                 ymin=std::min(ymin,p.y); ymax=std::max(ymax,p.y);
               }
               const double extent=std::hypot(xmax-xmin,ymax-ymin);
               if (extent>=0.06 && extent<=0.85) {
                 const double x=sx/cluster.size(), y=sy/cluster.size();
                 detections.push_back({x,y,
                     pose.position.x+vehicle_cos*x-vehicle_sin*y,
                     pose.position.y+vehicle_sin*x+vehicle_cos*y});
               }
             }
             cluster.clear();
           };
           const bool synchronized = std::abs(
               rclcpp::Time(track_odom_->header.stamp).seconds()-stamp)<=0.10;
           int previous_index=-100;
           if (synchronized && std::isfinite(pose.position.x) &&
               std::isfinite(pose.position.y) && std::isfinite(vehicle_yaw)) {
             for (std::size_t i=0;i<scan->ranges.size();++i) {
               const double d=scan->ranges[i];
               if (!std::isfinite(d) || d<scan->range_min ||
                   d>=scan->range_max || d>7.0) continue;
               const double a=scan->angle_min+i*scan->angle_increment;
               const double x=d*std::cos(a), y=d*std::sin(a);
               if (x<=0.10 || x>6.50 || std::abs(y)>2.20) continue;
               const double wx=pose.position.x+vehicle_cos*x-vehicle_sin*y;
               const double wy=pose.position.y+vehicle_sin*x+vehicle_cos*y;
               if (near_static_map(wx,wy)) continue;
               if (!cluster.empty() && (static_cast<int>(i)-previous_index>3 ||
                   std::hypot(x-cluster.back().x,y-cluster.back().y)>0.18))
                 finish_cluster();
               cluster.push_back({x,y});
               previous_index=static_cast<int>(i);
             }
             finish_cluster();
           }
           int selected=-1;
           double best=1e9;
           if (!v65_history_.empty()) {
             const auto &last=v65_history_.back();
             const double age=stamp-last.t;
             if (age>=0.0 && age<=0.35) {
               const double px=last.x+(v65_track_valid_?v65_vx_*age:0.0);
               const double py=last.y+(v65_track_valid_?v65_vy_*age:0.0);
               for (std::size_t i=0;i<detections.size();++i) {
                 const auto &d=detections[i];
                 const double error=std::hypot(d.wx-px,d.wy-py);
                 if (error<=0.35+3.5*age && error<best) {
                   selected=static_cast<int>(i); best=error;
                 }
               }
             }
           }
           if (selected<0) {
             v65_history_.clear();
             v65_preferred_side_=0; v65_side_until_=-1.0;
             best=1e9;
             for (std::size_t i=0;i<detections.size();++i) {
               const auto &d=detections[i];
               if (d.x<0.60 || std::abs(d.y)>1.50) continue;
               const double score=d.x+0.50*std::abs(d.y);
               if (score<best) { selected=static_cast<int>(i); best=score; }
             }
           }
           v65_track_valid_=false;
           if (selected>=0) {
             const auto &d=detections[selected];
             v65_history_.push_back({stamp,d.wx,d.wy});
             while (!v65_history_.empty() && stamp-v65_history_.front().t>1.0)
               v65_history_.erase(v65_history_.begin());
             if (v65_history_.size()>=5 &&
                 stamp-v65_history_.front().t>=0.40) {
               double mt=0.0,mx=0.0,my=0.0;
               const double t0=v65_history_.front().t;
               const double n=v65_history_.size();
               for (const auto &p:v65_history_) { mt+=p.t-t0; mx+=p.x; my+=p.y; }
               mt/=n; mx/=n; my/=n;
               double den=0.0,nx=0.0,ny=0.0;
               for (const auto &p:v65_history_) {
                 const double t=p.t-t0-mt;
                 den+=t*t; nx+=t*(p.x-mx); ny+=t*(p.y-my);
               }
               if (den>1e-8) {
                 v65_vx_=nx/den; v65_vy_=ny/den;
                 double err=0.0;
                 for (const auto &p:v65_history_) {
                   const double t=p.t-t0-mt;
                   const double ex=p.x-mx-v65_vx_*t, ey=p.y-my-v65_vy_*t;
                   err+=ex*ex+ey*ey;
                 }
                 v65_fit_error_=std::sqrt(err/n);
                 const double v=std::hypot(v65_vx_,v65_vy_);
                 v65_track_valid_=v65_fit_error_<=0.12 && v>=0.35 && v<=3.20;
               }
             }
           }
           if (!v65_track_valid_) { v65_preferred_side_=0; v65_side_until_=-1.0; }
         }

         bool v65_target_valid=false;
         double v65_target_x=0.0,v65_target_y=0.0,v65_target_speed=0.0;
         if (role_overtaking && v65_track_valid_ && !v65_history_.empty()) {
           const auto &last=v65_history_.back();
           const double age=stamp-last.t;
           if (age>=0.0 && age<=0.25) {
             const double dx=last.x+v65_vx_*age-pose.position.x;
             const double dy=last.y+v65_vy_*age-pose.position.y;
             v65_target_x=vehicle_cos*dx+vehicle_sin*dy;
             v65_target_y=-vehicle_sin*dx+vehicle_cos*dy;
             v65_target_speed=vehicle_cos*v65_vx_+vehicle_sin*v65_vy_;
             const double vy=-vehicle_sin*v65_vx_+vehicle_cos*v65_vy_;
             v65_target_valid=!gap_fallback && !front_blocked && have_front_reading &&
                 std::isfinite(actual_speed) && actual_speed<=2.80 &&
                 v65_target_x>=0.80 && v65_target_x<=4.00 &&
                 std::abs(v65_target_y)<=1.0 && v65_target_speed>=0.25 &&
                 std::abs(vy)<=0.45 && straight_speed>v65_target_speed+0.35 &&
                 std::abs(rclcpp::Time(track_odom_->header.stamp).seconds()-stamp)<=0.10;
           }
         }
         if (!v65_target_valid || stamp>v65_side_until_ || v65_side_until_-stamp>0.80) {
           v65_preferred_side_=0; v65_side_until_=-1.0;
         }
         // A score preference only; every existing hard/soft check still runs.
         auto v65_passing_side = [&](double angle,double hard,double soft)->int {
           if (!v65_target_valid || hard<v65_target_x+0.30 ||
               soft<std::min(std::min(2.5,horizon),v65_target_x+0.20)) return 0;
           const double k=std::tan(angle)/wheelbase;
           const double t=k*v65_target_x;
           if (std::abs(t)>0.60) return 0;
           double x=v65_target_x,y=0.0;
           if (std::abs(k)>1e-6) {
             x=std::sin(t)/k-lidar_offset+rear_to_center*std::cos(t);
             y=(1.0-std::cos(t))/k+rear_to_center*std::sin(t);
           }
           if (std::abs(x-v65_target_x)>0.30) return 0;
           const double separation=y-v65_target_y;
           return separation>=0.55?1:(separation<=-0.55?-1:0);
         };
         auto v65_side_bonus = [&](double angle,double hard,double soft)->double {
           const int side=v65_passing_side(angle,hard,soft);
           if (side==0) return 0.0;
           if (v65_preferred_side_==0) return 0.25;
           return side==v65_preferred_side_?0.45:0.0;
         };


          
          // SELECTIVE EARLY AVOIDANCE V2

          double early_clearance =
              safe_distance(steering);

          const double early_speed =
              std::abs(
                  track_odom_->twist.twist.linear.x);

          const double early_required =
              early_speed * reaction +
              early_speed * early_speed /
                  (2.0 * braking) +
              stop_margin;

          const double early_horizon =
              std::min(
                  horizon,
                  early_required + 0.50);

          // Early correction is restricted to
          // relatively straight and open sections.

          if (!gap_fallback &&
              !front_blocked &&
              have_front_reading &&
              speed > 0.0 &&
              std::isfinite(early_speed) &&
              early_speed >= 3.50 &&
              front_clearance >= 3.00 &&
              std::abs(steering) <= 0.045 &&
              early_clearance > 3.50 &&
              early_clearance < early_horizon &&
              early_horizon >= early_required + 0.30) {

            const double old_angle = steering;
            const double old_clearance = early_clearance;

            const double soft_horizon =
                std::min(3.0, horizon);

            const double soft_margin =
                param("lateral_extra_margin");

            const double nominal_soft =
                safe_distance(
                    old_angle,
                    soft_margin,
                    soft_horizon);

            double candidate_angles[2] = {
                old_angle + 0.02,
                old_angle - 0.02
            };

            double candidate_distances[2] = {
                -1.0, -1.0
            };

            // Preserve the stable controller when
            // the nearby trajectory is already tight.

            if (nominal_soft >= soft_horizon - 1e-6) {

              for (int i = 0; i < 2; ++i) {

                const double angle =
                    candidate_angles[i];

                if (std::abs(angle) > 0.06) {
                  continue;
                }

                const double curvature =
                    std::abs(
                        std::tan(angle) / wheelbase);

                const double lateral_acceleration =
                    early_speed *
                    early_speed *
                    curvature;

                if (lateral_acceleration > 2.5) {
                  continue;
                }

                const double hard_distance =
                    safe_distance(angle);

                if (hard_distance < early_horizon ||
                    hard_distance < old_clearance + 0.50) {
                  continue;
                }

                const double soft_distance =
                    safe_distance(
                        angle,
                        soft_margin,
                        soft_horizon);

                if (soft_distance <
                    soft_horizon - 1e-6) {
                  continue;
                }

                candidate_distances[i] = hard_distance;
              }
            }

            int selected = -1;

            if (candidate_distances[0] >= 0.0 &&
                candidate_distances[1] < 0.0) {

              selected = 0;

            } else if (
                candidate_distances[1] >= 0.0 &&
                candidate_distances[0] < 0.0) {

              selected = 1;

            } else if (
                candidate_distances[0] >= 0.0 &&
                candidate_distances[1] >= 0.0) {

              const double difference =
                  candidate_distances[0] -
                  candidate_distances[1];

              if (difference > 0.20) {
                selected = 0;

              } else if (difference < -0.20) {
                selected = 1;

              } else if (
                  std::abs(candidate_angles[0]) + 0.005 <
                  std::abs(candidate_angles[1])) {

                selected = 0;

              } else if (
                  std::abs(candidate_angles[1]) + 0.005 <
                  std::abs(candidate_angles[0])) {

                selected = 1;
              }
            }

            if (selected >= 0) {

              steering =
                  candidate_angles[selected];

              early_clearance =
                  candidate_distances[selected];
            }

            RCLCPP_INFO_THROTTLE(
                get_logger(), *get_clock(), 500,
                "EARLY_V2 | "
                "Toc do: %.2f m/s | "
                "Lookahead: %.2f m | "
                "QD cu: %.2f m | "
                "QD moi: %.2f m | "
                "QD mem: %.2f m | "
                "Lai cu: %.3f | "
                "Lai moi: %.3f | "
                "Mode: %s",
                early_speed,
                early_horizon,
                old_clearance,
                early_clearance,
                nominal_soft,
                old_angle,
                steering,
                selected >= 0 ?
                    "EARLY_CORRECT" : "KEEP");
          }

          // Existing Map Guard and Side Guard
          // remain responsible for close-range safety.

          const double original_steering = steering;

          double clearance = early_clearance;


          // MAP-AWARE TRAJECTORY SELECTION

          const double braking_speed =
              std::max(speed, actual_speed);

          const double required_distance =
              braking_speed * reaction +
              braking_speed * braking_speed /
                  (2.0 * braking) +
              stop_margin;

          const double planning_distance =
              std::min(
                  std::min(3.0, horizon),
                  std::max(
                      required_distance,
                      param("map_guard_anticipation")));

          const double nominal_clearance = clearance;

          double left_clearance = 0.0;
          double right_clearance = 0.0;

          bool guard_corrected = false;

          if (speed > 0.0 &&
              clearance < planning_distance) {

            double best_angle = steering;
            double best_distance = clearance;

            double best_score =
                std::min(clearance, planning_distance);

            auto evaluate = [&](double angle) {

              angle = std::max(
                  -max_steering_rad,
                  std::min(max_steering_rad, angle));

              const double distance =
                  safe_distance(angle);

              if (angle > 0.0)
                left_clearance =
                    std::max(left_clearance, distance);

              if (angle < 0.0)
                right_clearance =
                    std::max(right_clearance, distance);

              if (distance <= stop_margin ||
                  distance < nominal_clearance + 0.10)
                return;

              const double score =
                  std::min(
                      distance, planning_distance) -
                  0.45 * std::abs(
                      angle - original_steering);

              if (score > best_score + 0.02) {
                best_score = score;
                best_distance = distance;
                best_angle = angle;
              }
            };

            for (int i = -7; i <= 7; ++i) {
              evaluate(
                  max_steering_rad *
                  static_cast<double>(i) / 7.0);
            }

            evaluate(ftg_target_angle);
            evaluate(original_steering - 0.03);
            evaluate(original_steering + 0.03);

            steering = best_angle;
            clearance = best_distance;

            guard_corrected =
                std::abs(
                    steering - original_steering) > 1e-4;

            
            // ADAPTIVE AVOIDANCE SPEED

            const double base_avoid_speed =
                param("map_guard_avoid_speed");

            const double max_avoid_speed =
                std::max(
                    base_avoid_speed,
                    param("adaptive_avoid_max_speed"));

            double avoid_speed_limit =
                base_avoid_speed;

            double soft_clearance = 0.0;

            const double soft_horizon =
                std::min(
                    horizon,
                    std::max(
                        0.5,
                        param("lateral_prediction_horizon")));

            // Increase avoidance speed only if the
            // selected trajectory is sufficiently safe.

            if (guard_corrected &&
                !gap_fallback &&
                !front_blocked &&
                have_front_reading &&
                std::isfinite(actual_speed) &&
                clearance > 2.5 &&
                std::abs(steering) <= 0.15) {

              soft_clearance = safe_distance(
                  steering,
                  param("lateral_extra_margin"),
                  soft_horizon);

              const double speed_ratio =
                  std::max(
                      0.0,
                      std::min(
                          1.0,
                          (clearance - 2.5) / 2.0));

              const double candidate_speed =
                  base_avoid_speed +
                  (max_avoid_speed - base_avoid_speed) *
                  speed_ratio;

              const double check_speed =
                  std::max(
                      std::abs(actual_speed),
                      candidate_speed);

              const double required_distance =
                  check_speed * reaction +
                  check_speed * check_speed /
                      (2.0 * braking) +
                  stop_margin + 0.30;

              if (soft_clearance >= soft_horizon - 1e-6 &&
                  clearance >= required_distance) {

                avoid_speed_limit = candidate_speed;
              }
            }

            // Never exceed the original requested speed.

            speed = std::min(
                speed,
                avoid_speed_limit);

            RCLCPP_INFO_THROTTLE(
                get_logger(), *get_clock(), 500,
                "ADAPTIVE_AVOID | "
                "QD cung: %.2f m | "
                "QD mem: %.2f m | "
                "Lai: %.3f rad | "
                "Gioi han: %.2f m/s | "
                "Toc do: %.2f m/s | Mode: %s",
                clearance,
                soft_clearance,
                steering,
                avoid_speed_limit,
                speed,
                avoid_speed_limit > base_avoid_speed + 0.01 ?
                    "ADAPTIVE" : "CAUTION");

          }

          
          // PREDICTIVE LATERAL CLEARANCE PROTECTION

          const double lateral_horizon =
              std::min(
                  horizon,
                  std::max(
                      0.5,
                      param("lateral_prediction_horizon")));

          const double lateral_margin =
              std::max(
                  0.0,
                  param("lateral_extra_margin"));

          bool lateral_corrected = false;

          if (!gap_fallback &&
              !front_blocked &&
              have_front_reading &&
              speed > 0.0 &&
              clearance > 0.55) {

            const double nominal_soft =
                safe_distance(
                    steering,
                    lateral_margin,
                    lateral_horizon);

            const double hard_reference =
                std::min(
                    clearance,
                    lateral_horizon);

            const bool side_risk =
                nominal_soft < lateral_horizon - 0.10 &&
                nominal_soft + 0.15 < hard_reference;

            if (side_risk) {

              const double reference_steering =
                  steering;

              double best_angle = steering;
              double best_hard = clearance;
              double best_soft = nominal_soft;
              double best_score = nominal_soft;

              const double reference_speed =
                  std::max(
                      std::abs(actual_speed),
                      speed);

              const double required =
                  reference_speed * reaction +
                  reference_speed * reference_speed /
                      (2.0 * braking) +
                  stop_margin;

              const double hard_floor =
                  std::max(
                      0.55,
                      std::min(
                          clearance,
                          std::max(
                              lateral_horizon,
                              required)));

              // Smaller steering adjustments at higher speeds.

              const double adjust_scale =
                  std::max(
                      0.25,
                      std::min(
                          1.0,
                          2.5 /
                          std::max(
                              0.5,
                              std::abs(actual_speed))));

              for (int i = -3; i <= 3; ++i) {

                if (i == 0) {
                  continue;
                }

                const double angle =
                    std::max(
                        -0.35,
                        std::min(
                            0.35,
                            reference_steering +
                            i * 0.04 * adjust_scale));

                const double soft_distance =
                    safe_distance(
                        angle,
                        lateral_margin,
                        lateral_horizon);

                const double score =
                    soft_distance -
                    0.8 * std::abs(
                        angle - reference_steering);

                if (score <= best_score + 0.10) {
                  continue;
                }

                // Do not accept a trajectory that compromises
                // the existing hard collision protection.

                const double hard_distance =
                    safe_distance(angle);

                if (hard_distance < hard_floor) {
                  continue;
                }

                best_angle = angle;
                best_hard = hard_distance;
                best_soft = soft_distance;
                best_score = score;
              }

              if (std::abs(
                      best_angle -
                      reference_steering) > 1e-4) {

                steering = best_angle;
                clearance = best_hard;

                lateral_corrected = true;
                guard_corrected = true;
              }

              // Slow down in tight lateral situations.
              // Never increase the original speed command.

              speed = std::min(
                  speed,
                  param("lateral_adjust_speed"));

              RCLCPP_INFO_THROTTLE(
                  get_logger(), *get_clock(), 500,
                  "SIDE_GUARD | "
                  "QD mem cu: %.2f m | "
                  "QD mem moi: %.2f m | "
                  "QD cung: %.2f m | "
                  "Lai cu: %.3f | "
                  "Lai moi: %.3f | "
                  "Mode: %s",
                  nominal_soft,
                  best_soft,
                  clearance,
                  reference_steering,
                  steering,
                  lateral_corrected ?
                      "CORRECT" : "CAUTION");
            }
          }


          // MULTI-AGENT V3:
          // LOW-SPEED PREDICTIVE AVOIDANCE
          // AND SAFE STEERING MEMORY

          bool multi_close_risk = false;

          if (!front_blocked &&
              have_front_reading &&
              std::isfinite(actual_speed) &&
              actual_speed <= 2.8 &&
              speed > 0.0 &&
              (nearest_distance < 0.90 ||
               clearance < 1.50)) {

            const double soft_horizon =
                std::min(2.0, horizon);

            const double soft_margin =
                param("lateral_extra_margin");

            const double hard_horizon =
                std::min(3.0, horizon);

            const double old_steering = steering;
            const double old_clearance = clearance;

            const double nominal_soft =
                safe_distance(
                    steering,
                    soft_margin,
                    soft_horizon);

            const double required_hard =
                std::max({
                    0.80,
                    actual_speed * reaction +
                    actual_speed * actual_speed /
                        (2.0 * braking) +
                    stop_margin + 0.20,
                    std::min(clearance, 1.50)
                });

            if (nominal_soft < soft_horizon - 0.35 ||
                clearance < required_hard) {

              multi_close_risk = true;

              double best_angle = steering;
              double best_hard =
                  std::min(clearance, hard_horizon);
              double best_soft = nominal_soft;

              const bool nominal_valid =
                  best_hard >= required_hard &&
                  best_soft >= 0.50;

              double best_score =
                  nominal_valid ?
                  best_soft + 0.12 * best_hard :
                  -1e9;

              const bool memory_valid =
                  previous_safe_stamp_ >= 0.0 &&
                  stamp >= previous_safe_stamp_ &&
                  stamp - previous_safe_stamp_ <= 1.0;

              double memory_hard = -1.0;
              double memory_soft = -1.0;
              double memory_score = -1e9;

              auto evaluate_multi =
                  [&](double angle, bool memory) {

                angle = clamp(
                    angle,
                    -max_steering_rad,
                    max_steering_rad);

                const double hard =
                    safe_distance(
                        angle, 0.0, hard_horizon);

                if (hard < required_hard)
                  return;

                const double soft =
                    safe_distance(
                        angle,
                        soft_margin,
                        soft_horizon);

                if (soft < 0.50)
                  return;

                const double curvature =
                    std::abs(
                        std::tan(angle) / wheelbase);

                if (actual_speed * actual_speed *
                    curvature > 2.5)
                  return;

                if (!memory &&
                    nominal_valid &&
                    soft < nominal_soft + 0.15)
                  return;

                if (memory &&
                    nominal_valid &&
                    soft < nominal_soft - 0.05)
                  return;

                const double score =
                    soft + 0.12 * hard -
                    0.25 *
                    std::abs(angle - old_steering);

                if (memory) {
                  memory_hard = hard;
                  memory_soft = soft;
                  memory_score = score;
                }

                if (score > best_score + 0.05) {
                  best_score = score;
                  best_angle = angle;
                  best_hard = hard;
                  best_soft = soft;
                }
              };

              // SEARCH SMALL STEERING CORRECTIONS

              for (int i = -3; i <= 3; ++i) {

                evaluate_multi(
                    old_steering + i * 0.04,
                    false);
              }

              evaluate_multi(0.0, false);

              // REVALIDATE PREVIOUS SAFE STEERING

              if (memory_valid) {

                evaluate_multi(
                    previous_safe_steering_,
                    true);
              }

              bool kept_memory = false;

              if (memory_hard >= required_hard &&
                  memory_soft >= 0.50 &&
                  memory_score >= best_score - 0.12) {

                best_angle = previous_safe_steering_;
                best_hard = memory_hard;
                best_soft = memory_soft;
                kept_memory = true;
              }

              bool accepted = false;

              if (best_hard >= required_hard &&
                  best_soft >= 0.50 &&
                  std::abs(
                      best_angle - old_steering) > 1e-4) {

                // RECHECK FULL HARD TRAJECTORY

                const double full_clearance =
                    safe_distance(best_angle);

                if (full_clearance >= required_hard) {

                  steering = best_angle;
                  clearance = full_clearance;

                  guard_corrected = true;
                  accepted = true;
                }
              }

              // REDUCE SPEED BEFORE ENTERING TIGHT SPACE

              speed = std::min(
                  speed,
                  gap_fallback ? 0.45 : 0.75);

              RCLCPP_INFO_THROTTLE(
                  get_logger(), *get_clock(), 500,
                  "MULTI_V3 | "
                  "Vat can: %.2f m | "
                  "QD cung cu: %.2f m | "
                  "QD cung moi: %.2f m | "
                  "QD mem cu: %.2f m | "
                  "QD mem moi: %.2f m | "
                  "Lai cu: %.3f | "
                  "Lai moi: %.3f | "
                  "Mode: %s",
                  nearest_distance,
                  old_clearance,
                  clearance,
                  nominal_soft,
                  best_soft,
                  old_steering,
                  steering,
                  accepted ?
                    (kept_memory ? "MEMORY" : "CORRECT") :
                    "CAUTION");
            }
          }


          // MULTI-AGENT V4
          // PREDICTIVE BRAKING AND EARLY
          // TRAJECTORY SELECTION

          bool v4_active = false;

          double v4_speed_limit = straight_speed;

          double obstacle_x = 1e9;

          const double v4_soft_margin = 0.15;

          const double v4_heading =
              0.5 * (left_heading + right_heading);

          const bool v4_corridor =
              left_ok &&
              right_ok &&
              left_wall + right_wall >= 1.0 &&
              std::abs(left_heading - right_heading)
                  < 12.0 * rad &&
              std::abs(v4_heading) < 20.0 * rad;

          // DETECT OBSTACLES INSIDE THE TRACK

          if (v4_corridor &&
              !gap_fallback &&
              !front_blocked &&
              have_front_reading &&
              std::isfinite(actual_speed) &&
              speed > 0.0) {

            for (const auto & point : obstacles) {

              if (point.x < 0.65 ||
                  point.x > 4.0) {
                continue;
              }

              const double left_boundary =
                  left_offset +
                  std::tan(left_heading) * point.x;

              const double right_boundary =
                  right_offset +
                  std::tan(right_heading) * point.x;

              const double center =
                  0.5 *
                  (left_boundary + right_boundary);

              // Exclude points close to track walls.

              if (point.y > right_boundary + 0.30 &&
                  point.y < left_boundary - 0.30 &&
                  std::abs(point.y - center) < 0.65) {

                obstacle_x = std::min(
                    obstacle_x,
                    point.x);
              }
            }

            if (obstacle_x < 4.0) {

              const double lookahead =
                  std::min(
                      horizon,
                      std::min(
                          3.5,
                          std::max(
                              2.0,
                              obstacle_x + 0.45)));

              const double old_angle = steering;

              const double old_hard = clearance;

              const double old_soft =
                  safe_distance(
                      steering,
                      v4_soft_margin,
                      lookahead);

              // Intervene only when the current
              // trajectory has limited side clearance.

              if (old_soft < lookahead - 0.10) {

                v4_active = true;

                // EARLY PREDICTIVE BRAKING

                const double approach_speed = 0.75;

                const double comfortable_braking = 1.20;

                const double approach_reserve = 2.0;

                const double approach_reaction = 0.35;

                const double braking_space =
                    std::max(
                        0.0,
                        obstacle_x -
                        approach_reserve -
                        actual_speed *
                            approach_reaction);

                v4_speed_limit =
                    std::min(
                        straight_speed,
                        std::sqrt(
                            approach_speed *
                                approach_speed +
                            2.0 *
                                comfortable_braking *
                                braking_space));

                // EARLY TRAJECTORY SEARCH

                double best_angle = steering;

                double best_hard = clearance;

                double best_soft = old_soft;

                double best_score =
                    old_soft +
                    0.12 * std::min(clearance, 4.0);

                const double required_hard =
                    std::max({
                        0.80,
                        actual_speed * reaction +
                        actual_speed * actual_speed /
                            (2.0 * braking) +
                        stop_margin + 0.20,
                        std::min(clearance, 1.50)
                    });

                const double required_soft =
                    std::min(
                        lookahead,
                        std::max(
                            1.20,
                            obstacle_x + 0.15));

                // Do not make new large steering
                // corrections at high speed.

                if (actual_speed <= 2.8) {

                  auto evaluate_v4 =
                      [&](double angle,
                          bool memory) {

                    angle = clamp(
                        angle,
                        -max_steering_rad,
                        max_steering_rad);

                    const double curvature =
                        std::abs(
                            std::tan(angle) /
                            wheelbase);

                    if (actual_speed * actual_speed *
                        curvature > 2.5) {
                      return;
                    }

                    const double soft =
                        safe_distance(
                            angle,
                            v4_soft_margin,
                            lookahead);

                    if (soft < required_soft ||
                        soft < old_soft + 0.15) {
                      return;
                    }

                    const double hard =
                        safe_distance(angle);

                    if (hard < required_hard) {
                      return;
                    }

                    // Prioritize long trajectories
                    // with additional side clearance.

                    const double score =
                        soft +
                        0.12 * std::min(hard, 4.0) -
                        0.20 *
                            std::abs(
                                angle - old_angle) +
                        (memory ? 0.10 : 0.0);

                    if (score > best_score + 0.03) {

                      best_score = score;
                      best_angle = angle;
                      best_hard = hard;
                      best_soft = soft;
                    }
                  };

                  // Compare left and right candidates.

                  for (int i = -3; i <= 3; ++i) {

                    if (i != 0) {
                      evaluate_v4(
                          old_angle + i * 0.05,
                          false);
                    }
                  }

                  evaluate_v4(0.0, false);

                  // Revalidate previously safe steering.

                  if (previous_safe_stamp_ >= 0.0 &&
                      stamp >= previous_safe_stamp_ &&
                      stamp - previous_safe_stamp_
                          <= 1.0) {

                    evaluate_v4(
                        previous_safe_steering_,
                        true);
                  }
                }

                bool corrected = false;

                if (std::abs(
                        best_angle - old_angle) > 1e-4) {

                  steering = best_angle;

                  clearance = best_hard;

                  guard_corrected = true;

                  corrected = true;
                }

                // Be more cautious when no sufficiently
                // wide trajectory has been identified.

                if (best_soft < required_soft &&
                    obstacle_x < 1.80) {

                  v4_speed_limit =
                      std::min(
                          v4_speed_limit,
                          0.55);
                }

                RCLCPP_INFO_THROTTLE(
                    get_logger(), *get_clock(), 500,
                    "MULTI_V4 | "
                    "Vat can truoc: %.2f m | "
                    "Toc do thuc: %.2f m/s | "
                    "Gioi han: %.2f m/s | "
                    "QD cung cu: %.2f m | "
                    "QD cung moi: %.2f m | "
                    "QD mem cu: %.2f m | "
                    "QD mem moi: %.2f m | "
                    "Lai cu: %.3f | "
                    "Lai moi: %.3f | "
                    "Mode: %s",
                    obstacle_x,
                    actual_speed,
                    v4_speed_limit,
                    old_hard,
                    clearance,
                    old_soft,
                    best_soft,
                    old_angle,
                    steering,
                    corrected ?
                        "EARLY_AVOID" :
                        "PREDICTIVE_BRAKE");
              }
            }
          }


          // MULTI-AGENT V5.1
          // PREDICTIVE TRAJECTORY COMMITMENT

          bool v51_active = false;

          double v52_speed_limit = straight_speed;

          if (!front_blocked &&
              have_front_reading &&
              std::isfinite(actual_speed) &&
              actual_speed <= 2.8 &&
              speed > 0.0) {

            const bool risk =
                nominal_clearance < 2.80 ||
                (v4_active && clearance < 3.50);

            bool memory_valid =
                stamp <= v51_commit_until_ &&
                v51_commit_until_ - stamp <= 0.80;

            if (!risk &&
                !guard_corrected &&
                !v4_active &&
                nominal_clearance >= 3.50) {

              v51_commit_until_ = -1.0;
              memory_valid = false;
            }

            if (risk || memory_valid) {

              const double old_angle = steering;
              const double old_hard = clearance;

              const double hard_horizon =
                  std::min(5.0, horizon);

              const double soft_horizon =
                  std::min(2.5, horizon);

              const double soft_margin =
                  param("lateral_extra_margin");

              const double old_soft =
                  safe_distance(
                      steering,
                      soft_margin,
                      soft_horizon);

              const double required_hard =
                  std::max({
                      1.0,
                      actual_speed * reaction +
                      actual_speed * actual_speed /
                          (2.0 * braking) +
                      stop_margin + 0.30,
                      std::min(clearance, 2.0)
                  });

              const double required_soft =
                  std::max(
                      0.80,
                      old_soft - 0.10);

              auto score_trajectory =
                  [&](double hard,
                      double soft,
                      double angle) {

                return
                    0.65 * std::min(
                        hard, hard_horizon) +
                    0.80 * soft -
                    0.25 * std::abs(
                        angle - old_angle) + v65_side_bonus(angle, hard, soft);
              };

              const double old_score =
                  score_trajectory(
                      old_hard,
                      old_soft,
                      old_angle);

              double best_angle = steering;
              double best_hard = clearance;
              double best_soft = old_soft;
              double best_score = old_score;

              bool committed = false;
              bool selected = false;

              // REVALIDATE COMMITTED STEERING

              if (memory_valid) {

                const double angle =
                    clamp(
                        v51_commit_angle_,
                        -max_steering_rad,
                        max_steering_rad);

                const double hard =
                    safe_distance(angle);

                const double soft =
                    safe_distance(
                        angle,
                        soft_margin,
                        soft_horizon);

                const double curvature =
                    std::abs(
                        std::tan(angle) /
                        wheelbase);

                const double score =
                    score_trajectory(
                        hard, soft, angle);

                if (hard >= required_hard &&
                    soft >= required_soft &&
                    actual_speed * actual_speed *
                        curvature <= 2.5 &&
                    score >= old_score - 0.25) {

                  best_angle = angle;
                  best_hard = hard;
                  best_soft = soft;
                  best_score = score;

                  committed = true;
                  selected = true;

                } else {

                  // Cancel immediately when unsafe.

                  v51_commit_until_ = -1.0;
                  memory_valid = false;
                }
              }

              // SEARCH BOTH SIDES IF NO VALID MEMORY

              const bool search_due =
                  v52_last_search_stamp_ < 0.0 ||
                  stamp < v52_last_search_stamp_ ||
                  stamp - v52_last_search_stamp_
                      >= 0.12;

              if (risk &&
                  !committed &&
                  clearance < 4.65 &&
                  search_due) {

                v52_last_search_stamp_ = stamp;

                auto evaluate_v51 =
                    [&](double angle) {

                  angle = clamp(
                      angle,
                      -max_steering_rad,
                      max_steering_rad);

                  if (std::abs(
                          angle - old_angle) < 0.005)
                    return;

                  const double curvature =
                      std::abs(
                          std::tan(angle) /
                          wheelbase);

                  if (actual_speed * actual_speed *
                      curvature > 2.5)
                    return;

                  const double hard =
                      safe_distance(
                          angle,
                          0.0,
                          hard_horizon);

                  if (hard < required_hard)
                    return;

                  const double soft =
                      safe_distance(
                          angle,
                          soft_margin,
                          soft_horizon);

                  if (soft < required_soft)
                    return;

                  const double reference_hard =
                      std::min(
                          old_hard,
                          hard_horizon);

                  const bool better =
                      hard >= reference_hard + 0.35 ||
                      (hard >= reference_hard - 0.10 &&
                       soft >= old_soft + 0.35);

                  if (!better)
                    return;

                  const double score =
                      score_trajectory(
                          hard, soft, angle);

                  if (score > best_score + 0.15) {

                    best_score = score;
                    best_angle = angle;
                    best_hard = hard;
                    best_soft = soft;

                    selected = true;
                  }
                };

                // Full steering range:
                // -0.35 to +0.35 rad.

                for (int i = -7; i <= 7; ++i) {

                  evaluate_v51(
                      max_steering_rad *
                      static_cast<double>(i) / 7.0);
                }

                evaluate_v51(
                    previous_safe_steering_);
              }

              // Preserve a good avoidance trajectory
              // already found by Map Guard or V4.

              if (!selected &&
                  risk &&
                  guard_corrected &&
                  clearance >=
                      nominal_clearance + 1.0 &&
                  clearance >= required_hard &&
                  old_soft >= required_soft &&
                  actual_speed * actual_speed *
                      std::abs(
                          std::tan(steering) /
                          wheelbase) <= 2.5) {

                selected = true;
              }

              // FINAL HARD COLLISION VALIDATION

              if (selected) {

                const double full_hard =
                    committed ?
                    best_hard :
                    safe_distance(best_angle);

                if (full_hard >= required_hard &&
                    best_soft >= required_soft) {

                  steering = best_angle;
                  clearance = full_hard;

                  v51_active = true;

                 const int passing_side = v65_passing_side(steering, clearance, best_soft);
                 if (passing_side != 0) {
                   v65_preferred_side_ = passing_side;
                   v65_side_until_ = stamp + 0.75;
                 }


                  guard_corrected =
                      guard_corrected ||
                      std::abs(
                          steering -
                          original_steering) > 1e-4;

                  if (!committed) {

                    v51_commit_angle_ = steering;

                    v51_commit_until_ =
                        stamp + 0.75;
                  }

                  // MULTI-AGENT V5.2
                  // ADAPTIVE AVOIDANCE SPEED

                  const double soft_ratio =
                      clamp(
                          (best_soft - 0.80) / 1.70,
                          0.0, 1.0);

                  const double hard_ratio =
                      clamp(
                          (full_hard - 1.0) / 2.50,
                          0.0, 1.0);

                  const double quality =
                      std::min(
                          soft_ratio,
                          hard_ratio);

                  const double clearance_cap =
                      0.75 + 1.05 * quality;

                  const double curvature =
                      std::abs(
                          std::tan(steering) /
                          wheelbase);

                  const double curve_cap =
                      std::sqrt(
                          2.0 /
                          std::max(
                              curvature, 1e-6));

                  const bool wide_path =
                      best_soft >=
                          soft_horizon - 0.10 &&
                      full_hard >= 3.50;

                  if (wide_path) {

                    // No additional fixed
                    // avoidance speed limit.

                    v52_speed_limit =
                        std::min(
                            straight_speed,
                            curve_cap);

                  } else {

                    v52_speed_limit =
                        std::min({
                            straight_speed,
                            clearance_cap,
                            curve_cap
                        });
                  }

                  if (gap_fallback) {
                    v52_speed_limit =
                        std::min(
                            v52_speed_limit,
                            0.45);
                  }
                }
              }

              RCLCPP_INFO_THROTTLE(
                  get_logger(), *get_clock(), 250,
                  "MULTI_V51 | "
                  "Toc do thuc: %.2f | "
                  "QD cung cu: %.2f | "
                  "QD cung moi: %.2f | "
                  "QD mem cu: %.2f | "
                  "QD mem moi: %.2f | "
                  "Lai cu: %.3f | "
                  "Lai moi: %.3f | "
                  "Mode: %s",
                  actual_speed,
                  old_hard,
                  clearance,
                  old_soft,
                  v51_active ?
                      best_soft : old_soft,
                  old_angle,
                  steering,
                  v51_active ?
                      (committed ?
                          "HOLD" : "SELECT") :
                      "KEEP");
            }

          } else {

            v51_commit_until_ = -1.0;
          }

         if (v65_target_valid) {
           RCLCPP_INFO_THROTTLE(
               get_logger(), *get_clock(), 500,
               "MULTI_V651 | Target X: %.2f m | Target Y: %.2f m | "
               "Target speed: %.2f m/s | Ego speed: %.2f m/s | "
               "Fit error: %.3f m | Clearance: %.2f m | Steering: %.3f | Side: %s | Mode: %s",
               v65_target_x, v65_target_y, v65_target_speed, actual_speed,
               v65_fit_error_, clearance, steering,
               v65_preferred_side_>0?"LEFT":(v65_preferred_side_<0?"RIGHT":"NONE"),
               v51_active && v65_preferred_side_!=0?"PASS_PREFERENCE":"TRACKING");
         }

          RCLCPP_INFO_THROTTLE(
              get_logger(), *get_clock(), 500,
              "MAP_GUARD | Toc do thuc: %.2f | "
              "QD cu: %.2f | QD moi: %.2f | "
              "Trai: %.2f | Phai: %.2f | "
              "Lai: %.3f | Mode: %s",
              actual_speed,
              nominal_clearance,
              clearance,
              left_clearance,
              right_clearance,
              steering,
              guard_corrected ? "AVOID" : "NORMAL");

          // Calculate a speed limit from the available
          // braking distance.
          const double available_distance =
              std::max(0.0, clearance - stop_margin);

          const double bt = braking * reaction;

          const double safe_speed = std::max(
              0.0,
              std::sqrt(bt * bt +
                  2.0 * braking * available_distance) - bt);

          speed = std::min(speed, safe_speed);

          if (clearance <= stop_margin ||
              front_blocked ||
              !have_front_reading) {

            speed = 0.0;
          }

          RCLCPP_INFO_THROTTLE(
              get_logger(), *get_clock(), 500,
              "GUARD | Khoang an toan: %.2f m | "
              "Lai cu: %.3f | Lai moi: %.3f | "
              "Toc do an toan: %.2f m/s | Trang thai: %s",
              clearance,
              original_steering,
              steering,
              safe_speed,
              speed <= 0.0 ? "STOP" :
              (guard_corrected ? "CORRECT" : "NORMAL"));


          if (gap_fallback) {

            const double min_clearance =
                std::max(
                    stop_margin,
                    param("gap_recovery_clearance"));

            if (clearance < min_clearance) {
              speed = 0.0;
            }

            RCLCPP_INFO_THROTTLE(
                get_logger(), *get_clock(), 500,
                "GAP_RECOVERY | Vat can gan nhat: %.2f m | "
                "Goc vat can: %.1f do | "
                "QD an toan: %.2f m | "
                "Lai: %.3f | Toc do: %.2f | Mode: %s",
                nearest_distance,
                nearest_angle / rad,
                clearance,
                steering,
                speed,
                speed > 0.0 ? "RECOVER" : "STOP");
          }

          // TRAJECTORY-AWARE CORNER SPEED

          const double corner_speed_before = speed;

          if (!gap_fallback &&
              !front_blocked &&
              have_front_reading &&
              std::isfinite(actual_speed) &&
              std::isfinite(front_clearance) &&
              speed > 0.0 &&
              front_clearance >= 0.80 &&
              front_clearance < 2.50 &&
              clearance >= 1.50 &&
              std::abs(steering) <= 0.25 &&
              (guard_corrected ||
               std::abs(original_steering) >= 0.08 ||
               std::abs(steering) >= 0.08)) {

            // Gradually increase the permitted speed
            // according to available frontal clearance.

            const double corner_ratio =
                std::max(
                    0.0,
                    std::min(
                        1.0,
                        (front_clearance - 0.80) / 0.70));

            const double corner_assist =
                0.90 + 0.30 * corner_ratio;

            // Limit speed according to steering curvature.

            const double corner_curvature =
                std::abs(
                    std::tan(steering) / wheelbase);

            const double corner_curve_limit =
                corner_curvature > 1e-6 ?
                std::sqrt(2.0 / corner_curvature) :
                straight_speed;

            const double corner_candidate =
                std::min({
                    corner_assist,
                    corner_base_speed,
                    corner_curve_limit,
                    safe_speed,
                    param("corner_assist_max_speed"),
                    param("lateral_adjust_speed"),
                    straight_speed
                });

            if (corner_candidate > speed + 0.05) {

              const double corner_soft_horizon =
                  std::min(
                      horizon,
                      param("lateral_prediction_horizon"));

              // Check the FINAL steering trajectory,
              // after both Map Guard and Side Guard.

              const double corner_soft_clearance =
                  safe_distance(
                      steering,
                      param("lateral_extra_margin"),
                      corner_soft_horizon);

              const double corner_check_speed =
                  std::max(
                      std::abs(actual_speed),
                      corner_candidate);

              const double corner_required =
                  corner_check_speed * reaction +
                  corner_check_speed *
                      corner_check_speed /
                      (2.0 * braking) +
                  stop_margin + 0.30;

              const bool corner_safe =
                  corner_soft_clearance >=
                      corner_soft_horizon - 1e-6 &&
                  clearance >= corner_required;

              if (corner_safe) {
                speed = corner_candidate;
              }

              RCLCPP_INFO_THROTTLE(
                  get_logger(), *get_clock(), 500,
                  "CORNER_SPEED | "
                  "Phia truoc: %.2f m | "
                  "QD cung: %.2f m | "
                  "QD mem: %.2f m | "
                  "Lai: %.3f rad | "
                  "Toc do cu: %.2f m/s | "
                  "Toc do moi: %.2f m/s | "
                  "Mode: %s",
                  front_clearance,
                  clearance,
                  corner_soft_clearance,
                  steering,
                  corner_speed_before,
                  speed,
                  corner_safe ?
                      "ASSIST" : "CAUTION");
            }
          }

          // MULTI-AGENT V3 SPEED CAP

          if (multi_close_risk) {
            speed = std::min(
                speed,
                gap_fallback ? 0.45 : 0.75);
          }

          // MULTI-AGENT V4 FINAL SPEED CAP

          if (v4_active) {
            speed = std::min(
                speed,
                v4_speed_limit);
          }

          // V5.2 ADAPTIVE SPEED CAP

          if (v51_active) {

            const double before_v52 = speed;

            speed = std::min(
                speed,
                v52_speed_limit);

            RCLCPP_INFO_THROTTLE(
                get_logger(), *get_clock(), 500,
                "MULTI_V52 | "
                "QD an toan: %.2f m | "
                "Lai: %.3f rad | "
                "Toc do truoc: %.2f m/s | "
                "Gioi han V52: %.2f m/s | "
                "Toc do sau: %.2f m/s | "
                "Mode: %s",
                clearance,
                steering,
                before_v52,
                v52_speed_limit,
                speed,
                speed < before_v52 - 0.01 ?
                    "ADAPTIVE_LIMIT" :
                    "FREE");
          }


          // MULTI-AGENT V5.3
          // FINAL TRAJECTORY SPEED CONTROL

          if (v51_active &&
              !gap_fallback &&
              !front_blocked &&
              have_front_reading &&
              !multi_close_risk &&
              std::isfinite(actual_speed) &&
              std::isfinite(front_clearance) &&
              speed > 0.0 &&
              actual_speed <= 2.8 &&
              front_clearance >= 3.0 &&
              nearest_distance >= 0.90 &&
              clearance >= 4.0 &&
              std::abs(steering) <= 0.06) {

            const double before_v53 = speed;

            // Calculate speed from FINAL steering,
            // not the original Follow-the-Gap angle.

            const double final_curvature =
                std::abs(
                    std::tan(steering) / wheelbase);

            const double final_curve_cap =
                std::sqrt(
                    2.0 /
                    std::max(final_curvature, 1e-6));

            // Additional stopping-distance reserve.

            const double reserve = 0.45;

            const double usable_distance =
                std::max(
                    0.0,
                    clearance -
                    stop_margin -
                    reserve);

            const double final_brake_cap =
                std::max(
                    0.0,
                    std::sqrt(
                        bt * bt +
                        2.0 * braking * usable_distance)
                    - bt);

            // Conservative initial release speed.
            // Avoid crossing the V5.1 activation
            // threshold of 2.8 m/s.

            double candidate =
                std::min({
                    straight_speed,
                    2.60,
                    final_curve_cap,
                    final_brake_cap,
                    safe_speed,
                    clearance_speed,
                    v52_speed_limit
                });

            // Preserve V4 predictive braking.

            if (v4_active) {

              candidate = std::min(
                  candidate,
                  v4_speed_limit);
            }

            bool released = false;

            double final_soft = 0.0;

            double required = 0.0;

            if (candidate > speed + 0.05) {

              const double check_speed =
                  std::max(
                      std::abs(actual_speed),
                      candidate);

              required =
                  check_speed * reaction +
                  check_speed * check_speed /
                      (2.0 * braking) +
                  stop_margin + reserve;

              const double soft_horizon =
                  std::max(2.5, required);

              if (soft_horizon <= horizon &&
                  clearance >= required) {

                // Recheck the final trajectory
                // with additional lateral clearance.

                final_soft =
                    safe_distance(
                        steering,
                        param("lateral_extra_margin"),
                        soft_horizon);

                if (final_soft >=
                    soft_horizon - 1e-6) {

                  speed = candidate;

                  released = true;
                }
              }

              RCLCPP_INFO_THROTTLE(
                  get_logger(), *get_clock(), 500,
                  "MULTI_V53 | "
                  "Toc do thuc: %.2f m/s | "
                  "Toc do cu: %.2f m/s | "
                  "Toc do moi: %.2f m/s | "
                  "QD cung: %.2f m | "
                  "QD mem: %.2f m | "
                  "QD yeu cau: %.2f m | "
                  "Lai: %.3f rad | "
                  "Mode: %s",
                  actual_speed,
                  before_v53,
                  speed,
                  clearance,
                  final_soft,
                  required,
                  steering,
                  released ?
                      "SPEED_RELEASE" :
                      "CAUTION");
            }
          }

          // ADAPTIVE SPEED OPTIMIZATION


          // V6.6.2: static-only final-trajectory speed release.
          // Never release a stop, a narrow soft corridor, or a moving/unknown obstacle.
          // This does not change steering or the existing role cap/ramp.
          if (!gap_fallback && !front_blocked && have_front_reading &&
              !multi_close_risk && !lateral_corrected &&
              std::isfinite(actual_speed) && actual_speed >= 0.0 && actual_speed <= 2.2 &&
              std::isfinite(front_clearance) && front_clearance >= 2.0 &&
              speed >= 0.65 && speed < 1.80 &&
              (v51_active || guard_corrected) && clearance >= 4.0 &&
              std::abs(steering) <= 0.15 && horizon >= 3.5 &&
              (!v4_active || obstacle_x >= 1.80) &&
              std::abs(rclcpp::Time(track_odom_->header.stamp).seconds()-stamp) <= 0.10) {
            const double old = speed;
            const double margin = std::max(0.15, lateral_margin);
            const double curvature = std::abs(std::tan(steering)/wheelbase);
            const double curve_cap = std::sqrt(1.5/std::max(curvature,1e-6));
            const double candidate = std::min({1.8, straight_speed, curve_cap,
                safe_speed, clearance_speed,
                v51_active ? v52_speed_limit : straight_speed});
            const double v = std::max(candidate,actual_speed);
            const double required = std::max(3.5,
                v*std::max(reaction,0.35)+v*v/(2.0*braking)+stop_margin+0.50);
            double soft = 0.0;
            const char *reason = "NO_ADVANTAGE";
            if (candidate > speed+0.10 && required <= horizon && clearance >= required) {
              soft = safe_distance(steering,margin,required);
              if (soft < required-1e-6) {
                reason = "SOFT_BLOCK";
              } else {
                // Every nearby return must agree with a known occupied map cell.
                // Unmatched points (including potential opponents) block release.
                // Association is conservative but not a proof of object identity.
                const double association = 0.12 + cell_margin;
                const int radius = static_cast<int>(std::ceil(association/resolution));
                const double threshold = param("map_guard_occupied_threshold");
                bool static_only = true;
                int checked = 0;
                for (const auto &p: obstacles) {
                  if (std::hypot(p.x,p.y)>6.0) continue;
                  ++checked;
                  const double wx=pose.position.x+vehicle_cos*p.x-vehicle_sin*p.y;
                  const double wy=pose.position.y+vehicle_sin*p.x+vehicle_cos*p.y;
                  const double gx=mc*(wx-origin_x)+ms*(wy-origin_y);
                  const double gy=-ms*(wx-origin_x)+mc*(wy-origin_y);
                  const int ix=static_cast<int>(std::floor(gx/resolution));
                  const int iy=static_cast<int>(std::floor(gy/resolution));
                  bool matched=false;
                  for(int dy=-radius;dy<=radius && !matched;++dy) {
                    for(int dx=-radius;dx<=radius;++dx) {
                      const int xx=ix+dx, yy=iy+dy;
                      if(xx<0||yy<0||xx>=static_cast<int>(grid.info.width)||
                         yy>=static_cast<int>(grid.info.height)) continue;
                      if(std::hypot((xx+0.5)*resolution-gx,(yy+0.5)*resolution-gy)>association) continue;
                      const int value=grid.data[static_cast<std::size_t>(yy)*grid.info.width+xx];
                      if(value>=0 && value>=threshold) {matched=true;break;}
                    }
                  }
                  if(!matched) {static_only=false;break;}
                }
                if(static_only && checked>0) {
                  speed=candidate;
                  reason="RELEASE";
                } else reason="UNMATCHED_OBSTACLE";
              }
            } else if(candidate>speed+0.10) reason="HARD_BLOCK";
            RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 500,
                "V662_SPEED | Old: %.2f | New: %.2f | Hard: %.2f | Soft: %.2f | Need: %.2f | Steer: %.3f | Mode: %s",
                old,speed,clearance,soft,required,steering,reason);
          }

          // Role cap may only reduce the baseline requested speed.
          const double role_requested_cap = param("role_speed_limit");
          const double role_cap = std::isfinite(role_requested_cap) ?
              std::max(0.0, std::min(15.0, role_requested_cap)) : 0.0;
          speed = std::min(speed, role_cap);
          RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
              "ROLE_V66 | Overtaking: %s | Cap: %.2f",
              get_parameter("overtaking_enabled").as_bool() ? "ON" : "OFF", role_cap);
          double v686_accel = param("speed_acceleration");
          // V6.8.7: simulation-only final speed envelope. Keep the proven 5 m/s
          // baseline for low-speed phases; only release after a fresh footprint check.
          if (role_cap > 5.0 && std::isfinite(actual_speed) &&
              std::isfinite(steering) && speed > 0.0 && !front_blocked && have_front_reading) {
            const double old = speed;
            const double kappa = std::abs(std::tan(steering)/wheelbase);
            const double wz = track_odom_->twist.twist.angular.z;
            const double measured_kappa = actual_speed > 0.8 && std::isfinite(wz) ?
                std::abs(wz)/actual_speed : 0.0;
            const double effective_kappa = std::max({kappa, measured_kappa, 1e-6});
            const double lateral_accel = std::max(2.5, std::min(7.5, param("v68_lateral_accel")));
            const double curve_cap = std::sqrt(lateral_accel/effective_kappa);
            // The bridge checks the installed Gym straight-line brake model before racing.
            // Keep the old conservative planning brake for the other guards.
            const double high_brake = std::min(5.0, std::max(braking, 5.0 - 2.0*std::max(0.0,std::min(1.0,effective_kappa/0.15))));
            const double t_react = std::max(0.30, reaction);
            const double reserve = stop_margin + 0.50;
            const auto stop_distance = [&](double v) { return v*t_react+v*v/(2.0*high_brake)+reserve; };
            const auto brake_cap = [&](double d) {
              const double btr = high_brake*t_react;
              return std::max(0.0,std::sqrt(btr*btr+2.0*high_brake*std::max(0.0,d-reserve))-btr);
            };
            // Continuous turn/exit envelope, rather than a discontinuous steering threshold.
            const double corner_target = std::max(5.0,std::min(15.0,param("v67_corner_target")+5.0));
            const double turn_blend = std::max(0.0,std::min(1.0,(effective_kappa-0.035)/0.115));
            double goal = role_cap + (std::min(role_cap,corner_target)-role_cap)*turn_blend;
            if (guard_corrected || v4_active) goal = std::min(goal, 15.0);
            double trial = std::min({goal, curve_cap, std::max(5.0,actual_speed+9.0)});
            // Short curved arcs cannot satisfy a fixed 2.5 m minimum.
            // Only use a shorter preview at low speed, with the SAME brake
            // reserve, soft footprint and static association checks.
            const bool compact_turn = kappa >= 0.20 &&
                actual_speed <= 4.5 && std::abs(steering) <= 0.23;
            // Curve cap and full stopping distance remain mandatory.
            if (compact_turn) trial=std::min(trial,6.5);
            // Permit shorter visible arcs only at low speed. The full stopping
            // distance and the same padded footprint remain mandatory.
            const double minimum_preview = compact_turn ?
                std::max(1.35,std::min(2.5,0.95/std::max(kappa,1e-6))) : 2.5;
            const bool exit_open = actual_speed <= 7.0 && effective_kappa <= 0.15 &&
                front_clearance >= 2.5 && nearest_distance >= 0.70 &&
                std::abs(nearest_angle) >= 0.90;
            // Limit constant-curvature prediction to the visible forward arc.
            double arc_limit = std::min(v67_sensor_horizon, 1.0/std::max(kappa,1e-6));
            // Require a fresh, valid central scan for long straight acceleration.
            double central = scan->range_max;
            int central_count=0;
            for(std::size_t i=0;i<scan->ranges.size();++i) {
              const double a=scan->angle_min+i*scan->angle_increment;
              if(std::abs(a)>0.0523598776) continue;
              const double d=scan->ranges[i];
              if(std::isfinite(d) && d>=scan->range_min && d<=scan->range_max) {
                central=std::min(central,d); ++central_count;
              }
            }
            if (std::abs(steering)<0.04) arc_limit=std::min(arc_limit,std::max(0.0,central-0.6));
            const bool fresh = central_count>=10 && !v67_long_points.empty() &&
                std::isfinite(wz) && std::abs(now().seconds()-stamp)<=0.15 &&
                std::abs(rclcpp::Time(track_odom_->header.stamp).seconds()-stamp)<=0.10;
            double checked=0.0, candidate=old;
            const char *mode="BASELINE";
            if (trial>old+0.08 || actual_speed>4.5 || old>4.5) {
              const double requested = std::max(minimum_preview,stop_distance(std::max({trial,actual_speed,old})));
              const double limit=std::min(arc_limit,requested);
              if(fresh && limit>0.0) {
                checked=safe_distance(steering,std::max(0.10,lateral_margin),limit,true);
                const double envelope=std::min(curve_cap,brake_cap(checked));
                // Never keep a high command beyond the newly observed envelope.
                if(actual_speed>4.5 || old>4.5) {
                  speed=std::min(speed,envelope);
                  if(actual_speed>5.0 && checked+1e-6<stop_distance(actual_speed)) speed=0.0;
                  mode="HIGH_GUARD";
                }
                candidate=std::min({trial,envelope,role_cap});
                // V687: additional side-clear exit gate. The old route to
                // release stays intact. The new route requires a checked 3 m
                // padded corridor, independent of the raw forward ray.
                // All stop, dynamic/unknown-object and close-risk guards remain.
                const bool side_clear_exit = effective_kappa <= 0.20 &&
                    front_clearance >= 1.80 && nearest_distance >= 0.70 &&
                    std::abs(nearest_angle) >= 0.65 && checked >= 3.0 &&
                    clearance >= 3.0;
                if(speed>0.0 && candidate>speed+0.08 && checked>=minimum_preview-1e-6 &&
                   checked+1e-6>=stop_distance(std::max(actual_speed,candidate)) &&
                   !gap_fallback && !multi_close_risk && !lateral_corrected &&
                   std::abs(track_odom_->twist.twist.linear.y)<=0.35 &&
                   ((nearest_distance>=0.90 && front_clearance>=2.0) || exit_open || side_clear_exit) &&
                   (!v4_active || obstacle_x>=1.8 || exit_open || side_clear_exit) &&
                   std::abs(steering)<=(compact_turn ? 0.23 : 0.18)) {
                  // Reject a boost when any nearby return cannot be associated with
                  // the static map. Association is a heuristic, not object identity.
                  const double assoc=0.12+cell_margin;
                  const int cells=static_cast<int>(std::ceil(assoc/resolution));
                  bool static_only=true;
                  int count=0;
                  for(const auto &p:v67_long_points) {
                    if(std::hypot(p.x,p.y)>std::max(6.0,checked+1.0)) continue;
                    ++count;
                    const double wx=pose.position.x+vehicle_cos*p.x-vehicle_sin*p.y;
                    const double wy=pose.position.y+vehicle_sin*p.x+vehicle_cos*p.y;
                    const double gx=mc*(wx-origin_x)+ms*(wy-origin_y);
                    const double gy=-ms*(wx-origin_x)+mc*(wy-origin_y);
                    const int ix=static_cast<int>(std::floor(gx/resolution));
                    const int iy=static_cast<int>(std::floor(gy/resolution));
                    bool match=false;
                    for(int dy=-cells;dy<=cells&&!match;++dy) for(int dx=-cells;dx<=cells;++dx) {
                      const int xx=ix+dx, yy=iy+dy;
                      if(xx<0||yy<0||xx>=static_cast<int>(grid.info.width)||yy>=static_cast<int>(grid.info.height)) continue;
                      if(std::hypot((xx+0.5)*resolution-gx,(yy+0.5)*resolution-gy)>assoc) continue;
                      const int val=grid.data[static_cast<std::size_t>(yy)*grid.info.width+xx];
                      if(val>=0 && val>=occupied_threshold) {match=true;break;}
                    }
                    if(!match) {static_only=false;break;}
                  }
                  if(static_only && count>0) {
                    speed=candidate;mode=compact_turn ? "TURN_RELEASE" : (exit_open ? "EXIT_RELEASE" : (side_clear_exit ? "SIDE_EXIT_RELEASE" : "RELEASE"));
                    const bool open_straight = !guard_corrected && !v4_active &&
                        effective_kappa <= 0.035 && front_clearance >= 4.0;
                    // Command ramp bounded by a nominal combined acceleration budget.
                    // Use max(actual,candidate) to avoid overestimating grip at exit.
                    const double v_for_grip=std::max(actual_speed,candidate);
                    const double ay=v_for_grip*v_for_grip*effective_kappa;
                    const double grip_ax=std::sqrt(std::max(0.0,81.0-ay*ay));
                    const double ramp_target=open_straight ? 9.0 : 8.5;
                    // Nominal Gym power limit above v_switch; do not command more
                    // acceleration than the model can deliver at the current speed.
                    const double power_ax=9.51*std::min(1.0,7.319/std::max(0.1,actual_speed));
                    v686_accel=std::max(0.1,std::min({ramp_target,grip_ax,power_ax}));
                  }
                  else mode="UNKNOWN_OBJECT";
                } else if (candidate>speed+0.08 && speed>0.0) {
                  // Diagnose the first failed gate rather than obscuring it.
                  if (checked < minimum_preview-1e-6) mode="PREVIEW_GATE";
                  else if (checked+1e-6 < stop_distance(std::max(actual_speed,candidate))) mode="STOP_DISTANCE_GATE";
                  else if (gap_fallback) mode="RECOVERY_GATE";
                  else if (multi_close_risk) mode="CLOSE_RISK_GATE";
                  else if (lateral_corrected) mode="LATERAL_GATE";
                  else if (!(std::abs(track_odom_->twist.twist.linear.y)<=0.35)) mode="SLIP_GATE";
                  else if (!((nearest_distance>=0.90 && front_clearance>=2.0) || exit_open || side_clear_exit)) mode="FRONT_SIDE_GATE";
                  else if (v4_active && !(obstacle_x>=1.8 || exit_open || side_clear_exit)) mode="V4_GATE";
                  else mode="STEERING_GATE";
                } else if (speed>0.0 && envelope+0.08<trial) {
                  mode="ENVELOPE_LIMIT";
                }
              } else if (actual_speed>4.5 || old>4.5) {
                speed=0.0; mode="STALE_OR_UNOBSERVED";
              }
              RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 500,
                  "V687_SPEED | Actual: %.2f | Old: %.2f | New: %.2f | Curve cap: %.2f | Checked: %.2f | Stop need: %.2f | Brake: %.2f | Arc: %.2f | Trial: %.2f | Accel: %.2f | Mode: %s",
                  actual_speed,old,speed,curve_cap,checked,stop_distance(std::max(actual_speed,speed)),high_brake,arc_limit,trial,v686_accel,mode);
            }
          }
          const double speed_before_ramp = speed;

          const double speed_dt =
              (dt > 0.0 && dt < 0.25) ?
              std::min(dt, 0.10) : 0.05;

          const double acceleration =
              std::max(
                  0.1,
                  v686_accel);

          // Gradual acceleration.
          // Immediate deceleration remains available.
          if (speed > previous_speed_command_) {

            speed = std::min(
                speed,
                previous_speed_command_ +
                acceleration * speed_dt);
          }

          RCLCPP_INFO_THROTTLE(
              get_logger(), *get_clock(), 500,
              "SPEED_OPT | Toc do thuc: %.2f m/s | "
              "Muc tieu: %.2f m/s | "
              "Lenh cuoi: %.2f m/s | "
              "QD an toan: %.2f m | "
              "Goc cua: %.1f do | Mode: %s",
              actual_speed,
              speed_before_ramp,
              speed,
              clearance,
              turn_deg,
              gap_fallback ? "RECOVERY" :
              (guard_corrected ? "AVOID" : "NORMAL"));

          // STORE VALIDATED FINAL STEERING

          if (speed > 0.0 &&
              clearance >= 0.80 &&
              !front_blocked &&
              have_front_reading) {

            previous_safe_steering_ = steering;
            previous_safe_stamp_ = stamp;
          }

          command.drive.speed = speed;
            command.drive.steering_angle = steering;
            RCLCPP_INFO_THROTTLE(
              get_logger(), *get_clock(), 50,
              "Vung tranh: %zu tia | Gap: %zu tia | Tam gap: %.1f do | Tia chon: %.1f do | Huong bam: %.1f do | Lai: %.3f rad | Toc do du kien: %.2f m/s | Phia truoc: %.2f m | Trai: %.2f | Phai: %.2f | Bu: %.1f do | Heading: %.1f do | Wall: %.2f | Chon: %s",
              blocked_count, best_length, center_angle * 180.0 / std::acos(-1.0), target_deg, aim_angle * 180.0 / std::acos(-1.0),
              steering, speed, front_clearance,
              left_wall, right_wall, side_center_bias / rad,
             wall_heading_deg, wall_weight,
              kept_previous_gap ? "giu gap" : "gap rong nhat");
          } else {
            have_previous_target_ = false;
            RCLCPP_INFO_THROTTLE(
              get_logger(), *get_clock(), 1000, "Khong tim thay gap");
          }
        } else {
          have_previous_target_ = false;
          RCLCPP_INFO_THROTTLE(
            get_logger(), *get_clock(), 1000, "Khong co diem phan hoi trong vung truoc");
        }
        previous_speed_command_ = command.drive.speed;
        drive_pub_->publish(command);
      });
  }

private:
  nav_msgs::msg::OccupancyGrid::ConstSharedPtr track_map_;
  nav_msgs::msg::Odometry::ConstSharedPtr track_odom_;

  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;

  struct V65Sample { double t, x, y; };
  std::vector<V65Sample> v65_history_;
  double v65_last_update_ = -1.0;
  double v65_vx_ = 0.0, v65_vy_ = 0.0;
  double v65_fit_error_ = 0.0;
  bool v65_track_valid_ = false;
  int v65_preferred_side_ = 0;
  double v65_side_until_ = -1.0;

  double previous_speed_command_ = 0.0;

  double v51_commit_angle_ = 0.0;
  double v51_commit_until_ = -1.0;
  double v52_last_search_stamp_ = -1.0;


  // MULTI-AGENT V3 MEMORY
  double previous_safe_steering_ = 0.0;
  double previous_safe_stamp_ = -1.0;

  bool have_previous_target_ = false;
  double previous_target_angle_ = 0.0;
  double last_target_stamp_ = 0.0;
  rclcpp::Publisher<ackermann_msgs::msg::AckermannDriveStamped>::SharedPtr drive_pub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<GapFollowNode>());
  rclcpp::shutdown();
  return 0;
}
