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

          auto map_collision =
              [&](double rear_x,
                  double rear_y,
                  double relative_yaw) -> bool {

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
                std::abs(sn) * map_half_width;

            const double by =
                std::abs(sn) * map_half_length +
                std::abs(c) * map_half_width;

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
                    std::abs(ly) > map_half_width)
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
                    value >= param(
                        "map_guard_occupied_threshold"))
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

          // Predict vehicle motion using a bicycle model.
          auto safe_distance = [&](
              double angle,
              double extra_side_margin = 0.0,
              double check_limit = -1.0) -> double {

            const double limit =
                check_limit > 0.0 ?
                std::min(horizon, check_limit) :
                horizon;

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
              if (map_collision(x, y, yaw)) {
                return std::max(0.0, travel - step);
              }

              // Check the predicted vehicle footprint.
              for (const auto & point : obstacles) {

                const double dx = point.x - x;
                const double dy = point.y - y;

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

          // ADAPTIVE SPEED OPTIMIZATION

          const double speed_before_ramp = speed;

          const double speed_dt =
              (dt > 0.0 && dt < 0.25) ?
              std::min(dt, 0.10) : 0.05;

          const double acceleration =
              std::max(
                  0.1,
                  param("speed_acceleration"));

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

  double previous_speed_command_ = 0.0;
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
