#include <ArNetworking/ArNetworking.h>
#include <Aria/Aria.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <tf2/LinearMath/Quaternion.hpp>
#include <tf2/utils.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/transform_broadcaster.hpp>

#include "omron_agv/action/move_base.hpp"
#include "omron_agv/msg/omron.hpp"
#include "omron_agv/srv/dock_request.hpp"

namespace {

using namespace std::chrono_literals;
using SteadyClock = std::chrono::steady_clock;
using MoveBase = omron_agv::action::MoveBase;
using GoalHandle = std::shared_ptr<rclcpp_action::ServerGoalHandle<MoveBase>>;
using DockRequest = omron_agv::srv::DockRequest;

constexpr double radians_per_degree = 0.017453292519943295;
constexpr double max_forward_speed = 1.0;
constexpr double max_reverse_speed = 0.25;
constexpr double max_rotation_speed = 50.0 * radians_per_degree;
constexpr double stop_ratio_percent = 0.1;
constexpr auto velocity_timeout = 200ms;
constexpr auto interpolated_pose_timeout = 1s;

// Preserve the ROS 1 actionlib status codes carried by the Omron message.
enum class NavigationStatus : uint8_t {
    pending = 0,
    active = 1,
    succeeded = 3,
    aborted = 4,
    rejected = 5,
};

NavigationStatus navigationStatus(std::string_view status) {
    if (status.find("Failed: Cannot find path") != std::string_view::npos) {
        return NavigationStatus::rejected;
    }
    if (status.find("Failed") != std::string_view::npos) {
        return NavigationStatus::aborted;
    }
    if (status.find("Arrived") != std::string_view::npos) {
        return NavigationStatus::succeeded;
    }
    if (status.find("Undocking") != std::string_view::npos ||
        status.find("Going") != std::string_view::npos) {
        return NavigationStatus::active;
    }
    return NavigationStatus::pending;
}

struct RobotPose {
    double x_mm;
    double y_mm;
    double yaw_deg;
};

std::optional<RobotPose> poseCommand(const geometry_msgs::msg::Pose &pose,
                                     const std::string &frame) {
    const double x_mm = pose.position.x * 1000.0;
    const double y_mm = pose.position.y * 1000.0;
    const auto &q = pose.orientation;
    const double norm = std::hypot(std::hypot(q.x, q.y), std::hypot(q.z, q.w));
    constexpr double min_coordinate = std::numeric_limits<ArTypes::Byte4>::min();
    constexpr double max_coordinate = std::numeric_limits<ArTypes::Byte4>::max();

    if ((!frame.empty() && frame != "map") ||
        !std::isfinite(x_mm) || x_mm < min_coordinate || x_mm > max_coordinate ||
        !std::isfinite(y_mm) || y_mm < min_coordinate || y_mm > max_coordinate ||
        !std::isfinite(norm) || norm == 0.0) {
        return std::nullopt;
    }
    const tf2::Quaternion normalized(q.x / norm, q.y / norm, q.z / norm, q.w / norm);
    return RobotPose{x_mm, y_mm, tf2::getYaw(normalized) / radians_per_degree};
}

class RobotStatusNode final : public rclcpp::Node {
public:
    RobotStatusNode() : Node("status") {
        const auto host = declare_parameter<std::string>("host", "10.10.10.10");
        const auto port = declare_parameter<std::string>("port", "7272");
        const auto user = declare_parameter<std::string>("user", "steve");

        client_.enforceProtocolVersion("5MTX");
        ArArgumentBuilder args;
        args.addPlain("-host");
        args.addPlain(host.c_str());
        args.addPlain("-p");
        args.addPlain(port.c_str());
        args.addPlain("-u");
        args.addPlain(user.c_str());
        args.addPlain("-np");
        ArClientSimpleConnector connector(&args);
        connector.parseArgs();
        if (!connector.connectClient(&client_)) {
            throw std::runtime_error("Could not connect to Omron at " + host + ":" + port);
        }
        RCLCPP_INFO(get_logger(), "Connected to Omron at %s:%s", host.c_str(), port.c_str());

        status_pub_ = create_publisher<omron_agv::msg::Omron>("robot_status", 100);
        odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("odom", 50);
        transform_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
        velocity_sub_ = create_subscription<geometry_msgs::msg::Twist>(
            "cmd_vel", 10, [this](const geometry_msgs::msg::Twist &msg) { onVelocity(msg); });
        goal_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
            "/move_base_simple/goal", 10, [this](const geometry_msgs::msg::PoseStamped &msg) {
                onPoseCommand("gotoPose", msg.pose, msg.header.frame_id);
            });
        initial_pose_sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
            "/initialpose", 10,
            [this](const geometry_msgs::msg::PoseWithCovarianceStamped &msg) {
                onPoseCommand("localizeToPose", msg.pose.pose, msg.header.frame_id);
            });
        dock_service_ = create_service<DockRequest>(
            "dock", [this](const DockRequest::Request::SharedPtr,
                           DockRequest::Response::SharedPtr response) {
                response->result = !active_goal_ && stopManualDrive() && send("dock");
            });
        move_base_ = rclcpp_action::create_server<MoveBase>(
            this, "move_base",
            [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const MoveBase::Goal> goal) {
                if (active_goal_ || !client_.isConnected() || !client_.dataExists("gotoPose") ||
                    !client_.dataExists("updateStrings") || !client_.dataExists("stop") ||
                    !poseCommand(goal->target_pose.pose, goal->target_pose.header.frame_id)) {
                    return rclcpp_action::GoalResponse::REJECT;
                }
                return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
            },
            [this](const GoalHandle &goal) {
                if (goal == active_goal_ && send("stop")) {
                    return rclcpp_action::CancelResponse::ACCEPT;
                }
                return rclcpp_action::CancelResponse::REJECT;
            },
            [this](const GoalHandle &goal) { startGoal(goal); });

        telemetry_.status.battery_voltage = std::numeric_limits<float>::quiet_NaN();
        telemetry_.status.current_draw = std::numeric_limits<float>::quiet_NaN();

        const bool has_numbers = requestTelemetry("updateNumbers", numbers_cb_, 50);
        const bool has_x = requestTelemetry("DataStore_RobotPoseInterpolated_X", x_cb_, 30);
        const bool has_y = requestTelemetry("DataStore_RobotPoseInterpolated_Y", y_cb_, 30);
        const bool has_yaw = requestTelemetry("DataStore_RobotPoseInterpolated_Th", yaw_cb_, 30);
        if (!(has_x && has_y && has_yaw)) {
            RCLCPP_INFO(get_logger(), "Interpolated pose unavailable, using updateNumbers pose");
        }
        if (!has_numbers) {
            RCLCPP_WARN(get_logger(), "Omron does not advertise updateNumbers telemetry");
        }
        if (requestTelemetry("updateStrings", strings_cb_, -1)) {
            client_.requestOnce("updateStrings");
        }
        if (requestTelemetry("dockInfoChanged", dock_cb_, -1)) {
            client_.requestOnce("dockInfoChanged");
        }
        const bool has_voltage = requestTelemetry("DataStore_Battery1Voltage", voltage_cb_, 100);
        const bool has_current =
            requestTelemetry("DataStore_Battery1CurrentDraw", current_cb_, 100);
        if (!(has_voltage && has_current)) {
            RCLCPP_INFO(get_logger(), "Battery voltage or current draw unavailable, publishing NaN");
        }

        timer_ = create_wall_timer(25ms, [this]() { tick(); });
        client_.runAsync();
    }

    ~RobotStatusNode() override {
        if (active_goal_ || last_drive_command_) {
            send("stop");
        }
        client_.stopRunning();
        client_.join();
        if (client_.isConnected()) {
            client_.disconnect();
        }
    }

private:
    struct Telemetry {
        std::optional<RobotPose> numeric_pose;
        std::array<double, 3> interpolated{};
        std::array<SteadyClock::time_point, 3> interpolated_at{};
        double forward_mm_s = 0.0;
        double rotation_deg_s = 0.0;
        omron_agv::msg::Omron status;
        std::string status_text;
        uint64_t status_revision = 0;
        bool pose_updated = false;
        bool status_updated = false;
    };

    bool requestTelemetry(const char *name, ArFunctor1<ArNetPacket *> &callback, int period) {
        return client_.dataExists(name) && client_.addHandler(name, &callback) &&
               client_.request(name, period);
    }

    void onNumbers(ArNetPacket *packet) {
        const int battery = packet->bufToByte2();
        const RobotPose pose{static_cast<double>(packet->bufToByte4()),
                             static_cast<double>(packet->bufToByte4()),
                             static_cast<double>(packet->bufToByte2())};
        const double forward = packet->bufToByte2();
        const double rotation = packet->bufToByte2();
        if (!packet->isValid()) {
            return;
        }

        std::lock_guard<std::mutex> lock(telemetry_mutex_);
        telemetry_.numeric_pose = pose;
        telemetry_.forward_mm_s = forward;
        telemetry_.rotation_deg_s = rotation;
        telemetry_.status.batterypercentage = std::clamp(battery / 10, 0, 255);
        telemetry_.pose_updated = true;
        telemetry_.status_updated = true;
    }

    void onStrings(ArNetPacket *packet) {
        char text[256]{};
        packet->bufToStr(text, sizeof(text));
        if (!packet->isValid()) {
            return;
        }
        std::lock_guard<std::mutex> lock(telemetry_mutex_);
        if (telemetry_.status_text != text) {
            telemetry_.status_text = text;
            telemetry_.status.robotstatus = static_cast<uint8_t>(navigationStatus(text));
            ++telemetry_.status_revision;
            telemetry_.status_updated = true;
        }
    }

    void onDock(ArNetPacket *packet) {
        const auto state = packet->bufToUByte();
        if (!packet->isValid()) {
            return;
        }
        std::lock_guard<std::mutex> lock(telemetry_mutex_);
        telemetry_.status.dockstatus = state;
        telemetry_.status_updated = true;
    }

    static std::optional<double> dataStoreValue(ArNetPacket *packet) {
        char text[64]{};
        packet->bufToStr(text, sizeof(text));
        // Omron DataStore replies prefix the ASCII value with a status byte.
        char *end;
        const double value = std::strtod(text + 1, &end);
        if (!packet->isValid() || end == text + 1 || !std::isfinite(value)) {
            return std::nullopt;
        }
        return value;
    }

    void onPoseComponent(ArNetPacket *packet, size_t component) {
        const auto value = dataStoreValue(packet);
        if (!value) {
            return;
        }
        std::lock_guard<std::mutex> lock(telemetry_mutex_);
        telemetry_.interpolated[component] = *value;
        telemetry_.interpolated_at[component] = SteadyClock::now();
        telemetry_.pose_updated = true;
    }

    // Battery readings ride along with the next updateNumbers status message.
    void onVoltage(ArNetPacket *packet) {
        if (const auto value = dataStoreValue(packet)) {
            std::lock_guard<std::mutex> lock(telemetry_mutex_);
            telemetry_.status.battery_voltage = static_cast<float>(*value);
        }
    }

    void onCurrent(ArNetPacket *packet) {
        if (const auto value = dataStoreValue(packet)) {
            std::lock_guard<std::mutex> lock(telemetry_mutex_);
            telemetry_.status.current_draw = static_cast<float>(*value);
        }
    }

    void onX(ArNetPacket *packet) { onPoseComponent(packet, 0); }
    void onY(ArNetPacket *packet) { onPoseComponent(packet, 1); }
    void onYaw(ArNetPacket *packet) { onPoseComponent(packet, 2); }

    bool send(const char *name, ArNetPacket *packet = nullptr) {
        return client_.isConnected() && client_.dataExists(name) &&
               client_.requestOnce(name, packet);
    }

    bool sendPose(const char *name, const RobotPose &pose) {
        ArNetPacket packet;
        packet.byte4ToBuf(static_cast<ArTypes::Byte4>(pose.x_mm));
        packet.byte4ToBuf(static_cast<ArTypes::Byte4>(pose.y_mm));
        packet.byte4ToBuf(static_cast<ArTypes::Byte4>(pose.yaw_deg));
        return send(name, &packet);
    }

    void onPoseCommand(const char *name, const geometry_msgs::msg::Pose &pose,
                       const std::string &frame) {
        const auto command = poseCommand(pose, frame);
        if (active_goal_ || !command || !stopManualDrive() || !sendPose(name, *command)) {
            RCLCPP_WARN(get_logger(), "Could not send %s. Check the map frame and robot state.", name);
        }
    }

    bool stopManualDrive() {
        if (!last_drive_command_) {
            return true;
        }
        if (!send("stop")) {
            return false;
        }
        last_drive_command_.reset();
        return true;
    }

    void onVelocity(const geometry_msgs::msg::Twist &msg) {
        if (active_goal_) {
            return;
        }
        const double forward = msg.linear.x;
        const double rotation = msg.angular.z;
        if (!std::isfinite(forward) || !std::isfinite(rotation) ||
            forward > max_forward_speed || forward < -max_reverse_speed ||
            std::abs(rotation) > max_rotation_speed) {
            RCLCPP_WARN(get_logger(), "Rejected out-of-range cmd_vel");
            stopManualDrive();
            return;
        }
        const double translation_ratio =
            forward * 100.0 / (forward >= 0.0 ? max_forward_speed : max_reverse_speed);
        const double rotation_ratio = rotation * 100.0 / max_rotation_speed;
        // Treat commands below 0.1 % of full speed as stop, so small residual
        // commands do not keep the AGV in manual drive mode.
        if (std::abs(translation_ratio) <= stop_ratio_percent &&
            std::abs(rotation_ratio) <= stop_ratio_percent) {
            stopManualDrive();
            return;
        }

        // Only start manual driving when the controller also supports the watchdog stop.
        if (!client_.dataExists("stop")) {
            return;
        }
        ArNetPacket packet;
        packet.doubleToBuf(translation_ratio);
        packet.doubleToBuf(rotation_ratio);
        packet.doubleToBuf(100.0);
        packet.doubleToBuf(0.0);
        if (send("ratioDrive", &packet)) {
            last_drive_command_ = SteadyClock::now();
        }
    }

    void startGoal(const GoalHandle &goal) {
        const auto &target = goal->get_goal()->target_pose;
        const auto pose = poseCommand(target.pose, target.header.frame_id);
        {
            std::lock_guard<std::mutex> lock(telemetry_mutex_);
            goal_status_revision_ = telemetry_.status_revision;
        }
        if (!pose || !stopManualDrive() || !sendPose("gotoPose", *pose)) {
            goal->abort(std::make_shared<MoveBase::Result>());
            return;
        }
        active_goal_ = goal;
        next_feedback_ = SteadyClock::now();
    }

    void updateGoal(const Telemetry &telemetry, SteadyClock::time_point now) {
        if (!active_goal_) {
            return;
        }
        const auto result = std::make_shared<MoveBase::Result>();
        const auto state = static_cast<NavigationStatus>(telemetry.status.robotstatus);
        const bool new_status = telemetry.status_revision > goal_status_revision_;

        if (active_goal_->is_canceling()) {
            active_goal_->canceled(result);
        } else if (!client_.isConnected() ||
                   (new_status &&
                    (state == NavigationStatus::aborted || state == NavigationStatus::rejected))) {
            active_goal_->abort(result);
        } else if (new_status && state == NavigationStatus::succeeded) {
            active_goal_->succeed(result);
        } else {
            if (current_pose_ && now >= next_feedback_) {
                auto feedback = std::make_shared<MoveBase::Feedback>();
                feedback->base_position = *current_pose_;
                active_goal_->publish_feedback(feedback);
                next_feedback_ = now + 100ms;
            }
            return;
        }
        active_goal_.reset();
    }

    void publishPose(const RobotPose &pose, const Telemetry &telemetry) {
        tf2::Quaternion rotation;
        rotation.setRPY(0.0, 0.0, pose.yaw_deg * radians_per_degree);

        nav_msgs::msg::Odometry odom;
        odom.header.stamp = now();
        odom.header.frame_id = "map";
        odom.child_frame_id = "base_link";
        odom.pose.pose.position.x = pose.x_mm / 1000.0;
        odom.pose.pose.position.y = pose.y_mm / 1000.0;
        odom.pose.pose.orientation = tf2::toMsg(rotation);
        odom.twist.twist.linear.x = telemetry.forward_mm_s / 1000.0;
        odom.twist.twist.angular.z = telemetry.rotation_deg_s * radians_per_degree;
        odom_pub_->publish(odom);

        geometry_msgs::msg::TransformStamped transform;
        transform.header = odom.header;
        transform.child_frame_id = odom.child_frame_id;
        transform.transform.translation.x = odom.pose.pose.position.x;
        transform.transform.translation.y = odom.pose.pose.position.y;
        transform.transform.rotation = odom.pose.pose.orientation;
        transform_broadcaster_->sendTransform(transform);

        geometry_msgs::msg::PoseStamped stamped;
        stamped.header = odom.header;
        stamped.pose = odom.pose.pose;
        current_pose_ = stamped;
    }

    void tick() {
        Telemetry snapshot;
        {
            std::lock_guard<std::mutex> lock(telemetry_mutex_);
            snapshot = telemetry_;
            telemetry_.pose_updated = false;
            telemetry_.status_updated = false;
        }

        const auto now = SteadyClock::now();
        if (snapshot.status_updated) {
            status_pub_->publish(snapshot.status);
        }
        if (snapshot.pose_updated) {
            const auto &p = snapshot.interpolated;
            const bool interpolated_fresh = std::all_of(
                snapshot.interpolated_at.begin(), snapshot.interpolated_at.end(),
                [now](auto stamp) {
                    return stamp != SteadyClock::time_point{} &&
                           now - stamp <= interpolated_pose_timeout;
                });
            if (interpolated_fresh) {
                publishPose(RobotPose{p[0], p[1], p[2]}, snapshot);
            } else if (snapshot.numeric_pose) {
                publishPose(*snapshot.numeric_pose, snapshot);
            }
        }

        updateGoal(snapshot, now);
        if (last_drive_command_ && now - *last_drive_command_ >= velocity_timeout) {
            stopManualDrive();
        }
    }

    ArClientBase client_;
    ArFunctor1C<RobotStatusNode, ArNetPacket *> numbers_cb_{this, &RobotStatusNode::onNumbers};
    ArFunctor1C<RobotStatusNode, ArNetPacket *> strings_cb_{this, &RobotStatusNode::onStrings};
    ArFunctor1C<RobotStatusNode, ArNetPacket *> dock_cb_{this, &RobotStatusNode::onDock};
    ArFunctor1C<RobotStatusNode, ArNetPacket *> x_cb_{this, &RobotStatusNode::onX};
    ArFunctor1C<RobotStatusNode, ArNetPacket *> y_cb_{this, &RobotStatusNode::onY};
    ArFunctor1C<RobotStatusNode, ArNetPacket *> yaw_cb_{this, &RobotStatusNode::onYaw};
    ArFunctor1C<RobotStatusNode, ArNetPacket *> voltage_cb_{this, &RobotStatusNode::onVoltage};
    ArFunctor1C<RobotStatusNode, ArNetPacket *> current_cb_{this, &RobotStatusNode::onCurrent};
    std::mutex telemetry_mutex_;
    Telemetry telemetry_;
    std::optional<geometry_msgs::msg::PoseStamped> current_pose_;
    std::optional<SteadyClock::time_point> last_drive_command_;
    uint64_t goal_status_revision_ = 0;
    SteadyClock::time_point next_feedback_;
    GoalHandle active_goal_;

    rclcpp::Publisher<omron_agv::msg::Omron>::SharedPtr status_pub_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
    std::unique_ptr<tf2_ros::TransformBroadcaster> transform_broadcaster_;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr velocity_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initial_pose_sub_;
    rclcpp::Service<DockRequest>::SharedPtr dock_service_;
    rclcpp_action::Server<MoveBase>::SharedPtr move_base_;
    rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    Aria::init(Aria::SIGHANDLE_NONE);
    int result = 0;
    try {
        rclcpp::spin(std::make_shared<RobotStatusNode>());
    } catch (const std::exception &error) {
        RCLCPP_ERROR(rclcpp::get_logger("status"), "%s", error.what());
        result = 1;
    }
    Aria::shutdown();
    rclcpp::shutdown();
    return result;
}
