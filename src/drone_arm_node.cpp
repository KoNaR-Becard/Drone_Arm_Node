#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <px4_msgs/msg/actuator_motors.hpp>
#include <px4_msgs/msg/battery_status.hpp>
#include <px4_msgs/msg/estimator_status_flags.hpp>
#include <px4_msgs/msg/failsafe_flags.hpp>
#include <px4_msgs/msg/offboard_control_mode.hpp>
#include <px4_msgs/msg/sensor_combined.hpp>
#include <px4_msgs/msg/sensor_gps.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/vehicle_command_ack.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>

using namespace std::chrono_literals;

enum class DroneState
{
    sensor_check,
    offboard_warmup,
    arm_drone,
    motor_test_1_pct,
    disarm_drone,
    finished
};

class DroneArmNode : public rclcpp::Node
{
public:
    DroneArmNode() : Node("drone_arm_node")
    {
        battery_status_sub_ = this->create_subscription<px4_msgs::msg::BatteryStatus>(
            "/fmu/out/battery_status_v1",
            rclcpp::SensorDataQoS(),
            [this](const px4_msgs::msg::BatteryStatus::UniquePtr msg)
            {
                battery_status_msg_ = *msg;
                battery_status_ = true;
            });

        gps_status_sub_ = this->create_subscription<px4_msgs::msg::SensorGps>(
            "/fmu/out/vehicle_gps_position",
            rclcpp::SensorDataQoS(),
            [this](const px4_msgs::msg::SensorGps::UniquePtr msg)
            {
                gps_status_msg_ = *msg;
                gps_status_ = true;
            });

        imu_sub_ = this->create_subscription<px4_msgs::msg::SensorCombined>(
            "/fmu/out/sensor_combined",
            rclcpp::SensorDataQoS(),
            [this](const px4_msgs::msg::SensorCombined::UniquePtr msg)
            {
                imu_msg_ = *msg;
                imu_status_ = true;
            });

        vehicle_status_sub_ = this->create_subscription<px4_msgs::msg::VehicleStatus>(
            "/fmu/out/vehicle_status_v4",
            rclcpp::SensorDataQoS(),
            [this](const px4_msgs::msg::VehicleStatus::UniquePtr msg)
            {
                vehicle_status_msg_ = *msg;
                vehicle_status_ = true;
            });

        estimator_status_sub_ = this->create_subscription<px4_msgs::msg::EstimatorStatusFlags>(
            "/fmu/out/estimator_status_flags",
            rclcpp::SensorDataQoS(),
            [this](const px4_msgs::msg::EstimatorStatusFlags::UniquePtr msg)
            {
                estimator_status_msg_ = *msg;
                estimator_status_ = true;
            });

        failsafe_status_sub_ = this->create_subscription<px4_msgs::msg::FailsafeFlags>(
            "/fmu/out/failsafe_flags",
            rclcpp::SensorDataQoS(),
            [this](const px4_msgs::msg::FailsafeFlags::UniquePtr msg)
            {
                failsafe_status_msg_ = *msg;
                failsafe_status_ = true;
            });

        command_ack_sub_ = this->create_subscription<px4_msgs::msg::VehicleCommandAck>(
            "/fmu/out/vehicle_command_ack_v1",
            rclcpp::SensorDataQoS(),
            [this](const px4_msgs::msg::VehicleCommandAck::UniquePtr msg)
            {
                if (msg->result != px4_msgs::msg::VehicleCommandAck::VEHICLE_CMD_RESULT_ACCEPTED)
                {
                    RCLCPP_WARN(
                        this->get_logger(),
                        "Command %u rejected (result=%u, param1=%u)",
                        msg->command, msg->result, msg->result_param1);
                }
            });

        offboard_pub_ = this->create_publisher<px4_msgs::msg::OffboardControlMode>(
            "/fmu/in/offboard_control_mode", 10);

        actuator_motors_pub_ = this->create_publisher<px4_msgs::msg::ActuatorMotors>(
            "/fmu/in/actuator_motors", 10);

        vehicle_command_pub_ = this->create_publisher<px4_msgs::msg::VehicleCommand>(
            "/fmu/in/vehicle_command", 10);

        timer_ = this->create_timer(20ms, std::bind(&DroneArmNode::timerCallback, this));

        RCLCPP_INFO(this->get_logger(), "Drone Arm Node has been started.");
    }

private:
    uint64_t getCurrentTimeUs()
    {
        return static_cast<uint64_t>(this->get_clock()->now().nanoseconds() / 1000);
    }

    void publishOffboardMode()
    {
        px4_msgs::msg::OffboardControlMode msg{};
        msg.timestamp = getCurrentTimeUs();
        msg.direct_actuator = true;
        offboard_pub_->publish(msg);
    }

    void sendMotorSignal(float throttle)
    {
        px4_msgs::msg::ActuatorMotors msg{};
        msg.timestamp = getCurrentTimeUs();
        msg.timestamp_sample = msg.timestamp;
        msg.control.fill(NAN);
        msg.control[0] = throttle;
        msg.control[1] = throttle;
        msg.control[2] = throttle;
        msg.control[3] = throttle;
        actuator_motors_pub_->publish(msg);
    }

    void sendVehicleCommand(uint32_t command, float param1 = 0.0f, float param2 = 0.0f)
    {
        px4_msgs::msg::VehicleCommand msg{};
        msg.timestamp = getCurrentTimeUs();
        msg.command = command;
        msg.param1 = param1;
        msg.param2 = param2;
        msg.target_system = 1;
        msg.target_component = 1;
        msg.source_system = 1;
        msg.source_component = 1;
        msg.from_external = true;
        vehicle_command_pub_->publish(msg);
    }

    void printSensorReport()
    {
        RCLCPP_INFO(this->get_logger(), "=== DRONE SENSOR REPORT ===");
        RCLCPP_INFO(this->get_logger(), "VehicleStatus:    %s (pre_flight_checks_pass=%s)",
                    vehicle_status_ ? "OK" : "MISSING",
                    (vehicle_status_ && vehicle_status_msg_.pre_flight_checks_pass) ? "true" : "false");
        RCLCPP_INFO(this->get_logger(), "IMU:              %s (gyro_z=%.3f rad/s)",
                    imu_status_ ? "OK" : "MISSING", imu_msg_.gyro_rad[2]);
        RCLCPP_INFO(this->get_logger(), "Battery:          %s (%.2f V)",
                    battery_status_ ? "OK" : "MISSING", battery_status_msg_.voltage_v);
        RCLCPP_INFO(this->get_logger(), "GPS:              %s (fix_type=%u, satellites=%u)",
                    gps_status_ ? "OK" : "MISSING", gps_status_msg_.fix_type, gps_status_msg_.satellites_used);
        RCLCPP_INFO(this->get_logger(), "EstimatorFlags:   %s (tilt_align=%s, baro_hgt=%s)",
                    estimator_status_ ? "OK" : "MISSING",
                    estimator_status_msg_.cs_tilt_align ? "true" : "false",
                    estimator_status_msg_.cs_baro_hgt ? "true" : "false");
        RCLCPP_INFO(this->get_logger(), "FailsafeFlags:    %s (attitude_invalid=%s, motor_failure=%s)",
                    failsafe_status_ ? "OK" : "MISSING",
                    failsafe_status_msg_.attitude_invalid ? "true" : "false",
                    failsafe_status_msg_.fd_motor_failure ? "true" : "false");

        auto topics = this->get_topic_names_and_types();
        std::vector<std::string> camera_topics;
        for (const auto & topic : topics)
        {
            if (topic.first.find("/camera/") != std::string::npos ||
                topic.first.find("/realsense") != std::string::npos)
            {
                camera_topics.push_back(topic.first);
            }
        }
        RCLCPP_INFO(this->get_logger(), "External camera topics: %zu", camera_topics.size());
        for (const auto & name : camera_topics)
        {
            RCLCPP_INFO(this->get_logger(), "  - %s", name.c_str());
        }
        RCLCPP_INFO(this->get_logger(), "===========================");
    }

    void timerCallback()
    {
        ++tick_counter_;

        switch (current_state_)
        {
        case DroneState::sensor_check:
            if (tick_counter_ >= 100)
            {
                printSensorReport();
                if (!vehicle_status_ || !imu_status_)
                {
                    RCLCPP_ERROR(this->get_logger(), "Missing PX4 status or IMU data. Aborting before ARM.");
                    current_state_ = DroneState::finished;
                    rclcpp::shutdown();
                    return;
                }
                tick_counter_ = 0;
                current_state_ = DroneState::offboard_warmup;
            }
            break;

        case DroneState::offboard_warmup:
            publishOffboardMode();
            sendMotorSignal(0.0f);
            if (tick_counter_ >= 75)
            {
                RCLCPP_INFO(this->get_logger(), "Switching to OFFBOARD and sending ARM command...");
                sendVehicleCommand(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_DO_SET_MODE, 1.0f, 6.0f);
                sendVehicleCommand(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0f);
                tick_counter_ = 0;
                current_state_ = DroneState::arm_drone;
            }
            break;

        case DroneState::arm_drone:
            publishOffboardMode();
            sendMotorSignal(0.0f);
            if (vehicle_status_msg_.arming_state == px4_msgs::msg::VehicleStatus::ARMING_STATE_ARMED)
            {
                RCLCPP_INFO(this->get_logger(), "Drone ARMED. Running motors at 1%% for 3.0 s...");
                tick_counter_ = 0;
                current_state_ = DroneState::motor_test_1_pct;
            }
            else if (tick_counter_ > 150)
            {
                RCLCPP_ERROR(this->get_logger(), "ARM timeout (3.0 s). Check pre-arm status in QGC.");
                current_state_ = DroneState::finished;
                rclcpp::shutdown();
            }
            break;

        case DroneState::motor_test_1_pct:
            publishOffboardMode();
            sendMotorSignal(0.01f);
            if (tick_counter_ >= 150)
            {
                RCLCPP_INFO(this->get_logger(), "Motor test complete. Stopping motors and sending DISARM...");
                sendMotorSignal(0.0f);
                sendVehicleCommand(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, 0.0f);
                tick_counter_ = 0;
                current_state_ = DroneState::disarm_drone;
            }
            break;

        case DroneState::disarm_drone:
            publishOffboardMode();
            sendMotorSignal(0.0f);
            if (vehicle_status_msg_.arming_state != px4_msgs::msg::VehicleStatus::ARMING_STATE_ARMED)
            {
                RCLCPP_INFO(this->get_logger(), "Drone DISARMED. Sequence completed safely.");
                current_state_ = DroneState::finished;
                rclcpp::shutdown();
            }
            else if (tick_counter_ % 25 == 0)
            {
                sendVehicleCommand(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, 0.0f);
            }
            break;

        case DroneState::finished:
            break;
        }
    }

    DroneState current_state_{DroneState::sensor_check};
    uint32_t tick_counter_{0};
    bool battery_status_{false};
    bool gps_status_{false};
    bool imu_status_{false};
    bool vehicle_status_{false};
    bool estimator_status_{false};
    bool failsafe_status_{false};

    px4_msgs::msg::BatteryStatus battery_status_msg_{};
    px4_msgs::msg::SensorGps gps_status_msg_{};
    px4_msgs::msg::SensorCombined imu_msg_{};
    px4_msgs::msg::VehicleStatus vehicle_status_msg_{};
    px4_msgs::msg::EstimatorStatusFlags estimator_status_msg_{};
    px4_msgs::msg::FailsafeFlags failsafe_status_msg_{};

    rclcpp::Subscription<px4_msgs::msg::BatteryStatus>::SharedPtr battery_status_sub_;
    rclcpp::Subscription<px4_msgs::msg::SensorGps>::SharedPtr gps_status_sub_;
    rclcpp::Subscription<px4_msgs::msg::SensorCombined>::SharedPtr imu_sub_;
    rclcpp::Subscription<px4_msgs::msg::VehicleStatus>::SharedPtr vehicle_status_sub_;
    rclcpp::Subscription<px4_msgs::msg::EstimatorStatusFlags>::SharedPtr estimator_status_sub_;
    rclcpp::Subscription<px4_msgs::msg::FailsafeFlags>::SharedPtr failsafe_status_sub_;
    rclcpp::Subscription<px4_msgs::msg::VehicleCommandAck>::SharedPtr command_ack_sub_;
    rclcpp::Publisher<px4_msgs::msg::OffboardControlMode>::SharedPtr offboard_pub_;
    rclcpp::Publisher<px4_msgs::msg::ActuatorMotors>::SharedPtr actuator_motors_pub_;
    rclcpp::Publisher<px4_msgs::msg::VehicleCommand>::SharedPtr vehicle_command_pub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<DroneArmNode>());
    rclcpp::shutdown();
    return 0;
}