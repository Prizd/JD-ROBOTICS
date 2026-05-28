// board_node.cpp — 使用 Board 类的 ROS2 Node 示例
#include <chrono>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "std_msgs/msg/byte_multi_array.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/trigger.hpp"

#include "jd_rc/board.hpp"

using namespace std::chrono_literals;

class BoardNode : public rclcpp::Node {
public:
    BoardNode() : Node("jd_board"), board_(std::make_unique<jd::Board>()) {
        // ── ROS2 Publishers ──
        pub_imu_  = create_publisher<sensor_msgs::msg::Imu>("imu/data", 10);
        pub_imu_raw_ = create_publisher<std_msgs::msg::ByteMultiArray>("imu/raw", 10);
        pub_can_  = create_publisher<std_msgs::msg::ByteMultiArray>("can/rx", 10);
        pub_uart_ = create_publisher<std_msgs::msg::ByteMultiArray>("uart/rx", 10);
        pub_status_ = create_publisher<std_msgs::msg::String>("device/status", 10);
        pub_config_reply_ = create_publisher<std_msgs::msg::String>("config/reply", 10);

        // ── ROS2 Subscribers ──
        sub_can_ = create_subscription<std_msgs::msg::ByteMultiArray>("can/tx", 10,
            [this](const std_msgs::msg::ByteMultiArray::SharedPtr msg) {
                if (msg->data.size() < 5) return;
                jd::CanMsg m;
                std::memcpy(&m.id, msg->data.data(), 4);
                m.is_extended = false;
                m.data.assign(msg->data.begin() + 5, msg->data.end());
                board_->can_send(m);
            });

        sub_uart_ = create_subscription<std_msgs::msg::ByteMultiArray>("uart/tx", 10,
            [this](const std_msgs::msg::ByteMultiArray::SharedPtr msg) {
                board_->uart_send(0, msg->data.data(), msg->data.size());
            });

        sub_cmd_ = create_subscription<std_msgs::msg::String>("device/cmd", 10,
            [this](const std_msgs::msg::String::SharedPtr msg) {
                if (msg->data == "status")   board_->request_status();
                if (msg->data == "version")  board_->request_version();
                if (msg->data == "reset")    board_->reset();
                if (msg->data == "estop")    board_->estop();
            });

        // ── ROS2 Services ──
        srv_reset_ = create_service<std_srvs::srv::Trigger>("device/reset",
            [this](const std_srvs::srv::Trigger::Request::SharedPtr,
                   std_srvs::srv::Trigger::Response::SharedPtr res) {
                board_->reset();
                res->success = true; res->message = "OK";
            });

        srv_estop_ = create_service<std_srvs::srv::Trigger>("device/estop",
            [this](const std_srvs::srv::Trigger::Request::SharedPtr,
                   std_srvs::srv::Trigger::Response::SharedPtr res) {
                board_->estop();
                res->success = true; res->message = "OK";
            });

        // ── Board callbacks → ROS2 publish ──
        board_->set_imu_callback([this](const jd::ImuData& d) {
            // Raw IMU
            auto raw = std_msgs::msg::ByteMultiArray();
            raw.data = {uint8_t(d.accel_x), uint8_t(d.gyro_x)};
            pub_imu_raw_->publish(raw);
            // IMU message
            auto imu = sensor_msgs::msg::Imu();
            imu.header.stamp = now();
            imu.header.frame_id = "imu_link";
            imu.linear_acceleration.x = d.accel_x;
            imu.linear_acceleration.y = d.accel_y;
            imu.linear_acceleration.z = d.accel_z;
            imu.angular_velocity.x = d.gyro_x;
            imu.angular_velocity.y = d.gyro_y;
            imu.angular_velocity.z = d.gyro_z;
            pub_imu_->publish(imu);
        });

        board_->set_can_callback([this](const jd::CanMsg& m) {
            auto msg = std_msgs::msg::ByteMultiArray();
            msg.data = {uint8_t(m.id), uint8_t(m.id>>8), uint8_t(m.id>>16), uint8_t(m.id>>24)};
            msg.data.insert(msg.data.end(), m.data.begin(), m.data.end());
            pub_can_->publish(msg);
        });

        board_->set_uart_callback([this](const std::vector<uint8_t>& data) {
            auto msg = std_msgs::msg::ByteMultiArray();
            msg.data = data;
            pub_uart_->publish(msg);
        });

        board_->set_status_callback([this](const jd::StatusInfo& s) {
            char buf[128];
            snprintf(buf, sizeof(buf), "IMU:%d CAN:%d/%d/%d UART:%d/%d/%d/%d LED:%c ERR:%d",
                s.imu_ok, s.can1_ok, s.can2_ok, s.can3_ok,
                s.uart1_ok, s.uart2_ok, s.dbus_ok, s.uart4_ok,
                s.led_green ? 'G' : 'R', s.error);
            auto msg = std_msgs::msg::String();
            msg.data = buf;
            pub_status_->publish(msg);
        });

        // ── Connect ──
        std::string dev = this->declare_parameter("device", "/dev/serial/by-id/usb-lhyauwd_JD_ROBOTICS_LLD_DMH7_314036793233-if00");
        dev = this->get_parameter("device").as_string();

        if (board_->open(dev))
            RCLCPP_INFO(get_logger(), "Board connected: %s", dev.c_str());
        else
            RCLCPP_ERROR(get_logger(), "Cannot open %s", dev.c_str());
    }

    ~BoardNode() { board_->close(); }

private:
    std::unique_ptr<jd::Board> board_;

    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr pub_imu_;
    rclcpp::Publisher<std_msgs::msg::ByteMultiArray>::SharedPtr pub_imu_raw_, pub_can_, pub_uart_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_status_, pub_config_reply_;
    rclcpp::Subscription<std_msgs::msg::ByteMultiArray>::SharedPtr sub_can_, sub_uart_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_cmd_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_reset_, srv_estop_;
};

int main(int argc, char* argv[]) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<BoardNode>());
    rclcpp::shutdown();
    return 0;
}
