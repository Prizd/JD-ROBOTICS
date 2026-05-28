// JD Protocol — ROS2 Node (jd_rc)
#include <chrono>
#include <cmath>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "std_msgs/msg/byte_multi_array.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/trigger.hpp"

#include "jd_rc/device.hpp"

using namespace std::chrono_literals;

class JdRcNode : public rclcpp::Node {
    static constexpr double ACC_SCALE  = 24.0 * 9.81 / 32768.0;  // ±24g → m/s²
    static constexpr double GYRO_SCALE = 2000.0 * M_PI / 180.0 / 32768.0; // ±2000dps → rad/s

public:
    JdRcNode() : Node("jd_rc") {
        this->declare_parameter("device", "/dev/serial/by-id/usb-usb-JD_robotics_v1.0.0");
        device_path_ = this->get_parameter("device").as_string();

        pub_imu_ = create_publisher<sensor_msgs::msg::Imu>("imu/data", 10);
        pub_imu_raw_ = create_publisher<std_msgs::msg::ByteMultiArray>("imu/raw", 10);
        pub_can_rx_ = create_publisher<std_msgs::msg::ByteMultiArray>("can/rx", 10);
        pub_uart_rx_ = create_publisher<std_msgs::msg::ByteMultiArray>("uart/rx", 10);
        pub_status_ = create_publisher<std_msgs::msg::String>("device/status", 10);

        sub_can_tx_ = create_subscription<std_msgs::msg::ByteMultiArray>("can/tx", 10,
            [this](const std_msgs::msg::ByteMultiArray::SharedPtr msg) {
                do_with_device([&] {
                    if (msg->data.size() >= 5)
                        device_->send_can_frame(*(uint32_t*)msg->data.data(), false,
                            msg->data.data() + 5, msg->data.size() - 5);
                });
            });

        sub_uart_tx_ = create_subscription<std_msgs::msg::ByteMultiArray>("uart/tx", 10,
            [this](const std_msgs::msg::ByteMultiArray::SharedPtr msg) {
                do_with_device([&] {
                    device_->send_uart_data(0x00, msg->data.data(), msg->data.size());
                });
            });

        sub_device_cmd_ = create_subscription<std_msgs::msg::String>("device/cmd", 10,
            [this](const std_msgs::msg::String::SharedPtr msg) {
                do_with_device([&] {
                    if (msg->data == "reset") device_->reset();
                    else if (msg->data == "estop") device_->estop();
                    else if (msg->data == "status") device_->request_status();
                    else if (msg->data == "version") device_->request_version();
                });
            });

        srv_reset_ = create_service<std_srvs::srv::Trigger>("device/reset",
            [this](const std_srvs::srv::Trigger::Request::SharedPtr,
                   std_srvs::srv::Trigger::Response::SharedPtr res) {
                if (device_) { device_->reset(); res->success = true; res->message = "OK"; }
                else { res->success = false; res->message = "No device"; }
            });
        srv_estop_ = create_service<std_srvs::srv::Trigger>("device/estop",
            [this](const std_srvs::srv::Trigger::Request::SharedPtr,
                   std_srvs::srv::Trigger::Response::SharedPtr res) {
                if (device_) { device_->estop(); res->success = true; res->message = "OK"; }
                else { res->success = false; res->message = "No device"; }
            });

        // ── Subscribe to callbacks (re-registered on reconnect) ──

        reconnect_timer_ = create_wall_timer(2s, [this] { try_connect(); });
        try_connect();
        RCLCPP_INFO(get_logger(), "Ready (%s)", device_path_.c_str());
    }

    ~JdRcNode() { if (device_) device_->shutdown(); }

private:
    void try_connect() {
        if (device_ && device_->is_connected()) return;
        device_ = std::make_unique<jd::Device>();

        // Register callbacks
        device_->on_imu_accel([this](const jd::ImuAccel& a) {
            std_msgs::msg::ByteMultiArray raw;
            raw.data = {uint8_t(a.x), uint8_t(a.x>>8), uint8_t(a.y), uint8_t(a.y>>8),
                        uint8_t(a.z), uint8_t(a.z>>8)};
            pub_imu_raw_->publish(raw);
            accel_[0] = a.x * ACC_SCALE;
            accel_[1] = a.y * ACC_SCALE;
            accel_[2] = a.z * ACC_SCALE;
            have_accel_ = true;
            publish_imu();
        });
        device_->on_imu_gyro([this](const jd::ImuGyro& g) {
            gyro_[0] = g.x * GYRO_SCALE;
            gyro_[1] = g.y * GYRO_SCALE;
            gyro_[2] = g.z * GYRO_SCALE;
            have_gyro_ = true;
            publish_imu();
        });
        device_->on_can_frame([this](const jd::CanFrame& cf) {
            std_msgs::msg::ByteMultiArray msg;
            msg.data = {uint8_t(cf.id), uint8_t(cf.id>>8), uint8_t(cf.id>>16), uint8_t(cf.id>>24)};
            msg.data.insert(msg.data.end(), cf.data.begin(), cf.data.end());
            pub_can_rx_->publish(msg);
        });
        device_->on_uart_data([this](const jd::UartData& ud) {
            auto msg = std_msgs::msg::ByteMultiArray(); msg.data = ud.data;
            pub_uart_rx_->publish(msg);
        });
        device_->on_status([this](const jd::DeviceStatus& s) {
            char buf[128]; snprintf(buf, sizeof(buf),
                "IMU:%d CAN:%d/%d/%d UART:%d/%d/%d/%d LED:%c ERR:%d",
                s.imu_ok,s.can1_ok,s.can2_ok,s.can3_ok,
                s.uart1_ok,s.uart2_ok,s.dbus_ok,s.uart4_ok,
                s.led_green?'G':'R',s.error);
            auto msg = std_msgs::msg::String(); msg.data = buf;
            pub_status_->publish(msg);
        });

        if (device_->init(device_path_))
            RCLCPP_INFO(get_logger(), "Connected");
        else
            device_.reset();
    }

    void publish_imu() {
        if (!have_accel_ || !have_gyro_) return;
        auto imu = sensor_msgs::msg::Imu();
        imu.header.stamp = now();
        imu.header.frame_id = "imu_link";
        imu.angular_velocity.x = gyro_[0];
        imu.angular_velocity.y = gyro_[1];
        imu.angular_velocity.z = gyro_[2];
        imu.linear_acceleration.x = accel_[0];
        imu.linear_acceleration.y = accel_[1];
        imu.linear_acceleration.z = accel_[2];
        pub_imu_->publish(imu);
    }

    void do_with_device(std::function<void()> fn) {
        if (device_ && device_->is_connected()) fn();
    }

    std::unique_ptr<jd::Device> device_;
    std::string device_path_;

    double accel_[3] = {}, gyro_[3] = {};
    bool have_accel_ = false, have_gyro_ = false;

    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr pub_imu_;
    rclcpp::Publisher<std_msgs::msg::ByteMultiArray>::SharedPtr pub_imu_raw_, pub_can_rx_, pub_uart_rx_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_status_;
    rclcpp::Subscription<std_msgs::msg::ByteMultiArray>::SharedPtr sub_can_tx_, sub_uart_tx_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_device_cmd_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_reset_, srv_estop_;
    rclcpp::TimerBase::SharedPtr reconnect_timer_;
};

int main(int argc, char* argv[]) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<JdRcNode>());
    rclcpp::shutdown();
    return 0;
}
