#include <memory>
#include <cstdio>
#include <chrono>
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "jd_rc/board.hpp"

class TestNode : public rclcpp::Node {
    std::unique_ptr<jd::Board> board_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_;
    rclcpp::TimerBase::SharedPtr timer_;
public:
    TestNode() : Node("test_board"), board_(std::make_unique<jd::Board>()) {
        pub_ = create_publisher<std_msgs::msg::String>("test/output", 10);
        
        board_->set_imu_callback([this](const jd::ImuData& d) {
            char buf[128];
            snprintf(buf, sizeof(buf), "ACC(%.1f,%.1f,%.1f) GYR(%.4f,%.4f,%.4f)",
                d.accel_x, d.accel_y, d.accel_z, d.gyro_x, d.gyro_y, d.gyro_z);
            auto msg = std_msgs::msg::String(); msg.data = buf;
            pub_->publish(msg);
            RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000, "%s", buf);
        });
        
        board_->set_status_callback([this](const jd::StatusInfo& s) {
            RCLCPP_INFO(get_logger(), "STATUS: IMU=%d LED=%s", s.imu_ok, s.led_green?"GREEN":"RED");
        });

        if (board_->open("/dev/serial/by-id/usb-lhyauwd_JD_ROBOTICS_LLD_DMH7_314036793233-if00"))
            RCLCPP_INFO(get_logger(), "Board opened");
        else
            RCLCPP_ERROR(get_logger(), "Cannot open");

        timer_ = create_wall_timer(std::chrono::seconds(3), [this]() { board_->request_status(); });
    }
    ~TestNode() { board_->close(); }
};

int main(int a, char** v) { rclcpp::init(a,v); rclcpp::spin(std::make_shared<TestNode>()); rclcpp::shutdown(); return 0; }
