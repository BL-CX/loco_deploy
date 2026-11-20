//
// Created by biao on 24-9-11.
//

#ifndef KEYBOARDINPUT_H
#define KEYBOARDINPUT_H
#include <termios.h>
#include <unistd.h>

#include <control_input_msgs/msg/inputs.hpp>
#include <rclcpp/rclcpp.hpp>

template <typename T1, typename T2>
T1 max(const T1 a, const T2 b) {
    return (a > b ? a : b);
}

template <typename T1, typename T2>
T1 min(const T1 a, const T2 b) {
    return (a < b ? a : b);
}

class KeyboardInput final : public rclcpp::Node {
public:
    KeyboardInput();

    ~KeyboardInput() override {
        if (terminal_fd_ >= 0) {
            tcsetattr(terminal_fd_, TCSANOW, &old_tio_);
            close(terminal_fd_);
        }
    }

private:
    void timer_callback();

    void check_command(char key);
    void check_value(char key);

    control_input_msgs::msg::Inputs inputs_;
    rclcpp::Publisher<control_input_msgs::msg::Inputs>::SharedPtr publisher_;
    rclcpp::TimerBase::SharedPtr timer_;

    float sensitivity_left_ = 0.1;
    float sensitivity_right_ = 0.1;
    int terminal_fd_ = -1;
    termios old_tio_{};
};

#endif  // KEYBOARDINPUT_H
