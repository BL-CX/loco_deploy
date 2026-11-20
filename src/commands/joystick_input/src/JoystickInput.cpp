//
// Created by tlab-uav on 24-9-13.
//

#include "joystick_input/JoystickInput.h"

using std::placeholders::_1;

JoystickInput::JoystickInput() : Node("joystick_input_node") {
    publisher_ =
        create_publisher<control_input_msgs::msg::Inputs>("control_input", 10);
    subscription_ = create_subscription<sensor_msgs::msg::Joy>(
        "joy", 10, std::bind(&JoystickInput::joy_callback, this, _1));
}

void JoystickInput::joy_callback(sensor_msgs::msg::Joy::SharedPtr msg) {
    inputs_ = control_input_msgs::msg::Inputs();
    if (msg->buttons.size() < 15 || msg->axes.size() < 4) {
        inputs_.command = 1;  // Passive on an incompatible Joy message.
        publisher_->publish(inputs_);
        return;
    }
    inputs_.lx = msg->axes[0];
    inputs_.ly = msg->axes[1];
    inputs_.rx = msg->axes[2];
    inputs_.ry = msg->axes[3];
    if (msg->buttons[10]) {
        inputs_.command = 1;  // RB: passive
    } else if (msg->buttons[9]) {
        if (msg->buttons[1])
            inputs_.command = 3;  // LB + B: get down
        else if (msg->buttons[2])
            inputs_.command = 2;  // LB + X: get up
        else if (msg->buttons[0])
            inputs_.command = 4;  // LB + A: free stand
        else if (msg->buttons[3])
            inputs_.command = 5;  // LB + Y: RL0
        else if (msg->buttons[11])
            inputs_.command = 6;  // LB + D-pad up: RL1
        else if (msg->buttons[13])
            inputs_.command = 7;  // LB + D-pad left: RL2
        else if (msg->buttons[12])
            inputs_.command = 8;  // LB + D-pad down: RL3
        else if (msg->buttons[14])
            inputs_.command = 9;  // LB + D-pad right: RL4
    }
    publisher_->publish(inputs_);
}

int main(int argc, char *argv[]) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<JoystickInput>();
    spin(node);
    rclcpp::shutdown();
    return 0;
}
