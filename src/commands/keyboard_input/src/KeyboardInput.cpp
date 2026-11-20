//
// Created by biao on 24-9-11.
//

#include <fcntl.h>
#include <keyboard_input/KeyboardInput.h>

#include <stdexcept>

KeyboardInput::KeyboardInput() : Node("keyboard_input_node") {
    publisher_ =
        create_publisher<control_input_msgs::msg::Inputs>("control_input", 10);
    timer_ = create_wall_timer(std::chrono::milliseconds(20),
                               std::bind(&KeyboardInput::timer_callback, this));
    inputs_ = control_input_msgs::msg::Inputs();

    terminal_fd_ = open("/dev/tty", O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (terminal_fd_ < 0) {
        throw std::runtime_error("Keyboard input requires a controlling terminal");
    }
    if (tcgetattr(terminal_fd_, &old_tio_) != 0) {
        close(terminal_fd_);
        throw std::runtime_error("Failed to read keyboard terminal settings");
    }
    termios new_tio = old_tio_;
    new_tio.c_lflag &= ~(ICANON | ECHO);
    new_tio.c_cc[VMIN] = 0;
    new_tio.c_cc[VTIME] = 0;
    if (tcsetattr(terminal_fd_, TCSANOW, &new_tio) != 0) {
        close(terminal_fd_);
        throw std::runtime_error("Failed to configure keyboard terminal");
    }
    RCLCPP_INFO(get_logger(), "P: passive; 0: get up; 9: get down; 8: free stand; 1-5: RL0-RL4.");
    RCLCPP_INFO(get_logger(), "W/S: forward/back; A/D: left/right; Q/E: turn; I/K: height; Space: stop; Ctrl+C: quit.");
}

void KeyboardInput::timer_callback() {
    char key;
    if (read(terminal_fd_, &key, 1) == 1) {
        check_command(key);
        if (inputs_.command == 0)
            check_value(key);
        else {
            inputs_.lx = 0;
            inputs_.ly = 0;
            inputs_.rx = 0;
            inputs_.ry = 0;
        }
        publisher_->publish(inputs_);
    } else if (inputs_.command != 0) {
        inputs_.command = 0;
        publisher_->publish(inputs_);
    }
}

void KeyboardInput::check_command(const char key) {
    switch (key) {
        case 'p':
        case 'P':
            inputs_.command = 1;  // Passive
            break;
        case '0':
            inputs_.command = 2;  // Get up
            break;
        case '9':
            inputs_.command = 3;  // Get down
            break;
        case '8':
            inputs_.command = 4;  // Free stand
            break;
        case '1':
            inputs_.command = 5;  // RL0
            break;
        case '2':
            inputs_.command = 6;  // RL1
            break;
        case '3':
            inputs_.command = 7;  // RL2
            break;
        case '4':
            inputs_.command = 8;  // RL3
            break;
        case '5':
            inputs_.command = 9;  // RL4
            break;
        case ' ':
            inputs_.lx = 0;
            inputs_.ly = 0;
            inputs_.rx = 0;
            inputs_.ry = 0;
            inputs_.command = 0;
            break;
        default:
            inputs_.command = 0;
            break;
    }
}

void KeyboardInput::check_value(char key) {
    switch (key) {
        case 'w':
        case 'W':
            inputs_.ly = min<float>(inputs_.ly + sensitivity_left_, 1.0);
            break;
        case 's':
        case 'S':
            inputs_.ly = max<float>(inputs_.ly - sensitivity_left_, -1.0);
            break;
        case 'a':
        case 'A':
            inputs_.lx = min<float>(inputs_.lx + sensitivity_left_, 1.0);
            break;
        case 'd':
        case 'D':
            inputs_.lx = max<float>(inputs_.lx - sensitivity_left_, -1.0);
            break;

        case 'i':
        case 'I':
            inputs_.ry = min<float>(inputs_.ry + sensitivity_right_, 1.0);
            break;
        case 'k':
        case 'K':
            inputs_.ry = max<float>(inputs_.ry - sensitivity_right_, -1.0);
            break;
        case 'j':
        case 'J':
            inputs_.rx = min<float>(inputs_.rx + sensitivity_right_, 1.0);
            break;
        case 'l':
        case 'L':
            inputs_.rx = max<float>(inputs_.rx - sensitivity_right_, -1.0);
            break;
        default:
            break;
    }
}

int main(int argc, char *argv[]) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<KeyboardInput>();
    spin(node);
    rclcpp::shutdown();
    return 0;
}
