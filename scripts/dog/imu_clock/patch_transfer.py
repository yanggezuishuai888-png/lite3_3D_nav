#!/usr/bin/env python3
"""Apply the IMU clock integration to an isolated Lite3 transfer package."""
from pathlib import Path
import shutil
import sys


def replace(source, before, after):
    if source.count(before) != 1:
        raise ValueError(f"Expected one source anchor: {before.rstrip()!r}")
    return source.replace(before, after)


def main(package, trace_header):
    cpp = package / "src/Jetson2Motion.cpp"
    source = cpp.read_text()
    source = replace(source, '#include "rclcpp/rclcpp.hpp"\n',
                     '#include "rclcpp/rclcpp.hpp"\n#include "../include/board_imu_clock.hpp"\n'
                     '#include "../include/imu_trace.hpp"\n#include <cstdlib>\n')
    after_pub = '        imu_pub_200_ = create_publisher<sensor_msgs::msg::Imu>("/imu/data", reliable_sensor_qos);\n'
    source = replace(source, after_pub, after_pub + '''
        const char *imu_clock_enabled = std::getenv("LITE3_IMU_BOARD_CLOCK");
        if (imu_clock_enabled && std::strcmp(imu_clock_enabled, "1") == 0)
            corrected_imu_pub_ = create_publisher<sensor_msgs::msg::Imu>("/imu/data_corrected", reliable_sensor_qos);
''')
    source = replace(source, '        int64_t receive_steady_ns{0};\n',
                     '        int64_t receive_steady_ns{0};\n        bool kernel_stamp{false};\n')
    source = replace(source, '        current_receive_steady_ns_ = packet.receive_steady_ns;\n',
                     '        current_receive_steady_ns_ = packet.receive_steady_ns;\n'
                     '        current_kernel_stamp_ = packet.kernel_stamp;\n')
    source = replace(source, '                    packet.receive_steady_ns = steady_now_ns - delivery_delay_ns;\n',
                     '                    packet.receive_steady_ns = steady_now_ns - delivery_delay_ns;\n'
                     '                    packet.kernel_stamp = true;\n')
    source = replace(source, '            imu_pub_200_->publish(imu_msg);\n', '''            imu_pub_200_->publish(imu_msg);
            if (corrected_imu_pub_) {
                using Status = lite3::BoardImuClock::Status;
                const auto result = board_imu_clock_.update(
                    imu_data->timestamp, current_receive_steady_ns_, current_kernel_stamp_);
                if (result.status == Status::Restart || result.status == Status::Wrap)
                    RCLCPP_WARN(get_logger(), "Corrected IMU board time %s at tick %u",
                                result.status == Status::Restart ? "epoch changed" : "wrapped",
                                imu_data->timestamp);
                if (result.status == Status::Dropped) {
                    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                        "Corrected IMU discarded an unqualified tick (%u)", imu_data->timestamp);
                }
                if (result.stamp_ns > 0) {
                    imu_msg.header.stamp = rclcpp::Time(result.stamp_ns, RCL_STEADY_TIME);
                    corrected_imu_pub_->publish(imu_msg);
                }
                if (imu_trace_.enabled()) {
                    const char *stage = "board_published";
                    switch (result.status) {
                    case Status::WarmingUp: stage = "board_warming_up"; break;
                    case Status::Dropped: stage = "board_rejected"; break;
                    case Status::Restart: stage = "board_restart"; break;
                    case Status::Wrap: stage = "board_wrap"; break;
                    case Status::Ready: break;
                    }
                    imu_trace_.record(lite3_gateway::ImuTrace::Input, stage, 0, 0,
                                      current_receive_steady_ns_, result.stamp_ns,
                                      imu_data->timestamp, current_kernel_stamp_);
                }
                if (result.stamp_ns > 0) {
                    if (!corrected_imu_started_) {
                        corrected_imu_started_ = true;
                        RCLCPP_INFO(get_logger(), "Corrected IMU timestamps ready");
                    }
                }
            }
''')
    source = replace(source, '    rclcpp::TimerBase::SharedPtr diagnostics_timer_;\n',
                     '    rclcpp::TimerBase::SharedPtr diagnostics_timer_;\n'
                     '    lite3::BoardImuClock board_imu_clock_;\n'
                     '    lite3_gateway::ImuTrace imu_trace_{"LITE3_MOTION_IMU_TRACE",'
                     ' {lite3_gateway::ImuTrace::Input}};\n'
                     '    bool current_kernel_stamp_{false};\n'
                     '    bool corrected_imu_started_{false};\n'
                     '    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr corrected_imu_pub_;\n')
    shutil.copyfile(Path(__file__).with_name("board_imu_clock.hpp"), package / "include/board_imu_clock.hpp")
    shutil.copyfile(trace_header, package / "include/imu_trace.hpp")
    cpp.write_text(source)


if __name__ == "__main__":
    header = Path(sys.argv[2]) if len(sys.argv) > 2 else Path(__file__).with_name("imu_trace.hpp")
    main(Path(sys.argv[1]), header)
