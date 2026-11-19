// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES.
// SPDX-License-Identifier: Apache-2.0

#include "rclcpp/rclcpp.hpp"
#include "rmw/rmw.h"
#include "rosidl_buffer/buffer.hpp"
#include "rosidl_buffer_backend_registry/buffer_backend_registry.hpp"
#include "sensor_msgs/msg/image.hpp"

#include <chrono>
#include <cstdint>
#include <memory>
#include <numeric>
#include <stdexcept>
#include <string>
#include <type_traits>

namespace
{
void verify_cuda_backend()
{
    const char* identifier = rmw_get_implementation_identifier();
    const std::string middleware = identifier ? identifier : "<unknown>";
    if (middleware != "rmw_fastrtps_cpp")
    {
        throw std::runtime_error("Isaac Sim CUDA image transport requires rmw_fastrtps_cpp; active RMW is '" + middleware +
                                 "'. Select Fast DDS in both the simulator and subscriber terminals "
                                 "with RMW_IMPLEMENTATION=rmw_fastrtps_cpp. In Pixi shells, also unset LD_PRELOAD.");
    }

    try
    {
        rosidl_buffer_backend_registry::BufferBackendRegistry registry;
        if (!registry.create_backend_instance("cuda"))
        {
            throw std::runtime_error("The ROSIDL registry returned no CUDA backend.");
        }
    }
    catch (const std::exception& error)
    {
        throw std::runtime_error(std::string("Cannot load the ROSIDL CUDA buffer plugin. Install cuda_buffer_backend ") +
                                 "and source its Lyrical prefix in the subscriber terminal. " + error.what());
    }
}
} // namespace

class NativeBufferImageSubscriber : public rclcpp::Node
{
public:
    NativeBufferImageSubscriber()
        : Node("native_buffer_image_subscriber"),
          backend_(declare_parameter<std::string>("backend", "cuda")),
          warmup_frames_(declare_parameter<int>("warmup_frames", 30)),
          sample_frames_(declare_parameter<int>("sample_frames", 300)),
          min_width_(declare_parameter<int>("min_width", 1920)),
          min_height_(declare_parameter<int>("min_height", 1080)),
          timeout_seconds_(declare_parameter<int>("timeout_seconds", 60))
    {
        using ExpectedBuffer = rosidl::Buffer<uint8_t, std::allocator<uint8_t>>;
        static_assert(std::is_same_v<sensor_msgs::msg::Image::_data_type, ExpectedBuffer>);

        if (backend_ != "cpu" && backend_ != "cuda")
        {
            throw std::invalid_argument("backend must be 'cpu' or 'cuda'");
        }
        if (warmup_frames_ < 1 || sample_frames_ < 1 || min_width_ < 1 || min_height_ < 1 || timeout_seconds_ < 1)
        {
            throw std::invalid_argument("frame counts, dimensions, and timeout_seconds must be positive");
        }

        if (backend_ == "cuda")
        {
            verify_cuda_backend();
        }

        rclcpp::SubscriptionOptions options;
        options.acceptable_buffer_backends = backend_;

        rclcpp::SensorDataQoS qos;
        qos.keep_last(1);
        subscription_ = create_subscription<sensor_msgs::msg::Image>(
            "image", qos, [this](sensor_msgs::msg::Image::ConstSharedPtr message) { on_image(*message); }, options);
        timeout_ = create_wall_timer(std::chrono::seconds(timeout_seconds_), [this]() { on_timeout(); });

        RCLCPP_INFO(get_logger(), "Waiting for at least %dx%d sensor_msgs/msg/Image frames using backend '%s'",
                    min_width_, min_height_, backend_.c_str());
    }

    bool finished() const
    {
        return finished_;
    }

    bool succeeded() const
    {
        return succeeded_;
    }

private:
    void fail(const std::string& reason)
    {
        if (finished_)
        {
            return;
        }
        finished_ = true;
        RCLCPP_ERROR(get_logger(), "%s", reason.c_str());
    }

    void on_image(const sensor_msgs::msg::Image& message)
    {
        if (finished_)
        {
            return;
        }

        const std::string actual_backend = message.data.get_backend_type();
        if (actual_backend != backend_)
        {
            fail("Received backend '" + actual_backend + "'; expected '" + backend_ + "'");
            return;
        }
        if (message.width < static_cast<uint32_t>(min_width_) || message.height < static_cast<uint32_t>(min_height_))
        {
            fail("Received " + std::to_string(message.width) + "x" + std::to_string(message.height) +
                 " Image; expected at least " + std::to_string(min_width_) + "x" + std::to_string(min_height_));
            return;
        }

        const size_t expected_size = static_cast<size_t>(message.step) * message.height;
        if (message.data.size() != expected_size)
        {
            fail("Image payload has " + std::to_string(message.data.size()) + " bytes; expected " +
                 std::to_string(expected_size));
            return;
        }

        if (!payload_materialized_)
        {
            const auto bytes = message.data.to_vector();
            checksum_ = std::accumulate(bytes.begin(), bytes.end(), uint64_t{ 0 });
            payload_materialized_ = true;
        }

        if (warmup_received_ < warmup_frames_)
        {
            ++warmup_received_;
            if (warmup_received_ == warmup_frames_)
            {
                sample_start_ = std::chrono::steady_clock::now();
                RCLCPP_INFO(get_logger(), "Warmup complete; measuring %d frames", sample_frames_);
            }
            return;
        }

        ++sample_received_;
        if (sample_received_ < sample_frames_)
        {
            return;
        }

        const double seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - sample_start_).count();
        const double frames_per_second = static_cast<double>(sample_received_) / seconds;
        RCLCPP_INFO(get_logger(), "PASS backend=%s resolution=%ux%u frames=%d seconds=%.3f fps=%.2f checksum=%llu",
                    backend_.c_str(), message.width, message.height, sample_received_, seconds, frames_per_second,
                    static_cast<unsigned long long>(checksum_));
        succeeded_ = true;
        finished_ = true;
    }

    void on_timeout()
    {
        fail("Benchmark did not complete within " + std::to_string(timeout_seconds_) + " seconds");
    }

    std::string backend_;
    int warmup_frames_;
    int sample_frames_;
    int min_width_;
    int min_height_;
    int timeout_seconds_;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr subscription_;
    rclcpp::TimerBase::SharedPtr timeout_;
    std::chrono::steady_clock::time_point sample_start_;
    int warmup_received_{ 0 };
    int sample_received_{ 0 };
    uint64_t checksum_{ 0 };
    bool payload_materialized_{ false };
    bool finished_{ false };
    bool succeeded_{ false };
};

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    int exit_code = 1;
    try
    {
        auto node = std::make_shared<NativeBufferImageSubscriber>();
        rclcpp::executors::SingleThreadedExecutor executor;
        executor.add_node(node);
        while (rclcpp::ok() && !node->finished())
        {
            executor.spin_once();
        }
        exit_code = node->succeeded() ? 0 : 1;
    }
    catch (const std::exception& error)
    {
        RCLCPP_ERROR(rclcpp::get_logger("native_buffer_image_subscriber"), "%s", error.what());
    }
    // Release the executor's final Image before shutdown unloads its buffer backend.
    rclcpp::shutdown();
    return exit_code;
}
