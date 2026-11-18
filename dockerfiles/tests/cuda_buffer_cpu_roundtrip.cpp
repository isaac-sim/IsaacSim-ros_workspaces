// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES.
// SPDX-License-Identifier: Apache-2.0

#include <cuda_buffer/cuda_buffer_api.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>

#include <chrono>
#include <cstdint>
#include <iostream>
#include <stdexcept>
#include <string>
#include <thread>

int main(int argc, char** argv)
{
    if (argc != 2)
    {
        throw std::invalid_argument("Expected publish[-cuda], subscribe[-cuda], gpu, or no-device");
    }
    const std::string mode = argv[1];
    if (mode == "gpu")
    {
        if (!cuda_buffer_backend::CudaBufferImpl<uint8_t>::is_pool_ipc_capable())
        {
            throw std::runtime_error("The GPU regression requires CUDA IPC support");
        }
        cuda_buffer_backend::CudaBufferImpl<uint8_t> allocation(16);
        std::cout << "GPU capability and explicit CUDA allocation passed\n";
        return 0;
    }
    if (mode == "no-device")
    {
        if (cuda_buffer_backend::CudaBufferImpl<uint8_t>::is_pool_ipc_capable())
        {
            throw std::runtime_error("Unexpected GPU IPC capability without a visible device");
        }
        try
        {
            cuda_buffer_backend::CudaBufferImpl<uint8_t> allocation(16);
        }
        catch (const cuda_buffer_backend::CudaError&)
        {
            std::cout << "No-device capability is false; explicit CUDA allocation still fails\n";
            return 0;
        }
        throw std::runtime_error("Explicit CUDA allocation unexpectedly succeeded without a device");
    }

    rclcpp::init(argc, argv);
    const bool use_cuda = mode == "publish-cuda" || mode == "subscribe-cuda";
    const bool publish = mode == "publish" || mode == "publish-cuda";
    const auto node = std::make_shared<rclcpp::Node>(publish ? "fallback_publisher" : "fallback_subscriber");
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    if (publish)
    {
        auto publisher = node->create_publisher<sensor_msgs::msg::Image>("/cpu_fallback_test", 10);
        sensor_msgs::msg::Image image;
        image.height = 1;
        image.width = 1;
        image.step = 3;
        image.encoding = "rgb8";
        const uint8_t pixels[] = { 17, 23, 42 };
        if (use_cuda)
        {
            image.data = cuda_buffer_backend::allocate_buffer(3);
            auto output = cuda_buffer_backend::from_output_buffer(image.data, nullptr);
            cuda_buffer_backend::to_buffer(pixels, 3, output, nullptr, cudaMemcpyHostToDevice);
        }
        else
        {
            image.data.resize(3);
            for (size_t index = 0; index < 3; ++index)
            {
                image.data[index] = pixels[index];
            }
        }
        std::cout << (use_cuda ? "CUDA" : "Default CPU") << " publisher created\n";
        while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline)
        {
            publisher->publish(image);
            rclcpp::spin_some(node);
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }
    }
    else if (mode == "subscribe" || mode == "subscribe-cuda")
    {
        bool received = false;
        rclcpp::SubscriptionOptions options;
        if (use_cuda)
        {
            options.acceptable_buffer_backends = "cuda";
        }
        auto subscription = node->create_subscription<sensor_msgs::msg::Image>(
            "/cpu_fallback_test", 10,
            [&received, use_cuda](sensor_msgs::msg::Image::ConstSharedPtr image)
            {
                if (image->data.get_backend_type() != (use_cuda ? "cuda" : "cpu"))
                {
                    throw std::runtime_error("The received buffer has the wrong backend");
                }
                const auto bytes = image->data.to_vector();
                if (bytes.size() != 3 || bytes[0] != 17 || bytes[1] != 23 || bytes[2] != 42)
                {
                    throw std::runtime_error("The received image payload changed");
                }
                received = true;
            },
            options);
        std::cout << (use_cuda ? "CUDA" : "Default CPU") << " subscriber created\n";
        while (rclcpp::ok() && !received && std::chrono::steady_clock::now() < deadline)
        {
            rclcpp::spin_some(node);
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        if (!received)
        {
            throw std::runtime_error("CPU fallback image was not received within 10 seconds");
        }
        std::cout << "Separate-process FastDDS " << (use_cuda ? "CUDA" : "CPU") << " buffer round trip passed\n";
    }
    else
    {
        throw std::invalid_argument("Unknown test mode");
    }
    rclcpp::shutdown();
}
