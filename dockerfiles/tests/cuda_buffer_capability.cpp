// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES.
// SPDX-License-Identifier: Apache-2.0

#include <cuda_buffer/cuda_buffer_impl.hpp>

#include <cstdint>
#include <iostream>
#include <stdexcept>

namespace
{
CUresult initialization_result = CUDA_SUCCESS;
CUresult count_result = CUDA_SUCCESS;
int visible_devices = 0;

template <typename Callable>
void require_cuda_error(Callable callable)
{
    try
    {
        callable();
    }
    catch (const cuda_buffer_backend::CudaError&)
    {
        return;
    }
    throw std::runtime_error("Expected a CUDA error instead of silent fallback");
}
} // namespace

// Interpose only the two capability probes. All code being tested comes from
// the installed upstream header and library, including explicit allocation.
extern "C" CUresult CUDAAPI cuInit(unsigned int)
{
    return initialization_result;
}

extern "C" CUresult CUDAAPI cuDeviceGetCount(int* count)
{
    *count = visible_devices;
    return count_result;
}

int main()
{
    using Buffer = cuda_buffer_backend::CudaBufferImpl<uint8_t>;
    initialization_result = CUDA_ERROR_NO_DEVICE;
    if (Buffer::is_pool_ipc_capable())
    {
        throw std::runtime_error("No-device capability query reported GPU IPC support");
    }
    require_cuda_error([]() { Buffer explicit_cuda_allocation(16); });

    initialization_result = CUDA_SUCCESS;
    if (Buffer::is_pool_ipc_capable())
    {
        throw std::runtime_error("Zero visible devices reported GPU IPC support");
    }
    count_result = CUDA_ERROR_NO_DEVICE;
    if (Buffer::is_pool_ipc_capable())
    {
        throw std::runtime_error("No-device enumeration reported GPU IPC support");
    }

    initialization_result = CUDA_ERROR_OUT_OF_MEMORY;
    require_cuda_error([]() { (void)Buffer::is_pool_ipc_capable(); });
    initialization_result = CUDA_SUCCESS;
    count_result = CUDA_ERROR_UNKNOWN;
    require_cuda_error([]() { (void)Buffer::is_pool_ipc_capable(); });
    std::cout << "Capability query falls back only for absent devices; explicit allocation and other errors fail\n";
}
