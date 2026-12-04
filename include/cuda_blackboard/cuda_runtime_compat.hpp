#ifndef CUDA_BLACKBOARD__CUDA_RUNTIME_COMPAT_HPP_
#define CUDA_BLACKBOARD__CUDA_RUNTIME_COMPAT_HPP_

// Maps the CUDA runtime names used by this package to HIP when building for AMD GPUs.
// Another header that maps a name to the same HIP name can be included with this one.

#if defined(__HIP_PLATFORM_AMD__)

#include <hip/hip_runtime_api.h>

// Types
#define cudaStream_t hipStream_t
#define cudaEvent_t hipEvent_t
#define cudaError_t hipError_t
#define cudaMemPool_t hipMemPool_t
#define cudaMemPoolProps hipMemPoolProps
#define cudaMemcpyKind hipMemcpyKind

// Constants
#define cudaSuccess hipSuccess
#define cudaStreamNonBlocking hipStreamNonBlocking
#define cudaStreamLegacy hipStreamLegacy
#define cudaEventDisableTiming hipEventDisableTiming
#define cudaEventWaitDefault hipEventWaitDefault
#define cudaMemPoolAttrReleaseThreshold hipMemPoolAttrReleaseThreshold
#define cudaMemAllocationTypePinned hipMemAllocationTypePinned
#define cudaMemLocationTypeDevice hipMemLocationTypeDevice
#define cudaMemcpyHostToDevice hipMemcpyHostToDevice
#define cudaMemcpyDeviceToHost hipMemcpyDeviceToHost
#define cudaMemcpyDeviceToDevice hipMemcpyDeviceToDevice

// Streams and events
#define cudaStreamCreate hipStreamCreate
#define cudaStreamCreateWithFlags hipStreamCreateWithFlags
#define cudaStreamDestroy hipStreamDestroy
#define cudaStreamSynchronize hipStreamSynchronize
#define cudaStreamGetDevice hipStreamGetDevice
#define cudaStreamWaitEvent hipStreamWaitEvent
#define cudaEventCreateWithFlags hipEventCreateWithFlags
#define cudaEventRecord hipEventRecord
#define cudaEventSynchronize hipEventSynchronize
#define cudaEventDestroy hipEventDestroy

// Memory
#define cudaMemPoolCreate hipMemPoolCreate
#define cudaMemPoolDestroy hipMemPoolDestroy
#define cudaMemPoolSetAttribute hipMemPoolSetAttribute
#define cudaMallocFromPoolAsync hipMallocFromPoolAsync
#define cudaFreeAsync hipFreeAsync
#define cudaFree hipFree
#define cudaMallocHost hipHostMalloc
#define cudaFreeHost hipHostFree
#define cudaMemsetAsync hipMemsetAsync
#define cudaMemcpy hipMemcpy
#define cudaMemcpyAsync hipMemcpyAsync

// Errors and devices
#define cudaGetErrorName hipGetErrorName
#define cudaGetErrorString hipGetErrorString
#define cudaGetLastError hipGetLastError
#define cudaGetDeviceCount hipGetDeviceCount

#else

#include <cuda_runtime.h>

#endif

#endif  // CUDA_BLACKBOARD__CUDA_RUNTIME_COMPAT_HPP_
