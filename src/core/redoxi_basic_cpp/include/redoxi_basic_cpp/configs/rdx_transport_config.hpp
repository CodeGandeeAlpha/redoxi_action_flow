#pragma once

/**
 * @file rdx_transport_config.hpp
 * @brief Compile-time transport feature switches for intra-process and inter-process action delivery.
 * @details Defines integer 0/1 preprocessor macros RDX_ENABLE_INTRA_PROCESS and
 *          RDX_ENABLE_INTER_PROCESS (defaulting to hybrid mode 1/1) and fails compilation
 *          if either macro is outside {0, 1} or if both transports are disabled.
 */

#ifndef RDX_ENABLE_INTRA_PROCESS
#define RDX_ENABLE_INTRA_PROCESS 1
#endif

#ifndef RDX_ENABLE_INTER_PROCESS
#define RDX_ENABLE_INTER_PROCESS 1
#endif

#if (RDX_ENABLE_INTRA_PROCESS != 0) && (RDX_ENABLE_INTRA_PROCESS != 1)
#error "RDX_ENABLE_INTRA_PROCESS must be defined as 0 or 1"
#endif

#if (RDX_ENABLE_INTER_PROCESS != 0) && (RDX_ENABLE_INTER_PROCESS != 1)
#error "RDX_ENABLE_INTER_PROCESS must be defined as 0 or 1"
#endif

#if !RDX_ENABLE_INTRA_PROCESS && !RDX_ENABLE_INTER_PROCESS
#error "At least one of RDX_ENABLE_INTRA_PROCESS or RDX_ENABLE_INTER_PROCESS must be enabled"
#endif

namespace redoxi_works::transport_config
{

/**
 * @brief Compile-time flag indicating whether intra-process zero-copy action transport and frame pooling are enabled.
 */
inline constexpr bool kEnableIntraProcess = (RDX_ENABLE_INTRA_PROCESS != 0);

/**
 * @brief Compile-time flag indicating whether inter-process ROS 2 DDS action transport is enabled.
 */
inline constexpr bool kEnableInterProcess = (RDX_ENABLE_INTER_PROCESS != 0);

/**
 * @brief Compile-time flag indicating whether hybrid (intra-process + inter-process) mode is active.
 */
inline constexpr bool kIsHybridMode = kEnableIntraProcess && kEnableInterProcess;

} // namespace redoxi_works::transport_config
