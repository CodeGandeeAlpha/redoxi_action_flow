#pragma once

#include <cstdint>
#include <string>

#include <opencv2/core.hpp>

#include <redoxi_video_reader/backends/VideoCodecTypes.hpp>
#include <redoxi_video_reader/visibility_control.h>

namespace redoxi_works::video_readers
{

/**
 * @brief Query whether redoxi_video_reader was compiled with libyuv acceleration (`RDX_HAVE_LIBYUV=1`).
 * @return True if libyuv fast paths are compiled in, false if OpenCV fallback is active.
 */
REDOXI_VIDEO_READER_PUBLIC bool is_libyuv_enabled() noexcept;

/**
 * @brief Query whether redoxi_video_reader was compiled with libavformat/libavcodec (`RDX_HAVE_LIBAV=1`).
 * @return True if libav demux/decode paths are compiled in, false if OpenCV fallback is active.
 */
REDOXI_VIDEO_READER_PUBLIC bool is_libav_enabled() noexcept;

/**
 * @brief Acquire a cv::Mat buffer from InProcFramePool when intra-process pooling is enabled.
 *
 * When `RDX_ENABLE_INTRA_PROCESS=1`, acquires a 64-byte-aligned pooled buffer from
 * `redoxi_works::inproc::InProcFramePool::instance().acquire_mat()`; otherwise allocates a
 * standard OpenCV `cv::Mat`.
 *
 * @param width Image width in pixels.
 * @param height Image height in pixels.
 * @param cv_type OpenCV matrix element type (e.g., `CV_8UC3`, `CV_8UC1`).
 * @return Allocated or pooled `cv::Mat`, or empty matrix if dimensions are non-positive.
 */
REDOXI_VIDEO_READER_PUBLIC cv::Mat acquire_output_frame_mat(int width, int height, int cv_type);

/**
 * @brief Allocate a contiguous host-memory NV12 frame handle backed by an RAII byte buffer.
 *
 * Ensures row strides are aligned up to @p stride_align bytes (default 16 bytes) and sizes the
 * UV plane safely even for odd dimensions.
 *
 * @param width Frame width in pixels.
 * @param height Frame height in pixels.
 * @param pts_us Optional presentation timestamp in microseconds.
 * @param source_frame_index Optional monotonic source frame index.
 * @param stride_align Desired row stride alignment in bytes (must be >= 1; rounded up to even).
 * @return Valid CPU-backed Nv12FrameHandle, or an invalid handle if dimensions are non-positive.
 */
REDOXI_VIDEO_READER_PUBLIC Nv12FrameHandle allocate_cpu_nv12_frame(int width,
                                                                   int height,
                                                                   int64_t pts_us = 0,
                                                                   int64_t source_frame_index = -1,
                                                                   int stride_align = 16);

/**
 * @brief Convert an NV12 frame into a pooled `bgr8`, `rgb8`, or `mono8` `cv::Mat`.
 *
 * Byte-order mapping when `RDX_HAVE_LIBYUV=1`:
 * - `"bgr8"` (memory `[B, G, R]`, OpenCV `CV_8UC3`): uses `libyuv::NV12ToRGB24`.
 * - `"rgb8"` (memory `[R, G, B]`, OpenCV `CV_8UC3`): uses `libyuv::NV12ToRAW`.
 * - `"mono8"` (`CV_8UC1`): copies the Y luma plane row-wise.
 * Falls back cleanly to OpenCV `cv::cvtColor` when `RDX_HAVE_LIBYUV=0`.
 * Invokes `nv12.ensure_cpu_readable()` before touching plane memory.
 *
 * @param nv12 Valid input NV12 frame handle.
 * @param target_encoding Requested ROS image encoding (`"bgr8"`, `"rgb8"`, or `"mono8"`).
 * @param out_mat Output `cv::Mat` (allocated from `InProcFramePool` when empty or mismatched).
 * @param error_out Optional diagnostic error string populated on failure.
 * @return 0 on success, negative error code on failure.
 */
REDOXI_VIDEO_READER_PUBLIC int convert_nv12_to_mat(const Nv12FrameHandle &nv12,
                                                   const std::string &target_encoding,
                                                   cv::Mat &out_mat,
                                                   std::string *error_out = nullptr);

/**
 * @brief Convert packed 4:2:2 YUYV (YUY2) image data into a host NV12 frame handle.
 *
 * Uses `libyuv::YUY2ToNV12` (or `YUY2ToI420` + `I420ToNV12`) when libyuv is available and a
 * direct YUYV-to-NV12 planar subsampler when `RDX_HAVE_LIBYUV=0`.
 *
 * @param yuyv_data Pointer to packed YUYV bytes (`[Y0, U0, Y1, V0, ...]`).
 * @param yuyv_stride Row stride in bytes (>= `width * 2`).
 * @param width Frame width in pixels.
 * @param height Frame height in pixels.
 * @param pts_us Presentation timestamp in microseconds.
 * @param source_frame_index Source frame index.
 * @param out_nv12 Output CPU-backed NV12 frame handle.
 * @param error_out Optional diagnostic error string populated on failure.
 * @return 0 on success, negative error code on failure.
 */
REDOXI_VIDEO_READER_PUBLIC int convert_yuyv_to_nv12(const uint8_t *yuyv_data,
                                                    int yuyv_stride,
                                                    int width,
                                                    int height,
                                                    int64_t pts_us,
                                                    int64_t source_frame_index,
                                                    Nv12FrameHandle &out_nv12,
                                                    std::string *error_out = nullptr);

/**
 * @brief Convert packed 4:2:2 YUYV (YUY2) image data directly into a pooled `bgr8`/`rgb8`/`mono8` `cv::Mat`.
 *
 * Used by USB UVC capture when no resizing is required, preserving full 4:2:2 chroma resolution
 * without an extra NV12 scaling pass.
 *
 * @param yuyv_data Pointer to packed YUYV bytes.
 * @param yuyv_stride Row stride in bytes (>= `width * 2`).
 * @param width Frame width in pixels.
 * @param height Frame height in pixels.
 * @param target_encoding Requested ROS image encoding (`"bgr8"`, `"rgb8"`, or `"mono8"`).
 * @param out_mat Output pooled `cv::Mat`.
 * @param error_out Optional diagnostic error string populated on failure.
 * @return 0 on success, negative error code on failure.
 */
REDOXI_VIDEO_READER_PUBLIC int convert_yuyv_to_mat(const uint8_t *yuyv_data,
                                                   int yuyv_stride,
                                                   int width,
                                                   int height,
                                                   const std::string &target_encoding,
                                                   cv::Mat &out_mat,
                                                   std::string *error_out = nullptr);

/**
 * @brief Convert a `bgr8` (`CV_8UC3`) `cv::Mat` into a host NV12 frame handle.
 *
 * Useful for OpenCV fallback decode paths and unit-test frame synthesis.
 *
 * @param bgr Input non-empty `CV_8UC3` BGR image.
 * @param pts_us Presentation timestamp in microseconds.
 * @param source_frame_index Source frame index.
 * @param out_nv12 Output CPU-backed NV12 frame handle.
 * @param error_out Optional diagnostic error string populated on failure.
 * @return 0 on success, negative error code on failure.
 */
REDOXI_VIDEO_READER_PUBLIC int convert_bgr_to_nv12(const cv::Mat &bgr,
                                                   int64_t pts_us,
                                                   int64_t source_frame_index,
                                                   Nv12FrameHandle &out_nv12,
                                                   std::string *error_out = nullptr);

} // namespace redoxi_works::video_readers
