#pragma once

#include <memory>
#include <string>
#include <vector>

#include <redoxi_video_reader/backends/IFrameScaler.hpp>
#include <redoxi_video_reader/backends/IVideoDecoder.hpp>
#include <redoxi_video_reader/visibility_control.h>

namespace redoxi_works::video_readers
{

/**
 * @brief Portable built-in CPU software video decoder.
 *
 * Uses libavcodec when compiled with `RDX_HAVE_LIBAV=1` (supporting H.264, H.265, MJPEG,
 * JPEG, MPEG-4, and any other libavcodec decoder) and falls back cleanly to OpenCV
 * `cv::imdecode` for MJPEG/JPEG bitstreams when `RDX_HAVE_LIBAV=0`.
 */
class REDOXI_VIDEO_READER_PUBLIC CpuVideoDecoder : public IVideoDecoder
{
  public:
    /** @brief Construct an unopened CPU video decoder. */
    CpuVideoDecoder();

    /** @brief Close and release decoder resources. */
    ~CpuVideoDecoder() noexcept override;

    CpuVideoDecoder(const CpuVideoDecoder &) = delete;
    CpuVideoDecoder &operator=(const CpuVideoDecoder &) = delete;

    std::string backend_name() const override;
    bool is_hardware() const noexcept override;
    bool is_available(std::string *reason_out = nullptr) const noexcept override;
    bool supports_codec(VideoCodecId codec) const noexcept override;
    int open(const DecoderOpenConfig &config, std::string *error_out = nullptr) override;
    bool is_open() const noexcept override;
    /** @brief Inspect tuning consumed by the active decoder. */
    EffectiveDecoderConfig effective_config() const override;
    int decode(const EncodedPacket &packet,
               std::vector<Nv12FrameHandle> &out_frames,
               std::string *error_out = nullptr) override;
    int flush(std::vector<Nv12FrameHandle> &out_frames,
              std::string *error_out = nullptr) override;
    void close() noexcept override;

  private:
    struct Impl;
    std::unique_ptr<Impl> m_impl;
};

/**
 * @brief Portable built-in CPU NV12 frame scaler.
 *
 * Uses `libyuv::NV12Scale` (NEON-accelerated on aarch64) when `RDX_HAVE_LIBYUV=1` and
 * falls back cleanly to plane-wise OpenCV `cv::resize` on Y (`CV_8UC1`) and UV (`CV_8UC2`)
 * when libyuv is unavailable.
 */
class REDOXI_VIDEO_READER_PUBLIC CpuFrameScaler : public IFrameScaler
{
  public:
    /** @brief Construct an unopened CPU NV12 frame scaler. */
    CpuFrameScaler() = default;

    /** @brief Close scaler resources. */
    ~CpuFrameScaler() noexcept override = default;

    std::string backend_name() const override;
    bool is_hardware() const noexcept override;
    bool is_available(std::string *reason_out = nullptr) const noexcept override;
    bool can_scale(int in_width, int in_height,
                   int out_width, int out_height,
                   std::string *reason_out = nullptr) const noexcept override;
    int open(const ScalerOpenConfig &config, std::string *error_out = nullptr) override;
    bool is_open() const noexcept override;
    /** @brief Inspect tuning consumed by the active scaler. */
    EffectiveScalerConfig effective_config() const override;
    int scale(const Nv12FrameHandle &input,
              Nv12FrameHandle &output,
              std::string *error_out = nullptr) override;
    void close() noexcept override;

  private:
    ScalerOpenConfig m_config{};
    bool m_is_open{false};
};

} // namespace redoxi_works::video_readers
