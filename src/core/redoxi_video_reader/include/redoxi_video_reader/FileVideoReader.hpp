#pragma once

#include <atomic>
#include <cstdint>
#include <memory>
#include <string>

#include <redoxi_video_reader/backends/VideoCodecTypes.hpp>
#include <redoxi_video_reader/base/VideoReaderBackendOptions.hpp>
#include <redoxi_video_reader/base/VideoReaderBase.hpp>
#include <redoxi_video_reader/visibility_control.h>

namespace redoxi_works::video_readers
{

namespace file_video_reader_types
{

/**
 * @brief Initialization configuration for FileVideoReader.
 */
struct InitConfig : public RedoxiVideoReaderBase::InitConfig_t {
    //! Path or URL of the local video file to demux and decode.
    std::string video_url;

    //! Decoder backend selection policy ("auto", "rdk", or "cpu").
    std::string decoder_backend = "auto";

    //! Frame scaler backend selection policy ("auto", "rdk", or "cpu").
    std::string scaler_backend = "auto";

    //! Optional decoder tuning, independent of stream metadata.
    DecoderOptions decoder_options;

    //! Optional scaler tuning, independent of negotiated geometry.
    ScalerOptions scaler_options;

    /** @brief Parse source-specific settings from the node's JSON parameter. */
    static void parse_from_node_parameters(InitConfig *config, const common_nodes::BaseRosNode *node)
    {
        validate_video_reader_node_json(node->get_json_parameters(), VideoReaderSource::File);
        RedoxiVideoReaderBase::InitConfig_t::parse_from_node_parameters(config, node);
    }

    //! When true, reopen cleanly from video_start_time after draining EOF instead of stopping.
    bool auto_replay = false;

    JS_OBJECT_WITH_SUPER(
        JS_SUPER(RedoxiVideoReaderBase::InitConfig_t),
        JS_MEMBER(video_url),
        JS_MEMBER(decoder_backend),
        JS_MEMBER(decoder_options),
        JS_MEMBER(scaler_options),
        JS_MEMBER(scaler_backend),
        JS_MEMBER(auto_replay));
};

/**
 * @brief Runtime configuration for FileVideoReader.
 */
struct RuntimeConfig : public RedoxiVideoReaderBase::RuntimeConfig_t {
    //! Start playback timestamp in default time unit (microseconds); <= 0 starts from beginning.
    TimeUnit_t video_start_time{0};

    //! Stop playback timestamp in default time unit (microseconds); -1 disables end cutoff.
    TimeUnit_t video_end_time{-1};

    JS_OBJECT_WITH_SUPER(
        JS_SUPER(RedoxiVideoReaderBase::RuntimeConfig_t),
        JS_MEMBER(video_start_time),
        JS_MEMBER(video_end_time));
};

} // namespace file_video_reader_types

/**
 * @brief Composable Layer 1 video reader for local files with pluggable hardware/CPU decode and scaling.
 *
 * Uses libavformat file demuxing with automatic `h264_mp4toannexb` / `hevc_mp4toannexb` bitstream
 * filtering when compiled with `RDX_HAVE_LIBAV=1`, feeding `VideoIngestPipeline` for S100P VPU/PYM
 * or portable CPU decoding and NV12 scaling into pooled `bgr8`/`rgb8`/`mono8` frames. Falls back
 * cleanly to OpenCV `cv::VideoCapture` on minimal hosts built with `RDX_HAVE_LIBAV=0`.
 */
class REDOXI_VIDEO_READER_PUBLIC FileVideoReader : public RedoxiVideoReaderBase
{
  public:
    using InitConfig_t = file_video_reader_types::InitConfig;
    using RuntimeConfig_t = file_video_reader_types::RuntimeConfig;

    using RedoxiVideoReaderBase::RedoxiVideoReaderBase;

    /** @brief Destructor ensuring media streams and pipelines are released cleanly. */
    ~FileVideoReader() noexcept override;

    /** @brief Return the configured local video file path. */
    std::string get_video_url() const;

    /** @brief Return the active decoder backend identifier (empty if closed). */
    std::string get_active_decoder_name() const;

    /** @brief Return the active primary scaler backend identifier (empty if closed). */
    std::string get_active_scaler_name() const;

    /** @brief Inspect the tuning applied by the reader's latest decoder and scaler opens. */
    EffectiveVideoBackendConfig get_effective_backend_config() const;

    /** @brief Return true when the active decoder is hardware-accelerated. */
    bool is_decoder_hardware() const noexcept;

    /** @brief Return true when the active primary scaler is hardware-accelerated. */
    bool is_scaler_hardware() const noexcept;

    /** @brief Return the detected stream codec identifier. */
    VideoCodecId get_stream_codec_id() const noexcept;

    /** @brief Return the number of completed auto-replay restarts since `_open()`. */
    uint64_t get_replay_count() const noexcept;

  protected:
    int _open() override;
    int _close() override;
    int _update_runtime_config(std::shared_ptr<RootRuntimeConfig_t> config) override;
    ReadFrameResult _read_frame(SourceData_t &source_data, std::atomic<int64_t> &frame_number) override;

    DEFAULT_CONFIG_LOADER_IMPL(InitConfig_t, RuntimeConfig_t);

  private:
    struct Impl;
    struct REDOXI_VIDEO_READER_PUBLIC ImplDeleter {
        void operator()(Impl *ptr) const noexcept;
    };
    std::unique_ptr<Impl, ImplDeleter> m_file_impl;
};

} // namespace redoxi_works::video_readers
