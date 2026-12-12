#pragma once

#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

#include <redoxi_video_reader/backends/IFrameScaler.hpp>
#include <redoxi_video_reader/backends/IVideoDecoder.hpp>
#include <redoxi_video_reader/backends/VideoCodecTypes.hpp>
#include <redoxi_video_reader/visibility_control.h>

namespace redoxi_works::video_readers
{

/**
 * @brief Single decoded, optionally scaled, and color-converted frame produced by VideoIngestPipeline.
 */
struct VideoIngestOutputFrame {
    cv::Mat image;                  //!< Pooled output image matching target output_image_size and encoding.
    std::string encoding;           //!< Output ROS image encoding (e.g., "bgr8", "rgb8", "mono8").
    cv::Size source_size{0, 0};     //!< Pre-scale source frame dimensions (for ROI crop scaling).
    int64_t pts_us{0};              //!< Presentation timestamp in microseconds.
    int64_t source_frame_index{-1}; //!< Monotonic source frame index (-1 if unset).
};

/**
 * @brief Configuration for opening a VideoIngestPipeline.
 */
struct VideoIngestPipelineConfig {
    VideoBackendMode decoder_mode{VideoBackendMode::AUTO}; //!< Decoder backend policy.
    VideoBackendMode scaler_mode{VideoBackendMode::AUTO};  //!< Scaler backend policy.
    cv::Size output_image_size{-1, -1};                    //!< Requested output dimensions (-1 preserves aspect/size).
    std::string output_image_encoding{"bgr8"};             //!< Requested output encoding ("bgr8", "rgb8", "mono8").
    bool use_decoder{true};                                //!< True for compressed input packets; false for raw NV12/YUYV.
    DecoderOpenConfig decoder_config;                      //!< Decoder open parameters when use_decoder is true.
    ScalerOptions scaler_options;                          //!< User tuning retained across geometry changes.
};

/**
 * @brief Shared NV12-native decode -> scale -> color-convert ingest pipeline for Layer 1 video readers.
 *
 * Orchestrates backend selection via VideoBackendLoader, automatic CPU codec fallback in `AUTO`
 * mode, automatic software NV12 scale fallback when hardware scalers decline a geometry (such as
 * upscaling or odd/non-PYM dimensions), pooled `bgr8`/`rgb8`/`mono8` output conversion, and
 * per-stage `PerfProfiler` spans (`video_hw_decode`/`video_sw_decode`,
 * `video_hw_scale`/`video_sw_scale`, and `video_csc_to_bgr`).
 */
class REDOXI_VIDEO_READER_PUBLIC VideoIngestPipeline
{
  public:
    /** @brief Construct an unopened ingest pipeline. */
    VideoIngestPipeline() = default;

    /** @brief Close and release all decoder and scaler resources. */
    ~VideoIngestPipeline() noexcept;

    VideoIngestPipeline(const VideoIngestPipeline &) = delete;
    VideoIngestPipeline &operator=(const VideoIngestPipeline &) = delete;

    /**
     * @brief Open the ingest pipeline with the specified backend modes and output format.
     *
     * Eagerly resolves and validates the configured decoder (when `config.use_decoder` is true)
     * and scaler backend so explicit `RDK` mode fails deterministically during node `_open()`.
     *
     * @param config Pipeline configuration.
     * @param error_out Optional diagnostic error string populated on failure.
     * @param warning_out Optional warning string populated when `AUTO` mode falls back to CPU.
     * @return 0 on success, -EINVAL for invalid configuration, another negative code on backend failure.
     */
    int open(const VideoIngestPipelineConfig &config,
             std::string *error_out = nullptr,
             std::string *warning_out = nullptr);

    /**
     * @brief Update the target output image dimensions and encoding dynamically.
     * @param output_image_size Target dimensions (-1 preserves dimension/aspect).
     * @param output_image_encoding Target ROS image encoding ("bgr8", "rgb8", "mono8").
     */
    void set_output_format(const cv::Size &output_image_size,
                           const std::string &output_image_encoding);

    /**
     * @brief Submit one compressed bitstream packet and append 0..N ready output frames.
     * @param packet Encoded bitstream packet.
     * @param out_frames Output vector to which converted frames are appended.
     * @param error_out Optional diagnostic error string populated on failure.
     * @return 0 on success, negative error code on failure.
     */
    int process_encoded_packet(const EncodedPacket &packet,
                               std::vector<VideoIngestOutputFrame> &out_frames,
                               std::string *error_out = nullptr);

    /**
     * @brief Flush the active decoder at EOS and convert all drained NV12 frames.
     * @param out_frames Output vector to which drained frames are appended.
     * @param error_out Optional diagnostic error string populated on failure.
     * @return 0 on success, negative error code on failure.
     */
    int flush_decoder(std::vector<VideoIngestOutputFrame> &out_frames,
                      std::string *error_out = nullptr);

    /**
     * @brief Scale (if needed) and color-convert one NV12 frame into a pooled output frame.
     * @param nv12 Valid NV12 input frame handle.
     * @param out_frame Populated output frame on success.
     * @param error_out Optional diagnostic error string populated on failure.
     * @return 0 on success, negative error code on failure.
     */
    int process_nv12_frame(const Nv12FrameHandle &nv12,
                           VideoIngestOutputFrame &out_frame,
                           std::string *error_out = nullptr);

    /**
     * @brief Convert (and scale via NV12 when needed) one raw packed YUYV frame.
     * @param yuyv_data Pointer to packed YUYV bytes.
     * @param yuyv_stride Row stride in bytes (>= `width * 2`).
     * @param width Frame width in pixels.
     * @param height Frame height in pixels.
     * @param pts_us Presentation timestamp in microseconds.
     * @param source_frame_index Source frame index.
     * @param out_frame Populated output frame on success.
     * @param error_out Optional diagnostic error string populated on failure.
     * @return 0 on success, negative error code on failure.
     */
    int process_yuyv_frame(const uint8_t *yuyv_data,
                           int yuyv_stride,
                           int width,
                           int height,
                           int64_t pts_us,
                           int64_t source_frame_index,
                           VideoIngestOutputFrame &out_frame,
                           std::string *error_out = nullptr);

    /**
     * @brief Close decoder and scaler instances and reset internal state.
     */
    void close() noexcept;

    /** @brief Query whether the pipeline is currently open. */
    bool is_open() const noexcept { return m_is_open; }

    /** @brief Name of the active decoder backend, or empty if no decoder is active. */
    std::string active_decoder_name() const;

    /** @brief True if the active decoder is hardware-accelerated. */
    bool is_decoder_hardware() const noexcept;

    /** @brief Name of the primary configured scaler backend. */
    std::string active_scaler_name() const;

    /** @brief True if the primary configured scaler is hardware-accelerated. */
    bool is_scaler_hardware() const noexcept;

    /** @brief Thread-safe snapshot of the settings applied by the active backends. */
    EffectiveVideoBackendConfig effective_config() const;

    /** @brief Pipeline-thread marker that changes when scaler settings become effective. */
    uint64_t scaler_config_revision() const noexcept { return m_scaler_config_revision; }

    /** @brief True if any frame fell back from hardware scaling to CPU scaling (e.g., upscale). */
    bool used_scaler_fallback() const noexcept { return m_used_scaler_fallback; }

    /** @brief Total number of NV12 frames produced by the decoder or passed in. */
    uint64_t decoded_frame_count() const noexcept { return m_decoded_frame_count; }

    /** @brief Number of frames scaled by a hardware scaler (e.g., HB_PYM). */
    uint64_t hardware_scaled_frame_count() const noexcept { return m_hw_scaled_frame_count; }

    /** @brief Number of frames scaled by the software CPU scaler. */
    uint64_t software_scaled_frame_count() const noexcept { return m_sw_scaled_frame_count; }

  private:
    void _set_effective_scaler_config(IFrameScaler &scaler);

    int _ensure_scaler_for_geometry(int in_width,
                                    int in_height,
                                    int out_width,
                                    int out_height,
                                    IFrameScaler *&selected_scaler,
                                    std::string *error_out);

    VideoIngestPipelineConfig m_config{};
    bool m_is_open{false};

    std::shared_ptr<IVideoDecoder> m_decoder;
    std::shared_ptr<IFrameScaler> m_primary_scaler;
    std::shared_ptr<IFrameScaler> m_cpu_scaler;
    mutable std::mutex m_effective_mutex;
    EffectiveVideoBackendConfig m_effective_config;
    IFrameScaler *m_last_scaler{nullptr};
    uint64_t m_scaler_config_revision{0};

    cv::Size m_hw_scaler_in_size{0, 0};
    cv::Size m_hw_scaler_out_size{0, 0};
    cv::Size m_cpu_scaler_in_size{0, 0};
    cv::Size m_cpu_scaler_out_size{0, 0};

    bool m_used_scaler_fallback{false};
    bool m_logged_scaler_fallback{false};
    uint64_t m_decoded_frame_count{0};
    uint64_t m_hw_scaled_frame_count{0};
    uint64_t m_sw_scaled_frame_count{0};
};

} // namespace redoxi_works::video_readers
