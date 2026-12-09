#pragma once

#include <memory>
#include <string>
#include <vector>

#include <redoxi_video_reader/backends/IFrameScaler.hpp>
#include <redoxi_video_reader/backends/IVideoDecoder.hpp>
#include <redoxi_video_reader/backends/VideoCodecTypes.hpp>
#include <redoxi_video_reader/visibility_control.h>

namespace redoxi_works::video_readers
{

/** @brief Package name exporting the video decoder and scaler pluginlib base interfaces. */
inline constexpr const char *kVideoReaderPluginPackage = "redoxi_video_reader";

/** @brief Pluginlib base class name for compressed video decoders. */
inline constexpr const char *kVideoDecoderBaseClass = "redoxi_works::video_readers::IVideoDecoder";

/** @brief Pluginlib base class name for NV12 frame scalers. */
inline constexpr const char *kFrameScalerBaseClass = "redoxi_works::video_readers::IFrameScaler";

/** @brief Canonical S100P RDK hardware decoder plugin class name. */
inline constexpr const char *kRdkDecoderPluginClass = "redoxi_works::video_readers::rdk::RdkMediaCodecDecoder";

/** @brief Canonical S100P RDK hardware PYM scaler plugin class name. */
inline constexpr const char *kRdkScalerPluginClass = "redoxi_works::video_readers::rdk::RdkPymFrameScaler";

/**
 * @brief Process-wide pluginlib loader and policy selector for decoder and scaler backends.
 *
 * Keeps underlying `pluginlib::ClassLoader` instances alive for the lifetime of the process so
 * hardware plugin shared libraries remain safely mapped while plugin instances or RAII buffer
 * handles exist.
 */
class REDOXI_VIDEO_READER_PUBLIC VideoBackendLoader
{
  public:
    /**
     * @brief Access the process-wide VideoBackendLoader singleton.
     * @return Reference to the singleton loader instance.
     */
    static VideoBackendLoader &instance();

    VideoBackendLoader(const VideoBackendLoader &) = delete;
    VideoBackendLoader &operator=(const VideoBackendLoader &) = delete;
    VideoBackendLoader(VideoBackendLoader &&) = delete;
    VideoBackendLoader &operator=(VideoBackendLoader &&) = delete;

    /**
     * @brief Return all pluginlib-declared IVideoDecoder plugin class names.
     * @return List of discovered decoder plugin class names.
     */
    std::vector<std::string> list_decoder_plugins() const;

    /**
     * @brief Return all pluginlib-declared IFrameScaler plugin class names.
     * @return List of discovered scaler plugin class names.
     */
    std::vector<std::string> list_scaler_plugins() const;

    /**
     * @brief Create a decoder instance according to the requested backend mode and codec.
     *
     * Policy semantics:
     * - `CPU`: directly returns the built-in CPU decoder without loading RDK plugins or probing devices.
     * - `RDK`: loads the RDK plugin and verifies `is_available()` and `supports_codec(codec)`;
     *          returns `nullptr` with a clear diagnostic in @p error_out on failure (never falls back).
     * - `AUTO`: prefers the RDK plugin when installed, available, and supporting @p codec;
     *           otherwise falls back cleanly to the built-in CPU decoder and records the reason
     *           in @p warning_out when provided.
     *
     * @param mode Backend selection mode.
     * @param codec Compressed codec to decode.
     * @param error_out Optional diagnostic error string populated on failure.
     * @param warning_out Optional warning string populated when `AUTO` falls back to CPU.
     * @return Newly created decoder instance, or `nullptr` on failure.
     */
    std::shared_ptr<IVideoDecoder> create_decoder(VideoBackendMode mode,
                                                  VideoCodecId codec,
                                                  std::string *error_out = nullptr,
                                                  std::string *warning_out = nullptr) const;

    /**
     * @brief Create a scaler instance according to the requested backend mode.
     *
     * Policy semantics:
     * - `CPU`: directly returns the built-in CPU scaler without loading RDK plugins or probing devices.
     * - `RDK`: loads the RDK scaler plugin and verifies `is_available()`; returns `nullptr` with a
     *          clear diagnostic in @p error_out on failure (never falls back).
     * - `AUTO`: prefers the RDK scaler plugin when installed and available; otherwise falls back
     *           cleanly to the built-in CPU scaler and records the reason in @p warning_out.
     *
     * @param mode Backend selection mode.
     * @param error_out Optional diagnostic error string populated on failure.
     * @param warning_out Optional warning string populated when `AUTO` falls back to CPU.
     * @return Newly created scaler instance, or `nullptr` on failure.
     */
    std::shared_ptr<IFrameScaler> create_scaler(VideoBackendMode mode,
                                                std::string *error_out = nullptr,
                                                std::string *warning_out = nullptr) const;

    /**
     * @brief Explicitly instantiate the built-in portable CPU decoder.
     * @return Shared pointer to a new CpuVideoDecoder instance.
     */
    std::shared_ptr<IVideoDecoder> create_cpu_decoder() const;

    /**
     * @brief Explicitly instantiate the built-in portable CPU NV12 scaler.
     * @return Shared pointer to a new CpuFrameScaler instance.
     */
    std::shared_ptr<IFrameScaler> create_cpu_scaler() const;

  private:
    VideoBackendLoader();
    ~VideoBackendLoader() = default;

    struct Impl;
    Impl *m_impl{nullptr};
};

} // namespace redoxi_works::video_readers
