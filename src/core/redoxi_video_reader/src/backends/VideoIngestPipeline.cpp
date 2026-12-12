#include <redoxi_video_reader/backends/VideoIngestPipeline.hpp>
#include <redoxi_video_reader/backends/Nv12ColorConvert.hpp>
#include <redoxi_video_reader/backends/VideoBackendLoader.hpp>

#include <cerrno>

#include <sensor_msgs/image_encodings.hpp>

#include <redoxi_basic_cpp/logging/ros_logging.hpp>
#include <redoxi_basic_cpp/perf/perf_profiler.hpp>

namespace redoxi_works::video_readers
{

namespace
{

void set_msg(std::string *out, const std::string &msg)
{
    if (out != nullptr) {
        *out = msg;
    }
}

void append_msg(std::string *out, const std::string &msg)
{
    if (out == nullptr || msg.empty()) {
        return;
    }
    if (!out->empty()) {
        *out += "; ";
    }
    *out += msg;
}

} // namespace

VideoIngestPipeline::~VideoIngestPipeline() noexcept
{
    close();
}

int VideoIngestPipeline::open(const VideoIngestPipelineConfig &config,
                              std::string *error_out,
                              std::string *warning_out)
{
    close();

    if (const char *error = config.decoder_config.validation_error()) {
        set_msg(error_out, error);
        return -EINVAL;
    }
    if (const char *error = config.scaler_options.validation_error()) {
        set_msg(error_out, error);
        return -EINVAL;
    }
    if (const char *error = video_output_format_error(config.output_image_size, config.output_image_encoding)) {
        set_msg(error_out, error);
        return -EINVAL;
    }

    m_config = config;
    auto &loader = VideoBackendLoader::instance();
    m_cpu_scaler = loader.create_cpu_scaler();

    std::string scaler_err;
    std::string scaler_warn;
    m_primary_scaler = loader.create_scaler(config.scaler_mode, &scaler_err, &scaler_warn);
    if (!m_primary_scaler) {
        set_msg(error_out, scaler_err);
        close();
        return -1;
    }
    append_msg(warning_out, scaler_warn);

    if (config.use_decoder) {
        std::string dec_err;
        std::string dec_warn;
        m_decoder = loader.create_decoder(config.decoder_mode, config.decoder_config.codec, &dec_err, &dec_warn);
        if (!m_decoder) {
            set_msg(error_out, dec_err);
            close();
            return -1;
        }
        append_msg(warning_out, dec_warn);

        const char *cpu_error = cpu_decoder_options_error(config.decoder_config.codec, config.decoder_config);
        if (!m_decoder->is_hardware() && cpu_error != nullptr) {
            set_msg(error_out, cpu_error);
            close();
            return -EINVAL;
        }
        std::string open_err;
        if (m_decoder->open(config.decoder_config, &open_err) != 0) {
            if (config.decoder_mode == VideoBackendMode::AUTO && m_decoder->is_hardware()) {
                if (cpu_error != nullptr) {
                    set_msg(error_out, cpu_error);
                    close();
                    return -EINVAL;
                }
                append_msg(warning_out,
                           "Hardware decoder '" + m_decoder->backend_name() +
                               "' failed to open (" + open_err + "); falling back to CPU decoder");
                m_decoder->close();
                m_decoder = loader.create_cpu_decoder();
                open_err.clear();
                if (!m_decoder || m_decoder->open(config.decoder_config, &open_err) != 0) {
                    set_msg(error_out,
                            "CPU fallback decoder failed to open: " +
                                (open_err.empty() ? std::string("unknown error") : open_err));
                    close();
                    return -1;
                }
            } else {
                set_msg(error_out,
                        "Decoder '" + m_decoder->backend_name() + "' failed to open: " + open_err);
                close();
                return -1;
            }
        }
    }

    if (m_decoder) {
        const auto applied = m_decoder->effective_config();
        {
            std::lock_guard<std::mutex> lock(m_effective_mutex);
            m_effective_config.decoder = applied;
        }
        if (applied.input_buffer_count && applied.output_buffer_count && applied.dequeue_timeout_ms) {
            RDX_INFO_PRODUCTION(nullptr, __func__,
                                "Decoder {}: input_buffer_count={}, output_buffer_count={}, dequeue_timeout_ms={}; thread_count inapplicable",
                                applied.backend, *applied.input_buffer_count, *applied.output_buffer_count,
                                *applied.dequeue_timeout_ms);
        } else if (applied.thread_count.has_value()) {
            RDX_INFO_PRODUCTION(nullptr, __func__,
                                "Decoder {}: thread_count={}; RDK buffer counts and dequeue_timeout_ms inapplicable",
                                applied.backend, *applied.thread_count);
        }
    } else {
        RDX_INFO_PRODUCTION(nullptr, __func__, "{}", "Ingest decoder bypassed; decoder_options inapplicable");
    }
    m_is_open = true;
    return 0;
}

void VideoIngestPipeline::_set_effective_scaler_config(IFrameScaler &scaler)
{
    const auto applied = scaler.effective_config();
    {
        std::lock_guard<std::mutex> lock(m_effective_mutex);
        m_effective_config.scaler = applied;
    }
    m_last_scaler = &scaler;
    ++m_scaler_config_revision;
    if (applied.options.has_value()) {
        const auto &options = *applied.options;
        RDX_INFO_PRODUCTION(nullptr, __func__,
                            "Scaler {}: {}x{} -> {}x{}, output_buffer_count={}, timeout_ms={}, output_cached={}",
                            applied.backend, applied.input_size.width, applied.input_size.height,
                            applied.output_size.width, applied.output_size.height,
                            options.output_buffer_count, options.timeout_ms, options.output_cached);
    } else {
        RDX_INFO_PRODUCTION(nullptr, __func__,
                            "Scaler {}: {}x{} -> {}x{}; RDK scaler_options inapplicable",
                            applied.backend, applied.input_size.width, applied.input_size.height,
                            applied.output_size.width, applied.output_size.height);
    }
}

void VideoIngestPipeline::set_output_format(const cv::Size &output_image_size,
                                            const std::string &output_image_encoding)
{
    if (video_output_format_error(output_image_size, output_image_encoding) == nullptr) {
        m_config.output_image_size = output_image_size;
        m_config.output_image_encoding = output_image_encoding;
    }
}

int VideoIngestPipeline::_ensure_scaler_for_geometry(int in_width,
                                                     int in_height,
                                                     int out_width,
                                                     int out_height,
                                                     IFrameScaler *&selected_scaler,
                                                     std::string *error_out)
{
    selected_scaler = nullptr;
    const cv::Size in_size(in_width, in_height);
    const cv::Size out_size(out_width, out_height);
    ScalerOpenConfig sc_cfg;
    static_cast<ScalerOptions &>(sc_cfg) = m_config.scaler_options;
    sc_cfg.input_width = in_width;
    sc_cfg.input_height = in_height;
    sc_cfg.output_width = out_width;
    sc_cfg.output_height = out_height;

    if (m_primary_scaler && m_primary_scaler->is_hardware()) {
        std::string decline_reason;
        if (m_primary_scaler->can_scale(in_width, in_height, out_width, out_height, &decline_reason)) {
            if (!m_primary_scaler->is_open() || m_hw_scaler_in_size != in_size || m_hw_scaler_out_size != out_size) {
                m_primary_scaler->close();
                std::string open_err;
                if (m_primary_scaler->open(sc_cfg, &open_err) == 0) {
                    m_hw_scaler_in_size = in_size;
                    m_hw_scaler_out_size = out_size;
                    selected_scaler = m_primary_scaler.get();
                    _set_effective_scaler_config(*selected_scaler);
                    return 0;
                }
                if (m_config.scaler_mode == VideoBackendMode::RDK) {
                    set_msg(error_out,
                            "RDK hardware scaler '" + m_primary_scaler->backend_name() +
                                "' failed to open for " + std::to_string(in_width) + "x" +
                                std::to_string(in_height) + " -> " + std::to_string(out_width) + "x" +
                                std::to_string(out_height) + ": " + open_err);
                    return -1;
                }
                m_used_scaler_fallback = true;
                if (!m_logged_scaler_fallback) {
                    m_logged_scaler_fallback = true;
                    RDX_WARN_PRODUCTION(nullptr, __func__,
                                        "Hardware scaler open failed ({}x{} -> {}x{}): {}; falling back to CPU scaler",
                                        in_width, in_height, out_width, out_height, open_err);
                }
            } else {
                selected_scaler = m_primary_scaler.get();
                if (m_last_scaler != selected_scaler) {
                    _set_effective_scaler_config(*selected_scaler);
                }
                return 0;
            }
        } else {
            m_used_scaler_fallback = true;
            if (!m_logged_scaler_fallback) {
                m_logged_scaler_fallback = true;
                RDX_WARN_PRODUCTION(nullptr, __func__,
                                    "Hardware scaler declined {}x{} -> {}x{} ({}); using CPU NV12 scaler fallback",
                                    in_width, in_height, out_width, out_height,
                                    decline_reason.empty() ? "unsupported geometry" : decline_reason);
            }
        }
    }

    IFrameScaler *sw_scaler = (m_primary_scaler && !m_primary_scaler->is_hardware())
                                  ? m_primary_scaler.get()
                                  : m_cpu_scaler.get();
    if (sw_scaler == nullptr) {
        set_msg(error_out, "VideoIngestPipeline: no CPU fallback scaler available");
        return -1;
    }

    if (!sw_scaler->is_open() || m_cpu_scaler_in_size != in_size || m_cpu_scaler_out_size != out_size) {
        sw_scaler->close();
        if (sw_scaler->open(sc_cfg, error_out) != 0) {
            return -1;
        }
        m_cpu_scaler_in_size = in_size;
        m_cpu_scaler_out_size = out_size;
        _set_effective_scaler_config(*sw_scaler);
    } else if (m_last_scaler != sw_scaler) {
        _set_effective_scaler_config(*sw_scaler);
    }

    selected_scaler = sw_scaler;
    return 0;
}

int VideoIngestPipeline::process_nv12_frame(const Nv12FrameHandle &nv12,
                                            VideoIngestOutputFrame &out_frame,
                                            std::string *error_out)
{
    if (!m_is_open) {
        set_msg(error_out, "VideoIngestPipeline::process_nv12_frame called while closed");
        return -1;
    }
    if (!nv12.is_valid()) {
        set_msg(error_out, "VideoIngestPipeline::process_nv12_frame received invalid NV12 frame");
        return -1;
    }

    const cv::Size src_size(nv12.width, nv12.height);
    const cv::Size target_size = resolve_target_image_size(src_size, m_config.output_image_size);

    Nv12FrameHandle scaled_nv12;
    const Nv12FrameHandle *final_nv12 = &nv12;

    if (target_size.width > 0 && target_size.height > 0 && target_size != src_size) {
        IFrameScaler *scaler = nullptr;
        if (_ensure_scaler_for_geometry(src_size.width, src_size.height,
                                        target_size.width, target_size.height,
                                        scaler, error_out) != 0) {
            return -1;
        }

        int scale_ret = 0;
        if (scaler->is_hardware()) {
            RDX_PERF_SCOPE("video_hw_scale");
            scale_ret = scaler->scale(nv12, scaled_nv12, error_out);
        } else {
            RDX_PERF_SCOPE("video_sw_scale");
            scale_ret = scaler->scale(nv12, scaled_nv12, error_out);
        }
        if (scale_ret != 0) {
            return scale_ret;
        }
        if (scaler->is_hardware()) {
            ++m_hw_scaled_frame_count;
        } else {
            ++m_sw_scaled_frame_count;
        }
        final_nv12 = &scaled_nv12;
    }

    out_frame = VideoIngestOutputFrame{};
    out_frame.encoding = m_config.output_image_encoding;
    out_frame.source_size = src_size;
    out_frame.pts_us = final_nv12->pts_us;
    out_frame.source_frame_index = final_nv12->source_frame_index;

    {
        RDX_PERF_SCOPE("video_csc_to_bgr");
        const int csc_ret = convert_nv12_to_mat(*final_nv12,
                                                m_config.output_image_encoding,
                                                out_frame.image,
                                                error_out);
        if (csc_ret != 0) {
            return csc_ret;
        }
    }

    return 0;
}

int VideoIngestPipeline::process_encoded_packet(const EncodedPacket &packet,
                                                std::vector<VideoIngestOutputFrame> &out_frames,
                                                std::string *error_out)
{
    if (!m_is_open || !m_decoder) {
        set_msg(error_out, "VideoIngestPipeline::process_encoded_packet called without active decoder");
        return -1;
    }

    std::vector<Nv12FrameHandle> decoded_frames;
    int dec_ret = 0;
    if (m_decoder->is_hardware()) {
        RDX_PERF_SCOPE("video_hw_decode");
        dec_ret = m_decoder->decode(packet, decoded_frames, error_out);
    } else {
        RDX_PERF_SCOPE("video_sw_decode");
        dec_ret = m_decoder->decode(packet, decoded_frames, error_out);
    }
    if (dec_ret != 0) {
        return dec_ret;
    }

    for (auto &nv12 : decoded_frames) {
        ++m_decoded_frame_count;
        VideoIngestOutputFrame out_frame;
        const int ret = process_nv12_frame(nv12, out_frame, error_out);
        // Release NV12 handle promptly after conversion so hardware output buffers return to decoder pool.
        nv12.reset();
        if (ret != 0) {
            return ret;
        }
        out_frames.push_back(std::move(out_frame));
    }

    return 0;
}

int VideoIngestPipeline::flush_decoder(std::vector<VideoIngestOutputFrame> &out_frames,
                                       std::string *error_out)
{
    if (!m_is_open || !m_decoder) {
        return 0;
    }

    std::vector<Nv12FrameHandle> drained_frames;
    int flush_ret = 0;
    if (m_decoder->is_hardware()) {
        RDX_PERF_SCOPE("video_hw_decode");
        flush_ret = m_decoder->flush(drained_frames, error_out);
    } else {
        RDX_PERF_SCOPE("video_sw_decode");
        flush_ret = m_decoder->flush(drained_frames, error_out);
    }
    if (flush_ret != 0) {
        return flush_ret;
    }

    for (auto &nv12 : drained_frames) {
        ++m_decoded_frame_count;
        VideoIngestOutputFrame out_frame;
        const int ret = process_nv12_frame(nv12, out_frame, error_out);
        nv12.reset();
        if (ret != 0) {
            return ret;
        }
        out_frames.push_back(std::move(out_frame));
    }

    return 0;
}

int VideoIngestPipeline::process_yuyv_frame(const uint8_t *yuyv_data,
                                            int yuyv_stride,
                                            int width,
                                            int height,
                                            int64_t pts_us,
                                            int64_t source_frame_index,
                                            VideoIngestOutputFrame &out_frame,
                                            std::string *error_out)
{
    if (!m_is_open) {
        set_msg(error_out, "VideoIngestPipeline::process_yuyv_frame called while closed");
        return -1;
    }

    const cv::Size src_size(width, height);
    const cv::Size target_size = resolve_target_image_size(src_size, m_config.output_image_size);

    if (target_size.width <= 0 || target_size.height <= 0 || target_size == src_size) {
        out_frame = VideoIngestOutputFrame{};
        out_frame.encoding = m_config.output_image_encoding;
        out_frame.source_size = src_size;
        out_frame.pts_us = pts_us;
        out_frame.source_frame_index = source_frame_index;
        RDX_PERF_SCOPE("video_csc_to_bgr");
        const int ret = convert_yuyv_to_mat(yuyv_data,
                                            yuyv_stride,
                                            width,
                                            height,
                                            m_config.output_image_encoding,
                                            out_frame.image,
                                            error_out);
        if (ret == 0) {
            ++m_decoded_frame_count;
        }
        return ret;
    }

    Nv12FrameHandle nv12;
    {
        RDX_PERF_SCOPE("video_csc_to_bgr");
        const int conv_ret = convert_yuyv_to_nv12(yuyv_data,
                                                  yuyv_stride,
                                                  width,
                                                  height,
                                                  pts_us,
                                                  source_frame_index,
                                                  nv12,
                                                  error_out);
        if (conv_ret != 0) {
            return conv_ret;
        }
    }
    ++m_decoded_frame_count;
    return process_nv12_frame(nv12, out_frame, error_out);
}

void VideoIngestPipeline::close() noexcept
{
    {
        std::lock_guard<std::mutex> lock(m_effective_mutex);
        m_effective_config = {};
    }
    m_last_scaler = nullptr;
    if (m_decoder) {
        m_decoder->close();
        m_decoder.reset();
    }
    if (m_primary_scaler) {
        m_primary_scaler->close();
        m_primary_scaler.reset();
    }
    if (m_cpu_scaler) {
        m_cpu_scaler->close();
        m_cpu_scaler.reset();
    }
    m_hw_scaler_in_size = cv::Size(0, 0);
    m_hw_scaler_out_size = cv::Size(0, 0);
    m_cpu_scaler_in_size = cv::Size(0, 0);
    m_cpu_scaler_out_size = cv::Size(0, 0);
    m_used_scaler_fallback = false;
    m_logged_scaler_fallback = false;
    m_decoded_frame_count = 0;
    m_hw_scaled_frame_count = 0;
    m_sw_scaled_frame_count = 0;
    m_is_open = false;
}

EffectiveVideoBackendConfig VideoIngestPipeline::effective_config() const
{
    std::lock_guard<std::mutex> lock(m_effective_mutex);
    return m_effective_config;
}

std::string VideoIngestPipeline::active_decoder_name() const
{
    return m_decoder ? m_decoder->backend_name() : std::string();
}

bool VideoIngestPipeline::is_decoder_hardware() const noexcept
{
    return m_decoder ? m_decoder->is_hardware() : false;
}

std::string VideoIngestPipeline::active_scaler_name() const
{
    return m_primary_scaler ? m_primary_scaler->backend_name() : std::string();
}

bool VideoIngestPipeline::is_scaler_hardware() const noexcept
{
    return m_primary_scaler ? m_primary_scaler->is_hardware() : false;
}

} // namespace redoxi_works::video_readers
