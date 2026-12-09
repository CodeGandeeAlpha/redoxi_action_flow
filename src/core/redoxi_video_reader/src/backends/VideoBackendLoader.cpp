#include <redoxi_video_reader/backends/VideoBackendLoader.hpp>
#include <redoxi_video_reader/backends/CpuVideoBackends.hpp>

#include <algorithm>
#include <cctype>
#include <mutex>
#include <stdexcept>
#include <string>
#include <vector>

#include <pluginlib/class_loader.hpp>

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

std::string to_lower_copy(std::string_view text)
{
    std::string out;
    out.reserve(text.size());
    for (char ch : text) {
        out.push_back(static_cast<char>(std::tolower(static_cast<unsigned char>(ch))));
    }
    return out;
}

std::string find_rdk_plugin_class(const std::vector<std::string> &classes, const char *preferred_class)
{
    for (const auto &cls : classes) {
        if (cls == preferred_class) {
            return cls;
        }
    }
    for (const auto &cls : classes) {
        if (to_lower_copy(cls).find("rdk") != std::string::npos) {
            return cls;
        }
    }
    return {};
}

} // namespace

struct VideoBackendLoader::Impl {
    mutable std::mutex mutex;
    mutable std::unique_ptr<pluginlib::ClassLoader<IVideoDecoder>> decoder_loader;
    mutable std::unique_ptr<pluginlib::ClassLoader<IFrameScaler>> scaler_loader;

    pluginlib::ClassLoader<IVideoDecoder> *ensure_decoder_loader(std::string *error_out) const
    {
        if (!decoder_loader) {
            try {
                decoder_loader = std::make_unique<pluginlib::ClassLoader<IVideoDecoder>>(
                    kVideoReaderPluginPackage, kVideoDecoderBaseClass);
            } catch (const std::exception &e) {
                set_msg(error_out, std::string("Failed to initialize IVideoDecoder pluginlib loader: ") + e.what());
                return nullptr;
            }
        }
        return decoder_loader.get();
    }

    pluginlib::ClassLoader<IFrameScaler> *ensure_scaler_loader(std::string *error_out) const
    {
        if (!scaler_loader) {
            try {
                scaler_loader = std::make_unique<pluginlib::ClassLoader<IFrameScaler>>(
                    kVideoReaderPluginPackage, kFrameScalerBaseClass);
            } catch (const std::exception &e) {
                set_msg(error_out, std::string("Failed to initialize IFrameScaler pluginlib loader: ") + e.what());
                return nullptr;
            }
        }
        return scaler_loader.get();
    }
};

VideoBackendLoader::VideoBackendLoader()
    : m_impl(new Impl())
{
    // Intentionally keep m_impl alive for process lifetime so pluginlib ClassLoader
    // instances outlive all plugin objects and hardware RAII buffer handles.
}

VideoBackendLoader &VideoBackendLoader::instance()
{
    static VideoBackendLoader *s_instance = new VideoBackendLoader();
    return *s_instance;
}

std::vector<std::string> VideoBackendLoader::list_decoder_plugins() const
{
    std::lock_guard<std::mutex> lock(m_impl->mutex);
    std::string err;
    auto *loader = m_impl->ensure_decoder_loader(&err);
    if (loader == nullptr) {
        return {};
    }
    try {
        return loader->getDeclaredClasses();
    } catch (const std::exception &) {
        return {};
    }
}

std::vector<std::string> VideoBackendLoader::list_scaler_plugins() const
{
    std::lock_guard<std::mutex> lock(m_impl->mutex);
    std::string err;
    auto *loader = m_impl->ensure_scaler_loader(&err);
    if (loader == nullptr) {
        return {};
    }
    try {
        return loader->getDeclaredClasses();
    } catch (const std::exception &) {
        return {};
    }
}

std::shared_ptr<IVideoDecoder> VideoBackendLoader::create_cpu_decoder() const
{
    return std::make_shared<CpuVideoDecoder>();
}

std::shared_ptr<IFrameScaler> VideoBackendLoader::create_cpu_scaler() const
{
    return std::make_shared<CpuFrameScaler>();
}

std::shared_ptr<IVideoDecoder> VideoBackendLoader::create_decoder(VideoBackendMode mode,
                                                                  VideoCodecId codec,
                                                                  std::string *error_out,
                                                                  std::string *warning_out) const
{
    if (mode == VideoBackendMode::CPU) {
        return create_cpu_decoder();
    }

    std::string rdk_issue;
    std::shared_ptr<IVideoDecoder> rdk_decoder;

    {
        std::lock_guard<std::mutex> lock(m_impl->mutex);
        auto *loader = m_impl->ensure_decoder_loader(&rdk_issue);
        if (loader != nullptr) {
            try {
                const auto classes = loader->getDeclaredClasses();
                const std::string chosen = find_rdk_plugin_class(classes, kRdkDecoderPluginClass);
                if (chosen.empty()) {
                    rdk_issue = std::string("RDK video decoder plugin '") + kRdkDecoderPluginClass +
                                "' is not installed or not discovered by pluginlib";
                } else {
                    rdk_decoder = loader->createSharedInstance(chosen);
                    if (!rdk_decoder) {
                        rdk_issue = "pluginlib returned null instance for decoder plugin '" + chosen + "'";
                    }
                }
            } catch (const std::exception &e) {
                rdk_issue = std::string("Failed to load RDK video decoder plugin: ") + e.what();
                rdk_decoder.reset();
            }
        }
    }

    if (rdk_decoder) {
        std::string avail_reason;
        if (!rdk_decoder->is_available(&avail_reason)) {
            rdk_issue = "RDK video decoder plugin '" + rdk_decoder->backend_name() + "' is unavailable" +
                        (avail_reason.empty() ? "" : ": " + avail_reason);
            rdk_decoder.reset();
        } else if (!rdk_decoder->supports_codec(codec)) {
            rdk_issue = "RDK video decoder plugin '" + rdk_decoder->backend_name() +
                        "' does not support codec '" + video_codec_id_to_string(codec) + "'";
            rdk_decoder.reset();
        } else {
            return rdk_decoder;
        }
    }

    if (mode == VideoBackendMode::RDK) {
        set_msg(error_out, rdk_issue.empty() ? "Requested RDK decoder backend is unavailable" : rdk_issue);
        return nullptr;
    }

    // AUTO mode: fall back cleanly to built-in CPU decoder.
    set_msg(warning_out,
            "Falling back to CPU video decoder for codec '" +
                std::string(video_codec_id_to_string(codec)) + "': " + rdk_issue);
    return create_cpu_decoder();
}

std::shared_ptr<IFrameScaler> VideoBackendLoader::create_scaler(VideoBackendMode mode,
                                                                std::string *error_out,
                                                                std::string *warning_out) const
{
    if (mode == VideoBackendMode::CPU) {
        return create_cpu_scaler();
    }

    std::string rdk_issue;
    std::shared_ptr<IFrameScaler> rdk_scaler;

    {
        std::lock_guard<std::mutex> lock(m_impl->mutex);
        auto *loader = m_impl->ensure_scaler_loader(&rdk_issue);
        if (loader != nullptr) {
            try {
                const auto classes = loader->getDeclaredClasses();
                const std::string chosen = find_rdk_plugin_class(classes, kRdkScalerPluginClass);
                if (chosen.empty()) {
                    rdk_issue = std::string("RDK frame scaler plugin '") + kRdkScalerPluginClass +
                                "' is not installed or not discovered by pluginlib";
                } else {
                    rdk_scaler = loader->createSharedInstance(chosen);
                    if (!rdk_scaler) {
                        rdk_issue = "pluginlib returned null instance for scaler plugin '" + chosen + "'";
                    }
                }
            } catch (const std::exception &e) {
                rdk_issue = std::string("Failed to load RDK frame scaler plugin: ") + e.what();
                rdk_scaler.reset();
            }
        }
    }

    if (rdk_scaler) {
        std::string avail_reason;
        if (!rdk_scaler->is_available(&avail_reason)) {
            rdk_issue = "RDK frame scaler plugin '" + rdk_scaler->backend_name() + "' is unavailable" +
                        (avail_reason.empty() ? "" : ": " + avail_reason);
            rdk_scaler.reset();
        } else {
            return rdk_scaler;
        }
    }

    if (mode == VideoBackendMode::RDK) {
        set_msg(error_out, rdk_issue.empty() ? "Requested RDK scaler backend is unavailable" : rdk_issue);
        return nullptr;
    }

    // AUTO mode: fall back cleanly to built-in CPU scaler.
    set_msg(warning_out, "Falling back to CPU frame scaler: " + rdk_issue);
    return create_cpu_scaler();
}

} // namespace redoxi_works::video_readers
