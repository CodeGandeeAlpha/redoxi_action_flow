#pragma once

#include <algorithm>
#include <cctype>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <string_view>
#include <vector>

#include <opencv2/core.hpp>

#include <redoxi_video_reader/visibility_control.h>

namespace redoxi_works::video_readers
{

/**
 * @brief Supported compressed video bitstream codec identifiers.
 */
enum class VideoCodecId {
    UNKNOWN = 0, //!< Unspecified or unknown codec.
    H264,        //!< H.264 / AVC bitstream (Annex-B when passed to hardware decoders).
    H265,        //!< H.265 / HEVC bitstream (Annex-B when passed to hardware decoders).
    MJPEG,       //!< Motion-JPEG bitstream (self-contained JPEG frame per packet).
    JPEG,        //!< Still JPEG frame bitstream.
    MPEG4,       //!< MPEG-4 Part 2 bitstream (software fallback on S100P).
    OTHER        //!< Other compressed codec handled via software libavcodec fallback.
};

/**
 * @brief Backend selection policy for video decoding and frame scaling.
 */
enum class VideoBackendMode {
    AUTO = 0, //!< Prefer hardware RDK plugin when available and supported; fall back cleanly to CPU.
    RDK,      //!< Require S100P RDK hardware plugin; fail explicitly if unavailable.
    CPU       //!< Force built-in CPU software implementation without touching hardware plugins/devices.
};

/**
 * @brief Kind of optional native hardware buffer descriptor referenced by Nv12FrameHandle.
 */
enum class Nv12NativeBufferKind {
    NONE = 0,              //!< Host CPU memory only; native_buffer is nullptr.
    RDK_HBMEM_GRAPHIC_BUF, //!< native_buffer points to a const hb_mem_graphic_buf_t owned by owner.
    DMA_BUF                //!< Generic Linux DMA-BUF descriptor identified by dma_fd.
};

/**
 * @brief Convert a VideoCodecId enum to its canonical lowercase string name.
 * @param codec Codec identifier.
 * @return Null-terminated canonical codec string.
 */
inline const char *video_codec_id_to_string(VideoCodecId codec) noexcept
{
    switch (codec) {
        case VideoCodecId::H264:
            return "h264";
        case VideoCodecId::H265:
            return "h265";
        case VideoCodecId::MJPEG:
            return "mjpeg";
        case VideoCodecId::JPEG:
            return "jpeg";
        case VideoCodecId::MPEG4:
            return "mpeg4";
        case VideoCodecId::OTHER:
            return "other";
        case VideoCodecId::UNKNOWN:
        default:
            return "unknown";
    }
}

/**
 * @brief Parse a codec string (case-insensitive) into a VideoCodecId.
 * @param name Codec string such as "h264", "hevc", "h265", "mjpg", "mjpeg", "jpeg", "mpeg4".
 * @return Parsed VideoCodecId, or VideoCodecId::UNKNOWN if unrecognized.
 */
inline VideoCodecId video_codec_id_from_string(std::string_view name) noexcept
{
    std::string lower;
    lower.reserve(name.size());
    for (char ch : name) {
        lower.push_back(static_cast<char>(std::tolower(static_cast<unsigned char>(ch))));
    }
    if (lower == "h264" || lower == "avc") {
        return VideoCodecId::H264;
    }
    if (lower == "h265" || lower == "hevc") {
        return VideoCodecId::H265;
    }
    if (lower == "mjpeg" || lower == "mjpg") {
        return VideoCodecId::MJPEG;
    }
    if (lower == "jpeg" || lower == "jpg") {
        return VideoCodecId::JPEG;
    }
    if (lower == "mpeg4" || lower == "mp4v") {
        return VideoCodecId::MPEG4;
    }
    if (lower == "other") {
        return VideoCodecId::OTHER;
    }
    return VideoCodecId::UNKNOWN;
}

/**
 * @brief Convert a VideoBackendMode enum to its canonical lowercase string.
 * @param mode Backend mode.
 * @return Null-terminated string ("auto", "rdk", or "cpu").
 */
inline const char *video_backend_mode_to_string(VideoBackendMode mode) noexcept
{
    switch (mode) {
        case VideoBackendMode::AUTO:
            return "auto";
        case VideoBackendMode::RDK:
            return "rdk";
        case VideoBackendMode::CPU:
            return "cpu";
        default:
            return "auto";
    }
}

/**
 * @brief Parse a backend mode string ("auto", "rdk", or "cpu", case-insensitive).
 * @param text Input mode string.
 * @param out Output parsed mode on success.
 * @return True if @p text is a valid mode string, false otherwise.
 */
inline bool parse_video_backend_mode(std::string_view text, VideoBackendMode &out) noexcept
{
    std::string lower;
    lower.reserve(text.size());
    for (char ch : text) {
        lower.push_back(static_cast<char>(std::tolower(static_cast<unsigned char>(ch))));
    }
    if (lower.empty() || lower == "auto") {
        out = VideoBackendMode::AUTO;
        return true;
    }
    if (lower == "rdk") {
        out = VideoBackendMode::RDK;
        return true;
    }
    if (lower == "cpu") {
        out = VideoBackendMode::CPU;
        return true;
    }
    return false;
}

/**
 * @brief Resolve effective target output dimensions from source dimensions and requested output_image_size.
 *
 * Matches RedoxiVideoReaderBase resizing rules:
 * - Both requested dimensions > 0: exact target size.
 * - Only requested width > 0: preserve source aspect ratio using requested width.
 * - Only requested height > 0: preserve source aspect ratio using requested height.
 * - Both <= 0: preserve source dimensions unchanged.
 *
 * @param src_size Source frame dimensions (width x height).
 * @param requested_size Requested output_image_size (-1 means preserve/auto).
 * @return Resolved target dimensions, or (0, 0) if @p src_size is invalid.
 */
inline cv::Size resolve_target_image_size(const cv::Size &src_size,
                                          const cv::Size &requested_size) noexcept
{
    if (src_size.width <= 0 || src_size.height <= 0) {
        return cv::Size(0, 0);
    }
    if (requested_size.width > 0 && requested_size.height > 0) {
        return requested_size;
    }
    if (requested_size.width > 0) {
        const int new_height = static_cast<int>(
            src_size.height * (static_cast<double>(requested_size.width) / src_size.width));
        return cv::Size(requested_size.width, std::max(1, new_height));
    }
    if (requested_size.height > 0) {
        const int new_width = static_cast<int>(
            src_size.width * (static_cast<double>(requested_size.height) / src_size.height));
        return cv::Size(std::max(1, new_width), requested_size.height);
    }
    return src_size;
}

/**
 * @brief Non-owning view of one compressed bitstream packet submitted to an IVideoDecoder.
 */
struct EncodedPacket {
    const uint8_t *data{nullptr};   //!< Pointer to encoded bitstream bytes (valid for duration of decode()).
    std::size_t size{0};            //!< Payload length in bytes.
    int64_t pts_us{0};              //!< Presentation timestamp in microseconds (< 0 if unknown).
    int64_t dts_us{0};              //!< Decoding timestamp in microseconds (< 0 if unknown).
    int64_t source_frame_index{-1}; //!< Monotonic source packet index if known (-1 if unset).
    bool is_keyframe{false};        //!< True when packet carries an IDR/keyframe.
    bool is_eos{false};             //!< True when signaling an explicit end-of-stream marker.
};

/**
 * @brief NV12-native internal frame handle shared across decoders, scalers, and color conversion.
 *
 * Carries host-mapped Y/UV plane pointers and strides along with optional opaque hardware
 * ION/DMA buffer metadata so hardware decoders (e.g., RdkMediaCodecDecoder) can hand off
 * ION buffers zero-copy to hardware scalers (e.g., RdkPymFrameScaler). The @ref owner
 * shared pointer acts as the RAII releaser for all underlying CPU or hardware buffers and
 * must remain valid even if the originating decoder or scaler is closed before the handle drops.
 */
struct Nv12FrameHandle {
    int width{0};                     //!< Active frame width in pixels.
    int height{0};                    //!< Active frame height in pixels.
    const uint8_t *y_plane{nullptr};  //!< Host virtual address of Y luma plane.
    const uint8_t *uv_plane{nullptr}; //!< Host virtual address of interleaved UV chroma plane.
    int y_stride{0};                  //!< Row stride in bytes for y_plane (>= width).
    int uv_stride{0};                 //!< Row stride in bytes for uv_plane (>= width).
    int64_t pts_us{0};                //!< Presentation timestamp in microseconds.
    int64_t source_frame_index{-1};   //!< Monotonic source frame index (-1 if unset).

    Nv12NativeBufferKind native_kind{Nv12NativeBufferKind::NONE}; //!< Kind of native hardware descriptor.
    const void *native_buffer{nullptr}; //!< Optional opaque hardware buffer descriptor (e.g., const hb_mem_graphic_buf_t*).
    int dma_fd{-1};                     //!< Optional primary ION/DMA file descriptor (-1 if unused).
    uint64_t phys_addr{0};              //!< Optional physical address of Y plane (0 if unused).
    bool is_hardware_backed{false};     //!< True when backed by hardware ION/DMA memory.

    /**
     * @brief Optional cache-invalidation hook invoked prior to CPU reads of y_plane/uv_plane.
     *
     * Hardware backends allocating cached ION buffers may either invalidate before returning the
     * handle (leaving this empty) or populate this callback so CPU cache invalidation runs lazily
     * only when CPU code actually reads the frame pixels.
     */
    std::function<void()> prepare_cpu_read;

    /**
     * @brief RAII lifetime owner releasing backing CPU memory or returning hardware ION/codec buffers.
     */
    std::shared_ptr<void> owner;

    /**
     * @brief Check whether this handle holds valid NV12 plane pointers and geometry.
     * @return True if width, height, plane pointers, and strides are valid.
     */
    bool is_valid() const noexcept
    {
        return width > 0 && height > 0 &&
               y_plane != nullptr && uv_plane != nullptr &&
               y_stride >= width && uv_stride >= width;
    }

    /**
     * @brief Check whether this handle carries a native buffer descriptor of the requested kind.
     * @param expected Expected Nv12NativeBufferKind.
     * @return True if native_kind matches and native_buffer is non-null.
     */
    bool has_native_buffer(Nv12NativeBufferKind expected) const noexcept
    {
        return expected != Nv12NativeBufferKind::NONE &&
               native_kind == expected &&
               native_buffer != nullptr;
    }

    /**
     * @brief Ensure cached hardware buffers are coherent for CPU reads before inspecting pixels.
     */
    void ensure_cpu_readable() const
    {
        if (prepare_cpu_read) {
            prepare_cpu_read();
        }
    }

    /**
     * @brief Clear all fields and release the backing buffer owner.
     */
    void reset() noexcept
    {
        width = 0;
        height = 0;
        y_plane = nullptr;
        uv_plane = nullptr;
        y_stride = 0;
        uv_stride = 0;
        pts_us = 0;
        source_frame_index = -1;
        native_kind = Nv12NativeBufferKind::NONE;
        native_buffer = nullptr;
        dma_fd = -1;
        phys_addr = 0;
        is_hardware_backed = false;
        prepare_cpu_read = nullptr;
        owner.reset();
    }
};

/**
 * @brief Initialization parameters passed to IVideoDecoder::open().
 */
struct DecoderOpenConfig {
    VideoCodecId codec{VideoCodecId::UNKNOWN}; //!< Compressed bitstream codec identifier.
    int coded_width{0};                        //!< Coded frame width hint (0 if unknown before headers).
    int coded_height{0};                       //!< Coded frame height hint (0 if unknown before headers).
    double fps{0.0};                           //!< Optional nominal stream frame rate hint.
    std::vector<uint8_t> extradata;            //!< Optional codec extradata (SPS/PPS/VPS or container header).
    int av_codec_id{0};                        //!< Optional raw AVCodecID integer for CPU libavcodec fallback.
    const void *av_codecpar{nullptr};          //!< Optional non-owning const AVCodecParameters* valid during open() only.
    int input_buffer_count{4};                 //!< Hardware decoder input bitstream buffer count hint.
    int output_buffer_count{8};                //!< Hardware decoder output frame buffer count hint.
    int dequeue_timeout_ms{200};               //!< Bounded per-call wait timeout (ms) for hardware decode/drain.
    int thread_count{0};                       //!< CPU software decoder thread count hint (0 = auto).
};

/**
 * @brief Initialization parameters passed to IFrameScaler::open().
 */
struct ScalerOpenConfig {
    int input_width{0};        //!< Input NV12 frame width in pixels.
    int input_height{0};       //!< Input NV12 frame height in pixels.
    int output_width{0};       //!< Target NV12 frame width in pixels.
    int output_height{0};      //!< Target NV12 frame height in pixels.
    int output_buffer_count{4}; //!< Hardware scaler output buffer count hint.
    int timeout_ms{200};       //!< Bounded per-frame hardware scaling timeout in milliseconds.
    bool output_cached{true};  //!< Request cached ION output buffers for fast NEON CPU reads.
};

} // namespace redoxi_works::video_readers
