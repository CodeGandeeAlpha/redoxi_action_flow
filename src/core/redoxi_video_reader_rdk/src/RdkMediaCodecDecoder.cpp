#include <redoxi_video_reader_rdk/RdkMediaCodecDecoder.hpp>
#include <redoxi_video_reader_rdk/HbMemModuleGuard.hpp>

#include <redoxi_video_reader/backends/Nv12ColorConvert.hpp>

#include <hb_media_codec.h>
#include <hb_media_error.h>
#include <hb_mem_mgr.h>

#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

namespace redoxi_works::video_readers::rdk
{

namespace
{

constexpr uint32_t kBitstreamBufAlign = 1024u;
constexpr uint32_t kMinBitstreamBufBytes = 1024u * 1024u;
constexpr uint32_t kDefaultUnknownDimBitstreamBufBytes = 4u * 1024u * 1024u;
constexpr uint32_t kMaxBitstreamBufBytes = 16u * 1024u * 1024u;
constexpr std::size_t kMaxInflightMetaEntries = 256u;

// Standard ISO/IEC 10918-1 Annex K Huffman tables (DHT segment) for UVC MJPEG frames that omit DHT.
// Total length: 420 bytes (marker FF C4 + 2-byte length 0x01A2 + 4 Huffman tables).
constexpr uint8_t kStandardMjpegDhtSegment[420] = {
    0xff, 0xc4, 0x01, 0xa2,
    // DC luminance (table 0)
    0x00, 0x00, 0x01, 0x05, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08, 0x09, 0x0a, 0x0b,
    // DC chrominance (table 1)
    0x01, 0x00, 0x03, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08, 0x09, 0x0a, 0x0b,
    // AC luminance (table 0)
    0x10, 0x00, 0x02, 0x01, 0x03, 0x03, 0x02, 0x04, 0x03, 0x05, 0x05, 0x04, 0x04, 0x00, 0x00, 0x01,
    0x7d, 0x01, 0x02, 0x03, 0x00, 0x04, 0x11, 0x05, 0x12, 0x21, 0x31, 0x41, 0x06, 0x13, 0x51, 0x61,
    0x07, 0x22, 0x71, 0x14, 0x32, 0x81, 0x91, 0xa1, 0x08, 0x23, 0x42, 0xb1, 0xc1, 0x15, 0x52, 0xd1,
    0xf0, 0x24, 0x33, 0x62, 0x72, 0x82, 0x09, 0x0a, 0x16, 0x17, 0x18, 0x19, 0x1a, 0x25, 0x26, 0x27,
    0x28, 0x29, 0x2a, 0x34, 0x35, 0x36, 0x37, 0x38, 0x39, 0x3a, 0x43, 0x44, 0x45, 0x46, 0x47, 0x48,
    0x49, 0x4a, 0x53, 0x54, 0x55, 0x56, 0x57, 0x58, 0x59, 0x5a, 0x63, 0x64, 0x65, 0x66, 0x67, 0x68,
    0x69, 0x6a, 0x73, 0x74, 0x75, 0x76, 0x77, 0x78, 0x79, 0x7a, 0x83, 0x84, 0x85, 0x86, 0x87, 0x88,
    0x89, 0x8a, 0x92, 0x93, 0x94, 0x95, 0x96, 0x97, 0x98, 0x99, 0x9a, 0xa2, 0xa3, 0xa4, 0xa5, 0xa6,
    0xa7, 0xa8, 0xa9, 0xaa, 0xb2, 0xb3, 0xb4, 0xb5, 0xb6, 0xb7, 0xb8, 0xb9, 0xba, 0xc2, 0xc3, 0xc4,
    0xc5, 0xc6, 0xc7, 0xc8, 0xc9, 0xca, 0xd2, 0xd3, 0xd4, 0xd5, 0xd6, 0xd7, 0xd8, 0xd9, 0xda, 0xe1,
    0xe2, 0xe3, 0xe4, 0xe5, 0xe6, 0xe7, 0xe8, 0xe9, 0xea, 0xf1, 0xf2, 0xf3, 0xf4, 0xf5, 0xf6, 0xf7,
    0xf8, 0xf9, 0xfa,
    // AC chrominance (table 1)
    0x11, 0x00, 0x02, 0x01, 0x02, 0x04, 0x04, 0x03, 0x04, 0x07, 0x05, 0x04, 0x04, 0x00, 0x01, 0x02,
    0x77, 0x00, 0x01, 0x02, 0x03, 0x11, 0x04, 0x05, 0x21, 0x31, 0x06, 0x12, 0x41, 0x51, 0x07, 0x61,
    0x71, 0x13, 0x22, 0x32, 0x81, 0x08, 0x14, 0x42, 0x91, 0xa1, 0xb1, 0xc1, 0x09, 0x23, 0x33, 0x52,
    0xf0, 0x15, 0x62, 0x72, 0xd1, 0x0a, 0x16, 0x24, 0x34, 0xe1, 0x25, 0xf1, 0x17, 0x18, 0x19, 0x1a,
    0x26, 0x27, 0x28, 0x29, 0x2a, 0x35, 0x36, 0x37, 0x38, 0x39, 0x3a, 0x43, 0x44, 0x45, 0x46, 0x47,
    0x48, 0x49, 0x4a, 0x53, 0x54, 0x55, 0x56, 0x57, 0x58, 0x59, 0x5a, 0x63, 0x64, 0x65, 0x66, 0x67,
    0x68, 0x69, 0x6a, 0x73, 0x74, 0x75, 0x76, 0x77, 0x78, 0x79, 0x7a, 0x82, 0x83, 0x84, 0x85, 0x86,
    0x87, 0x88, 0x89, 0x8a, 0x92, 0x93, 0x94, 0x95, 0x96, 0x97, 0x98, 0x99, 0x9a, 0xa2, 0xa3, 0xa4,
    0xa5, 0xa6, 0xa7, 0xa8, 0xa9, 0xaa, 0xb2, 0xb3, 0xb4, 0xb5, 0xb6, 0xb7, 0xb8, 0xb9, 0xba, 0xc2,
    0xc3, 0xc4, 0xc5, 0xc6, 0xc7, 0xc8, 0xc9, 0xca, 0xd2, 0xd3, 0xd4, 0xd5, 0xd6, 0xd7, 0xd8, 0xd9,
    0xda, 0xe2, 0xe3, 0xe4, 0xe5, 0xe6, 0xe7, 0xe8, 0xe9, 0xea, 0xf2, 0xf3, 0xf4, 0xf5, 0xf6, 0xf7,
    0xf8, 0xf9, 0xfa
};

bool check_device_rw(const char *path, std::string *reason_out) noexcept
{
    if (::access(path, R_OK | W_OK) == 0) {
        return true;
    }
    if (reason_out != nullptr) {
        *reason_out = std::string(path) + " is not accessible (R/W): " + std::strerror(errno);
    }
    return false;
}

std::string format_mc_error(hb_s32 code)
{
    char err_buf[HB_ERR_MAX_STRING_SIZE];
    std::memset(err_buf, 0, sizeof(err_buf));
    (void)hb_mm_strerror(code, err_buf, sizeof(err_buf));
    if (err_buf[0] != '\0') {
        return std::to_string(code) + " (" + std::string(err_buf) + ")";
    }
    return std::to_string(code);
}

bool is_jpeg_codec_id(media_codec_id_t codec_id) noexcept
{
    return codec_id == MEDIA_CODEC_ID_MJPEG || codec_id == MEDIA_CODEC_ID_JPEG;
}

media_codec_id_t map_codec_id(VideoCodecId codec) noexcept
{
    switch (codec) {
        case VideoCodecId::H264:
            return MEDIA_CODEC_ID_H264;
        case VideoCodecId::H265:
            return MEDIA_CODEC_ID_H265;
        case VideoCodecId::MJPEG:
            return MEDIA_CODEC_ID_MJPEG;
        case VideoCodecId::JPEG:
            return MEDIA_CODEC_ID_JPEG;
        default:
            return MEDIA_CODEC_ID_NONE;
    }
}

bool has_annexb_start_code(const uint8_t *data, std::size_t size) noexcept
{
    if (data == nullptr || size < 3) {
        return false;
    }
    if (data[0] == 0x00 && data[1] == 0x00 && data[2] == 0x01) {
        return true;
    }
    return size >= 4 && data[0] == 0x00 && data[1] == 0x00 && data[2] == 0x00 && data[3] == 0x01;
}

uint32_t align_up(uint32_t value, uint32_t alignment) noexcept
{
    return (value + alignment - 1u) & ~(alignment - 1u);
}

uint32_t compute_bitstream_buf_size(int coded_width, int coded_height) noexcept
{
    if (coded_width <= 0 || coded_height <= 0) {
        return kDefaultUnknownDimBitstreamBufBytes;
    }
    const uint64_t raw_nv12_bytes =
        static_cast<uint64_t>(coded_width) * static_cast<uint64_t>(coded_height) * 3ULL / 2ULL;
    const uint64_t clamped = std::clamp<uint64_t>(
        raw_nv12_bytes, kMinBitstreamBufBytes, kMaxBitstreamBufBytes);
    return align_up(static_cast<uint32_t>(clamped), kBitstreamBufAlign);
}

// Find SOS marker offset if a JPEG frame omits DHT (common in UVC MJPG streams).
// Returns 0 when DHT is already present or the input is not a standard SOI JPEG header.
std::size_t find_mjpeg_dht_insert_offset(const uint8_t *data, std::size_t size) noexcept
{
    if (data == nullptr || size < 4 || data[0] != 0xff || data[1] != 0xd8) {
        return 0;
    }
    std::size_t pos = 2;
    bool has_dht = false;
    while (pos + 1 < size) {
        if (data[pos] != 0xff) {
            return 0;
        }
        while (pos < size && data[pos] == 0xff) {
            ++pos;
        }
        if (pos >= size) {
            return 0;
        }
        const uint8_t marker = data[pos];
        const std::size_t marker_start = pos - 1;
        ++pos;

        if (marker == 0xd9) {
            return 0; // EOI before SOS
        }
        if (marker == 0xda) {
            return has_dht ? 0 : marker_start;
        }
        if (marker == 0xc4) {
            has_dht = true;
        }
        // Standalone markers without a 2-byte length field (RST0..RST7, TEM, SOI)
        if ((marker >= 0xd0 && marker <= 0xd8) || marker == 0x01) {
            continue;
        }
        if (pos + 2 > size) {
            return 0;
        }
        const std::size_t seg_len =
            (static_cast<std::size_t>(data[pos]) << 8) | static_cast<std::size_t>(data[pos + 1]);
        if (seg_len < 2 || pos + seg_len > size) {
            return 0;
        }
        pos += seg_len;
    }
    return 0;
}

struct PacketMeta {
    int64_t pts_us{0};
    int64_t source_frame_index{-1};
};

struct CodecSession {
    HbMemModuleGuard mem_guard;
    std::mutex mutex;
    media_codec_context_t context{};
    media_codec_id_t codec_id{MEDIA_CODEC_ID_NONE};
    bool initialized{false};
    bool started{false};

    ~CodecSession() noexcept
    {
        std::lock_guard<std::mutex> lock(mutex);
        if (started) {
            (void)hb_mm_mc_stop(&context);
            started = false;
        }
        if (initialized) {
            (void)hb_mm_mc_release(&context);
            initialized = false;
        }
    }
};

struct DecodedOutputOwner {
    std::shared_ptr<CodecSession> session;
    media_codec_buffer_t buffer{};
    hb_mem_graphic_buf_t graphic_buf{};
    bool has_graphic_buf{false};
    std::atomic<bool> cpu_cache_invalidated{false};

    ~DecodedOutputOwner() noexcept
    {
        if (session) {
            std::lock_guard<std::mutex> lock(session->mutex);
            if (session->started) {
                (void)hb_mm_mc_queue_output_buffer(&session->context, &buffer, 0);
            }
        }
    }
};

bool populate_graphic_buf_from_vframe(const mc_video_frame_buffer_info_t &vf,
                                      const uint8_t *y_ptr,
                                      const uint8_t *uv_ptr,
                                      int display_w,
                                      int display_h,
                                      int y_stride,
                                      int uv_stride,
                                      int vstride,
                                      hb_mem_graphic_buf_t &out_gbuf) noexcept
{
    std::memset(&out_gbuf, 0, sizeof(out_gbuf));
    if (y_ptr == nullptr || uv_ptr == nullptr || display_w <= 0 || display_h <= 0) {
        return false;
    }

    const uint64_t y_vaddr = reinterpret_cast<uint64_t>(vf.vir_ptr[0]);
    hb_mem_buffer_type_t buf_type = HB_MEM_BUFFER_TYPE_MAX;
    if (hb_mem_get_buf_type_with_vaddr(y_vaddr, &buf_type) == 0 &&
        buf_type == HB_MEM_BUFFER_TYPE_GRAPHIC) {
        if (hb_mem_get_graph_buf_with_vaddr(y_vaddr, &out_gbuf) == 0) {
            if (out_gbuf.share_id[0] > 0 && out_gbuf.share_id[1] > 0) {
                const uint64_t y_crop_off = static_cast<uint64_t>(y_ptr - vf.vir_ptr[0]);
                const uint64_t uv_crop_off =
                    (vf.vir_ptr[1] != nullptr) ? static_cast<uint64_t>(uv_ptr - vf.vir_ptr[1]) : 0ULL;
                out_gbuf.width = display_w;
                out_gbuf.height = display_h;
                out_gbuf.stride = y_stride;
                out_gbuf.vstride = vstride;
                out_gbuf.virt_addr[0] = const_cast<uint8_t *>(y_ptr);
                out_gbuf.virt_addr[1] = const_cast<uint8_t *>(uv_ptr);
                out_gbuf.offset[0] += y_crop_off;
                out_gbuf.offset[1] += uv_crop_off;
                out_gbuf.phys_addr[0] += y_crop_off;
                out_gbuf.phys_addr[1] += uv_crop_off;
                return true;
            }
        }
    }

    hb_mem_common_buf_t com_buf{};
    bool got_com = (hb_mem_get_com_buf_with_vaddr(y_vaddr, &com_buf) == 0);
    if (!got_com && vf.fd[0] >= 0) {
        got_com = (hb_mem_get_com_buf(vf.fd[0], &com_buf) == 0);
    }
    if (!got_com || com_buf.share_id <= 0 || com_buf.virt_addr == nullptr) {
        return false;
    }

    if (y_ptr < com_buf.virt_addr ||
        static_cast<uint64_t>(y_ptr - com_buf.virt_addr) >= com_buf.size) {
        return false;
    }

    const uint64_t y_rel = static_cast<uint64_t>(y_ptr - com_buf.virt_addr);
    const uint64_t y_size = static_cast<uint64_t>(y_stride) * static_cast<uint64_t>(display_h);
    const uint64_t uv_size =
        static_cast<uint64_t>(uv_stride) * static_cast<uint64_t>((display_h + 1) / 2);

    out_gbuf.plane_cnt = 2;
    out_gbuf.format = MEM_PIX_FMT_NV12;
    out_gbuf.width = display_w;
    out_gbuf.height = display_h;
    out_gbuf.stride = y_stride;
    out_gbuf.vstride = vstride;
    out_gbuf.flags = com_buf.flags;
    out_gbuf.fd[0] = com_buf.fd;
    out_gbuf.share_id[0] = com_buf.share_id;
    out_gbuf.offset[0] = com_buf.offset + y_rel;
    out_gbuf.virt_addr[0] = const_cast<uint8_t *>(y_ptr);
    out_gbuf.phys_addr[0] =
        (vf.phy_ptr[0] != 0) ? (vf.phy_ptr[0] + static_cast<uint64_t>(y_ptr - vf.vir_ptr[0]))
                             : (com_buf.phys_addr + y_rel);
    out_gbuf.size[0] = y_size;

    const bool uv_in_same_buf =
        (uv_ptr >= com_buf.virt_addr &&
         static_cast<uint64_t>(uv_ptr - com_buf.virt_addr) < com_buf.size);
    if (uv_in_same_buf) {
        const uint64_t uv_rel = static_cast<uint64_t>(uv_ptr - com_buf.virt_addr);
        out_gbuf.is_contig = 1;
        out_gbuf.fd[1] = com_buf.fd;
        out_gbuf.share_id[1] = com_buf.share_id;
        out_gbuf.offset[1] = com_buf.offset + uv_rel;
        out_gbuf.virt_addr[1] = const_cast<uint8_t *>(uv_ptr);
        out_gbuf.phys_addr[1] =
            (vf.phy_ptr[1] != 0 && vf.vir_ptr[1] != nullptr)
                ? (vf.phy_ptr[1] + static_cast<uint64_t>(uv_ptr - vf.vir_ptr[1]))
                : (com_buf.phys_addr + uv_rel);
        out_gbuf.size[1] = uv_size;
        return true;
    }

    hb_mem_common_buf_t com_buf_uv{};
    const uint64_t uv_vaddr = reinterpret_cast<uint64_t>(uv_ptr);
    bool got_uv = (hb_mem_get_com_buf_with_vaddr(uv_vaddr, &com_buf_uv) == 0);
    if (!got_uv && vf.fd[1] >= 0) {
        got_uv = (hb_mem_get_com_buf(vf.fd[1], &com_buf_uv) == 0);
    }
    if (!got_uv || com_buf_uv.share_id <= 0 || com_buf_uv.virt_addr == nullptr ||
        uv_ptr < com_buf_uv.virt_addr) {
        return false;
    }

    const uint64_t uv_rel = static_cast<uint64_t>(uv_ptr - com_buf_uv.virt_addr);
    out_gbuf.is_contig = 0;
    out_gbuf.fd[1] = com_buf_uv.fd;
    out_gbuf.share_id[1] = com_buf_uv.share_id;
    out_gbuf.offset[1] = com_buf_uv.offset + uv_rel;
    out_gbuf.virt_addr[1] = const_cast<uint8_t *>(uv_ptr);
    out_gbuf.phys_addr[1] =
        (vf.phy_ptr[1] != 0 && vf.vir_ptr[1] != nullptr)
            ? (vf.phy_ptr[1] + static_cast<uint64_t>(uv_ptr - vf.vir_ptr[1]))
            : (com_buf_uv.phys_addr + uv_rel);
    out_gbuf.size[1] = uv_size;
    return true;
}

bool convert_non_nv12_vframe_to_cpu_nv12(const mc_video_frame_buffer_info_t &vf,
                                         int width,
                                         int height,
                                         int64_t pts_us,
                                         int64_t source_frame_index,
                                         Nv12FrameHandle &out_handle)
{
    if (width <= 0 || height <= 0 || vf.vir_ptr[0] == nullptr) {
        return false;
    }
    const int src_y_stride = (vf.stride > 0) ? vf.stride : width;
    const int src_vstride = (vf.vstride > 0) ? vf.vstride : height;
    const uint8_t *src_y = vf.vir_ptr[0];
    const uint8_t *src_p1 =
        (vf.vir_ptr[1] != nullptr)
            ? vf.vir_ptr[1]
            : (src_y + static_cast<std::size_t>(src_y_stride) * static_cast<std::size_t>(src_vstride));
    const int chroma_h = (height + 1) / 2;
    const int chroma_w = (width + 1) / 2;

    if (vf.pix_fmt == MC_PIXEL_FORMAT_YUYV422) {
        return convert_yuyv_to_nv12(
                   src_y,
                   (vf.stride >= width * 2) ? vf.stride : (width * 2),
                   width,
                   height,
                   pts_us,
                   source_frame_index,
                   out_handle,
                   nullptr) == 0;
    }

    Nv12FrameHandle cpu_nv12 = allocate_cpu_nv12_frame(width, height, pts_us, source_frame_index, 16);
    if (!cpu_nv12.is_valid()) {
        return false;
    }
    auto *dst_y = const_cast<uint8_t *>(cpu_nv12.y_plane);
    auto *dst_uv = const_cast<uint8_t *>(cpu_nv12.uv_plane);

    for (int row = 0; row < height; ++row) {
        std::memcpy(dst_y + static_cast<std::size_t>(row) * cpu_nv12.y_stride,
                    src_y + static_cast<std::size_t>(row) * src_y_stride,
                    static_cast<std::size_t>(width));
    }

    if (vf.pix_fmt == MC_PIXEL_FORMAT_NV16) {
        // 4:2:2 semi-planar UV (height rows, same stride as Y) -> subsample vertically to 4:2:0 NV12.
        for (int row = 0; row < chroma_h; ++row) {
            const int r0 = std::min(row * 2, height - 1);
            const int r1 = std::min(row * 2 + 1, height - 1);
            const uint8_t *s0 = src_p1 + static_cast<std::size_t>(r0) * src_y_stride;
            const uint8_t *s1 = src_p1 + static_cast<std::size_t>(r1) * src_y_stride;
            uint8_t *d = dst_uv + static_cast<std::size_t>(row) * cpu_nv12.uv_stride;
            for (int col = 0; col < chroma_w * 2; ++col) {
                d[col] = static_cast<uint8_t>((static_cast<unsigned>(s0[col]) +
                                               static_cast<unsigned>(s1[col]) + 1u) >>
                                              1);
            }
        }
        out_handle = std::move(cpu_nv12);
        return true;
    }

    if (vf.pix_fmt == MC_PIXEL_FORMAT_NV21) {
        for (int row = 0; row < chroma_h; ++row) {
            const uint8_t *s = src_p1 + static_cast<std::size_t>(row) * src_y_stride;
            uint8_t *d = dst_uv + static_cast<std::size_t>(row) * cpu_nv12.uv_stride;
            for (int col = 0; col < chroma_w; ++col) {
                d[col * 2] = s[col * 2 + 1];
                d[col * 2 + 1] = s[col * 2];
            }
        }
        out_handle = std::move(cpu_nv12);
        return true;
    }

    if (vf.pix_fmt == MC_PIXEL_FORMAT_YUV420P || vf.pix_fmt == MC_PIXEL_FORMAT_YUV422P) {
        const int src_c_stride = std::max(chroma_w, src_y_stride / 2);
        const uint8_t *src_u = src_p1;
        const int u_rows = (vf.pix_fmt == MC_PIXEL_FORMAT_YUV422P) ? src_vstride : ((src_vstride + 1) / 2);
        const uint8_t *src_v =
            (vf.vir_ptr[2] != nullptr)
                ? vf.vir_ptr[2]
                : (src_u + static_cast<std::size_t>(src_c_stride) * static_cast<std::size_t>(u_rows));
        const bool is_422 = (vf.pix_fmt == MC_PIXEL_FORMAT_YUV422P);
        for (int row = 0; row < chroma_h; ++row) {
            const int sr = is_422 ? std::min(row * 2, height - 1) : row;
            const uint8_t *su = src_u + static_cast<std::size_t>(sr) * src_c_stride;
            const uint8_t *sv = src_v + static_cast<std::size_t>(sr) * src_c_stride;
            uint8_t *d = dst_uv + static_cast<std::size_t>(row) * cpu_nv12.uv_stride;
            for (int col = 0; col < chroma_w; ++col) {
                d[col * 2] = su[col];
                d[col * 2 + 1] = sv[col];
            }
        }
        out_handle = std::move(cpu_nv12);
        return true;
    }

    return false;
}

} // namespace

struct RdkMediaCodecDecoder::Impl {
    std::shared_ptr<CodecSession> session;
    DecoderOpenConfig config{};
    media_codec_id_t mc_codec_id{MEDIA_CODEC_ID_NONE};
    uint32_t bitstream_buf_size{0};
    uint32_t bitstream_buf_count{4};
    int frame_buf_count{8};
    int dequeue_timeout_ms{200};

    std::vector<uint8_t> pending_annexb_extradata;
    std::vector<uint8_t> scratch_packet_buf;

    uint64_t next_pts_key{1};
    uint64_t submitted_packets{0};
    uint64_t emitted_frames{0};
    uint32_t consecutive_empty_decodes{0};
    bool eos_sent{false};

    std::unordered_map<uint64_t, PacketMeta> inflight_meta;
    std::deque<std::pair<uint64_t, PacketMeta>> fifo_meta;

    void reset_stream_tracking()
    {
        pending_annexb_extradata.clear();
        scratch_packet_buf.clear();
        next_pts_key = 1;
        submitted_packets = 0;
        emitted_frames = 0;
        consecutive_empty_decodes = 0;
        eos_sent = false;
        inflight_meta.clear();
        fifo_meta.clear();
    }

    PacketMeta pop_meta_for_output(hb_u64 raw_pts)
    {
        if (raw_pts != 0) {
            auto it = inflight_meta.find(raw_pts);
            if (it != inflight_meta.end()) {
                PacketMeta meta = it->second;
                inflight_meta.erase(it);
                auto fifo_it = std::find_if(
                    fifo_meta.begin(),
                    fifo_meta.end(),
                    [raw_pts](const auto &entry) { return entry.first == raw_pts; });
                if (fifo_it != fifo_meta.end()) {
                    fifo_meta.erase(fifo_it);
                }
                return meta;
            }
        }
        if (!fifo_meta.empty()) {
            const uint64_t key = fifo_meta.front().first;
            PacketMeta meta = fifo_meta.front().second;
            fifo_meta.pop_front();
            inflight_meta.erase(key);
            return meta;
        }
        PacketMeta fallback{};
        fallback.pts_us = static_cast<int64_t>(raw_pts);
        fallback.source_frame_index = static_cast<int64_t>(emitted_frames);
        return fallback;
    }

    void record_packet_meta(uint64_t key, const EncodedPacket &packet)
    {
        PacketMeta meta{};
        meta.pts_us = packet.pts_us;
        meta.source_frame_index = packet.source_frame_index;
        inflight_meta[key] = meta;
        fifo_meta.emplace_back(key, meta);

        while (fifo_meta.size() > kMaxInflightMetaEntries) {
            const uint64_t oldest_key = fifo_meta.front().first;
            fifo_meta.pop_front();
            inflight_meta.erase(oldest_key);
        }
    }

    bool wrap_output_buffer(const media_codec_buffer_t &out_buf,
                            const media_codec_output_buffer_info_t &out_info,
                            Nv12FrameHandle &out_handle)
    {
        const auto &vf = out_buf.vframe_buf;
        if (vf.vir_ptr[0] == nullptr || vf.width <= 0 || vf.height <= 0) {
            return false;
        }

        int display_w = vf.width;
        int display_h = vf.height;
        int crop_x = 0;
        int crop_y = 0;

        if (is_jpeg_codec_id(mc_codec_id)) {
            const auto &jfi = out_info.jpeg_frame_info;
            if (jfi.display_width > 0 && jfi.display_width <= vf.width) {
                display_w = jfi.display_width;
            } else if (config.coded_width > 0 && config.coded_width <= vf.width) {
                display_w = config.coded_width;
            }
            if (jfi.display_height > 0 && jfi.display_height <= vf.height) {
                display_h = jfi.display_height;
            } else if (config.coded_height > 0 && config.coded_height <= vf.height) {
                display_h = config.coded_height;
            }
        } else {
            const auto &vfi = out_info.video_frame_info;
            if (vfi.display_width > 0 && vfi.display_width <= vf.width) {
                display_w = vfi.display_width;
            }
            if (vfi.display_height > 0 && vfi.display_height <= vf.height) {
                display_h = vfi.display_height;
            }
            const auto &rect = vfi.display_rect;
            if (rect.width > 0u && rect.height > 0u &&
                rect.x_pos + rect.width <= static_cast<hb_u32>(vf.width) &&
                rect.y_pos + rect.height <= static_cast<hb_u32>(vf.height)) {
                crop_x = static_cast<int>(rect.x_pos & ~1u);
                crop_y = static_cast<int>(rect.y_pos & ~1u);
                display_w = static_cast<int>(rect.width);
                display_h = static_cast<int>(rect.height);
            }
        }

        const PacketMeta meta = pop_meta_for_output(vf.pts);

        // Defensive conversion if JPU ever emits a non-NV12 format (e.g., 4:2:2 NV16/YUV422P JPEG).
        if (vf.pix_fmt != MC_PIXEL_FORMAT_NV12) {
            if (vf.size > 0) {
                (void)hb_mem_invalidate_buf_with_vaddr(
                    reinterpret_cast<uint64_t>(vf.vir_ptr[0]), vf.size);
            }
            const bool converted = convert_non_nv12_vframe_to_cpu_nv12(
                vf, display_w, display_h, meta.pts_us, meta.source_frame_index, out_handle);
            // Release hardware output buffer immediately because out_handle owns a CPU copy.
            {
                std::lock_guard<std::mutex> lock(session->mutex);
                if (session->started) {
                    media_codec_buffer_t release_buf = out_buf;
                    (void)hb_mm_mc_queue_output_buffer(&session->context, &release_buf, 0);
                }
            }
            if (converted) {
                ++emitted_frames;
            }
            return converted;
        }

        const int y_stride = (vf.stride > 0) ? vf.stride : vf.width;
        const int vstride = (vf.vstride > 0) ? vf.vstride : vf.height;
        const int uv_stride = y_stride;

        const uint8_t *base_y = vf.vir_ptr[0];
        const uint8_t *base_uv =
            (vf.vir_ptr[1] != nullptr)
                ? vf.vir_ptr[1]
                : (base_y + static_cast<std::size_t>(y_stride) * static_cast<std::size_t>(vstride));

        const uint8_t *y_ptr = base_y + static_cast<std::size_t>(crop_y) * y_stride + crop_x;
        const uint8_t *uv_ptr = base_uv + static_cast<std::size_t>(crop_y / 2) * uv_stride + crop_x;

        auto owner = std::make_shared<DecodedOutputOwner>();
        owner->session = session;
        owner->buffer = out_buf;
        owner->has_graphic_buf = populate_graphic_buf_from_vframe(
            vf, y_ptr, uv_ptr, display_w, display_h, y_stride, uv_stride, vstride, owner->graphic_buf);

        out_handle.reset();
        out_handle.width = display_w;
        out_handle.height = display_h;
        out_handle.y_plane = y_ptr;
        out_handle.uv_plane = uv_ptr;
        out_handle.y_stride = y_stride;
        out_handle.uv_stride = uv_stride;
        out_handle.pts_us = meta.pts_us;
        out_handle.source_frame_index = meta.source_frame_index;
        out_handle.is_hardware_backed = true;
        out_handle.dma_fd = (vf.fd[0] >= 0) ? vf.fd[0] : (owner->has_graphic_buf ? owner->graphic_buf.fd[0] : -1);
        out_handle.phys_addr =
            (vf.phy_ptr[0] != 0) ? vf.phy_ptr[0] : (owner->has_graphic_buf ? owner->graphic_buf.phys_addr[0] : 0ULL);

        if (owner->has_graphic_buf) {
            out_handle.native_kind = Nv12NativeBufferKind::RDK_HBMEM_GRAPHIC_BUF;
            out_handle.native_buffer = &owner->graphic_buf;
        }

        // Lazy cache invalidation before CPU reads; skipped entirely when consumed zero-copy by HB_PYM.
        const bool maybe_cached =
            !owner->has_graphic_buf || ((owner->graphic_buf.flags & HB_MEM_USAGE_CACHED) != 0);
        if (maybe_cached) {
            std::weak_ptr<DecodedOutputOwner> weak_owner = owner;
            const uint64_t y_bytes = static_cast<uint64_t>(y_stride) * static_cast<uint64_t>(display_h);
            const uint64_t uv_bytes =
                static_cast<uint64_t>(uv_stride) * static_cast<uint64_t>((display_h + 1) / 2);
            out_handle.prepare_cpu_read = [weak_owner, y_ptr, uv_ptr, y_bytes, uv_bytes]() {
                auto locked = weak_owner.lock();
                if (!locked) {
                    return;
                }
                if (!locked->cpu_cache_invalidated.exchange(true, std::memory_order_acq_rel)) {
                    if (y_ptr != nullptr && y_bytes > 0) {
                        (void)hb_mem_invalidate_buf_with_vaddr(
                            reinterpret_cast<uint64_t>(y_ptr), y_bytes);
                    }
                    if (uv_ptr != nullptr && uv_bytes > 0) {
                        (void)hb_mem_invalidate_buf_with_vaddr(
                            reinterpret_cast<uint64_t>(uv_ptr), uv_bytes);
                    }
                }
            };
        }

        out_handle.owner = std::move(owner);
        ++emitted_frames;
        return true;
    }

    // Attempt one hb_mm_mc_dequeue_output_buffer call.
    // Returns: 1 if a valid frame was appended, 0 if timed out or skipped non-display output,
    // 2 if EOS end-of-sequence was observed (possibly after appending the final frame),
    // <0 on fatal SDK error.
    int try_dequeue_one(int timeout_ms,
                        std::vector<Nv12FrameHandle> &out_frames,
                        std::string *error_out)
    {
        media_codec_buffer_t out_buf{};
        media_codec_output_buffer_info_t out_info{};
        std::memset(&out_buf, 0, sizeof(out_buf));
        std::memset(&out_info, 0, sizeof(out_info));

        // Hobot libmultimedia treats timeout_ms == 0 as an immediate error (HB_MEDIA_ERR_UNKNOWN)
        // rather than HB_MEDIA_ERR_WAIT_TIMEOUT when no output buffer is ready.
        const int effective_timeout_ms = std::max(1, timeout_ms);

        hb_s32 ret = 0;
        {
            std::lock_guard<std::mutex> lock(session->mutex);
            if (!session->started) {
                return -EINVAL;
            }
            ret = hb_mm_mc_dequeue_output_buffer(
                &session->context, &out_buf, &out_info, effective_timeout_ms);
        }

        if (ret == HB_MEDIA_ERR_WAIT_TIMEOUT) {
            return 0;
        }
        if (ret != 0) {
            if (error_out != nullptr) {
                *error_out = "hb_mm_mc_dequeue_output_buffer() failed: " + format_mc_error(ret);
            }
            return static_cast<int>(ret);
        }

        if (out_buf.type != MC_VIDEO_FRAME_BUFFER) {
            std::lock_guard<std::mutex> lock(session->mutex);
            if (session->started) {
                (void)hb_mm_mc_queue_output_buffer(&session->context, &out_buf, 0);
            }
            return 0;
        }

        const bool jpeg_mode = is_jpeg_codec_id(mc_codec_id);
        const hb_s32 decode_result = jpeg_mode ? out_info.jpeg_frame_info.decode_result
                                               : out_info.video_frame_info.decode_result;
        const hb_s32 display_index = jpeg_mode ? out_info.jpeg_frame_info.frame_display_index
                                               : out_info.video_frame_info.frame_display_index;
        const bool frame_end = (out_buf.vframe_buf.frame_end != 0);
        const bool reached_eos = frame_end || (!jpeg_mode && display_index == -1);

        const bool has_valid_frame =
            (decode_result != 0) &&
            (out_buf.vframe_buf.size > 0u) &&
            (out_buf.vframe_buf.vir_ptr[0] != nullptr) &&
            (jpeg_mode || display_index >= 0);

        if (!has_valid_frame) {
            std::lock_guard<std::mutex> lock(session->mutex);
            if (session->started) {
                (void)hb_mm_mc_queue_output_buffer(&session->context, &out_buf, 0);
            }
            return reached_eos ? 2 : 0;
        }

        Nv12FrameHandle frame;
        if (!wrap_output_buffer(out_buf, out_info, frame)) {
            std::lock_guard<std::mutex> lock(session->mutex);
            if (session->started) {
                (void)hb_mm_mc_queue_output_buffer(&session->context, &out_buf, 0);
            }
            return reached_eos ? 2 : 0;
        }

        out_frames.push_back(std::move(frame));
        return reached_eos ? 2 : 1;
    }

    int drain_ready_outputs(int max_frames,
                            std::vector<Nv12FrameHandle> &out_frames,
                            std::string *error_out)
    {
        int drained = 0;
        for (int i = 0; i < max_frames; ++i) {
            mc_inter_status_t status{};
            std::memset(&status, 0, sizeof(status));
            hb_s32 st_ret = -1;
            {
                std::lock_guard<std::mutex> lock(session->mutex);
                if (!session->started) {
                    return -EINVAL;
                }
                st_ret = hb_mm_mc_get_status(&session->context, &status);
            }
            if (st_ret != 0 || status.cur_output_buf_cnt == 0u) {
                break;
            }
            const int res = try_dequeue_one(5, out_frames, error_out);
            if (res < 0) {
                return res;
            }
            if (res == 1 || res == 2) {
                ++drained;
            }
            if (res != 1) {
                break;
            }
        }
        return drained;
    }
};

RdkMediaCodecDecoder::RdkMediaCodecDecoder()
    : m_impl(std::make_unique<Impl>())
{
}

RdkMediaCodecDecoder::~RdkMediaCodecDecoder() noexcept
{
    close();
}

std::string RdkMediaCodecDecoder::backend_name() const
{
    return "rdk_mediacodec";
}

bool RdkMediaCodecDecoder::is_available(std::string *reason_out) const noexcept
{
    if (!check_device_rw("/dev/ion", reason_out)) {
        return false;
    }
    const bool has_vpu = (::access("/dev/vpu", R_OK | W_OK) == 0);
    const bool has_jpu = (::access("/dev/jpu", R_OK | W_OK) == 0);
    if (!has_vpu && !has_jpu) {
        if (reason_out != nullptr) {
            *reason_out = "Neither /dev/vpu nor /dev/jpu is accessible (R/W); check vpu/jpu group permissions";
        }
        return false;
    }
    return true;
}

bool RdkMediaCodecDecoder::supports_codec(VideoCodecId codec) const noexcept
{
    return map_codec_id(codec) != MEDIA_CODEC_ID_NONE;
}

int RdkMediaCodecDecoder::open(const DecoderOpenConfig &config, std::string *error_out)
{
    close();

    if (const char *error = config.validation_error()) {
        if (error_out != nullptr) {
            *error_out = error;
        }
        return -EINVAL;
    }

    const media_codec_id_t mc_id = map_codec_id(config.codec);
    if (mc_id == MEDIA_CODEC_ID_NONE) {
        if (error_out != nullptr) {
            *error_out = std::string("RdkMediaCodecDecoder does not support codec '") +
                         video_codec_id_to_string(config.codec) + "'";
        }
        return -ENOTSUP;
    }

    if (!check_device_rw("/dev/ion", error_out)) {
        return -EACCES;
    }
    const char *hw_dev = is_jpeg_codec_id(mc_id) ? "/dev/jpu" : "/dev/vpu";
    if (!check_device_rw(hw_dev, error_out)) {
        return -EACCES;
    }

    auto new_session = std::make_shared<CodecSession>();
    const int mem_ret = HbMemModuleGuard::acquire(new_session->mem_guard, error_out);
    if (mem_ret != 0) {
        return mem_ret;
    }

    std::memset(&new_session->context, 0, sizeof(new_session->context));
    hb_s32 ret = hb_mm_mc_get_default_context(mc_id, 0, &new_session->context);
    if (ret != 0) {
        if (error_out != nullptr) {
            *error_out = "hb_mm_mc_get_default_context() failed: " + format_mc_error(ret);
        }
        return static_cast<int>(ret);
    }

    new_session->codec_id = mc_id;
    new_session->context.codec_id = mc_id;
    new_session->context.encoder = 0;

    auto &params = new_session->context.video_dec_params;
    params.feed_mode = MC_FEEDING_MODE_FRAME_SIZE;
    params.pix_fmt = MC_PIXEL_FORMAT_NV12;
    params.bitstream_buf_size = compute_bitstream_buf_size(config.coded_width, config.coded_height);
    params.bitstream_buf_count = static_cast<hb_u32>(config.input_buffer_count);
    params.frame_buf_count = static_cast<hb_u32>(config.output_buffer_count);
    params.external_bitstream_buf = 0;

    switch (mc_id) {
        case MEDIA_CODEC_ID_H264:
            params.h264_dec_config.bandwidth_Opt = 1;
            params.h264_dec_config.reorder_enable = 1;
            params.h264_dec_config.skip_mode = 0;
            break;
        case MEDIA_CODEC_ID_H265:
            params.h265_dec_config.bandwidth_Opt = 1;
            params.h265_dec_config.reorder_enable = 1;
            params.h265_dec_config.skip_mode = 0;
            params.h265_dec_config.cra_as_bla = 0;
            params.h265_dec_config.dec_temporal_id_mode = 0;
            params.h265_dec_config.target_dec_temporal_id_plus1 = 0;
            break;
        case MEDIA_CODEC_ID_MJPEG:
            params.mjpeg_dec_config.rot_degree = MC_CCW_0;
            params.mjpeg_dec_config.mir_direction = MC_DIRECTION_NONE;
            params.mjpeg_dec_config.frame_crop_enable = 0;
            break;
        case MEDIA_CODEC_ID_JPEG:
            params.jpeg_dec_config.rot_degree = MC_CCW_0;
            params.jpeg_dec_config.mir_direction = MC_DIRECTION_NONE;
            params.jpeg_dec_config.frame_crop_enable = 0;
            break;
        default:
            return -ENOTSUP;
    }

    ret = hb_mm_mc_initialize(&new_session->context);
    if (ret != 0) {
        if (error_out != nullptr) {
            *error_out = "hb_mm_mc_initialize() failed: " + format_mc_error(ret);
        }
        return static_cast<int>(ret);
    }
    new_session->initialized = true;

    ret = hb_mm_mc_configure(&new_session->context);
    if (ret != 0) {
        if (error_out != nullptr) {
            *error_out = "hb_mm_mc_configure() failed: " + format_mc_error(ret);
        }
        return static_cast<int>(ret);
    }

    mc_av_codec_startup_params_t startup{};
    std::memset(&startup, 0, sizeof(startup));
    ret = hb_mm_mc_start(&new_session->context, &startup);
    if (ret != 0) {
        if (error_out != nullptr) {
            *error_out = "hb_mm_mc_start() failed: " + format_mc_error(ret);
        }
        return static_cast<int>(ret);
    }
    new_session->started = true;

    m_impl->reset_stream_tracking();
    m_impl->session = std::move(new_session);
    m_impl->config = config;
    m_impl->mc_codec_id = mc_id;
    m_impl->bitstream_buf_size = params.bitstream_buf_size;
    m_impl->bitstream_buf_count = params.bitstream_buf_count;
    m_impl->frame_buf_count = static_cast<int>(params.frame_buf_count);
    m_impl->dequeue_timeout_ms = config.dequeue_timeout_ms;

    if (!is_jpeg_codec_id(mc_id) &&
        has_annexb_start_code(config.extradata.data(), config.extradata.size())) {
        m_impl->pending_annexb_extradata = config.extradata;
    }

    return 0;
}

bool RdkMediaCodecDecoder::is_open() const noexcept
{
    return m_impl && m_impl->session != nullptr && m_impl->session->started;
}

EffectiveDecoderConfig RdkMediaCodecDecoder::effective_config() const
{
    auto effective = IVideoDecoder::effective_config();
    if (is_open()) {
        effective.input_buffer_count = static_cast<int>(m_impl->bitstream_buf_count);
        effective.output_buffer_count = m_impl->frame_buf_count;
        effective.dequeue_timeout_ms = m_impl->dequeue_timeout_ms;
    }
    return effective;
}

int RdkMediaCodecDecoder::decode(const EncodedPacket &packet,
                                 std::vector<Nv12FrameHandle> &out_frames,
                                 std::string *error_out)
{
    if (!is_open()) {
        if (error_out != nullptr) {
            *error_out = "RdkMediaCodecDecoder::decode() called while decoder is closed";
        }
        return -EINVAL;
    }

    if (packet.data == nullptr || packet.size == 0) {
        if (packet.is_eos) {
            return flush(out_frames, error_out);
        }
        return 0;
    }

    const uint8_t *payload_ptr = packet.data;
    std::size_t payload_size = packet.size;

    // Prepend Annex-B extradata on first packet when not already prefixed by the packet itself.
    if (!m_impl->pending_annexb_extradata.empty()) {
        const auto &extra = m_impl->pending_annexb_extradata;
        const bool already_present =
            (payload_size >= extra.size() &&
             std::memcmp(payload_ptr, extra.data(), extra.size()) == 0);
        if (!already_present && extra.size() + payload_size <= m_impl->bitstream_buf_size) {
            m_impl->scratch_packet_buf.resize(extra.size() + payload_size);
            std::memcpy(m_impl->scratch_packet_buf.data(), extra.data(), extra.size());
            std::memcpy(m_impl->scratch_packet_buf.data() + extra.size(), payload_ptr, payload_size);
            payload_ptr = m_impl->scratch_packet_buf.data();
            payload_size = m_impl->scratch_packet_buf.size();
        }
        m_impl->pending_annexb_extradata.clear();
    }

    // For MJPEG/JPEG frames from UVC cameras that omit DHT, inject the standard Annex K DHT segment.
    if (is_jpeg_codec_id(m_impl->mc_codec_id)) {
        const std::size_t insert_off = find_mjpeg_dht_insert_offset(payload_ptr, payload_size);
        if (insert_off > 0 &&
            payload_size + sizeof(kStandardMjpegDhtSegment) <= m_impl->bitstream_buf_size) {
            m_impl->scratch_packet_buf.resize(payload_size + sizeof(kStandardMjpegDhtSegment));
            std::memcpy(m_impl->scratch_packet_buf.data(), payload_ptr, insert_off);
            std::memcpy(m_impl->scratch_packet_buf.data() + insert_off,
                        kStandardMjpegDhtSegment,
                        sizeof(kStandardMjpegDhtSegment));
            std::memcpy(m_impl->scratch_packet_buf.data() + insert_off + sizeof(kStandardMjpegDhtSegment),
                        payload_ptr + insert_off,
                        payload_size - insert_off);
            payload_ptr = m_impl->scratch_packet_buf.data();
            payload_size = m_impl->scratch_packet_buf.size();
        }
    }

    if (payload_size > m_impl->bitstream_buf_size) {
        if (error_out != nullptr) {
            *error_out = "Compressed packet size (" + std::to_string(payload_size) +
                         " bytes) exceeds configured MediaCodec bitstream buffer size (" +
                         std::to_string(m_impl->bitstream_buf_size) + " bytes)";
        }
        return -EMSGSIZE;
    }

    // Dequeue an input bitstream buffer, draining ready outputs if the input pool is temporarily backed up.
    media_codec_buffer_t in_buf{};
    std::memset(&in_buf, 0, sizeof(in_buf));
    in_buf.type = MC_VIDEO_STREAM_BUFFER;

    const int input_wait_ms = std::clamp(m_impl->dequeue_timeout_ms, 50, 1000);
    hb_s32 dq_ret = HB_MEDIA_ERR_WAIT_TIMEOUT;
    for (int attempt = 0; attempt < 4; ++attempt) {
        {
            std::lock_guard<std::mutex> lock(m_impl->session->mutex);
            dq_ret = hb_mm_mc_dequeue_input_buffer(&m_impl->session->context, &in_buf, input_wait_ms);
        }
        if (dq_ret == 0) {
            break;
        }
        if (dq_ret == HB_MEDIA_ERR_WAIT_TIMEOUT) {
            const int drain_status = m_impl->try_dequeue_one(10, out_frames, error_out);
            if (drain_status < 0) {
                return drain_status;
            }
            continue;
        }
        if (error_out != nullptr) {
            *error_out = "hb_mm_mc_dequeue_input_buffer() failed: " + format_mc_error(dq_ret);
        }
        return static_cast<int>(dq_ret);
    }

    if (dq_ret != 0) {
        if (error_out != nullptr) {
            *error_out = "hb_mm_mc_dequeue_input_buffer() timed out waiting for free input slot";
        }
        return -ETIMEDOUT;
    }

    if (in_buf.vstream_buf.vir_ptr == nullptr || in_buf.vstream_buf.size < payload_size) {
        const hb_u32 avail_size = in_buf.vstream_buf.size;
        // Return the unusable buffer cleanly with 0 bytes so it is not leaked.
        in_buf.vstream_buf.size = 0;
        in_buf.vstream_buf.stream_end = 0;
        {
            std::lock_guard<std::mutex> lock(m_impl->session->mutex);
            (void)hb_mm_mc_queue_input_buffer(&m_impl->session->context, &in_buf, input_wait_ms);
        }
        if (error_out != nullptr) {
            *error_out = "MediaCodec input buffer too small (" +
                         std::to_string(avail_size) + " < " +
                         std::to_string(payload_size) + ")";
        }
        return -EMSGSIZE;
    }

    std::memcpy(in_buf.vstream_buf.vir_ptr, payload_ptr, payload_size);
    const uint64_t pts_key = m_impl->next_pts_key++;
    if (m_impl->next_pts_key == 0) {
        m_impl->next_pts_key = 1;
    }
    in_buf.type = MC_VIDEO_STREAM_BUFFER;
    in_buf.vstream_buf.size = static_cast<hb_u32>(payload_size);
    in_buf.vstream_buf.stream_end = 0;
    in_buf.vstream_buf.pts = pts_key;
    m_impl->record_packet_meta(pts_key, packet);

    hb_s32 q_ret = 0;
    {
        std::lock_guard<std::mutex> lock(m_impl->session->mutex);
        q_ret = hb_mm_mc_queue_input_buffer(&m_impl->session->context, &in_buf, input_wait_ms);
    }
    if (q_ret != 0) {
        if (error_out != nullptr) {
            *error_out = "hb_mm_mc_queue_input_buffer() failed: " + format_mc_error(q_ret);
        }
        return static_cast<int>(q_ret);
    }
    ++m_impl->submitted_packets;

    // Dequeue ready outputs:
    // - JPU (MJPEG/JPEG) is strictly 1-in 1-out, so wait up to dequeue_timeout_ms.
    // - VPU (H.264/H.265) supports B-frame reordering and asynchronous hardware/CPU overlap:
    //   immediately drain any ready frames reported by hb_mm_mc_get_status(), and only apply a
    //   brief bounded wait when the VPU input pipeline is saturated or several consecutive packets
    //   produced no output (avoiding 20 ms timeout stalls on every P/ref-B reorder packet).
    const bool jpeg_mode = is_jpeg_codec_id(m_impl->mc_codec_id);
    if (jpeg_mode) {
        const int first_res = m_impl->try_dequeue_one(m_impl->dequeue_timeout_ms, out_frames, error_out);
        if (first_res < 0) {
            return first_res;
        }
        if (first_res == 1 || first_res == 2) {
            m_impl->consecutive_empty_decodes = 0;
        }
    } else {
        const int max_batch = std::max(1, m_impl->frame_buf_count / 2);
        const int drained = m_impl->drain_ready_outputs(max_batch, out_frames, error_out);
        if (drained < 0) {
            return drained;
        }
        if (drained > 0) {
            m_impl->consecutive_empty_decodes = 0;
        } else {
            ++m_impl->consecutive_empty_decodes;
            mc_inter_status_t status{};
            std::memset(&status, 0, sizeof(status));
            hb_s32 st_ret = -1;
            {
                std::lock_guard<std::mutex> lock(m_impl->session->mutex);
                st_ret = hb_mm_mc_get_status(&m_impl->session->context, &status);
            }
            const uint32_t input_limit = std::min(
                m_impl->bitstream_buf_count,
                std::max<uint32_t>(2u, static_cast<uint32_t>(m_impl->frame_buf_count / 2)));
            const bool should_wait =
                (st_ret != 0) ||
                (status.cur_input_buf_cnt >= input_limit) ||
                (m_impl->consecutive_empty_decodes >= std::max<uint32_t>(4u, input_limit));
            if (should_wait) {
                const int wait_res = m_impl->try_dequeue_one(5, out_frames, error_out);
                if (wait_res < 0) {
                    return wait_res;
                }
                if (wait_res == 1 || wait_res == 2) {
                    m_impl->consecutive_empty_decodes = 0;
                    if (wait_res == 1 && max_batch > 1) {
                        const int extra = m_impl->drain_ready_outputs(max_batch - 1, out_frames, error_out);
                        if (extra < 0) {
                            return extra;
                        }
                    }
                }
            }
        }
    }

    if (packet.is_eos) {
        return flush(out_frames, error_out);
    }

    return 0;
}

int RdkMediaCodecDecoder::flush(std::vector<Nv12FrameHandle> &out_frames,
                                std::string *error_out)
{
    if (!is_open()) {
        return 0;
    }
    if (m_impl->submitted_packets == 0) {
        return 0;
    }

    const bool jpeg_mode = is_jpeg_codec_id(m_impl->mc_codec_id);

    // Drain any already-decoded output frames before queuing stream_end so VPU slots stay free.
    if (!jpeg_mode) {
        const int pre_drained = m_impl->drain_ready_outputs(
            std::max(1, m_impl->frame_buf_count), out_frames, error_out);
        if (pre_drained < 0) {
            return pre_drained;
        }
    }

    // Send explicit stream_end = 1 marker so VPU drains all buffered B-frame / DPB reorder frames.
    if (!m_impl->eos_sent) {
        media_codec_buffer_t eos_buf{};
        std::memset(&eos_buf, 0, sizeof(eos_buf));
        eos_buf.type = MC_VIDEO_STREAM_BUFFER;

        const int input_wait_ms = std::clamp(m_impl->dequeue_timeout_ms, 50, 500);
        hb_s32 dq_ret = HB_MEDIA_ERR_WAIT_TIMEOUT;
        for (int attempt = 0; attempt < 5; ++attempt) {
            {
                std::lock_guard<std::mutex> lock(m_impl->session->mutex);
                dq_ret = hb_mm_mc_dequeue_input_buffer(&m_impl->session->context, &eos_buf, input_wait_ms);
            }
            if (dq_ret == 0) {
                break;
            }
            if (dq_ret == HB_MEDIA_ERR_WAIT_TIMEOUT) {
                const int drain_res = m_impl->try_dequeue_one(20, out_frames, error_out);
                if (drain_res < 0) {
                    return drain_res;
                }
                continue;
            }
            break;
        }

        if (dq_ret == 0) {
            eos_buf.type = MC_VIDEO_STREAM_BUFFER;
            eos_buf.vstream_buf.size = 0;
            eos_buf.vstream_buf.stream_end = 1;
            eos_buf.vstream_buf.pts = 0;

            hb_s32 q_ret = 0;
            {
                std::lock_guard<std::mutex> lock(m_impl->session->mutex);
                q_ret = hb_mm_mc_queue_input_buffer(&m_impl->session->context, &eos_buf, input_wait_ms);
            }
            if (q_ret != 0 && !jpeg_mode) {
                if (error_out != nullptr) {
                    *error_out = "hb_mm_mc_queue_input_buffer(stream_end=1) failed: " +
                                 format_mc_error(q_ret);
                }
                return static_cast<int>(q_ret);
            }
            m_impl->eos_sent = true;
        } else if (!jpeg_mode) {
            if (error_out != nullptr) {
                *error_out = "Failed to dequeue input buffer for EOS stream_end flush: " +
                             format_mc_error(dq_ret);
            }
            return static_cast<int>(dq_ret);
        }
    }

    // Drain remaining output frames with a strict wall-clock deadline and iteration cap (never hangs).
    const int step_timeout_ms = jpeg_mode ? 20 : std::clamp(m_impl->dequeue_timeout_ms / 2, 30, 150);
    const int total_budget_ms = jpeg_mode ? 100 : std::max(m_impl->dequeue_timeout_ms * 5, 1000);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(total_budget_ms);

    int consecutive_timeouts = 0;
    const int max_iterations = std::max(m_impl->frame_buf_count * 2, 32);

    for (int iter = 0; iter < max_iterations; ++iter) {
        if (std::chrono::steady_clock::now() >= deadline) {
            break;
        }

        const int res = m_impl->try_dequeue_one(step_timeout_ms, out_frames, error_out);
        if (res < 0) {
            return res;
        }
        if (res == 2) {
            // Explicit frame_end or frame_display_index == -1 reached.
            break;
        }
        if (res == 1) {
            consecutive_timeouts = 0;
            continue;
        }

        // Timeout or non-display skip.
        ++consecutive_timeouts;
        if (jpeg_mode) {
            break;
        }

        mc_inter_status_t status{};
        std::memset(&status, 0, sizeof(status));
        hb_s32 st_ret = -1;
        {
            std::lock_guard<std::mutex> lock(m_impl->session->mutex);
            st_ret = hb_mm_mc_get_status(&m_impl->session->context, &status);
        }
        if ((st_ret == 0 && status.cur_input_buf_cnt == 0 && status.cur_output_buf_cnt == 0) ||
            consecutive_timeouts >= 3) {
            break;
        }
    }

    return 0;
}

void RdkMediaCodecDecoder::close() noexcept
{
    if (!m_impl) {
        return;
    }
    // Dropping m_impl->session releases the hardware synchronously when no Nv12FrameHandle is live,
    // or defers stop/release until the last live Nv12FrameHandle drops (avoiding use-after-free).
    m_impl->session.reset();
    m_impl->reset_stream_tracking();
    m_impl->mc_codec_id = MEDIA_CODEC_ID_NONE;
    m_impl->bitstream_buf_size = 0;
}

} // namespace redoxi_works::video_readers::rdk
