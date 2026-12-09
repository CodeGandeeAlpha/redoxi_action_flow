#include <redoxi_video_reader/backends/Nv12ColorConvert.hpp>

#include <algorithm>
#include <cstring>
#include <memory>
#include <vector>

#include <opencv2/imgproc.hpp>
#include <sensor_msgs/image_encodings.hpp>

#include <redoxi_basic_cpp/configs/rdx_transport_config.hpp>
#if RDX_ENABLE_INTRA_PROCESS
#    include <redoxi_common_cpp/inproc/InProcFramePool.hpp>
#endif

#if RDX_HAVE_LIBYUV
#    include <libyuv.h>
#endif

namespace redoxi_works::video_readers
{

namespace
{

enum class ParsedEncoding {
    INVALID = 0,
    BGR8,
    RGB8,
    MONO8
};

ParsedEncoding parse_target_encoding(const std::string &encoding) noexcept
{
    if (encoding == sensor_msgs::image_encodings::BGR8) {
        return ParsedEncoding::BGR8;
    }
    if (encoding == sensor_msgs::image_encodings::RGB8) {
        return ParsedEncoding::RGB8;
    }
    if (encoding == sensor_msgs::image_encodings::MONO8) {
        return ParsedEncoding::MONO8;
    }
    return ParsedEncoding::INVALID;
}

void set_error(std::string *error_out, const std::string &msg)
{
    if (error_out != nullptr) {
        *error_out = msg;
    }
}

void copy_plane_rows(const uint8_t *src,
                     int src_stride,
                     uint8_t *dst,
                     int dst_stride,
                     int row_bytes,
                     int rows) noexcept
{
    if (src_stride == row_bytes && dst_stride == row_bytes) {
        std::memcpy(dst, src, static_cast<std::size_t>(row_bytes) * static_cast<std::size_t>(rows));
        return;
    }
    for (int r = 0; r < rows; ++r) {
        std::memcpy(dst + static_cast<std::ptrdiff_t>(r) * dst_stride,
                    src + static_cast<std::ptrdiff_t>(r) * src_stride,
                    static_cast<std::size_t>(row_bytes));
    }
}

} // namespace

bool is_libyuv_enabled() noexcept
{
#if RDX_HAVE_LIBYUV
    return true;
#else
    return false;
#endif
}

bool is_libav_enabled() noexcept
{
#if RDX_HAVE_LIBAV
    return true;
#else
    return false;
#endif
}

cv::Mat acquire_output_frame_mat(int width, int height, int cv_type)
{
    if (width <= 0 || height <= 0) {
        return cv::Mat();
    }
#if RDX_ENABLE_INTRA_PROCESS
    return redoxi_works::inproc::InProcFramePool::instance().acquire_mat(height, width, cv_type);
#else
    return cv::Mat(height, width, cv_type);
#endif
}

Nv12FrameHandle allocate_cpu_nv12_frame(int width,
                                        int height,
                                        int64_t pts_us,
                                        int64_t source_frame_index,
                                        int stride_align)
{
    Nv12FrameHandle handle;
    if (width <= 0 || height <= 0) {
        return handle;
    }

    int align = std::max(2, stride_align);
    if ((align % 2) != 0) {
        ++align;
    }

    const int y_stride = ((width + align - 1) / align) * align;
    const int uv_min_stride = ((width + 1) / 2) * 2;
    const int uv_stride = ((uv_min_stride + align - 1) / align) * align;
    const int uv_rows = (height + 1) / 2;

    const std::size_t y_bytes = static_cast<std::size_t>(y_stride) * static_cast<std::size_t>(height);
    const std::size_t uv_bytes = static_cast<std::size_t>(uv_stride) * static_cast<std::size_t>(uv_rows);

    auto buffer = std::make_shared<std::vector<uint8_t>>(y_bytes + uv_bytes);
    handle.width = width;
    handle.height = height;
    handle.y_plane = buffer->data();
    handle.uv_plane = buffer->data() + y_bytes;
    handle.y_stride = y_stride;
    handle.uv_stride = uv_stride;
    handle.pts_us = pts_us;
    handle.source_frame_index = source_frame_index;
    handle.native_kind = Nv12NativeBufferKind::NONE;
    handle.native_buffer = nullptr;
    handle.dma_fd = -1;
    handle.phys_addr = 0;
    handle.is_hardware_backed = false;
    handle.owner = std::move(buffer);
    return handle;
}

int convert_nv12_to_mat(const Nv12FrameHandle &nv12,
                        const std::string &target_encoding,
                        cv::Mat &out_mat,
                        std::string *error_out)
{
    if (!nv12.is_valid()) {
        set_error(error_out, "convert_nv12_to_mat: invalid NV12 frame handle");
        return -1;
    }

    const ParsedEncoding enc = parse_target_encoding(target_encoding);
    if (enc == ParsedEncoding::INVALID) {
        set_error(error_out, "convert_nv12_to_mat: unsupported target encoding '" + target_encoding + "'");
        return -1;
    }

    const int cv_type = (enc == ParsedEncoding::MONO8) ? CV_8UC1 : CV_8UC3;
    if (out_mat.empty() || out_mat.cols != nv12.width || out_mat.rows != nv12.height || out_mat.type() != cv_type) {
        out_mat = acquire_output_frame_mat(nv12.width, nv12.height, cv_type);
        if (out_mat.empty()) {
            set_error(error_out, "convert_nv12_to_mat: failed to acquire output cv::Mat");
            return -1;
        }
    }

    nv12.ensure_cpu_readable();

    if (enc == ParsedEncoding::MONO8) {
        copy_plane_rows(nv12.y_plane,
                        nv12.y_stride,
                        out_mat.data,
                        static_cast<int>(out_mat.step[0]),
                        nv12.width,
                        nv12.height);
        return 0;
    }

#if RDX_HAVE_LIBYUV
    // IMPORTANT: libyuv uses little-endian naming:
    // - libyuv::NV12ToRGB24 writes memory bytes [B, G, R] == OpenCV bgr8
    // - libyuv::NV12ToRAW   writes memory bytes [R, G, B] == OpenCV rgb8
    int ret = 0;
    if (enc == ParsedEncoding::BGR8) {
        ret = libyuv::NV12ToRGB24(nv12.y_plane,
                                  nv12.y_stride,
                                  nv12.uv_plane,
                                  nv12.uv_stride,
                                  out_mat.data,
                                  static_cast<int>(out_mat.step[0]),
                                  nv12.width,
                                  nv12.height);
    } else {
        ret = libyuv::NV12ToRAW(nv12.y_plane,
                                nv12.y_stride,
                                nv12.uv_plane,
                                nv12.uv_stride,
                                out_mat.data,
                                static_cast<int>(out_mat.step[0]),
                                nv12.width,
                                nv12.height);
    }
    if (ret != 0) {
        set_error(error_out, "convert_nv12_to_mat: libyuv NV12 conversion failed with code " + std::to_string(ret));
        return -1;
    }
    return 0;
#else
    const int cvt_code = (enc == ParsedEncoding::BGR8) ? cv::COLOR_YUV2BGR_NV12 : cv::COLOR_YUV2RGB_NV12;
    const bool even_dims = ((nv12.width % 2) == 0) && ((nv12.height % 2) == 0);
    const bool tightly_contiguous = even_dims &&
                                    (nv12.y_stride == nv12.width) &&
                                    (nv12.uv_stride == nv12.width) &&
                                    (nv12.uv_plane == nv12.y_plane + static_cast<std::ptrdiff_t>(nv12.y_stride) * nv12.height);

    if (tightly_contiguous) {
        cv::Mat nv12_view(nv12.height * 3 / 2,
                          nv12.width,
                          CV_8UC1,
                          const_cast<uint8_t *>(nv12.y_plane));
        cv::cvtColor(nv12_view, out_mat, cvt_code);
        return 0;
    }

    const int even_w = nv12.width + (nv12.width & 1);
    const int even_h = nv12.height + (nv12.height & 1);
    const int uv_src_rows = (nv12.height + 1) / 2;
    const int uv_src_bytes = ((nv12.width + 1) / 2) * 2;
    const int uv_dst_rows = even_h / 2;

    thread_local std::vector<uint8_t> scratch_nv12;
    scratch_nv12.resize(static_cast<std::size_t>(even_w) * static_cast<std::size_t>(even_h) * 3 / 2);

    uint8_t *dst_y = scratch_nv12.data();
    uint8_t *dst_uv = dst_y + static_cast<std::size_t>(even_w) * static_cast<std::size_t>(even_h);

    for (int r = 0; r < nv12.height; ++r) {
        const uint8_t *src_row = nv12.y_plane + static_cast<std::ptrdiff_t>(r) * nv12.y_stride;
        uint8_t *dst_row = dst_y + static_cast<std::ptrdiff_t>(r) * even_w;
        std::memcpy(dst_row, src_row, static_cast<std::size_t>(nv12.width));
        if (even_w > nv12.width) {
            dst_row[even_w - 1] = src_row[nv12.width - 1];
        }
    }
    if (even_h > nv12.height) {
        std::memcpy(dst_y + static_cast<std::ptrdiff_t>(even_h - 1) * even_w,
                    dst_y + static_cast<std::ptrdiff_t>(nv12.height - 1) * even_w,
                    static_cast<std::size_t>(even_w));
    }

    for (int r = 0; r < uv_dst_rows; ++r) {
        const int src_r = std::min(r, uv_src_rows - 1);
        const uint8_t *src_row = nv12.uv_plane + static_cast<std::ptrdiff_t>(src_r) * nv12.uv_stride;
        uint8_t *dst_row = dst_uv + static_cast<std::ptrdiff_t>(r) * even_w;
        const int copy_bytes = std::min(even_w, uv_src_bytes);
        std::memcpy(dst_row, src_row, static_cast<std::size_t>(copy_bytes));
        if (even_w > copy_bytes && copy_bytes >= 2) {
            dst_row[even_w - 2] = src_row[copy_bytes - 2];
            dst_row[even_w - 1] = src_row[copy_bytes - 1];
        }
    }

    cv::Mat nv12_mat(even_h * 3 / 2, even_w, CV_8UC1, scratch_nv12.data());
    if (even_dims) {
        cv::cvtColor(nv12_mat, out_mat, cvt_code);
    } else {
        cv::Mat padded_out;
        cv::cvtColor(nv12_mat, padded_out, cvt_code);
        padded_out(cv::Rect(0, 0, nv12.width, nv12.height)).copyTo(out_mat);
    }
    return 0;
#endif
}

int convert_yuyv_to_nv12(const uint8_t *yuyv_data,
                         int yuyv_stride,
                         int width,
                         int height,
                         int64_t pts_us,
                         int64_t source_frame_index,
                         Nv12FrameHandle &out_nv12,
                         std::string *error_out)
{
    if (yuyv_data == nullptr || width <= 0 || height <= 0 || yuyv_stride < width * 2) {
        set_error(error_out, "convert_yuyv_to_nv12: invalid input arguments");
        return -1;
    }

    out_nv12 = allocate_cpu_nv12_frame(width, height, pts_us, source_frame_index, 16);
    if (!out_nv12.is_valid()) {
        set_error(error_out, "convert_yuyv_to_nv12: failed to allocate NV12 buffer");
        return -1;
    }

    uint8_t *dst_y = const_cast<uint8_t *>(out_nv12.y_plane);
    uint8_t *dst_uv = const_cast<uint8_t *>(out_nv12.uv_plane);

#if RDX_HAVE_LIBYUV && RDX_HAVE_LIBYUV_YUY2_TO_NV12
    const int ret = libyuv::YUY2ToNV12(yuyv_data,
                                       yuyv_stride,
                                       dst_y,
                                       out_nv12.y_stride,
                                       dst_uv,
                                       out_nv12.uv_stride,
                                       width,
                                       height);
    if (ret != 0) {
        set_error(error_out, "convert_yuyv_to_nv12: libyuv::YUY2ToNV12 failed with code " + std::to_string(ret));
        return -1;
    }
    return 0;
#elif RDX_HAVE_LIBYUV
    const int uv_w = (width + 1) / 2;
    const int uv_h = (height + 1) / 2;
    const std::size_t plane_bytes = static_cast<std::size_t>(uv_w) * static_cast<std::size_t>(uv_h);
    thread_local std::vector<uint8_t> scratch_u;
    thread_local std::vector<uint8_t> scratch_v;
    scratch_u.resize(plane_bytes);
    scratch_v.resize(plane_bytes);

    const int ret = libyuv::YUY2ToI420(yuyv_data,
                                       yuyv_stride,
                                       dst_y,
                                       out_nv12.y_stride,
                                       scratch_u.data(),
                                       uv_w,
                                       scratch_v.data(),
                                       uv_w,
                                       width,
                                       height);
    if (ret != 0) {
        set_error(error_out, "convert_yuyv_to_nv12: libyuv::YUY2ToI420 failed with code " + std::to_string(ret));
        return -1;
    }
    libyuv::MergeUVPlane(scratch_u.data(),
                         uv_w,
                         scratch_v.data(),
                         uv_w,
                         dst_uv,
                         out_nv12.uv_stride,
                         uv_w,
                         uv_h);
    return 0;
#else
    const int pairs = width / 2;
    for (int y = 0; y < height; y += 2) {
        const int y1 = std::min(y + 1, height - 1);
        const uint8_t *src0 = yuyv_data + static_cast<std::ptrdiff_t>(y) * yuyv_stride;
        const uint8_t *src1 = yuyv_data + static_cast<std::ptrdiff_t>(y1) * yuyv_stride;
        uint8_t *dy0 = dst_y + static_cast<std::ptrdiff_t>(y) * out_nv12.y_stride;
        uint8_t *dy1 = dst_y + static_cast<std::ptrdiff_t>(y1) * out_nv12.y_stride;
        uint8_t *duv = dst_uv + static_cast<std::ptrdiff_t>(y / 2) * out_nv12.uv_stride;

        for (int p = 0; p < pairs; ++p) {
            const int s = p * 4;
            const int x = p * 2;
            dy0[x] = src0[s + 0];
            dy0[x + 1] = src0[s + 2];
            if (y1 != y) {
                dy1[x] = src1[s + 0];
                dy1[x + 1] = src1[s + 2];
            }
            const int u_avg = (static_cast<int>(src0[s + 1]) + static_cast<int>(src1[s + 1]) + 1) >> 1;
            const int v_avg = (static_cast<int>(src0[s + 3]) + static_cast<int>(src1[s + 3]) + 1) >> 1;
            duv[x] = static_cast<uint8_t>(u_avg);
            duv[x + 1] = static_cast<uint8_t>(v_avg);
        }
        if ((width & 1) != 0) {
            const int x = width - 1;
            const int s = pairs * 4;
            dy0[x] = src0[s];
            if (y1 != y) {
                dy1[x] = src1[s];
            }
            duv[pairs * 2] = 128;
            duv[pairs * 2 + 1] = 128;
        }
    }
    return 0;
#endif
}

int convert_yuyv_to_mat(const uint8_t *yuyv_data,
                        int yuyv_stride,
                        int width,
                        int height,
                        const std::string &target_encoding,
                        cv::Mat &out_mat,
                        std::string *error_out)
{
    if (yuyv_data == nullptr || width <= 0 || height <= 0 || yuyv_stride < width * 2) {
        set_error(error_out, "convert_yuyv_to_mat: invalid input arguments");
        return -1;
    }

    const ParsedEncoding enc = parse_target_encoding(target_encoding);
    if (enc == ParsedEncoding::INVALID) {
        set_error(error_out, "convert_yuyv_to_mat: unsupported target encoding '" + target_encoding + "'");
        return -1;
    }

    const int cv_type = (enc == ParsedEncoding::MONO8) ? CV_8UC1 : CV_8UC3;
    if (out_mat.empty() || out_mat.cols != width || out_mat.rows != height || out_mat.type() != cv_type) {
        out_mat = acquire_output_frame_mat(width, height, cv_type);
        if (out_mat.empty()) {
            set_error(error_out, "convert_yuyv_to_mat: failed to acquire output cv::Mat");
            return -1;
        }
    }

    if (enc == ParsedEncoding::MONO8) {
        for (int r = 0; r < height; ++r) {
            const uint8_t *src = yuyv_data + static_cast<std::ptrdiff_t>(r) * yuyv_stride;
            uint8_t *dst = out_mat.ptr<uint8_t>(r);
            for (int c = 0; c < width; ++c) {
                dst[c] = src[c * 2];
            }
        }
        return 0;
    }

#if RDX_HAVE_LIBYUV
    const int argb_stride = width * 4;
    thread_local std::vector<uint8_t> scratch_argb;
    scratch_argb.resize(static_cast<std::size_t>(argb_stride) * static_cast<std::size_t>(height));

    int ret = libyuv::YUY2ToARGB(yuyv_data,
                                 yuyv_stride,
                                 scratch_argb.data(),
                                 argb_stride,
                                 width,
                                 height);
    if (ret != 0) {
        set_error(error_out, "convert_yuyv_to_mat: libyuv::YUY2ToARGB failed with code " + std::to_string(ret));
        return -1;
    }
    if (enc == ParsedEncoding::BGR8) {
        ret = libyuv::ARGBToRGB24(scratch_argb.data(),
                                  argb_stride,
                                  out_mat.data,
                                  static_cast<int>(out_mat.step[0]),
                                  width,
                                  height);
    } else {
        ret = libyuv::ARGBToRAW(scratch_argb.data(),
                                argb_stride,
                                out_mat.data,
                                static_cast<int>(out_mat.step[0]),
                                width,
                                height);
    }
    if (ret != 0) {
        set_error(error_out, "convert_yuyv_to_mat: libyuv ARGB->BGR/RGB failed with code " + std::to_string(ret));
        return -1;
    }
    return 0;
#else
    cv::Mat yuyv_mat(height, width, CV_8UC2, const_cast<uint8_t *>(yuyv_data), static_cast<std::size_t>(yuyv_stride));
    const int cvt_code = (enc == ParsedEncoding::BGR8) ? cv::COLOR_YUV2BGR_YUY2 : cv::COLOR_YUV2RGB_YUY2;
    cv::cvtColor(yuyv_mat, out_mat, cvt_code);
    return 0;
#endif
}

int convert_bgr_to_nv12(const cv::Mat &bgr,
                        int64_t pts_us,
                        int64_t source_frame_index,
                        Nv12FrameHandle &out_nv12,
                        std::string *error_out)
{
    if (bgr.empty() || bgr.type() != CV_8UC3) {
        set_error(error_out, "convert_bgr_to_nv12: input must be a non-empty CV_8UC3 BGR cv::Mat");
        return -1;
    }

    out_nv12 = allocate_cpu_nv12_frame(bgr.cols, bgr.rows, pts_us, source_frame_index, 16);
    if (!out_nv12.is_valid()) {
        set_error(error_out, "convert_bgr_to_nv12: failed to allocate NV12 buffer");
        return -1;
    }

    uint8_t *dst_y = const_cast<uint8_t *>(out_nv12.y_plane);
    uint8_t *dst_uv = const_cast<uint8_t *>(out_nv12.uv_plane);

#if RDX_HAVE_LIBYUV
    const int uv_w = (bgr.cols + 1) / 2;
    const int uv_h = (bgr.rows + 1) / 2;
    const std::size_t uv_plane_bytes = static_cast<std::size_t>(uv_w) * static_cast<std::size_t>(uv_h);
    thread_local std::vector<uint8_t> scratch_u;
    thread_local std::vector<uint8_t> scratch_v;
    scratch_u.resize(uv_plane_bytes);
    scratch_v.resize(uv_plane_bytes);

    // libyuv RGB24 is [B, G, R] in memory, matching OpenCV CV_8UC3 BGR8.
    const int ret = libyuv::RGB24ToI420(bgr.data,
                                        static_cast<int>(bgr.step[0]),
                                        dst_y,
                                        out_nv12.y_stride,
                                        scratch_u.data(),
                                        uv_w,
                                        scratch_v.data(),
                                        uv_w,
                                        bgr.cols,
                                        bgr.rows);
    if (ret != 0) {
        set_error(error_out, "convert_bgr_to_nv12: libyuv::RGB24ToI420 failed with code " + std::to_string(ret));
        return -1;
    }
    libyuv::MergeUVPlane(scratch_u.data(),
                         uv_w,
                         scratch_v.data(),
                         uv_w,
                         dst_uv,
                         out_nv12.uv_stride,
                         uv_w,
                         uv_h);
    return 0;
#else
    cv::Mat bgr_even;
    const int even_w = bgr.cols + (bgr.cols & 1);
    const int even_h = bgr.rows + (bgr.rows & 1);
    if (even_w == bgr.cols && even_h == bgr.rows) {
        bgr_even = bgr;
    } else {
        cv::copyMakeBorder(bgr, bgr_even, 0, even_h - bgr.rows, 0, even_w - bgr.cols, cv::BORDER_REPLICATE);
    }

    cv::Mat yuv_i420;
    cv::cvtColor(bgr_even, yuv_i420, cv::COLOR_BGR2YUV_I420);

    const uint8_t *src_y = yuv_i420.data;
    const int uv_w = even_w / 2;
    const int uv_h = even_h / 2;
    const uint8_t *src_u = src_y + static_cast<std::ptrdiff_t>(even_w) * even_h;
    const uint8_t *src_v = src_u + static_cast<std::ptrdiff_t>(uv_w) * uv_h;

    copy_plane_rows(src_y, even_w, dst_y, out_nv12.y_stride, bgr.cols, bgr.rows);
    for (int r = 0; r < uv_h; ++r) {
        const uint8_t *u_row = src_u + static_cast<std::ptrdiff_t>(r) * uv_w;
        const uint8_t *v_row = src_v + static_cast<std::ptrdiff_t>(r) * uv_w;
        uint8_t *uv_row = dst_uv + static_cast<std::ptrdiff_t>(r) * out_nv12.uv_stride;
        for (int c = 0; c < uv_w; ++c) {
            uv_row[c * 2] = u_row[c];
            uv_row[c * 2 + 1] = v_row[c];
        }
    }
    return 0;
#endif
}

} // namespace redoxi_works::video_readers
