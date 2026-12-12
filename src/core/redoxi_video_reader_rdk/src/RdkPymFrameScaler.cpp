#include <redoxi_video_reader_rdk/RdkPymFrameScaler.hpp>
#include <redoxi_video_reader_rdk/HbMemModuleGuard.hpp>

#include <hb_mem_mgr.h>
#include <hbn_vpf_interface.h>

#include <cstdint>

extern "C" {
#include <hbn_pym_cfg.h>
}

#include <sys/time.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cstring>
#include <memory>
#include <mutex>
#include <string>

namespace redoxi_works::video_readers::rdk
{

namespace
{

constexpr uint32_t kPymMinDim = 32u;
constexpr uint32_t kPymMaxDim = 4096u;
constexpr uint32_t kPymMagicNumber = 0x12345678u;
constexpr int32_t kPymAutoAllocCtxId = -1;

constexpr uint32_t kDefPixNumBeforeSol = 2u;
constexpr uint32_t kDefSuffixHb = 100u;
constexpr uint32_t kDefPrefixHb = 2u;
constexpr uint32_t kDefSuffixVb = 10u;
constexpr uint32_t kDefPrefixVb = 0u;

constexpr uint32_t align_up_16(uint32_t value) noexcept
{
    return (value + 15u) & ~15u;
}

constexpr uint32_t floor_align_2(uint32_t value) noexcept
{
    return value & ~1u;
}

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

struct PymLayerPlan {
    uint8_t ds_roi_sel{PYM_SRC_SEL};
    uint8_t ds_roi_layer{0};
    uint8_t bl_max_layer_en{0};
    uint32_t region_width{0};
    uint32_t region_height{0};
    uint32_t out_width{0};
    uint32_t out_height{0};
    uint32_t wstride_y{0};
    uint32_t wstride_uv{0};
    uint32_t vstride{0};
};

// Matches libvpf.so pym_downscale_ratio(): step = (65536 * region) / out - 65536 <= 65535.
bool satisfies_ds_ratio(uint32_t region_dim, uint32_t out_dim) noexcept
{
    if (out_dim == 0u || region_dim < out_dim) {
        return false;
    }
    const uint64_t scaled = (65536ULL * static_cast<uint64_t>(region_dim)) / static_cast<uint64_t>(out_dim);
    if (scaled < 65536ULL) {
        return false;
    }
    return (scaled - 65536ULL) <= 65535ULL;
}

bool plan_pym_layer(int in_width,
                    int in_height,
                    int out_width,
                    int out_height,
                    PymLayerPlan &plan,
                    std::string *reason_out) noexcept
{
    if (in_width <= 0 || in_height <= 0 || out_width <= 0 || out_height <= 0) {
        if (reason_out != nullptr) {
            *reason_out = "HB_PYM requires positive input and output dimensions";
        }
        return false;
    }

    const auto in_w = static_cast<uint32_t>(in_width);
    const auto in_h = static_cast<uint32_t>(in_height);
    const auto out_w = static_cast<uint32_t>(out_width);
    const auto out_h = static_cast<uint32_t>(out_height);

    if (out_w > in_w || out_h > in_h) {
        if (reason_out != nullptr) {
            *reason_out = "HB_PYM only supports downscaling (requested " +
                          std::to_string(in_width) + "x" + std::to_string(in_height) + " -> " +
                          std::to_string(out_width) + "x" + std::to_string(out_height) + ")";
        }
        return false;
    }

    if (in_w < kPymMinDim || in_h < kPymMinDim || in_w > kPymMaxDim || in_h > kPymMaxDim ||
        out_w < kPymMinDim || out_h < kPymMinDim || out_w > kPymMaxDim || out_h > kPymMaxDim) {
        if (reason_out != nullptr) {
            *reason_out = "HB_PYM dimensions must lie within [32, 4096]";
        }
        return false;
    }

    if ((in_w & 1u) != 0u || (in_h & 1u) != 0u || (out_w & 1u) != 0u || (out_h & 1u) != 0u) {
        if (reason_out != nullptr) {
            *reason_out = "HB_PYM requires even input and output dimensions";
        }
        return false;
    }

    // Search SRC (octave=0, ratio=1) and BL0..BL4 (octave=1..5, ratio=2..32).
    for (uint32_t octave = 0; octave < MAX_DS_NUM; ++octave) {
        const uint32_t layer_w = (octave == 0u) ? in_w : floor_align_2(in_w >> octave);
        const uint32_t layer_h = (octave == 0u) ? in_h : floor_align_2(in_h >> octave);
        if (layer_w < kPymMinDim || layer_h < kPymMinDim) {
            break;
        }
        if (satisfies_ds_ratio(layer_w, out_w) && satisfies_ds_ratio(layer_h, out_h)) {
            plan.ds_roi_sel = (octave == 0u) ? static_cast<uint8_t>(PYM_SRC_SEL)
                                             : static_cast<uint8_t>(PYM_BL_SEL);
            plan.ds_roi_layer = (octave == 0u) ? 0u : static_cast<uint8_t>(octave - 1u);
            plan.bl_max_layer_en = static_cast<uint8_t>(octave);
            plan.region_width = layer_w;
            plan.region_height = layer_h;
            plan.out_width = out_w;
            plan.out_height = out_h;
            plan.wstride_y = align_up_16(out_w);
            plan.wstride_uv = align_up_16(out_w);
            plan.vstride = out_h;
            return true;
        }
    }

    if (reason_out != nullptr) {
        *reason_out = "No single HB_PYM SRC/BL octave supports " +
                      std::to_string(in_width) + "x" + std::to_string(in_height) + " -> " +
                      std::to_string(out_width) + "x" + std::to_string(out_height) +
                      " within DS ratio (0.5, 1.0]";
    }
    return false;
}

struct PymSession {
    HbMemModuleGuard mem_guard;
    std::mutex mutex;
    hbn_vnode_handle_t vnode_fd{-1};
    bool opened{false};
    bool started{false};
    uint32_t in_width{0};
    uint32_t in_height{0};
    uint32_t in_stride_y{0};
    uint32_t in_stride_uv{0};
    uint32_t out_width{0};
    uint32_t out_height{0};
    uint32_t output_buffer_count{0};
    bool output_cached{true};

    ~PymSession() noexcept
    {
        std::lock_guard<std::mutex> lock(mutex);
        if (started) {
            (void)hbn_vnode_stop(vnode_fd);
            started = false;
        }
        if (opened) {
            (void)hbn_vnode_close(vnode_fd);
            opened = false;
        }
    }
};

struct PymOutputOwner {
    std::shared_ptr<PymSession> session;
    hbn_vnode_image_group_t img_group{};

    ~PymOutputOwner() noexcept
    {
        if (session) {
            std::lock_guard<std::mutex> lock(session->mutex);
            if (session->started) {
                (void)hbn_vnode_releaseframe_group(session->vnode_fd, 0, &img_group);
            }
        }
    }
};

struct FeedbackIonBuffer {
    HbMemModuleGuard mem_guard;
    hb_mem_graphic_buf_t buf{};
    bool allocated{false};
    uint32_t width{0};
    uint32_t height{0};
    uint32_t stride{0};

    void reset() noexcept
    {
        if (allocated) {
            if (buf.fd[0] >= 0) {
                (void)hb_mem_free_buf(buf.fd[0]);
            }
            std::memset(&buf, 0, sizeof(buf));
            allocated = false;
            width = 0;
            height = 0;
            stride = 0;
        }
        mem_guard.release();
    }

    ~FeedbackIonBuffer() noexcept
    {
        reset();
    }
};

int create_pym_session(const ScalerOpenConfig &config,
                       const PymLayerPlan &plan,
                       uint32_t in_stride_y,
                       uint32_t in_stride_uv,
                       std::shared_ptr<PymSession> &out_session,
                       std::string *error_out)
{
    auto session = std::make_shared<PymSession>();
    const int mem_ret = HbMemModuleGuard::acquire(session->mem_guard, error_out);
    if (mem_ret != 0) {
        return mem_ret;
    }

    pym_cfg_t pym_cfg{};
    std::memset(&pym_cfg, 0, sizeof(pym_cfg));

    pym_cfg.hw_id = 0u;
    pym_cfg.pym_mode = PYM_M2M_MODE; // Offline feedback mode (3)
    pym_cfg.output_buf_num = static_cast<uint32_t>(config.output_buffer_count);
    pym_cfg.fb_buf_num = 2u;
    pym_cfg.layer_num_trans_next = 0;
    pym_cfg.layer_num_share_prev = -1;
    pym_cfg.out_buf_noinvalid = 1u;
    pym_cfg.out_buf_noncached = config.output_cached ? 0u : 1u;
    pym_cfg.in_buf_noclean = 1u;
    pym_cfg.in_buf_noncached = 0u;
    pym_cfg.magicNumber = kPymMagicNumber;

    pym_cfg.chn_ctrl.pixel_num_before_sol = kDefPixNumBeforeSol;
    pym_cfg.chn_ctrl.suffix_hb_val = kDefSuffixHb;
    pym_cfg.chn_ctrl.prefix_hb_val = kDefPrefixHb;
    pym_cfg.chn_ctrl.suffix_vb_val = kDefSuffixVb;
    pym_cfg.chn_ctrl.prefix_vb_val = kDefPrefixVb;
    pym_cfg.chn_ctrl.bl_max_layer_en = plan.bl_max_layer_en;

    pym_cfg.chn_ctrl.src_in_width = static_cast<uint32_t>(config.input_width);
    pym_cfg.chn_ctrl.src_in_height = static_cast<uint32_t>(config.input_height);
    pym_cfg.chn_ctrl.src_in_stride_y = in_stride_y;
    pym_cfg.chn_ctrl.src_in_stride_uv = in_stride_uv;

    pym_cfg.chn_ctrl.ds_roi_sel[0] = plan.ds_roi_sel;
    pym_cfg.chn_ctrl.ds_roi_layer[0] = plan.ds_roi_layer;
    pym_cfg.chn_ctrl.ds_roi_en = 1u;

    roi_box_t &roi = pym_cfg.chn_ctrl.ds_roi_info[0];
    roi.start_left = 0u;
    roi.start_top = 0u;
    roi.region_width = plan.region_width;
    roi.region_height = plan.region_height;
    roi.out_width = plan.out_width;
    roi.out_height = plan.out_height;
    roi.wstride_y = plan.wstride_y;
    roi.wstride_uv = plan.wstride_uv;
    roi.vstride = plan.vstride;

    hobot_status ret = hbn_vnode_open(HB_PYM, pym_cfg.hw_id, kPymAutoAllocCtxId, &session->vnode_fd);
    if (ret != 0) {
        if (error_out != nullptr) {
            *error_out = "hbn_vnode_open(HB_PYM) failed with status " + std::to_string(ret);
        }
        return static_cast<int>(ret < 0 ? ret : -EIO);
    }
    session->opened = true;

    ret = hbn_vnode_set_attr(session->vnode_fd, &pym_cfg);
    if (ret != 0) {
        if (error_out != nullptr) {
            *error_out = "hbn_vnode_set_attr(HB_PYM) failed with status " + std::to_string(ret);
        }
        return static_cast<int>(ret < 0 ? ret : -EINVAL);
    }

    ret = hbn_vnode_set_ichn_attr(session->vnode_fd, 0, &pym_cfg);
    if (ret != 0) {
        if (error_out != nullptr) {
            *error_out = "hbn_vnode_set_ichn_attr(HB_PYM) failed with status " + std::to_string(ret);
        }
        return static_cast<int>(ret < 0 ? ret : -EINVAL);
    }

    ret = hbn_vnode_set_ochn_attr(session->vnode_fd, 0, &pym_cfg);
    if (ret != 0) {
        if (error_out != nullptr) {
            *error_out = "hbn_vnode_set_ochn_attr(HB_PYM) failed with status " + std::to_string(ret);
        }
        return static_cast<int>(ret < 0 ? ret : -EINVAL);
    }

    hbn_buf_alloc_attr_t alloc_attr{};
    std::memset(&alloc_attr, 0, sizeof(alloc_attr));
    alloc_attr.buffers_num = pym_cfg.output_buf_num;
    alloc_attr.is_contig = 1u;
    alloc_attr.flags =
        static_cast<int64_t>(HB_MEM_USAGE_CPU_READ_OFTEN) |
        static_cast<int64_t>(HB_MEM_USAGE_CPU_WRITE_OFTEN);
    if (config.output_cached) {
        alloc_attr.flags |= static_cast<int64_t>(HB_MEM_USAGE_CACHED);
    }
    ret = hbn_vnode_set_ochn_buf_attr(session->vnode_fd, 0, &alloc_attr);
    if (ret != 0) {
        if (error_out != nullptr) {
            *error_out = "hbn_vnode_set_ochn_buf_attr(HB_PYM) failed with status " + std::to_string(ret);
        }
        return static_cast<int>(ret < 0 ? ret : -ENOMEM);
    }

    ret = hbn_vnode_start(session->vnode_fd);
    if (ret != 0) {
        if (error_out != nullptr) {
            *error_out = "hbn_vnode_start(HB_PYM) failed with status " + std::to_string(ret);
        }
        return static_cast<int>(ret < 0 ? ret : -EIO);
    }
    session->started = true;
    session->in_width = pym_cfg.chn_ctrl.src_in_width;
    session->in_height = pym_cfg.chn_ctrl.src_in_height;
    session->in_stride_y = in_stride_y;
    session->in_stride_uv = in_stride_uv;
    session->out_width = plan.out_width;
    session->out_height = plan.out_height;
    session->output_buffer_count = alloc_attr.buffers_num;
    session->output_cached = (alloc_attr.flags & HB_MEM_USAGE_CACHED) != 0;

    out_session = std::move(session);
    return 0;
}

void copy_nv12_into_graphic_buf(const Nv12FrameHandle &input, hb_mem_graphic_buf_t &dst) noexcept
{
    const int width = input.width;
    const int height = input.height;
    const int dst_stride = dst.stride;
    const int chroma_h = height / 2;

    uint8_t *dst_y = dst.virt_addr[0];
    uint8_t *dst_uv = dst.virt_addr[1];

    if (input.y_stride == dst_stride) {
        std::memcpy(dst_y,
                    input.y_plane,
                    static_cast<std::size_t>(dst_stride) * static_cast<std::size_t>(height));
    } else {
        for (int row = 0; row < height; ++row) {
            std::memcpy(dst_y + static_cast<std::size_t>(row) * dst_stride,
                        input.y_plane + static_cast<std::size_t>(row) * input.y_stride,
                        static_cast<std::size_t>(width));
        }
    }

    if (input.uv_stride == dst_stride) {
        std::memcpy(dst_uv,
                    input.uv_plane,
                    static_cast<std::size_t>(dst_stride) * static_cast<std::size_t>(chroma_h));
    } else {
        for (int row = 0; row < chroma_h; ++row) {
            std::memcpy(dst_uv + static_cast<std::size_t>(row) * dst_stride,
                        input.uv_plane + static_cast<std::size_t>(row) * input.uv_stride,
                        static_cast<std::size_t>(width));
        }
    }
}

bool can_submit_ion_zero_copy(const Nv12FrameHandle &input, const hb_mem_graphic_buf_t *&out_gbuf) noexcept
{
    if (!input.has_native_buffer(Nv12NativeBufferKind::RDK_HBMEM_GRAPHIC_BUF)) {
        return false;
    }
    const auto *gbuf = static_cast<const hb_mem_graphic_buf_t *>(input.native_buffer);
    if (gbuf == nullptr || gbuf->plane_cnt < 2 || gbuf->share_id[0] <= 0 || gbuf->share_id[1] <= 0) {
        return false;
    }
    if (input.y_stride < input.width || input.y_stride > static_cast<int>(kPymMaxDim) ||
        (input.y_stride % 16) != 0) {
        return false;
    }
    if (input.uv_stride < input.width || input.uv_stride > static_cast<int>(kPymMaxDim) ||
        (input.uv_stride % 16) != 0) {
        return false;
    }

    // Require tightly contiguous Y + UV planes so kernel PYM DMA reads UV at the exact row offset
    // regardless of whether vertical padding existed in the decoder's vstride.
    const uint64_t expected_uv_offset =
        gbuf->offset[0] + static_cast<uint64_t>(input.y_stride) * static_cast<uint64_t>(input.height);
    if (gbuf->is_contig == 0 || gbuf->share_id[0] != gbuf->share_id[1] ||
        gbuf->offset[1] != expected_uv_offset) {
        return false;
    }

    out_gbuf = gbuf;
    return true;
}

} // namespace

struct RdkPymFrameScaler::Impl {
    std::shared_ptr<PymSession> session;
    FeedbackIonBuffer feedback_buf;
    ScalerOpenConfig config{};
    PymLayerPlan plan{};
    uint32_t frame_seq{0};
    bool zero_copy_disabled{false};

    int ensure_feedback_buffer(std::string *error_out)
    {
        const uint32_t req_w = static_cast<uint32_t>(config.input_width);
        const uint32_t req_h = static_cast<uint32_t>(config.input_height);
        const uint32_t req_stride = align_up_16(req_w);

        if (feedback_buf.allocated &&
            feedback_buf.width == req_w &&
            feedback_buf.height == req_h &&
            feedback_buf.stride == req_stride) {
            return 0;
        }

        feedback_buf.reset();
        const int mem_ret = HbMemModuleGuard::acquire(feedback_buf.mem_guard, error_out);
        if (mem_ret != 0) {
            return mem_ret;
        }

        const int64_t alloc_flags =
            static_cast<int64_t>(HB_MEM_USAGE_MAP_INITIALIZED) |
            static_cast<int64_t>(HB_MEM_USAGE_PRIV_HEAP_2_RESERVED) |
            static_cast<int64_t>(HB_MEM_USAGE_CPU_READ_OFTEN) |
            static_cast<int64_t>(HB_MEM_USAGE_CPU_WRITE_OFTEN) |
            static_cast<int64_t>(HB_MEM_USAGE_CACHED) |
            static_cast<int64_t>(HB_MEM_USAGE_GRAPHIC_CONTIGUOUS_BUF);

        const int32_t ret = hb_mem_alloc_graph_buf(
            static_cast<int32_t>(req_w),
            static_cast<int32_t>(req_h),
            MEM_PIX_FMT_NV12,
            alloc_flags,
            static_cast<int32_t>(req_stride),
            static_cast<int32_t>(req_h),
            &feedback_buf.buf);
        if (ret != 0) {
            feedback_buf.mem_guard.release();
            if (error_out != nullptr) {
                *error_out = "hb_mem_alloc_graph_buf() failed for PYM feedback input: " +
                             std::to_string(ret);
            }
            return static_cast<int>(ret);
        }

        feedback_buf.allocated = true;
        feedback_buf.width = req_w;
        feedback_buf.height = req_h;
        feedback_buf.stride = req_stride;
        return 0;
    }

    int ensure_session_strides(uint32_t stride_y, uint32_t stride_uv, std::string *error_out)
    {
        if (session && session->started &&
            session->in_stride_y == stride_y &&
            session->in_stride_uv == stride_uv) {
            return 0;
        }
        std::shared_ptr<PymSession> next_session;
        const int ret = create_pym_session(config, plan, stride_y, stride_uv, next_session, error_out);
        if (ret != 0) {
            return ret;
        }
        session = std::move(next_session);
        return 0;
    }
};

RdkPymFrameScaler::RdkPymFrameScaler()
    : m_impl(std::make_unique<Impl>())
{
}

RdkPymFrameScaler::~RdkPymFrameScaler() noexcept
{
    close();
}

std::string RdkPymFrameScaler::backend_name() const
{
    return "rdk_pym";
}

bool RdkPymFrameScaler::is_available(std::string *reason_out) const noexcept
{
    if (!check_device_rw("/dev/ion", reason_out)) {
        return false;
    }
    if (!check_device_rw("/dev/pym0_src", reason_out)) {
        return false;
    }
    if (!check_device_rw("/dev/pym0_cap", reason_out)) {
        return false;
    }
    return true;
}

bool RdkPymFrameScaler::can_scale(int in_width,
                                  int in_height,
                                  int out_width,
                                  int out_height,
                                  std::string *reason_out) const noexcept
{
    PymLayerPlan plan{};
    return plan_pym_layer(in_width, in_height, out_width, out_height, plan, reason_out);
}

int RdkPymFrameScaler::open(const ScalerOpenConfig &config, std::string *error_out)
{
    close();

    if (const char *error = config.validation_error()) {
        if (error_out != nullptr) {
            *error_out = error;
        }
        return -EINVAL;
    }

    if (!is_available(error_out)) {
        return -EACCES;
    }

    PymLayerPlan plan{};
    if (!plan_pym_layer(config.input_width,
                        config.input_height,
                        config.output_width,
                        config.output_height,
                        plan,
                        error_out)) {
        return -EINVAL;
    }

    const uint32_t default_stride = align_up_16(static_cast<uint32_t>(config.input_width));
    std::shared_ptr<PymSession> new_session;
    const int ret = create_pym_session(
        config, plan, default_stride, default_stride, new_session, error_out);
    if (ret != 0) {
        return ret;
    }

    m_impl->session = std::move(new_session);
    m_impl->config = config;
    m_impl->plan = plan;
    m_impl->frame_seq = 0;
    m_impl->zero_copy_disabled = false;
    return 0;
}

bool RdkPymFrameScaler::is_open() const noexcept
{
    return m_impl && m_impl->session != nullptr && m_impl->session->started;
}

EffectiveScalerConfig RdkPymFrameScaler::effective_config() const
{
    auto effective = IFrameScaler::effective_config();
    if (is_open()) {
        const auto &config = m_impl->config;
        effective.options = ScalerOptions{
            static_cast<int>(m_impl->session->output_buffer_count),
            config.timeout_ms,
            m_impl->session->output_cached,
        };
        effective.input_size = cv::Size(config.input_width, config.input_height);
        effective.output_size = cv::Size(config.output_width, config.output_height);
    }
    return effective;
}

int RdkPymFrameScaler::scale(const Nv12FrameHandle &input,
                             Nv12FrameHandle &output,
                             std::string *error_out)
{
    if (!is_open()) {
        if (error_out != nullptr) {
            *error_out = "RdkPymFrameScaler::scale() called while scaler is closed";
        }
        return -EINVAL;
    }
    if (!input.is_valid()) {
        if (error_out != nullptr) {
            *error_out = "RdkPymFrameScaler::scale() received an invalid NV12 input handle";
        }
        return -EINVAL;
    }
    if (input.width != m_impl->config.input_width || input.height != m_impl->config.input_height) {
        if (error_out != nullptr) {
            *error_out = "RdkPymFrameScaler input dimension mismatch: expected " +
                         std::to_string(m_impl->config.input_width) + "x" +
                         std::to_string(m_impl->config.input_height) + ", got " +
                         std::to_string(input.width) + "x" + std::to_string(input.height);
        }
        return -EINVAL;
    }

    hbn_vnode_image_t in_img{};
    std::memset(&in_img, 0, sizeof(in_img));
    in_img.info.frame_id = ++m_impl->frame_seq;
    in_img.info.timestamps =
        static_cast<uint64_t>(input.pts_us >= 0 ? input.pts_us : 0) * 1000ULL;
    (void)gettimeofday(&in_img.info.tv, nullptr);
    in_img.info.bufferindex = 0;

    bool sent = false;
    const hb_mem_graphic_buf_t *native_gbuf = nullptr;
    if (!m_impl->zero_copy_disabled && can_submit_ion_zero_copy(input, native_gbuf)) {
        const int cfg_ret = m_impl->ensure_session_strides(
            static_cast<uint32_t>(input.y_stride),
            static_cast<uint32_t>(input.uv_stride),
            error_out);
        if (cfg_ret != 0) {
            return cfg_ret;
        }
        in_img.buffer = *native_gbuf;
        hobot_status send_ret = 0;
        {
            std::lock_guard<std::mutex> lock(m_impl->session->mutex);
            send_ret = hbn_vnode_sendframe(m_impl->session->vnode_fd, 0, &in_img);
        }
        if (send_ret == 0) {
            sent = true;
        } else {
            // Fall back cleanly to the reusable feedback ION buffer if the driver rejects the
            // decoder's imported share_id descriptor.
            m_impl->zero_copy_disabled = true;
        }
    }

    if (!sent) {
        const int fb_ret = m_impl->ensure_feedback_buffer(error_out);
        if (fb_ret != 0) {
            return fb_ret;
        }
        const uint32_t fb_stride = static_cast<uint32_t>(m_impl->feedback_buf.buf.stride);
        const int cfg_ret = m_impl->ensure_session_strides(fb_stride, fb_stride, error_out);
        if (cfg_ret != 0) {
            return cfg_ret;
        }

        input.ensure_cpu_readable();
        copy_nv12_into_graphic_buf(input, m_impl->feedback_buf.buf);

        const int32_t flush0 = hb_mem_flush_buf_with_vaddr(
            reinterpret_cast<uint64_t>(m_impl->feedback_buf.buf.virt_addr[0]),
            m_impl->feedback_buf.buf.size[0]);
        const int32_t flush1 = hb_mem_flush_buf_with_vaddr(
            reinterpret_cast<uint64_t>(m_impl->feedback_buf.buf.virt_addr[1]),
            m_impl->feedback_buf.buf.size[1]);
        if (flush0 != 0 || flush1 != 0) {
            if (error_out != nullptr) {
                *error_out = "hb_mem_flush_buf_with_vaddr() failed before HB_PYM feedback sendframe (" +
                             std::to_string(flush0) + ", " + std::to_string(flush1) + ")";
            }
            return -EIO;
        }

        in_img.buffer = m_impl->feedback_buf.buf;
        hobot_status send_ret = 0;
        {
            std::lock_guard<std::mutex> lock(m_impl->session->mutex);
            send_ret = hbn_vnode_sendframe(m_impl->session->vnode_fd, 0, &in_img);
        }
        if (send_ret != 0) {
            if (error_out != nullptr) {
                *error_out = "hbn_vnode_sendframe(HB_PYM) failed with status " +
                             std::to_string(send_ret);
            }
            return static_cast<int>(send_ret < 0 ? send_ret : -EIO);
        }
    }

    auto out_owner = std::make_shared<PymOutputOwner>();
    out_owner->session = m_impl->session;
    std::memset(&out_owner->img_group, 0, sizeof(out_owner->img_group));

    const uint32_t timeout_ms =
        static_cast<uint32_t>(m_impl->config.timeout_ms);
    hobot_status get_ret = 0;
    {
        std::lock_guard<std::mutex> lock(m_impl->session->mutex);
        get_ret = hbn_vnode_getframe_group(
            m_impl->session->vnode_fd, 0, timeout_ms, &out_owner->img_group);
    }
    if (get_ret != 0) {
        // Clear session pointer so ~PymOutputOwner() does not release an unacquired group.
        out_owner->session.reset();
        if (error_out != nullptr) {
            *error_out = "hbn_vnode_getframe_group(HB_PYM) failed with status " +
                         std::to_string(get_ret);
        }
        return static_cast<int>(get_ret < 0 ? get_ret : -ETIMEDOUT);
    }

    const hb_mem_graphic_buf_t &out_gbuf = out_owner->img_group.buf_group.graph_group[0];
    if (out_gbuf.virt_addr[0] == nullptr || out_gbuf.virt_addr[1] == nullptr) {
        if (error_out != nullptr) {
            *error_out = "HB_PYM returned null NV12 output plane pointers";
        }
        return -EIO;
    }

    // Invalidate cached ION output planes before returning so CPU libyuv reads see fresh DMA data.
    if (m_impl->session->output_cached) {
        if (out_gbuf.size[0] > 0u) {
            (void)hb_mem_invalidate_buf_with_vaddr(
                reinterpret_cast<uint64_t>(out_gbuf.virt_addr[0]), out_gbuf.size[0]);
        }
        if (out_gbuf.size[1] > 0u) {
            (void)hb_mem_invalidate_buf_with_vaddr(
                reinterpret_cast<uint64_t>(out_gbuf.virt_addr[1]), out_gbuf.size[1]);
        }
    }

    const int out_stride =
        (out_gbuf.stride > 0) ? out_gbuf.stride : static_cast<int>(m_impl->plan.wstride_y);

    output.reset();
    output.width = m_impl->config.output_width;
    output.height = m_impl->config.output_height;
    output.y_plane = out_gbuf.virt_addr[0];
    output.uv_plane = out_gbuf.virt_addr[1];
    output.y_stride = out_stride;
    output.uv_stride = out_stride;
    output.pts_us = input.pts_us;
    output.source_frame_index = input.source_frame_index;
    output.native_kind = Nv12NativeBufferKind::RDK_HBMEM_GRAPHIC_BUF;
    output.native_buffer = &out_owner->img_group.buf_group.graph_group[0];
    output.dma_fd = out_gbuf.fd[0];
    output.phys_addr = out_gbuf.phys_addr[0];
    output.is_hardware_backed = true;
    output.owner = std::move(out_owner);

    return 0;
}

void RdkPymFrameScaler::close() noexcept
{
    if (!m_impl) {
        return;
    }
    m_impl->session.reset();
    m_impl->feedback_buf.reset();
    m_impl->frame_seq = 0;
    m_impl->zero_copy_disabled = false;
}

} // namespace redoxi_works::video_readers::rdk
