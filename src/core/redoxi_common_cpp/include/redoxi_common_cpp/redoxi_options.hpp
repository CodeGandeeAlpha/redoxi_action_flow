#pragma once

#include <memory>
#include <optional>
#include <vector>
#include <redoxi_basic_cpp/configs/rdx_transport_config.hpp>
#include <redoxi_common_cpp/visibility_control.h>
#include <redoxi_shared_memory/SharedMemoryTypes.hpp>

#if RDX_ENABLE_INTRA_PROCESS
namespace redoxi_works::inproc
{
struct InProcFrameEntry;
} // namespace redoxi_works::inproc
#endif

#if RDX_ENABLE_INTER_PROCESS
namespace redoxi_works::shared_memory
{
class PosixShmLeaseHandle;
} // namespace redoxi_works::shared_memory
#endif

namespace redoxi_works::options
{

/**
 * @brief Storage options controlling how large frame payloads are encoded into ROS messages.
 */
struct REDOXI_COMMON_CPP_PUBLIC MessageStorageOptions {
    using TimeUnit_t = DefaultTimeUnit_t;
    using ShmPutOptions_t = shared_memory::ShmPutOptions;

    /**
     * @brief Default shared-memory alive duration applied by the default constructor.
     */
    static TimeUnit_t DefaultTimeout;

    /**
     * @brief Construct default message storage options (StorageType::Auto).
     */
    MessageStorageOptions();

    /**
     * @brief Policy selecting how frame pixel buffers are stored in a Frame message.
     */
    enum class StorageType {
        Auto,          //!< Automatically select InProc (when an InProcLeaseScope or lease collector is active), SharedMemory, or RosSerialized.
        RosSerialized, //!< Serialize pixels inline into sensor_msgs::msg::Image raw_image and clear shm_token.
        SharedMemory,  //!< Store pixels in the configured external shared-memory service.
        InProc,        //!< Store pixels in the process-local InProcFrameStore and emit an "inproc" shm_token.
    };

    StorageType storage_type = StorageType::Auto;
    std::optional<ShmPutOptions_t> shm_put_options; //!< External SHM put options (used when storage_type is SharedMemory or Auto with SHM).

#if RDX_ENABLE_INTRA_PROCESS
    /**
     * @brief Optional explicit lease collector for StorageType::InProc outside an active InProcLeaseScope.
     * @details When non-null, FrameMediator::to_frame_msg() appends acquired/created InProcFrameLease
     *          handles into this vector so the caller retains ownership of the stored frame entry.
     */
    std::vector<std::shared_ptr<const inproc::InProcFrameEntry>> *inproc_lease_collector = nullptr;
#endif

#if RDX_ENABLE_INTER_PROCESS
    /**
     * @brief Optional explicit lease collector for POSIX SHM frames outside an active PosixShmLeaseScope.
     * @details When non-null, FrameMediator::to_frame_msg() appends acquired/created PosixShmFrameLease
     *          handles into this vector so the caller retains ownership of the published or passed-through
     *          POSIX shared-memory slot.
     */
    std::vector<std::shared_ptr<const shared_memory::PosixShmLeaseHandle>> *posix_shm_lease_collector = nullptr;
#endif
};

} // namespace redoxi_works::options
