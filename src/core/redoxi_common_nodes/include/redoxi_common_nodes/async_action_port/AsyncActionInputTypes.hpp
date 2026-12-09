#pragma once

#include <redoxi_basic_cpp/configs/rdx_transport_config.hpp>
#include <redoxi_common_cpp/redoxi_concepts.hpp>
#include <redoxi_common_nodes/async_action_port/PortServerGoalHandle.hpp>
#include <redoxi_common_nodes/async_action_port/input_port_concepts.hpp>
#include <redoxi_public_msgs/action/process_frame.hpp>
#include <rosidl_runtime_cpp/traits.hpp>
#include <json_struct/json_struct.h>
#include <any>
#include <utility>
#include <vector>
#if RDX_ENABLE_INTER_PROCESS
#include <redoxi_shared_memory/PosixShmManager.hpp>
#endif
namespace redoxi_works
{

namespace input_port_types
{

// using _SampleAction = redoxi_public_msgs::action::ProcessFrame;

//! A data received by action server (the port)
template <RosActionConcept TAction>
struct DefaultReceiveSourceData {
    using ActionType_t = TAction;
    using Goal_t = typename ActionType_t::Goal;
    using GoalHandle_t = PortServerGoalHandle<ActionType_t>;
    using GoalHandlePromise_t = std::promise<std::shared_ptr<GoalHandle_t>>;

    virtual ~DefaultReceiveSourceData() = default;

    //! Get goal uuid
    virtual rclcpp_action::GoalUUID get_goal_uuid() const
    {
        return m_goal_uuid;
    }

    /**
     * @brief Retrieve the transport-agnostic server goal handle using the zero-promise fast path.
     * @details Returns m_ready_goal_handle directly in O(1) when populated (intra-process goals),
     *          otherwise blocks on m_goal_handle_future.get() (ROS 2 DDS goals).
     * @return Shared pointer to the PortServerGoalHandle, or nullptr if unavailable.
     */
    virtual std::shared_ptr<GoalHandle_t> get_goal_handle() const
    {
        if (m_ready_goal_handle) {
            return m_ready_goal_handle;
        }
        if (m_goal_handle_future.valid()) {
            return m_goal_handle_future.get();
        }
        return nullptr;
    }

    /**
     * @brief Get a shared_future resolving to the transport-agnostic server goal handle.
     * @details For DDS goals returns the promise-backed future; for in-process goals with
     *          m_ready_goal_handle set, lazily materializes a pre-satisfied shared_future on demand
     *          without allocating a promise on the hot path.
     * @return Shared future yielding the PortServerGoalHandle.
     */
    virtual std::shared_future<std::shared_ptr<GoalHandle_t>> get_goal_handle_future() const
    {
        if (m_goal_handle_future.valid()) {
            return m_goal_handle_future;
        }
        if (m_ready_goal_handle) {
            std::promise<std::shared_ptr<GoalHandle_t>> ready_promise;
            ready_promise.set_value(m_ready_goal_handle);
            return ready_promise.get_future().share();
        }
        return m_goal_handle_future;
    }

    //! Get goal handle promise
    virtual std::shared_ptr<GoalHandlePromise_t> get_goal_handle_promise()
    {
        return m_goal_handle_promise;
    }

    //! Get goal
    virtual const Goal_t *get_goal() const
    {
        return m_goal.get();
    }

    //! Set goal, using shared_ptr because the goal is owned by the ROS action server
    virtual void set_goal(std::shared_ptr<const Goal_t> goal)
    {
        m_goal = goal;
    }

    //! Set goal uuid
    virtual void set_goal_uuid(rclcpp_action::GoalUUID goal_uuid)
    {
        m_goal_uuid = goal_uuid;
    }

    /**
     * @brief Store an already-constructed PortServerGoalHandle directly without allocating a std::promise.
     * @param goal_handle Ready transport-agnostic server goal handle.
     */
    virtual void set_goal_handle_ready(std::shared_ptr<GoalHandle_t> goal_handle)
    {
        m_ready_goal_handle = std::move(goal_handle);
    }

    //! Set goal handle promise
    virtual void set_goal_handle_promise(std::shared_ptr<GoalHandlePromise_t> goal_handle_promise)
    {
        m_goal_handle_promise = goal_handle_promise;

        // create the future
        m_goal_handle_future = m_goal_handle_promise->get_future();
    }

#if RDX_ENABLE_INTER_PROCESS
    /**
     * @brief Get the adopted POSIX shared-memory frame leases pinned by this received goal.
     * @return Const reference to the vector of pinned PosixShmFrameLease handles.
     */
    virtual const std::vector<shared_memory::PosixShmFrameLease> &get_shm_leases() const
    {
        return m_shm_leases;
    }

    /**
     * @brief Set the adopted POSIX shared-memory frame leases retained by this received goal.
     * @param leases Vector of PosixShmFrameLease handles kept alive until this source data drops.
     */
    virtual void set_shm_leases(std::vector<shared_memory::PosixShmFrameLease> leases)
    {
        m_shm_leases = std::move(leases);
    }

    /**
     * @brief Release all adopted POSIX shared-memory frame leases held by this received goal.
     */
    virtual void clear_shm_leases() noexcept
    {
        m_shm_leases.clear();
    }
#endif

    // any other things that the user wants to store
    std::any auxiliary_data;

  public:
    rclcpp_action::GoalUUID m_goal_uuid{};
    std::shared_ptr<const Goal_t> m_goal;
    std::shared_ptr<GoalHandle_t> m_ready_goal_handle;
    std::shared_ptr<GoalHandlePromise_t> m_goal_handle_promise;
    std::shared_future<std::shared_ptr<GoalHandle_t>> m_goal_handle_future;
#if RDX_ENABLE_INTER_PROCESS
    std::vector<shared_memory::PosixShmFrameLease> m_shm_leases;
#endif
};
static_assert(ReceiveSourceDataConcept<DefaultReceiveSourceData<_SampleAction>>,
              "DefaultReceiveSourceData does not satisfy ReceiveSourceDataConcept");

//! The init config for the action input port
template <TimeDurationConcept TTimeUnit, RosActionConcept TAction>
struct DefaultInitConfig {
    using TimeUnit_t = TTimeUnit;
    using ActionType_t = TAction;
    inline static constexpr int64_t DefaultBufferCapacity = 8;
    inline static constexpr TimeUnit_t DefaultGoalResultExpireTime{std::chrono::milliseconds(1000)};
    virtual ~DefaultInitConfig() = default;

    //! Get number of buffer requests
    //! If the value is not positive, it means the queue is unbounded
    virtual int64_t get_buffer_capacity() const
    {
        return buffer_capacity;
    }

    //! Get the name of the action
    virtual const std::string &get_action_name() const
    {
        return action_name;
    }

    //! Set the buffer capacity
    virtual void set_buffer_capacity(int64_t capacity)
    {
        buffer_capacity = capacity;
    }

    //! Set the action name
    virtual void set_action_name(const std::string &name)
    {
        action_name = name;
    }

    //! Get the goal result expire time
    virtual TimeUnit_t get_goal_result_expire_time() const
    {
        return goal_result_expire_time;
    }

    //! Set the goal result expire time
    virtual void set_goal_result_expire_time(TimeUnit_t expire_time)
    {
        goal_result_expire_time = expire_time;
    }

  protected:
    int64_t buffer_capacity = DefaultBufferCapacity;
    std::string action_name;
    TimeUnit_t goal_result_expire_time = DefaultGoalResultExpireTime;
    std::string _action_goal_type = rosidl_generator_traits::name<typename ActionType_t::Goal>();

  public:
    JS_OBJECT(JS_MEMBER(_action_goal_type),
              JS_MEMBER(buffer_capacity),
              JS_MEMBER(action_name),
              JS_MEMBER(goal_result_expire_time));
};
static_assert(InitConfigConcept<DefaultInitConfig<_SampleTimeUnit, _SampleAction>>);

//! for quick construction of a specification
template <RosActionConcept TAction,
          ActionDataTraitConcept TActionDataTrait,
          TimeDurationConcept TTimeUnit>
struct DefaultAsyncActionInputPortSpec {
    using ActionType_t = TAction;
    using ActionGoal_t = typename ActionType_t::Goal;
    using ActionDataTrait_t = TActionDataTrait;
    using TimeUnit_t = TTimeUnit;

    using ReceiveSourceData_t = DefaultReceiveSourceData<ActionType_t>;
    using InitConfig_t = DefaultInitConfig<TTimeUnit, ActionType_t>;
};
static_assert(AsyncActionInputPortSpecConcept<
              DefaultAsyncActionInputPortSpec<_SampleAction,
                                              RedoxiActionDataTrait<_SampleAction>,
                                              _SampleTimeUnit>>);

} // namespace input_port_types

} // namespace redoxi_works
