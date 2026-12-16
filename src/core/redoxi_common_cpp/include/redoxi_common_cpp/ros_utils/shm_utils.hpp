#pragma once

#include <redoxi_public_msgs/msg/shared_memory_token.hpp>

namespace redoxi_works::shm_utils
{
/**
 * @brief Lightweight structural inspection helpers for SharedMemoryToken messages.
 */
struct ShmTokenTraits {
    using TokenMsg_t = redoxi_public_msgs::msg::SharedMemoryToken;

    /**
     * @brief Check if the token carries structurally populated shared-memory fields.
     * @param token The token to check.
     * @return True if service_type, region_key, object identifier, and object_size are populated.
     */
    static bool is_valid(const TokenMsg_t &token)
    {
        // has service name and region key?
        bool is_connectible = !token.region_key.empty() && !token.service_type.empty();

        // has object id or object key?
        bool has_id = token.object_id != token.INVALID_OBJECT_ID || !token.object_key.empty();

        // has object size?
        bool has_size = token.object_size != token.INVALID_OBJECT_SIZE;

        // if all of them are true, the token is valid
        return is_connectible && has_id && has_size;
    }
};
} // namespace redoxi_works::shm_utils
