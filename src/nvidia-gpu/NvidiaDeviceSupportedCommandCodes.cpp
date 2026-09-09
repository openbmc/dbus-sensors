/*
 * SPDX-FileCopyrightText: Copyright OpenBMC Authors
 * SPDX-License-Identifier: Apache-2.0
 */

#include "NvidiaDeviceSupportedCommandCodes.hpp"

#include <NvidiaGpuMctpVdm.hpp>
#include <OcpMctpVdm.hpp>
#include <phosphor-logging/lg2.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <span>
#include <system_error>
#include <utility>

namespace gpu
{

void DeviceSupportedCommandCodes::refresh(std::function<void()> onComplete)
{
    if (outstandingQueries != 0)
    {
        refreshPending = true;
        if (onComplete)
        {
            onPendingRefreshComplete = std::move(onComplete);
        }
        return;
    }

    onRefreshComplete = std::move(onComplete);
    pendingCommands = {};
    outstandingQueries = 1;
    queryFailed = false;

    if (encodeGetSupportedMessageTypesRequest(
            0, getSupportedMessageTypesRequestBuffer) != 0)
    {
        lg2::error("EID {EID}: failed to encode GetSupportedMessageTypes",
                   "EID", eid);
        abandon();
        return;
    }

    mctpRequester.sendRecvMsg(
        eid, getSupportedMessageTypesRequestBuffer,
        [weak{weak_from_this()}, eid{eid}](const std::error_code& ec,
                                           std::span<const uint8_t> response) {
            const auto self = weak.lock();
            if (!self)
            {
                lg2::error(
                    "EID {EID}: DeviceSupportedCommandCodes expired in GetSupportedMessageTypes callback",
                    "EID", eid);
                return;
            }
            self->onMessageTypes(ec, response);
        });
}

void DeviceSupportedCommandCodes::onMessageTypes(
    const std::error_code& ec, std::span<const uint8_t> response)
{
    ocp::accelerator_management::CompletionCode cc{};
    uint16_t reasonCode = 0;
    std::array<uint8_t, supportedListBitfieldSize> bitmap{};

    if (ec ||
        decodeGetSupportedMessageTypesResponse(response, cc, reasonCode,
                                               bitmap) != 0 ||
        cc != ocp::accelerator_management::CompletionCode::SUCCESS)
    {
        lg2::error("EID {EID}: GetSupportedMessageTypes failed", "EID", eid);
        abandon();
        return;
    }

    for (const auto type :
         {MessageType::DEVICE_CAPABILITY_DISCOVERY, MessageType::NETWORK_PORT,
          MessageType::PCIE_LINK, MessageType::PLATFORM_ENVIRONMENTAL})
    {
        const auto bit = static_cast<uint8_t>(type);
        if ((bitmap[bit / 8U] & (1U << (bit % 8U))) != 0)
        {
            queryCommandCodes(type);
        }
    }

    completeQuery();
}

void DeviceSupportedCommandCodes::queryCommandCodes(const MessageType type)
{
    ++outstandingQueries;

    if (encodeGetSupportedCommandCodesRequest(
            0, static_cast<uint8_t>(type),
            getSupportedCommandCodesRequestBuffer) != 0)
    {
        lg2::error("EID {EID}: failed to encode GetSupportedCommandCodes for "
                   "type {TYPE}",
                   "EID", eid, "TYPE", static_cast<int>(type));
        abandon();
        return;
    }

    mctpRequester.sendRecvMsg(
        eid, getSupportedCommandCodesRequestBuffer,
        [type, weak{weak_from_this()}, eid{eid}](
            const std::error_code& ec, std::span<const uint8_t> response) {
            const auto self = weak.lock();
            if (!self)
            {
                lg2::error(
                    "EID {EID}: DeviceSupportedCommandCodes expired in GetSupportedCommandCodes callback",
                    "EID", eid);
                return;
            }
            self->onCommandCodes(type, ec, response);
        });
}

void DeviceSupportedCommandCodes::onCommandCodes(
    const MessageType type, const std::error_code& ec,
    std::span<const uint8_t> response)
{
    ocp::accelerator_management::CompletionCode cc{};
    uint16_t reasonCode = 0;
    std::array<uint8_t, supportedListBitfieldSize> bitmap{};

    if (ec)
    {
        lg2::error("EID {EID}: GetSupportedCommandCodes for type {TYPE} "
                   "failed: MCTP transport error: {ERROR}",
                   "EID", eid, "TYPE", static_cast<int>(type), "ERROR",
                   ec.message());
        abandon();
        return;
    }

    if (const int rc = decodeGetSupportedCommandCodesResponse(
            response, cc, reasonCode, bitmap);
        rc != 0)
    {
        lg2::error("EID {EID}: GetSupportedCommandCodes for type {TYPE} "
                   "failed: decode error rc={RC}",
                   "EID", eid, "TYPE", static_cast<int>(type), "RC", rc);
        abandon();
        return;
    }

    if (cc != ocp::accelerator_management::CompletionCode::SUCCESS)
    {
        lg2::error("EID {EID}: GetSupportedCommandCodes for type {TYPE} "
                   "failed: cc={CC} reasonCode={RSN}",
                   "EID", eid, "TYPE", static_cast<int>(type), "CC",
                   static_cast<int>(cc), "RSN", reasonCode);
        abandon();
        return;
    }

    pendingCommands[static_cast<size_t>(type)] = bitmap;

    completeQuery();
}

void DeviceSupportedCommandCodes::abandon()
{
    queryFailed = true;
    completeQuery();
}

// A partial set would gate off every command of the types that were not
// answered, so the answered types are only committed once every type has been
// read.
void DeviceSupportedCommandCodes::completeQuery()
{
    --outstandingQueries;
    if (outstandingQueries != 0)
    {
        return;
    }

    if (!queryFailed)
    {
        commands = pendingCommands;
        queried = true;
    }

    finish();
}

void DeviceSupportedCommandCodes::finish()
{
    if (onRefreshComplete)
    {
        const auto callback = std::move(onRefreshComplete);
        onRefreshComplete = nullptr;
        callback();
    }

    if (refreshPending)
    {
        refreshPending = false;
        auto pendingCallback = std::move(onPendingRefreshComplete);
        onPendingRefreshComplete = nullptr;
        refresh(std::move(pendingCallback));
    }
}

bool DeviceSupportedCommandCodes::has(MessageType type, uint8_t command) const
{
    if (!queried)
    {
        return true;
    }
    return (commands[static_cast<size_t>(type)][command / 8U] &
            (1U << (command % 8U))) != 0;
}

bool DeviceSupportedCommandCodes::supports(
    DeviceCapabilityDiscoveryCommands command) const
{
    return has(MessageType::DEVICE_CAPABILITY_DISCOVERY,
               static_cast<uint8_t>(command));
}

bool DeviceSupportedCommandCodes::supports(NetworkPortCommands command) const
{
    return has(MessageType::NETWORK_PORT, static_cast<uint8_t>(command));
}

bool DeviceSupportedCommandCodes::supports(PcieLinkCommands command) const
{
    return has(MessageType::PCIE_LINK, static_cast<uint8_t>(command));
}

bool DeviceSupportedCommandCodes::supports(
    PlatformEnvironmentalCommands command) const
{
    return has(MessageType::PLATFORM_ENVIRONMENTAL,
               static_cast<uint8_t>(command));
}

} // namespace gpu
