/*
 * SPDX-FileCopyrightText: Copyright OpenBMC Authors
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include <MctpRequester.hpp>
#include <NvidiaGpuMctpVdm.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <span>
#include <system_error>

namespace gpu
{

class DeviceSupportedCommandCodes :
    public std::enable_shared_from_this<DeviceSupportedCommandCodes>
{
  public:
    DeviceSupportedCommandCodes(uint8_t eid,
                                mctp::MctpRequester& mctpRequester) :
        eid(eid), mctpRequester(mctpRequester)
    {}

    void refresh(std::function<void()> onComplete);

    bool supports(DeviceCapabilityDiscoveryCommands command) const;
    bool supports(NetworkPortCommands command) const;
    bool supports(PcieLinkCommands command) const;
    bool supports(PlatformEnvironmentalCommands command) const;

  private:
    static constexpr size_t maxMessageTypes =
        static_cast<size_t>(MessageType::FIRMWARE) + 1;

    void onMessageTypes(const std::error_code& ec,
                        std::span<const uint8_t> response);
    void queryCommandCodes(MessageType type);
    void onCommandCodes(MessageType type, const std::error_code& ec,
                        std::span<const uint8_t> response);
    void abandon();
    void completeQuery();
    void finish();
    bool has(MessageType type, uint8_t command) const;

    uint8_t eid;
    mctp::MctpRequester& mctpRequester;
    std::function<void()> onRefreshComplete;
    std::function<void()> onPendingRefreshComplete;
    bool refreshPending{false};
    bool queried{false};
    std::array<std::array<uint8_t, supportedListBitfieldSize>, maxMessageTypes>
        commands{};
    std::array<std::array<uint8_t, supportedListBitfieldSize>, maxMessageTypes>
        pendingCommands{};
    size_t outstandingQueries{0};
    bool queryFailed{false};

    std::array<uint8_t, getSupportedMessageTypesRequestSize>
        getSupportedMessageTypesRequestBuffer{};
    std::array<uint8_t, getSupportedCommandCodesRequestSize>
        getSupportedCommandCodesRequestBuffer{};
};

} // namespace gpu
