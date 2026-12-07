/*
 * SPDX-FileCopyrightText: Copyright OpenBMC Authors
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include "MctpRequester.hpp"

#include <NvidiaGpuMctpVdm.hpp>
#include <sdbusplus/asio/object_server.hpp>
#include <sdbusplus/message/native_types.hpp>

#include <cstddef>
#include <cstdint>
#include <map>
#include <memory>
#include <span>
#include <string>
#include <system_error>
#include <vector>

class NvidiaPciePortCdrErrors :
    public std::enable_shared_from_this<NvidiaPciePortCdrErrors>
{
  public:
    static constexpr gpu::PcieLinkCommands requiredCommand =
        gpu::PcieLinkCommands::QueryVectorDataSourcesV2;

    NvidiaPciePortCdrErrors(
        mctp::MctpRequester& mctpRequester, const std::string& name,
        const std::string& pcieDeviceName, uint8_t eid,
        gpu::PciePortType portType, uint8_t upstreamPortNumber,
        uint8_t portNumber, sdbusplus::asio::object_server& objectServer);

    ~NvidiaPciePortCdrErrors();

    NvidiaPciePortCdrErrors(const NvidiaPciePortCdrErrors&) = delete;
    NvidiaPciePortCdrErrors& operator=(const NvidiaPciePortCdrErrors&) = delete;
    NvidiaPciePortCdrErrors(NvidiaPciePortCdrErrors&&) = delete;
    NvidiaPciePortCdrErrors& operator=(NvidiaPciePortCdrErrors&&) = delete;

    void update();

  private:
    struct Lane
    {
        std::shared_ptr<sdbusplus::asio::dbus_interface> value;
        std::shared_ptr<sdbusplus::asio::dbus_interface> association;
    };

    void processLinkResponse(const std::error_code& ec,
                             std::span<const uint8_t> response);

    void requestLane(uint8_t speedCode, uint8_t lane);

    void processLaneResponse(uint8_t lane, const std::error_code& ec,
                             std::span<const uint8_t> response);

    void addLane(size_t index);

    void removeLanesFrom(size_t newWidth);

    void removeLane(Lane& lane);

    mctp::MctpRequester& mctpRequester;

    sdbusplus::asio::object_server& objectServer;

    uint8_t eid;

    gpu::PciePortType portType;

    uint8_t upstreamPortNumber;

    uint8_t portNumber;

    std::string lanePathPrefix;

    sdbusplus::object_path portPath;

    std::vector<uint8_t> linkRequest;

    std::vector<uint32_t> values;

    std::map<size_t, Lane> lanes;
};
