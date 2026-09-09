/*
 * SPDX-FileCopyrightText: Copyright OpenBMC Authors
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include "MctpRequester.hpp"

#include <NvidiaGpuMctpVdm.hpp>
#include <sdbusplus/asio/connection.hpp>
#include <sdbusplus/asio/object_server.hpp>

#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <vector>

struct NvidiaPcieInterface :
    public std::enable_shared_from_this<NvidiaPcieInterface>
{
  public:
    static constexpr gpu::PcieLinkCommands requiredCommandV1 =
        gpu::PcieLinkCommands::QueryScalarGroupTelemetryV1;

    static constexpr gpu::PcieLinkCommands requiredCommandV2 =
        gpu::PcieLinkCommands::QueryScalarGroupTelemetryV2;

    NvidiaPcieInterface(
        std::shared_ptr<sdbusplus::asio::connection>& conn,
        mctp::MctpRequester& mctpRequester, const std::string& name,
        const std::string& path, uint8_t eid,
        sdbusplus::asio::object_server& objectServer,
        gpu::DeviceIdentification deviceType,
        const std::optional<std::string>& networkAdapterName = std::nullopt);

    ~NvidiaPcieInterface();

    NvidiaPcieInterface(const NvidiaPcieInterface&) = delete;
    NvidiaPcieInterface& operator=(const NvidiaPcieInterface&) = delete;
    NvidiaPcieInterface(NvidiaPcieInterface&&) = delete;
    NvidiaPcieInterface& operator=(NvidiaPcieInterface&&) = delete;

    void update();

    static size_t decodeLinkWidth(uint32_t value);

  private:
    static constexpr size_t maxTelemetryValues = 64;

    void processResponse(const std::error_code& ec,
                         std::span<const uint8_t> response);

    static std::string mapPcieGeneration(uint32_t value);

    uint8_t eid{};

    std::string path;

    std::shared_ptr<sdbusplus::asio::connection> conn;

    mctp::MctpRequester& mctpRequester;

    sdbusplus::asio::object_server& objectServer;

    std::vector<uint8_t> request;

    gpu::DeviceIdentification deviceType;

    std::shared_ptr<sdbusplus::asio::dbus_interface> pcieDeviceInterface;
    std::shared_ptr<sdbusplus::asio::dbus_interface> switchInterface;
    std::shared_ptr<sdbusplus::asio::dbus_interface> powerStateInterface;
    std::shared_ptr<sdbusplus::asio::dbus_interface> associationInterface;

    std::vector<uint32_t> telemetryValues{maxTelemetryValues};
};
