/*
 * SPDX-FileCopyrightText: Copyright OpenBMC Authors
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include "MctpRequester.hpp"

#include <NvidiaGpuMctpVdm.hpp>
#include <sdbusplus/asio/connection.hpp>
#include <sdbusplus/asio/object_server.hpp>

#include <cstdint>
#include <memory>
#include <span>
#include <string>
#include <vector>

struct NvidiaPcieFunction :
    public std::enable_shared_from_this<NvidiaPcieFunction>
{
  public:
    static constexpr gpu::PcieLinkCommands requiredCommandV1 =
        gpu::PcieLinkCommands::QueryScalarGroupTelemetryV1;

    static constexpr gpu::PcieLinkCommands requiredCommandV2 =
        gpu::PcieLinkCommands::QueryScalarGroupTelemetryV2;

    NvidiaPcieFunction(
        std::shared_ptr<sdbusplus::asio::connection>& conn,
        mctp::MctpRequester& mctpRequester, const std::string& pcieDeviceName,
        const std::string& path, uint8_t eid, uint8_t functionNumber,
        sdbusplus::asio::object_server& objectServer,
        gpu::DeviceIdentification deviceType);

    ~NvidiaPcieFunction();

    NvidiaPcieFunction(const NvidiaPcieFunction&) = delete;
    NvidiaPcieFunction& operator=(const NvidiaPcieFunction&) = delete;
    NvidiaPcieFunction(NvidiaPcieFunction&&) = delete;
    NvidiaPcieFunction& operator=(NvidiaPcieFunction&&) = delete;

    void update();

  private:
    static constexpr size_t maxTelemetryValues = 16;
    static constexpr size_t busNumberIndex = 4;

    void processResponse(const std::error_code& ec,
                         std::span<const uint8_t> response);

    void processBusNumberResponse(const std::error_code& ec,
                                  std::span<const uint8_t> response);

    uint8_t eid{};

    std::string path;

    std::shared_ptr<sdbusplus::asio::connection> conn;

    mctp::MctpRequester& mctpRequester;

    sdbusplus::asio::object_server& objectServer;

    gpu::DeviceIdentification deviceType{};

    std::vector<uint8_t> request;

    std::vector<uint8_t> busNumberRequest;

    std::shared_ptr<sdbusplus::asio::dbus_interface> pcieFunctionInterface;
    std::shared_ptr<sdbusplus::asio::dbus_interface> associationInterface;

    std::vector<uint32_t> telemetryValues{maxTelemetryValues};
};
