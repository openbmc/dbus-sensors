/*
 * SPDX-FileCopyrightText: Copyright OpenBMC Authors
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include "MctpRequester.hpp"
#include "Thresholds.hpp"
#include "sensor.hpp"

#include <NvidiaGpuMctpVdm.hpp>
#include <sdbusplus/asio/connection.hpp>
#include <sdbusplus/asio/object_server.hpp>

#include <array>
#include <cstdint>
#include <memory>
#include <span>
#include <string>
#include <system_error>
#include <vector>

constexpr uint8_t gpuVoltageSensorId{0};

struct NvidiaGpuVoltageSensor :
    public Sensor,
    public std::enable_shared_from_this<NvidiaGpuVoltageSensor>
{
  public:
    static constexpr gpu::PlatformEnvironmentalCommands requiredCommand =
        gpu::PlatformEnvironmentalCommands::GET_VOLTAGE;

    NvidiaGpuVoltageSensor(
        std::shared_ptr<sdbusplus::asio::connection>& conn,
        mctp::MctpRequester& mctpRequester, const std::string& name,
        const std::string& sensorConfiguration, uint8_t eid, uint8_t sensorId,
        sdbusplus::asio::object_server& objectServer,
        std::vector<thresholds::Threshold>&& thresholdData,
        gpu::DeviceIdentification deviceType);

    ~NvidiaGpuVoltageSensor() override;

    void checkThresholds() override;

    void update();

    // Re-target polling to a new EID after the device is re-enumerated with a
    // different endpoint ID.
    void setEid(uint8_t newEid)
    {
        eid = newEid;
    }

  private:
    void processResponse(const std::error_code& ec,
                         std::span<const uint8_t> buffer);

    uint8_t eid{};

    uint8_t sensorId;

    std::shared_ptr<sdbusplus::asio::connection> conn;

    mctp::MctpRequester& mctpRequester;

    sdbusplus::asio::object_server& objectServer;

    std::array<uint8_t, gpu::getVoltageRequestSize> request{};

    bool requestEncoded{false};

    std::shared_ptr<sdbusplus::asio::dbus_interface>
        commonPhysicalContextInterface;
};
