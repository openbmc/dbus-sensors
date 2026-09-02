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
#include <sdbusplus/message/native_types.hpp>

#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

struct NvidiaSmaLeakSensor :
    public Sensor,
    public std::enable_shared_from_this<NvidiaSmaLeakSensor>
{
  public:
    NvidiaSmaLeakSensor(
        std::shared_ptr<sdbusplus::asio::connection>& conn,
        mctp::MctpRequester& mctpRequester, const std::string& name,
        const std::string& sensorConfiguration, uint8_t eid, uint8_t sensorId,
        sdbusplus::asio::object_server& objectServer,
        std::vector<thresholds::Threshold>&& thresholdData,
        gpu::DeviceIdentification deviceType);

    ~NvidiaSmaLeakSensor() override;

    void checkThresholds() override;

    void update();

    void updateState(uint8_t value);

    // Re-target polling to a new EID after the device is re-enumerated with a
    // different endpoint ID.
    void setEid(uint8_t newEid)
    {
        eid = newEid;
    }

  private:
    void processResponse(const std::error_code& ec,
                         std::span<const uint8_t> buffer);

    void addMonitoringAssociation(
        std::shared_ptr<sdbusplus::asio::dbus_interface>& interface,
        const sdbusplus::object_path& path,
        const sdbusplus::object_path& monitoredPath,
        const std::string& detectorName);

    uint8_t eid{};

    uint8_t sensorId{};

    std::shared_ptr<sdbusplus::asio::connection> conn;

    mctp::MctpRequester& mctpRequester;

    sdbusplus::asio::object_server& objectServer;

    std::array<uint8_t, gpu::getLeakDetectionInfoRequestSize> request{};

    std::shared_ptr<sdbusplus::asio::dbus_interface>
        commonPhysicalContextInterface;

    std::vector<gpu::LeakSensorData> parsedSensors;

    std::shared_ptr<sdbusplus::asio::dbus_interface> leakDetectorInterface;

    std::shared_ptr<sdbusplus::asio::dbus_interface> leakFaultInterface;

    std::shared_ptr<sdbusplus::asio::dbus_interface> leakDetectorAssociation;

    std::shared_ptr<sdbusplus::asio::dbus_interface> leakFaultAssociation;

    enum class LeakState
    {
        Normal,
        Abnormal
    };

    LeakState lastLeakState = LeakState::Normal;

    LeakState lastLeakFault = LeakState::Normal;
};
