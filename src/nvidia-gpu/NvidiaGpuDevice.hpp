/*
 * SPDX-FileCopyrightText: Copyright OpenBMC Authors
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include "Inventory.hpp"
#include "MctpRequester.hpp"
#include "NvidiaDeviceSupportedCommandCodes.hpp"
#include "NvidiaEventReporting.hpp"
#include "NvidiaGpuClockFrequencyMetric.hpp"
#include "NvidiaGpuClockSpeedControl.hpp"
#include "NvidiaGpuMctpVdm.hpp"
#include "NvidiaGpuMemoryClockFrequency.hpp"
#include "NvidiaGpuMemoryDevice.hpp"
#include "NvidiaGpuNvlinkPortHealth.hpp"
#include "NvidiaGpuPowerControl.hpp"
#include "NvidiaGpuPowerSensor.hpp"
#include "NvidiaGpuResetRequired.hpp"
#include "NvidiaGpuTempSensor.hpp"
#include "NvidiaGpuXid.hpp"
#include "NvidiaSensorConfig.hpp"

#include <NvidiaDriverInformation.hpp>
#include <NvidiaGpuEccMode.hpp>
#include <NvidiaGpuEnergySensor.hpp>
#include <NvidiaGpuMemoryCapacityUtilization.hpp>
#include <NvidiaGpuPowerPeakReading.hpp>
#include <NvidiaGpuUtilizationMetrics.hpp>
#include <NvidiaGpuViolationDuration.hpp>
#include <NvidiaGpuVoltageSensor.hpp>
#include <NvidiaLongRunningHandler.hpp>
#include <NvidiaNVLinkPortCharacteristics.hpp>
#include <NvidiaNVLinkPortControl.hpp>
#include <NvidiaNVLinkPortMetrics.hpp>
#include <NvidiaNVLinkPortStatus.hpp>
#include <NvidiaPcieFunction.hpp>
#include <NvidiaPcieInterface.hpp>
#include <NvidiaPciePort.hpp>
#include <NvidiaPciePortMetrics.hpp>
#include <SerialQueue.hpp>
#include <boost/asio/io_context.hpp>
#include <boost/asio/steady_timer.hpp>
#include <sdbusplus/asio/connection.hpp>
#include <sdbusplus/asio/object_server.hpp>
#include <sdbusplus/message/native_types.hpp>

#include <array>
#include <chrono>
#include <cstdint>
#include <memory>
#include <span>
#include <string>
#include <vector>

class GpuDevice : public std::enable_shared_from_this<GpuDevice>
{
  public:
    GpuDevice(const NvidiaMctpVdmConfig& config, const std::string& name,
              const std::shared_ptr<sdbusplus::asio::connection>& conn,
              uint8_t eid, boost::asio::io_context& io,
              mctp::MctpRequester& mctpRequester,
              sdbusplus::asio::object_server& objectServer);

    ~GpuDevice();

    const sdbusplus::object_path& getPath() const
    {
        return path;
    }

    void init();

  private:
    void requeryCapabilities();

    void onSupportedCommandsRefreshed();

    void makeSensors();

    void readPriority();

    void readRoundRobin();

    void readLongRunning();

    void getNvLinkPortCounts();

    void processNvLinkPortCountsResponse(const std::error_code& ec,
                                         std::span<const uint8_t> response);

    void processTLimitThresholds(const std::error_code& ec);

    void getTLimitThresholds();

    uint8_t eid{};

    void getNextThermalParameter();
    void readThermalParameterCallback(const std::error_code& ec,
                                      std::span<const uint8_t> buffer);

    std::chrono::milliseconds sensorPollMs;

    boost::asio::steady_timer waitTimerPriority;

    boost::asio::steady_timer waitTimerRoundRobin;

    boost::asio::steady_timer waitTimerLongRunning;

    mctp::MctpRequester& mctpRequester;

    boost::asio::io_context& io;

    std::shared_ptr<sdbusplus::asio::connection> conn;

    sdbusplus::asio::object_server& objectServer;

    std::shared_ptr<NvidiaGpuTempSensor> tempSensor;
    std::shared_ptr<NvidiaGpuTempSensor> tLimitSensor;
    std::shared_ptr<NvidiaGpuTempSensor> dramTempSensor;
    std::shared_ptr<NvidiaGpuPowerSensor> powerSensor;
    std::shared_ptr<NvidiaGpuPowerPeakReading> peakPower;
    std::shared_ptr<NvidiaGpuEnergySensor> energySensor;
    std::shared_ptr<NvidiaGpuVoltageSensor> voltageSensor;
    std::shared_ptr<NvidiaDriverInformation> driverInfo;
    std::shared_ptr<NvidiaGpuPowerControl> gpuPowerControl;
    std::shared_ptr<sdbusplus::asio::dbus_interface> powerCapInterface;
    std::shared_ptr<sdbusplus::asio::dbus_interface> dramAssociationInterface;
    std::shared_ptr<sdbusplus::asio::dbus_interface> dramItemInterface;
    std::shared_ptr<sdbusplus::asio::dbus_interface> firmwareVersionInterface;
    std::shared_ptr<sdbusplus::asio::dbus_interface>
        firmwareAssociationInterface;

    std::shared_ptr<NvidiaPcieInterface> pcieInterface;
    std::shared_ptr<NvidiaPciePortInfo> pciePort;
    std::shared_ptr<NvidiaPcieFunction> pcieFunction;
    std::vector<std::shared_ptr<NvidiaPciePortMetrics>> pciePortMetrics;
    std::shared_ptr<NvidiaGpuMemoryDevice> memoryDevice;
    std::shared_ptr<NvidiaGpuMemoryClockFrequency> memoryClockFrequency;

    std::array<uint8_t, gpu::queryPortsAvailableRequestSize>
        nvLinkPortCountRequest{};
    // The Connector.Port and association interfaces of every NVLink port, kept
    // so they can be removed from the object server on teardown.
    std::vector<std::shared_ptr<sdbusplus::asio::dbus_interface>>
        nvLinkPortInterfaces;
    std::vector<std::shared_ptr<NvidiaNVLinkPortStatus>> nvLinkPortStatuses;
    std::vector<std::shared_ptr<NvidiaNVLinkPortCharacteristics>>
        nvLinkPortCharacteristics;
    std::vector<std::shared_ptr<NvidiaNVLinkPortMetrics>> nvLinkPortMetrics;
    std::shared_ptr<NvidiaNVLinkPortControl> nvLinkPortControl;

    std::shared_ptr<NvidiaEventReportingConfig> eventReporting;
    std::shared_ptr<SerialQueue> longRunningQueue;
    std::shared_ptr<NvidiaLongRunningResponseHandler> longRunningHandler;
    std::shared_ptr<NvidiaGpuUtilizationMetrics> utilizationMetrics;
    std::shared_ptr<NvidiaGpuViolationDuration> violationDuration;
    std::shared_ptr<NvidiaGpuEccMode> eccMode;
    std::shared_ptr<NvidiaGpuMemoryCapacityUtilization>
        memoryCapacityUtilization;

    std::shared_ptr<NvidiaXidEventHandler> xidEventHandler;

    std::shared_ptr<NvidiaResetRequiredEventHandler> resetRequiredEventHandler;

    std::shared_ptr<NvidiaNvlinkPortHealthEventHandler>
        nvlinkPortHealthEventHandler;

    std::array<uint8_t, gpu::readThermalParametersRequestSize>
        thermalParamReqMsg{};
    std::array<int32_t, 3> thresholds{};
    size_t current_threshold_index{};

    std::string name;

    sdbusplus::object_path path;

    std::shared_ptr<Inventory> inventory;
    bool inventoryStarted{false};

    std::shared_ptr<NvidiaGpuClockFrequencyMetric> clockFrequencyMetric;
    std::shared_ptr<NvidiaGpuClockSpeedControl> gpuClockSpeedControl;

    std::shared_ptr<gpu::DeviceSupportedCommandCodes> supportedCommands;
};
