/*
 * SPDX-FileCopyrightText: Copyright OpenBMC Authors
 * SPDX-License-Identifier: Apache-2.0
 */

#include "NvidiaGpuDevice.hpp"

#include "Thresholds.hpp"
#include "Utils.hpp"

#include <Inventory.hpp>
#include <MctpRequester.hpp>
#include <NvidiaDeviceSupportedCommandCodes.hpp>
#include <NvidiaDriverInformation.hpp>
#include <NvidiaEventReporting.hpp>
#include <NvidiaGpuClockFrequencyMetric.hpp>
#include <NvidiaGpuClockSpeedControl.hpp>
#include <NvidiaGpuEccMode.hpp>
#include <NvidiaGpuEnergySensor.hpp>
#include <NvidiaGpuMctpVdm.hpp>
#include <NvidiaGpuMemoryCapacityUtilization.hpp>
#include <NvidiaGpuMemoryClockFrequency.hpp>
#include <NvidiaGpuMemoryDevice.hpp>
#include <NvidiaGpuNvlinkPortHealth.hpp>
#include <NvidiaGpuPowerControl.hpp>
#include <NvidiaGpuPowerPeakReading.hpp>
#include <NvidiaGpuPowerSensor.hpp>
#include <NvidiaGpuResetRequired.hpp>
#include <NvidiaGpuTempSensor.hpp>
#include <NvidiaGpuUtilizationMetrics.hpp>
#include <NvidiaGpuViolationDuration.hpp>
#include <NvidiaGpuVoltageSensor.hpp>
#include <NvidiaGpuXid.hpp>
#include <NvidiaLongRunningHandler.hpp>
#include <NvidiaNVLinkPortCharacteristics.hpp>
#include <NvidiaNVLinkPortMetrics.hpp>
#include <NvidiaNVLinkPortStatus.hpp>
#include <NvidiaPcieFunction.hpp>
#include <NvidiaPcieInterface.hpp>
#include <NvidiaPciePort.hpp>
#include <NvidiaPciePortMetrics.hpp>
#include <NvidiaSensorConfig.hpp>
#include <NvidiaUtils.hpp>
#include <OcpMctpVdm.hpp>
#include <SerialQueue.hpp>
#include <boost/asio/io_context.hpp>
#include <phosphor-logging/lg2.hpp>
#include <sdbusplus/asio/connection.hpp>
#include <sdbusplus/asio/object_server.hpp>
#include <sdbusplus/message/native_types.hpp>

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <format>
#include <functional>
#include <initializer_list>
#include <limits>
#include <memory>
#include <span>
#include <string>
#include <system_error>
#include <utility>
#include <vector>

static constexpr const char* controlPowerPrefix =
    "/xyz/openbmc_project/control/power/";

static constexpr uint8_t gpuTLimitCriticalThresholdId{1};
static constexpr uint8_t gpuTLimitWarningThresholdId{2};
static constexpr uint8_t gpuTLimitHardshutDownThresholdId{4};

// nota bene: the order has to match the order in processTLimitThresholds
static constexpr auto thresholdIds = std::to_array<uint8_t>(
    {gpuTLimitWarningThresholdId, gpuTLimitCriticalThresholdId,
     gpuTLimitHardshutDownThresholdId});

static constexpr const char* dramIfaceName =
    "xyz.openbmc_project.Inventory.Item.Dimm";
static constexpr const char* powerBoundsIfaceName =
    "xyz.openbmc_project.Inventory.Decorator.PowerBounds";

static constexpr const char* softwareInventoryPath =
    "/xyz/openbmc_project/software/";

GpuDevice::GpuDevice(const GpuDeviceConfig& config,
                     const std::shared_ptr<sdbusplus::asio::connection>& conn,
                     uint8_t eid, boost::asio::io_context& io,
                     mctp::MctpRequester& mctpRequester,
                     sdbusplus::asio::object_server& objectServer) :
    eid(eid), sensorPollMs(std::chrono::milliseconds{config.pollRate}),
    waitTimerPriority(io, std::chrono::steady_clock::duration(0)),
    waitTimerRoundRobin(io, std::chrono::steady_clock::duration(0)),
    waitTimerLongRunning(io, std::chrono::steady_clock::duration(0)),
    mctpRequester(mctpRequester), io(io), conn(conn),
    objectServer(objectServer), name(escapeName(config.name)),
    path(config.path),
    supportedCommands(
        std::make_shared<gpu::DeviceSupportedCommandCodes>(eid, mctpRequester))
{
    const std::string powerControlPath = controlPowerPrefix + this->name;

    powerCapInterface = objectServer.add_interface(
        powerControlPath, "xyz.openbmc_project.Control.Power.Cap");

    powerCapInterface->register_property("MinPowerCapValue", uint32_t{0});
    powerCapInterface->register_property("MaxPowerCapValue",
                                         std::numeric_limits<uint32_t>::max());
    powerCapInterface->register_property("DefaultPowerCap",
                                         std::numeric_limits<uint32_t>::max());

    const sdbusplus::object_path gpuPath = inventoryPrefix / this->name;
    const sdbusplus::object_path dramPath =
        inventoryPrefix / std::format("{}_{}", this->name, dramInventorySuffix);

    powerBoundsInterface =
        objectServer.add_interface(gpuPath, powerBoundsIfaceName);
    powerBoundsInterface->register_property(
        "MinPowerWatts", std::numeric_limits<uint32_t>::max());
    powerBoundsInterface->register_property(
        "MaxPowerWatts", std::numeric_limits<uint32_t>::max());

    if (!powerBoundsInterface->initialize())
    {
        lg2::error(
            "Error initializing PowerBounds interface for {NAME}, eid={EID}",
            "NAME", this->name, "EID", eid);
    }

    std::vector<Association> associations;
    associations.emplace_back("contained_by", "containing", gpuPath);

    dramAssociationInterface =
        objectServer.add_interface(dramPath, association::interface);
    dramAssociationInterface->register_property("Associations", associations);

    if (!dramAssociationInterface->initialize())
    {
        lg2::error(
            "Error initializing DRAM association interface for {NAME}, eid={EID}",
            "NAME", this->name, "EID", eid);
    }

    dramItemInterface = objectServer.add_interface(dramPath, dramIfaceName);
    dramItemInterface->register_property(
        "MemoryType",
        std::string("xyz.openbmc_project.Inventory.Item.Dimm.DeviceType.HBM"));
    dramItemInterface->register_property(
        "ECC", std::string(
                   "xyz.openbmc_project.Inventory.Item.Dimm.Ecc.SingleBitECC"));
    dramItemInterface->register_property("MemorySizeInKB", size_t{0});
    dramItemInterface->register_property("MemoryConfiguredSpeedInMhz",
                                         uint16_t{0});
    dramItemInterface->register_property("AllowedSpeedsMT",
                                         std::vector<uint16_t>(2, 0));

    if (!dramItemInterface->initialize())
    {
        lg2::error(
            "Error initializing DRAM Item.Dimm interface for {NAME}, eid={EID}",
            "NAME", this->name, "EID", eid);
    }

    const std::string firmwarePath =
        std::format("{}{}_Firmware", softwareInventoryPath, this->name);

    firmwareVersionInterface = objectServer.add_interface(
        firmwarePath, "xyz.openbmc_project.Software.Version");
    firmwareVersionInterface->register_property<std::string>("Version", "");
    firmwareVersionInterface->register_property<std::string>(
        "Purpose", "xyz.openbmc_project.Software.Version.VersionPurpose.Other");

    if (!firmwareVersionInterface->initialize())
    {
        lg2::error(
            "Error initializing firmware Version interface for {NAME}, eid={EID}",
            "NAME", this->name, "EID", eid);
    }

    std::vector<Association> firmwareAssociations;
    firmwareAssociations.emplace_back("running", "ran_on", gpuPath);

    firmwareAssociationInterface =
        objectServer.add_interface(firmwarePath, association::interface);
    firmwareAssociationInterface->register_property("Associations",
                                                    firmwareAssociations);

    if (!firmwareAssociationInterface->initialize())
    {
        lg2::error(
            "Error initializing firmware association interface for {NAME}, eid={EID}",
            "NAME", this->name, "EID", eid);
    }
}

GpuDevice::~GpuDevice()
{
    objectServer.remove_interface(powerCapInterface);
    objectServer.remove_interface(dramAssociationInterface);
    objectServer.remove_interface(dramItemInterface);
    objectServer.remove_interface(firmwareVersionInterface);
    objectServer.remove_interface(firmwareAssociationInterface);
    objectServer.remove_interface(powerBoundsInterface);

    for (auto& interface : nvLinkPortInterfaces)
    {
        objectServer.remove_interface(interface);
    }
}

void GpuDevice::init()
{
    inventory = std::make_shared<Inventory>(
        conn, objectServer, name, mctpRequester,
        gpu::DeviceIdentification::DEVICE_GPU, eid, io, powerCapInterface,
        dramItemInterface, firmwareVersionInterface, powerBoundsInterface);

    supportedCommands->refresh([weak{weak_from_this()}, eid{eid}]() {
        const std::shared_ptr<GpuDevice> self = weak.lock();
        if (!self)
        {
            lg2::error("GPU EID {EID} expired before its supported command "
                       "codes were read",
                       "EID", eid);
            return;
        }
        self->onSupportedCommandsRefreshed();
    });
}

void GpuDevice::onSupportedCommandsRefreshed()
{
    if (supportedCommands->supports(Inventory::requiredCommand))
    {
        inventoryStarted = true;
        inventory->init();
    }

    makeSensors();

    eventReporting->init(*supportedCommands);
}

void GpuDevice::requeryCapabilities()
{
    lg2::info("Rediscovery event received for GPU EID {EID}", "EID", eid);

    supportedCommands->refresh([weak{weak_from_this()}, eid{eid}]() {
        const std::shared_ptr<GpuDevice> self = weak.lock();
        if (!self)
        {
            lg2::error("GPU EID {EID} expired before its re-queried supported "
                       "command codes were read",
                       "EID", eid);
            return;
        }
        if (!self->inventoryStarted &&
            self->supportedCommands->supports(Inventory::requiredCommand))
        {
            self->inventoryStarted = true;
            self->inventory->init();
        }
        self->eventReporting->init(*self->supportedCommands);
    });
}

void GpuDevice::makeSensors()
{
    tempSensor = std::make_shared<NvidiaGpuTempSensor>(
        conn, mctpRequester, name + "_TEMP_0", path, eid, gpuTempSensorId,
        objectServer, std::vector<thresholds::Threshold>{},
        gpu::DeviceIdentification::DEVICE_GPU);

    dramTempSensor = std::make_shared<NvidiaGpuTempSensor>(
        conn, mctpRequester, name + "_DRAM_0_TEMP_0", path, eid,
        gpuDramTempSensorId, objectServer,
        std::vector<thresholds::Threshold>{thresholds::Threshold{
            thresholds::Level::CRITICAL, thresholds::Direction::HIGH, 95.0}},
        gpu::DeviceIdentification::DEVICE_GPU);

    powerSensor = std::make_shared<NvidiaGpuPowerSensor>(
        conn, mctpRequester, name + "_Power_0", path, eid, gpuPowerSensorId,
        objectServer, std::vector<thresholds::Threshold>{},
        gpu::DeviceIdentification::DEVICE_GPU);

    peakPower = std::make_shared<NvidiaGpuPowerPeakReading>(
        mctpRequester, name + "_Power_0", eid, gpuPeakPowerSensorId,
        objectServer);

    energySensor = std::make_shared<NvidiaGpuEnergySensor>(
        conn, mctpRequester, name + "_Energy_0", path, eid, gpuEnergySensorId,
        objectServer, std::vector<thresholds::Threshold>{},
        gpu::DeviceIdentification::DEVICE_GPU);

    voltageSensor = std::make_shared<NvidiaGpuVoltageSensor>(
        conn, mctpRequester, name + "_Voltage_0", path, eid, gpuVoltageSensorId,
        objectServer, std::vector<thresholds::Threshold>{},
        gpu::DeviceIdentification::DEVICE_GPU);

    longRunningQueue = std::make_shared<SerialQueue>(io);

    longRunningHandler = std::make_shared<NvidiaLongRunningResponseHandler>(io);

    xidEventHandler = std::make_shared<NvidiaXidEventHandler>(name, conn);

    resetRequiredEventHandler =
        std::make_shared<NvidiaResetRequiredEventHandler>(name, conn);

    nvlinkPortHealthEventHandler =
        std::make_shared<NvidiaNvlinkPortHealthEventHandler>(name, conn);

    eventReporting = std::make_shared<NvidiaEventReportingConfig>(
        eid, mctpRequester,
        std::initializer_list<EventDescriptor>{
            {gpu::MessageType::DEVICE_CAPABILITY_DISCOVERY,
             static_cast<uint8_t>(
                 gpu::DeviceCapabilityDiscoveryEvents::REDISCOVERY),
             [weak{weak_from_this()},
              eid{eid}](const EventInfo&, std::span<const uint8_t>) {
                 const std::shared_ptr<GpuDevice> self = weak.lock();
                 if (!self)
                 {
                     lg2::error("GPU EID {EID} expired before the rediscovery "
                                "event could be handled",
                                "EID", eid);
                     return;
                 }
                 self->requeryCapabilities();
             }},
            {gpu::MessageType::DEVICE_CAPABILITY_DISCOVERY,
             static_cast<uint8_t>(
                 gpu::DeviceCapabilityDiscoveryEvents::LONG_RUNNING_RESPONSE),
             std::bind_front(&NvidiaLongRunningResponseHandler::handler,
                             longRunningHandler)},
            {gpu::MessageType::PLATFORM_ENVIRONMENTAL,
             static_cast<uint8_t>(gpu::PlatformEnvironmentalEvent::XID),
             std::bind_front(&NvidiaXidEventHandler::handleXidEvent,
                             xidEventHandler)},
            {gpu::MessageType::PLATFORM_ENVIRONMENTAL,
             static_cast<uint8_t>(
                 gpu::PlatformEnvironmentalEvent::RESET_REQUIRED),
             std::bind_front(
                 &NvidiaResetRequiredEventHandler::handleResetRequiredEvent,
                 resetRequiredEventHandler)},
            {gpu::MessageType::NETWORK_PORT,
             static_cast<uint8_t>(gpu::NetworkPortEvent::THRESHOLD),
             std::bind_front(&NvidiaNvlinkPortHealthEventHandler::
                                 handleNvlinkPortHealthEvent,
                             nvlinkPortHealthEventHandler)}});

    utilizationMetrics = std::make_shared<NvidiaGpuUtilizationMetrics>(
        mctpRequester, objectServer, name, eid, longRunningQueue,
        longRunningHandler);

    violationDuration = std::make_shared<NvidiaGpuViolationDuration>(
        mctpRequester, objectServer, name, eid, longRunningQueue,
        longRunningHandler);

    eccMode = std::make_shared<NvidiaGpuEccMode>(
        mctpRequester, objectServer, name, eid, longRunningQueue,
        longRunningHandler);

    memoryCapacityUtilization =
        std::make_shared<NvidiaGpuMemoryCapacityUtilization>(
            mctpRequester, objectServer, name, eid, longRunningQueue,
            longRunningHandler, inventory);

    driverInfo = std::make_shared<NvidiaDriverInformation>(
        conn, mctpRequester, name, eid, objectServer, path.parent_path());

    gpuPowerControl = std::make_shared<NvidiaGpuPowerControl>(
        objectServer, name, mctpRequester, eid, io, powerCapInterface,
        inventory, supportedCommands);

    gpuClockSpeedControl = std::make_shared<NvidiaGpuClockSpeedControl>(
        objectServer, name, mctpRequester, eid, io, inventory,
        supportedCommands);

    pcieInterface = std::make_shared<NvidiaPcieInterface>(
        conn, mctpRequester, name, path, eid, objectServer,
        gpu::DeviceIdentification::DEVICE_GPU);

    pciePort = std::make_shared<NvidiaPciePortInfo>(
        conn, mctpRequester, "UP_0", name, path, eid,
        gpu::PciePortType::UPSTREAM, 0, 0, objectServer,
        gpu::DeviceIdentification::DEVICE_GPU);

    pcieFunction = std::make_shared<NvidiaPcieFunction>(
        conn, mctpRequester, name, path, eid, 0, objectServer,
        gpu::DeviceIdentification::DEVICE_GPU);

    pciePortMetrics.emplace_back(makeNvidiaPciePortErrors(
        conn, mctpRequester, "UP_0", name, path, eid,
        gpu::PciePortType::UPSTREAM, 0, 0, objectServer,
        gpu::DeviceIdentification::DEVICE_GPU));

    pciePortMetrics.emplace_back(makeNvidiaPciePortCounters(
        conn, mctpRequester, "UP_0", name, path, eid,
        gpu::PciePortType::UPSTREAM, 0, 0, objectServer,
        gpu::DeviceIdentification::DEVICE_GPU));

    pciePortMetrics.emplace_back(makeNvidiaPciePortL0ToRecoveryCount(
        conn, mctpRequester, "UP_0", name, path, eid,
        gpu::PciePortType::UPSTREAM, 0, 0, objectServer,
        gpu::DeviceIdentification::DEVICE_GPU));

    memoryDevice = std::make_shared<NvidiaGpuMemoryDevice>(
        conn, mctpRequester, name, eid, objectServer);

    memoryClockFrequency = std::make_shared<NvidiaGpuMemoryClockFrequency>(
        mctpRequester, name, eid, dramItemInterface);

    clockFrequencyMetric = std::make_shared<NvidiaGpuClockFrequencyMetric>(
        mctpRequester, name, eid, objectServer);

    getTLimitThresholds();

    if (supportedCommands->supports(
            gpu::NetworkPortCommands::QueryPortsAvailable))
    {
        getNvLinkPortCounts();
    }

    lg2::info("Added GPU {NAME} Sensors with chassis path: {PATH}.", "NAME",
              name, "PATH", path);
    readPriority();
    readRoundRobin();
    readLongRunning();
}

void GpuDevice::getTLimitThresholds()
{
    if (!supportedCommands->supports(
            NvidiaGpuTempSensor::thermalParameterCommand))
    {
        processTLimitThresholds(std::make_error_code(std::errc::not_supported));
        return;
    }

    thresholds = {};
    current_threshold_index = 0;
    getNextThermalParameter();
}

void GpuDevice::readThermalParameterCallback(const std::error_code& ec,
                                             std::span<const uint8_t> buffer)
{
    if (ec)
    {
        lg2::error(
            "Error reading thermal parameter: sending message over MCTP failed, rc={RC}",
            "RC", ec.message());
        processTLimitThresholds(ec);
        return;
    }

    ocp::accelerator_management::CompletionCode cc{};
    uint16_t reasonCode = 0;
    int32_t threshold = 0;

    int rc = gpu::decodeReadThermalParametersResponse(buffer, cc, reasonCode,
                                                      threshold);

    if (rc != 0 || cc != ocp::accelerator_management::CompletionCode::SUCCESS)
    {
        lg2::error(
            "Error reading thermal parameter: decode failed, rc={RC}, cc={CC}, reasonCode={RESC}",
            "RC", rc, "CC", cc, "RESC", reasonCode);
        processTLimitThresholds(
            std::make_error_code(std::errc::protocol_error));
        return;
    }

    thresholds[current_threshold_index] = threshold;

    current_threshold_index++;

    if (current_threshold_index < thresholdIds.size())
    {
        getNextThermalParameter();
        return;
    }
    processTLimitThresholds(std::error_code{});
}

void GpuDevice::getNextThermalParameter()
{
    uint8_t id = thresholdIds[current_threshold_index];
    auto rc =
        gpu::encodeReadThermalParametersRequest(0, id, thermalParamReqMsg);
    if (rc != 0)
    {
        lg2::error(
            "Error reading thermal parameter for eid {EID} and parameter id {PID} : encode failed. rc={RC}",
            "EID", eid, "PID", id, "RC", rc);
        processTLimitThresholds(
            std::make_error_code(static_cast<std::errc>(rc)));
        return;
    }

    mctpRequester.sendRecvMsg(
        eid, thermalParamReqMsg,
        [weak{weak_from_this()}](const std::error_code& ec,
                                 std::span<const uint8_t> buffer) {
            std::shared_ptr<GpuDevice> self = weak.lock();
            if (!self)
            {
                lg2::error("Failed to get lock on GpuDevice");
                return;
            }
            self->readThermalParameterCallback(ec, buffer);
        });
}

void GpuDevice::processTLimitThresholds(const std::error_code& ec)
{
    std::vector<thresholds::Threshold> tLimitThresholds{};
    if (!ec)
    {
        tLimitThresholds = {
            thresholds::Threshold{thresholds::Level::WARNING,
                                  thresholds::Direction::LOW,
                                  static_cast<double>(thresholds[0])},
            thresholds::Threshold{thresholds::Level::CRITICAL,
                                  thresholds::Direction::LOW,
                                  static_cast<double>(thresholds[1])},
            thresholds::Threshold{thresholds::Level::HARDSHUTDOWN,
                                  thresholds::Direction::LOW,
                                  static_cast<double>(thresholds[2])}};
    }

    tLimitSensor = std::make_shared<NvidiaGpuTempSensor>(
        conn, mctpRequester, name + "_TEMP_1", path, eid, gpuTLimitSensorId,
        objectServer, std::move(tLimitThresholds),
        gpu::DeviceIdentification::DEVICE_GPU);
}

void GpuDevice::readPriority()
{
    if (supportedCommands->supports(NvidiaGpuTempSensor::requiredCommand))
    {
        tempSensor->update();
    }
    if (tLimitSensor)
    {
        if (supportedCommands->supports(NvidiaGpuTempSensor::requiredCommand))
        {
            tLimitSensor->update();
        }
    }
    if (supportedCommands->supports(NvidiaGpuTempSensor::requiredCommand))
    {
        dramTempSensor->update();
    }
    if (supportedCommands->supports(NvidiaGpuPowerSensor::requiredCommand))
    {
        powerSensor->update();
    }
    if (supportedCommands->supports(NvidiaGpuEnergySensor::requiredCommand))
    {
        energySensor->update();
    }

    waitTimerPriority.expires_after(std::chrono::milliseconds(sensorPollMs));
    waitTimerPriority.async_wait(
        [weak{weak_from_this()}](const boost::system::error_code& ec) {
            std::shared_ptr<GpuDevice> self = weak.lock();
            if (!self)
            {
                lg2::error("Invalid reference to GpuDevice");
                return;
            }
            if (ec)
            {
                return;
            }
            self->readPriority();
        });
}

void GpuDevice::readRoundRobin()
{
    if (supportedCommands->supports(NvidiaGpuPowerPeakReading::requiredCommand))
    {
        peakPower->update();
    }
    if (supportedCommands->supports(NvidiaGpuVoltageSensor::requiredCommand))
    {
        voltageSensor->update();
    }
    if (supportedCommands->supports(NvidiaDriverInformation::requiredCommand))
    {
        driverInfo->update();
    }
    if (supportedCommands->supports(NvidiaGpuPowerControl::requiredCommand))
    {
        gpuPowerControl->update();
    }
    if (supportedCommands->supports(
            NvidiaGpuClockSpeedControl::requiredCommand))
    {
        gpuClockSpeedControl->update();
    }
    if (supportedCommands->supports(NvidiaPcieInterface::requiredCommandV1))
    {
        pcieInterface->update();
    }
    if (supportedCommands->supports(NvidiaPciePortInfo::requiredCommandV1))
    {
        pciePort->update();
    }
    if (supportedCommands->supports(NvidiaPcieFunction::requiredCommandV1))
    {
        pcieFunction->update();
    }
    if (supportedCommands->supports(NvidiaPciePortMetrics::requiredCommandV1))
    {
        for (auto& metrics : pciePortMetrics)
        {
            metrics->update();
        }
    }
    if (supportedCommands->supports(NvidiaGpuMemoryDevice::requiredCommand))
    {
        memoryDevice->update();
    }
    if (supportedCommands->supports(
            NvidiaGpuMemoryClockFrequency::requiredCommand))
    {
        memoryClockFrequency->update();
    }
    if (supportedCommands->supports(
            NvidiaGpuClockFrequencyMetric::requiredCommand))
    {
        clockFrequencyMetric->update();
    }
    if (supportedCommands->supports(NvidiaNVLinkPortStatus::requiredCommand))
    {
        for (auto& portStatus : nvLinkPortStatuses)
        {
            portStatus->update();
        }
    }
    if (supportedCommands->supports(
            NvidiaNVLinkPortCharacteristics::requiredCommand))
    {
        for (auto& portCharacteristics : nvLinkPortCharacteristics)
        {
            portCharacteristics->update();
        }
    }
    if (supportedCommands->supports(NvidiaNVLinkPortMetrics::requiredCommand))
    {
        for (auto& metrics : nvLinkPortMetrics)
        {
            metrics->update();
        }
    }

    waitTimerRoundRobin.expires_after(roundRobinPollRate);
    waitTimerRoundRobin.async_wait(
        [weak{weak_from_this()}](const boost::system::error_code& ec) {
            std::shared_ptr<GpuDevice> self = weak.lock();
            if (!self)
            {
                lg2::error("Invalid reference to GpuDevice");
                return;
            }
            if (ec)
            {
                return;
            }
            self->readRoundRobin();
        });
}

void GpuDevice::readLongRunning()
{
    if (supportedCommands->supports(
            NvidiaGpuUtilizationMetrics::requiredCommand))
    {
        utilizationMetrics->update();
    }
    if (supportedCommands->supports(
            NvidiaGpuViolationDuration::requiredCommand))
    {
        violationDuration->update();
    }
    if (supportedCommands->supports(NvidiaGpuEccMode::requiredCommand))
    {
        eccMode->update();
    }
    if (supportedCommands->supports(
            NvidiaGpuMemoryCapacityUtilization::requiredCommand))
    {
        memoryCapacityUtilization->update();
    }

    waitTimerLongRunning.expires_after(longRunningPollRate);
    waitTimerLongRunning.async_wait(
        [weak{weak_from_this()}](const boost::system::error_code& ec) {
            std::shared_ptr<GpuDevice> self = weak.lock();
            if (!self)
            {
                lg2::error("Invalid reference to GpuDevice");
                return;
            }
            if (ec)
            {
                return;
            }
            self->readLongRunning();
        });
}

void GpuDevice::getNvLinkPortCounts()
{
    const int rc =
        gpu::encodeQueryPortsAvailableRequest(0, nvLinkPortCountRequest);

    if (rc != 0)
    {
        lg2::error(
            "Error querying NVLink ports available: encode failed, rc={RC}, EID={EID}",
            "RC", rc, "EID", eid);
        return;
    }

    mctpRequester.sendRecvMsg(
        eid, nvLinkPortCountRequest,
        [weak{weak_from_this()}](const std::error_code& ec,
                                 std::span<const uint8_t> buffer) {
            std::shared_ptr<GpuDevice> self = weak.lock();
            if (!self)
            {
                lg2::error("Invalid reference to GpuDevice");
                return;
            }
            self->processNvLinkPortCountsResponse(ec, buffer);
        });
}

namespace
{

// The two interfaces that make up one NVLink port's inventory object. The port
// telemetry classes publish onto the Connector.Port interface, and the GPU
// device removes both when it goes away.
struct NvLinkPortInterfaces
{
    std::shared_ptr<sdbusplus::asio::dbus_interface> port;
    std::shared_ptr<sdbusplus::asio::dbus_interface> association;
};

// Creates the inventory object of one NVLink port under the GPU: its
// Connector.Port interface, seeded with the properties that no telemetry
// command reports, and its association back to the GPU.
NvLinkPortInterfaces makeNvLinkPortObject(
    sdbusplus::asio::object_server& objectServer,
    const sdbusplus::object_path& gpuPath, uint8_t eid, uint8_t portIndex)
{
    const sdbusplus::object_path dbusPath =
        gpuPath / std::format("NVLink_{}", portIndex);

    NvLinkPortInterfaces interfaces;

    interfaces.port = objectServer.add_interface(
        dbusPath, "xyz.openbmc_project.Inventory.Connector.Port");

    interfaces.port->register_property(
        "PortProtocol",
        std::string("xyz.openbmc_project.Inventory.Connector.Port."
                    "PortProtocol.NVLink"));

    interfaces.port->register_property(
        "PortType", std::string("xyz.openbmc_project.Inventory.Connector.Port."
                                "PortType.Bidirectional"));

    interfaces.port->register_property("Speed",
                                       std::numeric_limits<uint64_t>::max());

    interfaces.port->register_property("MaxSpeed",
                                       std::numeric_limits<uint64_t>::max());

    interfaces.port->register_property("Width",
                                       std::numeric_limits<size_t>::max());

    interfaces.port->register_property(
        "LinkStatus",
        std::string("xyz.openbmc_project.Inventory.Connector.Port."
                    "LinkStatus.Unknown"));

    interfaces.port->register_property(
        "LinkState", std::string("xyz.openbmc_project.Inventory.Connector.Port."
                                 "LinkState.Unknown"));

    if (!interfaces.port->initialize())
    {
        lg2::error(
            "Error initializing NVLink Port interface, eid={EID}, portIndex={PI}",
            "EID", eid, "PI", portIndex);
    }

    std::vector<Association> associations;
    associations.emplace_back("connected_to", "connecting", gpuPath);

    interfaces.association =
        objectServer.add_interface(dbusPath, association::interface);
    interfaces.association->register_property("Associations", associations);

    if (!interfaces.association->initialize())
    {
        lg2::error(
            "Error initializing Association interface for NVLink Port, eid={EID}, portIndex={PI}",
            "EID", eid, "PI", portIndex);
    }

    return interfaces;
}

} // namespace

void GpuDevice::processNvLinkPortCountsResponse(
    const std::error_code& ec, std::span<const uint8_t> response)
{
    if (ec)
    {
        lg2::error(
            "Error querying NVLink ports available: sending message over MCTP failed, rc={RC}, EID={EID}",
            "RC", ec.message(), "EID", eid);
        return;
    }

    ocp::accelerator_management::CompletionCode cc{};
    uint16_t reasonCode = 0;
    uint8_t numberNvPorts = 0;

    const int rc = gpu::decodeQueryPortsAvailableResponse(
        response, cc, reasonCode, numberNvPorts);

    if (rc != 0 || cc != ocp::accelerator_management::CompletionCode::SUCCESS)
    {
        lg2::error(
            "Error querying NVLink ports available: decode failed, rc={RC}, cc={CC}, reasonCode={RESC}, EID={EID}",
            "RC", rc, "CC", static_cast<uint8_t>(cc), "RESC", reasonCode, "EID",
            eid);
        return;
    }

    lg2::info("GPU {NAME} with eid {EID} has {NUM} NVLink ports.", "NAME", name,
              "EID", eid, "NUM", numberNvPorts);

    const sdbusplus::object_path gpuPath = inventoryPrefix / name;

    nvLinkPortInterfaces.reserve(static_cast<size_t>(numberNvPorts) * 2);
    nvLinkPortStatuses.reserve(numberNvPorts);
    nvLinkPortCharacteristics.reserve(numberNvPorts);
    nvLinkPortMetrics.reserve(numberNvPorts);

    for (uint8_t i = 0; i < numberNvPorts; ++i)
    {
        const NvLinkPortInterfaces interfaces =
            makeNvLinkPortObject(objectServer, gpuPath, eid, i);

        nvLinkPortInterfaces.emplace_back(interfaces.port);
        nvLinkPortInterfaces.emplace_back(interfaces.association);

        nvLinkPortStatuses.emplace_back(
            std::make_shared<NvidiaNVLinkPortStatus>(mctpRequester, eid, i,
                                                     interfaces.port));

        nvLinkPortCharacteristics.emplace_back(
            std::make_shared<NvidiaNVLinkPortCharacteristics>(
                mctpRequester, eid, i, interfaces.port));

        nvLinkPortMetrics.emplace_back(makeNvidiaNVLinkPortMetrics(
            conn, mctpRequester, name, eid, i, objectServer));
    }
}
