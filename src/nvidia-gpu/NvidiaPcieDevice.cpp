/*
 * SPDX-FileCopyrightText: Copyright OpenBMC Authors
 * SPDX-License-Identifier: Apache-2.0
 */

#include "NvidiaPcieDevice.hpp"

#include "NvidiaDriverInformation.hpp"
#include "NvidiaEthPort.hpp"
#include "NvidiaGpuMctpVdm.hpp"
#include "NvidiaIbPort.hpp"
#include "NvidiaPcieFunction.hpp"
#include "NvidiaPcieInterface.hpp"
#include "NvidiaPciePort.hpp"
#include "NvidiaPciePortMetrics.hpp"
#include "NvidiaSensorConfig.hpp"
#include "NvidiaTransceiver.hpp"
#include "NvidiaTransceiverMetrics.hpp"
#include "NvidiaUtils.hpp"
#include "Utils.hpp"

#include <MctpRequester.hpp>
#include <NvidiaDeviceSupportedCommandCodes.hpp>
#include <OcpMctpVdm.hpp>
#include <boost/asio/io_context.hpp>
#include <phosphor-logging/lg2.hpp>
#include <sdbusplus/asio/connection.hpp>
#include <sdbusplus/asio/object_server.hpp>
#include <sdbusplus/message/native_types.hpp>

#include <array>
#include <chrono>
#include <cstdint>
#include <format>
#include <memory>
#include <span>
#include <string>
#include <system_error>
#include <utility>
#include <vector>

PcieDevice::PcieDevice(
    const NvidiaMctpVdmConfig& config, const PcieDeviceConfigs& pcieConfig,
    const std::shared_ptr<sdbusplus::asio::connection>& conn, uint8_t eid,
    boost::asio::io_context& io, mctp::MctpRequester& mctpRequester,
    sdbusplus::asio::object_server& objectServer) :
    eid(eid), waitTimerRoundRobin(io, std::chrono::steady_clock::duration(0)),
    mctpRequester(mctpRequester), conn(conn), objectServer(objectServer),
    pcieConfig(pcieConfig), name(escapeName(config.name)), path(config.path),
    supportedCommands(
        std::make_shared<gpu::DeviceSupportedCommandCodes>(eid, mctpRequester))
{}

PcieDevice::~PcieDevice()
{
    objectServer.remove_interface(networkAdapterInterface);
    objectServer.remove_interface(networkAdapterAssociationInterface);
    objectServer.remove_interface(locationCodeInterface);
    objectServer.remove_interface(embeddedConnectorInterface);
}

void PcieDevice::init()
{
    supportedCommands->refresh(nullptr);

    sdbusplus::object_path networkAdapterPath =
        inventoryPrefix / (name + "_NIC");

    networkAdapterInterface = objectServer.add_interface(
        networkAdapterPath,
        "xyz.openbmc_project.Inventory.Item.NetworkAdapter");

    std::vector<Association> associations;
    associations.emplace_back("contained_by", "containing", path.parent_path());

    networkAdapterAssociationInterface =
        objectServer.add_interface(networkAdapterPath, association::interface);
    networkAdapterAssociationInterface->register_property(
        "Associations", associations);

    locationCodeInterface = objectServer.add_interface(
        networkAdapterPath,
        "xyz.openbmc_project.Inventory.Decorator.LocationCode");
    locationCodeInterface->register_property("LocationCode", name);

    embeddedConnectorInterface = objectServer.add_interface(
        networkAdapterPath, "xyz.openbmc_project.Inventory.Connector.Embedded");

    if (!networkAdapterInterface->initialize())
    {
        lg2::error(
            "Error initializing network adapter interface for {NAME}, eid={EID}",
            "NAME", name, "EID", eid);
    }

    if (!networkAdapterAssociationInterface->initialize())
    {
        lg2::error(
            "Error initializing Association interface for Network Adapter for {NAME}, eid={EID}",
            "NAME", name, "EID", eid);
    }

    if (!locationCodeInterface->initialize())
    {
        lg2::error(
            "Error initializing LocationCode interface for Network Adapter for {NAME}, eid={EID}",
            "NAME", name, "EID", eid);
    }

    if (!embeddedConnectorInterface->initialize())
    {
        lg2::error(
            "Error initializing Embedded Connector interface for Network Adapter for {NAME}, eid={EID}",
            "NAME", name, "EID", eid);
    }

    driverInfo = std::make_shared<NvidiaDriverInformation>(
        conn, mctpRequester, name + "_NIC", eid, objectServer,
        networkAdapterPath, nvidiaManufacturer);

    getPortTelemetryCapabilities();

    getPciePortCounts();
}

void PcieDevice::discoverNetworkPorts()
{
    for (uint64_t k = 0; k < pcieConfig.networkPortCount; ++k)
    {
        getNetworkPortAddresses(static_cast<uint16_t>(k + 1));
    }
}

void PcieDevice::getPciePortCounts()
{
    const int rc = gpu::encodeListPciePortsRequest(0, getPciePortCountsRequest);

    if (rc != 0)
    {
        lg2::error(
            "Error updating PCIe Port Counts: encode failed, rc={RC}, EID={EID}",
            "RC", rc, "EID", eid);
        return;
    }

    mctpRequester.sendRecvMsg(
        eid, getPciePortCountsRequest,
        [weak{weak_from_this()}](const std::error_code& ec,
                                 std::span<const uint8_t> buffer) {
            std::shared_ptr<PcieDevice> self = weak.lock();
            if (!self)
            {
                lg2::error("Invalid reference to PcieDevice");
                return;
            }
            self->processPciePortCountsResponse(ec, buffer);
        });
}

void PcieDevice::processPciePortCountsResponse(
    const std::error_code& ec, std::span<const uint8_t> response)
{
    if (ec)
    {
        lg2::error(
            "Error processing PCIe Port Counts response: sending message over MCTP failed, rc={RC}, EID={EID}",
            "RC", ec.message(), "EID", eid);
        return;
    }

    ocp::accelerator_management::CompletionCode cc{};
    uint16_t reasonCode = 0;

    const int rc = gpu::decodeListPciePortsResponse(
        response, cc, reasonCode, pcieDeviceInfo.numUpstreamPorts,
        pcieDeviceInfo.numDownstreamPorts);

    if (rc != 0 || cc != ocp::accelerator_management::CompletionCode::SUCCESS)
    {
        lg2::error(
            "Error processing PCIe Port Counts response: decode failed, rc={RC}, cc={CC}, reasonCode={RESC}, EID={EID}",
            "RC", rc, "CC", static_cast<uint8_t>(cc), "RESC", reasonCode, "EID",
            eid);
        return;
    }

    lg2::info("PCIe Device with eid {EID} has {UP} upstream ports.", "EID", eid,
              "UP", pcieDeviceInfo.numUpstreamPorts);

    makeSensors();
}

void PcieDevice::getPortTelemetryCapabilities()
{
    const int rc = gpu::encodeQueryPortTelemetryCapabilitiesRequest(
        0, getPortTelemetryCapabilitiesRequest);

    if (rc != 0)
    {
        lg2::error(
            "Error updating Port Telemetry Capabilities: encode failed, rc={RC}, EID={EID}",
            "RC", rc, "EID", eid);
        discoverNetworkPorts();
        return;
    }

    mctpRequester.sendRecvMsg(
        eid, getPortTelemetryCapabilitiesRequest,
        [eid{this->eid}, weak{weak_from_this()}](
            const std::error_code& ec, std::span<const uint8_t> buffer) {
            std::shared_ptr<PcieDevice> self = weak.lock();
            if (!self)
            {
                lg2::error("Invalid reference to PcieDevice, EID={EID}", "EID",
                           eid);
                return;
            }
            self->processPortTelemetryCapabilitiesResponse(ec, buffer);
        });
}

void PcieDevice::processPortTelemetryCapabilitiesResponse(
    const std::error_code& ec, std::span<const uint8_t> response)
{
    if (ec)
    {
        lg2::error(
            "Error processing Port Telemetry Capabilities response: sending message over MCTP failed, rc={RC}, EID={EID}",
            "RC", ec.message(), "EID", eid);
        discoverNetworkPorts();
        return;
    }

    ocp::accelerator_management::CompletionCode cc{};
    uint16_t reasonCode = 0;
    uint8_t maxGroupId = 0;
    std::array<uint8_t, gpu::supportedListBitfieldSize> supportedGroups{};

    const int rc = gpu::decodeQueryPortTelemetryCapabilitiesResponse(
        response, cc, reasonCode, maxGroupId, supportedGroups);

    const uint8_t group =
        static_cast<uint8_t>(gpu::PortTelemetryGroupId::OpticalModule);

    opticalModuleTelemetrySupported =
        rc == 0 && cc == ocp::accelerator_management::CompletionCode::SUCCESS &&
        group <= maxGroupId &&
        (supportedGroups[group / 8] & (1U << (group % 8))) != 0;

    if (!opticalModuleTelemetrySupported)
    {
        lg2::info(
            "PCIe Device with eid {EID} reports no optical module telemetry: rc={RC}, cc={CC}, reasonCode={RESC}",
            "EID", eid, "RC", rc, "CC", static_cast<uint8_t>(cc), "RESC",
            reasonCode);
    }

    discoverNetworkPorts();
}

void PcieDevice::getNetworkPortAddresses(const uint16_t portNumber)
{
    const int rc = gpu::encodeGetPortNetworkAddressesRequest(
        0, portNumber, getPortNetworkAddressesRequest);

    if (rc != 0)
    {
        lg2::error(
            "Error updating Network Port Addresses: encode failed, rc={RC}, EID={EID}",
            "RC", rc, "EID", eid);
        return;
    }

    mctpRequester.sendRecvMsg(
        eid, getPortNetworkAddressesRequest,
        [portNumber, eid{this->eid}, weak{weak_from_this()}](
            const std::error_code& ec, std::span<const uint8_t> buffer) {
            std::shared_ptr<PcieDevice> self = weak.lock();
            if (!self)
            {
                lg2::error("Invalid reference to PcieDevice, EID={EID}", "EID",
                           eid);
                return;
            }
            self->processGetNetworkPortAddressesResponse(portNumber, ec,
                                                         buffer);
        });
}

void PcieDevice::processGetNetworkPortAddressesResponse(
    const uint16_t portNumber, const std::error_code& ec,
    std::span<const uint8_t> response)
{
    if (ec)
    {
        lg2::error(
            "Error processing Network Port Addresses response: sending message over MCTP failed, rc={RC}, EID={EID}",
            "RC", ec.message(), "EID", eid);
        return;
    }

    ocp::accelerator_management::CompletionCode cc{};
    uint16_t reasonCode = 0;
    gpu::NetworkPortLinkType linkType = gpu::NetworkPortLinkType::UNKNOWN;
    std::vector<std::pair<uint8_t, uint64_t>> addresses;

    const int rc = gpu::decodeGetPortNetworkAddressesResponse(
        response, cc, reasonCode, linkType, addresses);

    if (rc != 0 || cc != ocp::accelerator_management::CompletionCode::SUCCESS)
    {
        lg2::error(
            "Error processing Network Port Addresses response: decode failed, rc={RC}, cc={CC}, reasonCode={RESC}, EID={EID}",
            "RC", rc, "CC", static_cast<uint8_t>(cc), "RESC", reasonCode, "EID",
            eid);
        return;
    }

    const std::string nicDeviceName = name + "_NIC";

    const std::string portName = std::format("Port_{}", portNumber);

    if (linkType == gpu::NetworkPortLinkType::ETHERNET)
    {
        lg2::info(
            "Port {PN} of PCIe Device with eid {EID} is of type Ethernet.",
            "EID", eid, "PN", portNumber);

        ethPortMetrics.emplace_back(std::make_shared<NvidiaEthPortMetrics>(
            conn, mctpRequester, portName, nicDeviceName, path, eid, portNumber,
            objectServer, addresses));
    }
    else if (linkType == gpu::NetworkPortLinkType::INFINIBAND)
    {
        lg2::info(
            "Port {PN} of PCIe Device with eid {EID} is of type InfiniBand.",
            "EID", eid, "PN", portNumber);

        ibPorts.emplace_back(std::make_shared<NvidiaIbPort>(
            portName, nicDeviceName, eid, portNumber, objectServer, addresses));
    }
    else
    {
        return;
    }

    if (opticalModuleTelemetrySupported)
    {
        const sdbusplus::object_path portPath =
            inventoryPrefix / nicDeviceName / portName;
        const sdbusplus::object_path transceiverPath = portPath / "Transceiver";

        transceivers.emplace_back(std::make_shared<NvidiaTransceiver>(
            objectServer, transceiverPath, portPath, eid, portNumber));

        transceiverMetrics.emplace_back(
            std::make_shared<NvidiaTransceiverMetrics>(
                objectServer, mctpRequester, nicDeviceName, portName,
                transceiverPath, eid, portNumber));
    }
}

void PcieDevice::makeSensors()
{
    const std::string pcieDeviceName = name + "_PCIe";

    pcieInterface = std::make_shared<NvidiaPcieInterface>(
        conn, mctpRequester, pcieDeviceName, path, eid, objectServer,
        gpu::DeviceIdentification::DEVICE_PCIE, name);

    pcieFunction = std::make_shared<NvidiaPcieFunction>(
        conn, mctpRequester, pcieDeviceName, path, eid, 0, objectServer,
        gpu::DeviceIdentification::DEVICE_PCIE);

    uint64_t downstreamPortIndex = 0;

    for (uint64_t i = 0; i < pcieDeviceInfo.numUpstreamPorts; ++i)
    {
        const std::string portName = std::format("UP_{}", i);

        pciePorts.emplace_back(std::make_shared<NvidiaPciePortInfo>(
            conn, mctpRequester, portName, pcieDeviceName, path, eid,
            gpu::PciePortType::UPSTREAM, i, 0, objectServer,
            gpu::DeviceIdentification::DEVICE_PCIE));

        pciePortMetrics.emplace_back(makeNvidiaPciePortErrors(
            conn, mctpRequester, portName, pcieDeviceName, path, eid,
            gpu::PciePortType::UPSTREAM, i, 0, objectServer,
            gpu::DeviceIdentification::DEVICE_PCIE));

        pciePortMetrics.emplace_back(makeNvidiaPciePortCounters(
            conn, mctpRequester, portName, pcieDeviceName, path, eid,
            gpu::PciePortType::UPSTREAM, i, 0, objectServer,
            gpu::DeviceIdentification::DEVICE_PCIE));

        pciePortMetrics.emplace_back(makeNvidiaPciePortL0ToRecoveryCount(
            conn, mctpRequester, portName, pcieDeviceName, path, eid,
            gpu::PciePortType::UPSTREAM, i, 0, objectServer,
            gpu::DeviceIdentification::DEVICE_PCIE));

        for (uint64_t j = 0; j < pcieDeviceInfo.numDownstreamPorts[i]; ++j)
        {
            const std::string portName =
                std::format("DOWN_{}", downstreamPortIndex);

            pciePorts.emplace_back(std::make_shared<NvidiaPciePortInfo>(
                conn, mctpRequester, portName, pcieDeviceName, path, eid,
                gpu::PciePortType::DOWNSTREAM, i, downstreamPortIndex,
                objectServer, gpu::DeviceIdentification::DEVICE_PCIE));

            pciePortMetrics.emplace_back(makeNvidiaPciePortErrors(
                conn, mctpRequester, portName, pcieDeviceName, path, eid,
                gpu::PciePortType::DOWNSTREAM, i, downstreamPortIndex,
                objectServer, gpu::DeviceIdentification::DEVICE_PCIE));

            pciePortMetrics.emplace_back(makeNvidiaPciePortCounters(
                conn, mctpRequester, portName, pcieDeviceName, path, eid,
                gpu::PciePortType::DOWNSTREAM, i, downstreamPortIndex,
                objectServer, gpu::DeviceIdentification::DEVICE_PCIE));

            pciePortMetrics.emplace_back(makeNvidiaPciePortL0ToRecoveryCount(
                conn, mctpRequester, portName, pcieDeviceName, path, eid,
                gpu::PciePortType::DOWNSTREAM, i, downstreamPortIndex,
                objectServer, gpu::DeviceIdentification::DEVICE_PCIE));

            ++downstreamPortIndex;
        }
    }

    lg2::info("Added PCIe {NAME} Sensors with chassis path: {PATH}.", "NAME",
              name, "PATH", path);

    readRoundRobin();
}

void PcieDevice::readRoundRobin()
{
    if (supportedCommands->supports(NvidiaDriverInformation::requiredCommand))
    {
        driverInfo->update();
    }

    if (supportedCommands->supports(NvidiaPcieInterface::requiredCommandV2))
    {
        pcieInterface->update();
    }
    if (supportedCommands->supports(NvidiaPcieFunction::requiredCommandV2))
    {
        pcieFunction->update();
    }
    if (supportedCommands->supports(NvidiaPciePortInfo::requiredCommandV2))
    {
        for (auto& port : pciePorts)
        {
            port->update();
        }
    }
    if (supportedCommands->supports(NvidiaPciePortMetrics::requiredCommandV2))
    {
        for (auto& portMetrics : pciePortMetrics)
        {
            portMetrics->update();
        }
    }

    if (supportedCommands->supports(NvidiaEthPortMetrics::requiredCommand))
    {
        for (auto& ethPortMetric : ethPortMetrics)
        {
            ethPortMetric->update();
        }
    }

    if (supportedCommands->supports(NvidiaTransceiverMetrics::requiredCommand))
    {
        for (auto& transceiverMetric : transceiverMetrics)
        {
            transceiverMetric->update();
        }
    }

    waitTimerRoundRobin.expires_after(roundRobinPollRate);
    waitTimerRoundRobin.async_wait(
        [weak{weak_from_this()}](const boost::system::error_code& ec) {
            if (ec)
            {
                return;
            }
            std::shared_ptr<PcieDevice> self = weak.lock();
            if (!self)
            {
                return;
            }
            self->readRoundRobin();
        });
}
