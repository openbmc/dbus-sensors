/*
 * SPDX-FileCopyrightText: Copyright OpenBMC Authors
 * SPDX-License-Identifier: Apache-2.0
 */

#include "NvidiaPciePortMetrics.hpp"

#include "NvidiaUtils.hpp"
#include "Utils.hpp"

#include <bits/basic_string.h>

#include <MctpRequester.hpp>
#include <NvidiaGpuMctpVdm.hpp>
#include <OcpMctpVdm.hpp>
#include <phosphor-logging/lg2.hpp>
#include <sdbusplus/asio/connection.hpp>
#include <sdbusplus/asio/object_server.hpp>
#include <sdbusplus/message/native_types.hpp>

#include <cstddef>
#include <cstdint>
#include <format>
#include <functional>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <system_error>
#include <vector>

using std::string;

NvidiaPciePortMetrics::NvidiaPciePortMetrics(
    std::shared_ptr<sdbusplus::asio::connection>& conn,
    mctp::MctpRequester& mctpRequester, const std::string& name,
    const std::string& pcieDeviceName, const std::string& path, uint8_t eid,
    gpu::PciePortType portType, uint8_t upstreamPortNumber, uint8_t portNumber,
    sdbusplus::asio::object_server& objectServer,
    gpu::PcieScalarGroupId scalarGroupId,
    const std::vector<NvidiaMetricInfo>& metricsInfo,
    gpu::DeviceIdentification deviceType) :
    eid(eid), portType(portType), upstreamPortNumber(upstreamPortNumber),
    portNumber(portNumber), scalarGroupId(scalarGroupId), path(path),
    conn(conn), mctpRequester(mctpRequester), objectServer(objectServer),
    deviceType(deviceType), metricsInfo(metricsInfo)
{
    int rc = 0;
    switch (deviceType)
    {
        case gpu::DeviceIdentification::DEVICE_GPU:
            request.resize(gpu::queryScalarGroupTelemetryV1RequestSize);
            rc = gpu::encodeQueryScalarGroupTelemetryV1Request(
                0, 0, scalarGroupId, request);
            break;
        case gpu::DeviceIdentification::DEVICE_PCIE:
            request.resize(gpu::queryScalarGroupTelemetryV2RequestSize);
            rc = gpu::encodeQueryScalarGroupTelemetryV2Request(
                0, portType, this->upstreamPortNumber, portNumber,
                scalarGroupId, request);
            break;
        default:
            break;
    }
    if (rc != 0)
    {
        request.clear();
        lg2::error(
            "Failed to encode PCIe Port Metrics request: rc={RC}, EID={EID}, PortType={PT}, UpstreamPortNumber={UP}, PortNumber={PN}, ScalarGroup={SG}",
            "RC", rc, "EID", eid, "PT", static_cast<uint8_t>(portType), "UP",
            upstreamPortNumber, "PN", portNumber, "SG",
            static_cast<uint8_t>(scalarGroupId));
    }

    const std::string metricsDbusPathPrefix =
        metricPath + std::format("port_{}_{}", pcieDeviceName, name);

    const sdbusplus::object_path portDbusPath =
        inventoryPrefix / pcieDeviceName / name;

    for (const NvidiaMetricInfo& info : metricsInfo)
    {
        const uint8_t id = info.metricId;
        const char* name = info.metricName;
        const std::string metricsDbusPath = metricsDbusPathPrefix + name;

        metricValueInterfaces[id] =
            objectServer.add_interface(metricsDbusPath, metricInterface);
        metricValueInterfaces[id]->register_property("Unit", info.unit);
        metricValueInterfaces[id]->register_property("Value", 0.0);

        std::vector<Association> associations;
        associations.emplace_back("measuring", "measured_by", portDbusPath);

        metricAssociationInterfaces[id] =
            objectServer.add_interface(metricsDbusPath, association::interface);
        metricAssociationInterfaces[id]->register_property("Associations",
                                                           associations);

        if (!metricValueInterfaces[id]->initialize())
        {
            lg2::error(
                "Error initializing PCIe Port Metric interface, eid={EID}, "
                "portType={PT}, portNumber={PN}, scalarGroup={SG}, metric={MN}",
                "EID", eid, "PT", static_cast<uint8_t>(portType), "PN",
                portNumber, "SG", static_cast<uint8_t>(scalarGroupId), "MN",
                name);
        }

        if (!metricAssociationInterfaces[id]->initialize())
        {
            lg2::error(
                "Error initializing PCIe Port Metric Association interface, eid={EID}, "
                "portType={PT}, portNumber={PN}, scalarGroup={SG}, metric={MN}",
                "EID", eid, "PT", static_cast<uint8_t>(portType), "PN",
                portNumber, "SG", static_cast<uint8_t>(scalarGroupId), "MN",
                name);
        }
    }
}

NvidiaPciePortMetrics::~NvidiaPciePortMetrics()
{
    for (const auto& iface : metricValueInterfaces)
    {
        objectServer.remove_interface(iface);
    }
    for (const auto& iface : metricAssociationInterfaces)
    {
        objectServer.remove_interface(iface);
    }
}

void NvidiaPciePortMetrics::processResponse(
    const std::error_code& sendRecvMsgResult, std::span<const uint8_t> response)
{
    if (sendRecvMsgResult)
    {
        lg2::error(
            "Error updating PCIe Port Metrics: sending message over MCTP failed, "
            "rc={RC}, EID={EID}, PortType={PT}, UpstreamPortNumber={UP}, PortNumber={PN}, ScalarGroup={SG}",
            "RC", sendRecvMsgResult.message(), "EID", eid, "PT",
            static_cast<uint8_t>(portType), "UP", upstreamPortNumber, "PN",
            portNumber, "SG", static_cast<uint8_t>(scalarGroupId));
        return;
    }

    ocp::accelerator_management::CompletionCode cc{};
    uint16_t reasonCode = 0;
    size_t numTelemetryValue = 0;

    int rc = 0;
    switch (deviceType)
    {
        case gpu::DeviceIdentification::DEVICE_GPU:
            rc = gpu::decodeQueryScalarGroupTelemetryV1Response(
                response, cc, reasonCode, numTelemetryValue, telemetryValues);
            break;
        case gpu::DeviceIdentification::DEVICE_PCIE:
            rc = gpu::decodeQueryScalarGroupTelemetryV2Response(
                response, cc, reasonCode, numTelemetryValue, telemetryValues);
            break;
        default:
            return;
    }

    if (rc != 0 || cc != ocp::accelerator_management::CompletionCode::SUCCESS)
    {
        lg2::error(
            "Error updating PCIe Port Errors: decode failed, "
            "rc={RC}, cc={CC}, reasonCode={RESC}, EID={EID}, PortType={PT}, UpstreamPortNumber={UP}, PortNumber={PN}, ScalarGroup={SG}",
            "RC", rc, "CC", static_cast<uint8_t>(cc), "RESC", reasonCode, "EID",
            eid, "PT", static_cast<uint8_t>(portType), "UP", upstreamPortNumber,
            "PN", portNumber, "SG", static_cast<uint8_t>(scalarGroupId));
        return;
    }

    for (const NvidiaMetricInfo& info : metricsInfo)
    {
        if (info.metricId >= numTelemetryValue ||
            (info.highMetricId && *info.highMetricId >= numTelemetryValue))
        {
            continue;
        }

        uint64_t value = telemetryValues[info.metricId];
        if (info.highMetricId)
        {
            value |= static_cast<uint64_t>(telemetryValues[*info.highMetricId])
                     << 32;
        }

        metricValueInterfaces[info.metricId]->set_property(
            "Value", static_cast<double>(value * info.scale));
    }
}

void NvidiaPciePortMetrics::update()
{
    if (request.empty())
    {
        return;
    }

    mctpRequester.sendRecvMsg(
        eid, request,
        [weak{weak_from_this()}](const std::error_code& ec,
                                 std::span<const uint8_t> buffer) {
            std::shared_ptr<NvidiaPciePortMetrics> self = weak.lock();
            if (!self)
            {
                lg2::error("Invalid reference to NvidiaPciePortMetrics");
                return;
            }
            self->processResponse(ec, buffer);
        });
}

std::shared_ptr<NvidiaPciePortMetrics> makeNvidiaPciePortErrors(
    std::shared_ptr<sdbusplus::asio::connection>& conn,
    mctp::MctpRequester& mctpRequester, const std::string& name,
    const std::string& pcieDeviceName, const std::string& path, uint8_t eid,
    gpu::PciePortType portType, uint8_t upstreamPortNumber, uint8_t portNumber,
    sdbusplus::asio::object_server& objectServer,
    gpu::DeviceIdentification deviceType)
{
    return std::make_shared<NvidiaPciePortMetrics>(
        conn, mctpRequester, name, pcieDeviceName, path, eid, portType,
        upstreamPortNumber, portNumber, objectServer,
        gpu::PcieScalarGroupId::AerErrorCounters,
        std::vector<NvidiaMetricInfo>{
            {0, "/pcie/non_fatal_error_count", metricUnitCount},
            {1, "/pcie/fatal_error_count", metricUnitCount},
            {2, "/pcie/unsupported_request_count", metricUnitCount},
            {3, "/pcie/correctable_error_count", metricUnitCount},
        },
        deviceType);
}

std::shared_ptr<NvidiaPciePortMetrics> makeNvidiaPciePortCounters(
    std::shared_ptr<sdbusplus::asio::connection>& conn,
    mctp::MctpRequester& mctpRequester, const std::string& name,
    const std::string& pcieDeviceName, const std::string& path, uint8_t eid,
    gpu::PciePortType portType, uint8_t upstreamPortNumber, uint8_t portNumber,
    sdbusplus::asio::object_server& objectServer,
    gpu::DeviceIdentification deviceType)
{
    std::vector<NvidiaMetricInfo> metricsInfo{
        {1, "/pcie/nak_received_count", metricUnitCount},
        {2, "/pcie/nak_sent_count", metricUnitCount},
        {4, "/pcie/replay_rollover_count", metricUnitCount},
        {6, "/pcie/replay_count", metricUnitCount},
    };
    if (deviceType == gpu::DeviceIdentification::DEVICE_PCIE)
    {
        metricsInfo.push_back(
            {7, "/pcie/dllp_crc_error_count", metricUnitCount});
    }

    return std::make_shared<NvidiaPciePortMetrics>(
        conn, mctpRequester, name, pcieDeviceName, path, eid, portType,
        upstreamPortNumber, portNumber, objectServer,
        gpu::PcieScalarGroupId::DetailedErrorCounters, metricsInfo, deviceType);
}

std::shared_ptr<NvidiaPciePortMetrics> makeNvidiaPciePortRecoveryCounters(
    std::shared_ptr<sdbusplus::asio::connection>& conn,
    mctp::MctpRequester& mctpRequester, const std::string& name,
    const std::string& pcieDeviceName, const std::string& path, uint8_t eid,
    gpu::PciePortType portType, uint8_t upstreamPortNumber, uint8_t portNumber,
    sdbusplus::asio::object_server& objectServer,
    gpu::DeviceIdentification deviceType)
{
    std::vector<NvidiaMetricInfo> metricsInfo{
        {0, "/pcie/l0_to_recovery_count", metricUnitCount},
    };
    if (deviceType == gpu::DeviceIdentification::DEVICE_PCIE)
    {
        metricsInfo.push_back(
            {2, "/pcie/training_sequence_error_count", metricUnitCount});
        metricsInfo.push_back(
            {3, "/pcie/framing_error_count", metricUnitCount});
        metricsInfo.push_back({4, "/pcie/link_down_count", metricUnitCount});
    }

    return std::make_shared<NvidiaPciePortMetrics>(
        conn, mctpRequester, name, pcieDeviceName, path, eid, portType,
        upstreamPortNumber, portNumber, objectServer,
        gpu::PcieScalarGroupId::RecoveryCounter, metricsInfo, deviceType);
}

std::shared_ptr<NvidiaPciePortMetrics> makeNvidiaPciePortTlpCounters(
    std::shared_ptr<sdbusplus::asio::connection>& conn,
    mctp::MctpRequester& mctpRequester, const std::string& name,
    const std::string& pcieDeviceName, const std::string& path, uint8_t eid,
    gpu::PciePortType portType, uint8_t upstreamPortNumber, uint8_t portNumber,
    sdbusplus::asio::object_server& objectServer,
    gpu::DeviceIdentification deviceType)
{
    constexpr uint64_t bytesPerDword = 4;

    return std::make_shared<NvidiaPciePortMetrics>(
        conn, mctpRequester, name, pcieDeviceName, path, eid, portType,
        upstreamPortNumber, portNumber, objectServer,
        gpu::PcieScalarGroupId::OutboundTlpCounters,
        std::vector<NvidiaMetricInfo>{
            {0, "/pcie/outbound_read_tlp_count", metricUnitCount},
            {2, "/pcie/outbound_read_tlp_bytes", metricUnitBytes, 1,
             bytesPerDword},
            {3, "/pcie/outbound_write_tlp_count", metricUnitCount},
            {5, "/pcie/outbound_write_tlp_bytes", metricUnitBytes, 4,
             bytesPerDword},
            {6, "/pcie/outbound_completion_tlp_count", metricUnitCount},
            {7, "/pcie/outbound_completion_tlp_bytes", metricUnitBytes,
             std::nullopt, bytesPerDword},
            {8, "/pcie/tag_unavailability_drops", metricUnitCount},
            {9, "/pcie/completion_credit_exhaustion_drops", metricUnitCount},
            {10, "/pcie/np_credit_exhaustion_drops", metricUnitCount},
            {11, "/pcie/inbound_completion_tlp_count", metricUnitCount},
            {13, "/pcie/inbound_completion_tlp_bytes", metricUnitBytes, 12,
             bytesPerDword},
        },
        deviceType);
}
