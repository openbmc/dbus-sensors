/*
 * SPDX-FileCopyrightText: Copyright OpenBMC Authors
 * SPDX-License-Identifier: Apache-2.0
 */

#include "NvidiaPciePortCdrErrors.hpp"

#include "MctpRequester.hpp"
#include "NvidiaPcieInterface.hpp"
#include "NvidiaUtils.hpp"
#include "Utils.hpp"

#include <NvidiaGpuMctpVdm.hpp>
#include <OcpMctpVdm.hpp>
#include <phosphor-logging/lg2.hpp>
#include <sdbusplus/asio/object_server.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <format>
#include <limits>
#include <memory>
#include <span>
#include <string>
#include <system_error>
#include <utility>
#include <vector>

NvidiaPciePortCdrErrors::NvidiaPciePortCdrErrors(
    mctp::MctpRequester& mctpRequester, const std::string& name,
    const std::string& pcieDeviceName, uint8_t eid, gpu::PciePortType portType,
    uint8_t upstreamPortNumber, uint8_t portNumber,
    sdbusplus::asio::object_server& objectServer) :
    mctpRequester(mctpRequester), objectServer(objectServer), eid(eid),
    portType(portType), upstreamPortNumber(upstreamPortNumber),
    portNumber(portNumber),
    lanePathPrefix(std::string(metricPath) +
                   std::format("port_{}_{}/pcie/cdr_error_count/lane_",
                               pcieDeviceName, name)),
    portPath(inventoryPrefix / pcieDeviceName / name)
{
    linkRequest.resize(gpu::queryScalarGroupTelemetryV2RequestSize);
    const int rc = gpu::encodeQueryScalarGroupTelemetryV2Request(
        0, portType, upstreamPortNumber, portNumber,
        gpu::PcieScalarGroupId::LinkSpeedWidth, linkRequest);
    if (rc != 0)
    {
        linkRequest.clear();
        lg2::error(
            "Failed to encode PCIe port link request for CDR errors: rc={RC}, EID={EID}, PortType={PT}, PortNumber={PN}",
            "RC", rc, "EID", eid, "PT", static_cast<uint8_t>(portType), "PN",
            portNumber);
    }
}

NvidiaPciePortCdrErrors::~NvidiaPciePortCdrErrors()
{
    for (auto& [index, lane] : lanes)
    {
        removeLane(lane);
    }
}

void NvidiaPciePortCdrErrors::removeLane(Lane& lane)
{
    objectServer.remove_interface(lane.value);
    objectServer.remove_interface(lane.association);
}

void NvidiaPciePortCdrErrors::removeLanesFrom(size_t newWidth)
{
    for (auto it = lanes.lower_bound(newWidth); it != lanes.end();)
    {
        removeLane(it->second);
        it = lanes.erase(it);
    }
}

void NvidiaPciePortCdrErrors::update()
{
    if (linkRequest.empty())
    {
        return;
    }

    mctpRequester.sendRecvMsg(
        eid, linkRequest,
        [weak{weak_from_this()}](const std::error_code& ec,
                                 std::span<const uint8_t> buffer) {
            std::shared_ptr<NvidiaPciePortCdrErrors> self = weak.lock();
            if (!self)
            {
                lg2::error("Invalid reference to NvidiaPciePortCdrErrors");
                return;
            }
            self->processLinkResponse(ec, buffer);
        });
}

void NvidiaPciePortCdrErrors::processLinkResponse(
    const std::error_code& ec, std::span<const uint8_t> response)
{
    if (ec)
    {
        lg2::error(
            "Error updating PCIe port CDR errors: sending link request failed, rc={RC}, EID={EID}, PortType={PT}, PortNumber={PN}",
            "RC", ec.message(), "EID", eid, "PT",
            static_cast<uint8_t>(portType), "PN", portNumber);
        return;
    }

    ocp::accelerator_management::CompletionCode cc{};
    uint16_t reasonCode = 0;
    size_t numValues = 0;
    const int rc = gpu::decodeQueryScalarGroupTelemetryV2Response(
        response, cc, reasonCode, numValues, values);
    if (rc != 0 || cc != ocp::accelerator_management::CompletionCode::SUCCESS ||
        numValues < 2)
    {
        lg2::error(
            "Error updating PCIe port CDR errors: link decode failed, rc={RC}, cc={CC}, reasonCode={RESC}, EID={EID}, PortType={PT}, PortNumber={PN}",
            "RC", rc, "CC", static_cast<uint8_t>(cc), "RESC", reasonCode, "EID",
            eid, "PT", static_cast<uint8_t>(portType), "PN", portNumber);
        return;
    }

    constexpr uint32_t maxLinkCode = 6;
    const uint32_t speedCode = values[0];
    const uint32_t widthCode = values[1];
    if (speedCode == 0 || speedCode > maxLinkCode || widthCode == 0 ||
        widthCode > maxLinkCode)
    {
        return;
    }

    const size_t newWidth = NvidiaPcieInterface::decodeLinkWidth(widthCode);
    removeLanesFrom(newWidth);
    for (size_t lane = 0; lane < newWidth; ++lane)
    {
        addLane(lane);
        requestLane(static_cast<uint8_t>(speedCode),
                    static_cast<uint8_t>(lane));
    }
}

void NvidiaPciePortCdrErrors::addLane(size_t index)
{
    if (lanes.contains(index))
    {
        return;
    }

    const std::string path = lanePathPrefix + std::to_string(index);

    Lane lane;
    lane.value = objectServer.add_interface(path, metricInterface);
    lane.value->register_property("Unit", metricUnitCount);
    lane.value->register_property("Value",
                                  std::numeric_limits<double>::quiet_NaN());

    std::vector<Association> associations;
    associations.emplace_back("measuring", "measured_by", portPath);
    lane.association = objectServer.add_interface(path, association::interface);
    lane.association->register_property("Associations", associations);

    if (!lane.value->initialize() || !lane.association->initialize())
    {
        lg2::error(
            "Error initializing PCIe lane CDR error interfaces, EID={EID}, PortType={PT}, PortNumber={PN}, Lane={LANE}",
            "EID", eid, "PT", static_cast<uint8_t>(portType), "PN", portNumber,
            "LANE", index);
    }

    lanes.emplace(index, std::move(lane));
}

void NvidiaPciePortCdrErrors::requestLane(uint8_t speedCode, uint8_t lane)
{
    std::array<uint8_t, gpu::queryVectorDataSourcesV2RequestSize> request{};
    const int rc = gpu::encodeQueryVectorDataSourcesV2Request(
        0, portType, upstreamPortNumber, portNumber,
        gpu::PcieVectorGroupId::CdrErrorCounts, speedCode, lane, request);
    if (rc != 0)
    {
        lg2::error(
            "Failed to encode PCIe lane CDR error request: rc={RC}, EID={EID}, PortType={PT}, PortNumber={PN}, Lane={LANE}",
            "RC", rc, "EID", eid, "PT", static_cast<uint8_t>(portType), "PN",
            portNumber, "LANE", lane);
        return;
    }

    mctpRequester.sendRecvMsg(
        eid, request,
        [weak{weak_from_this()},
         lane](const std::error_code& ec, std::span<const uint8_t> buffer) {
            std::shared_ptr<NvidiaPciePortCdrErrors> self = weak.lock();
            if (!self)
            {
                lg2::error("Invalid reference to NvidiaPciePortCdrErrors");
                return;
            }
            self->processLaneResponse(lane, ec, buffer);
        });
}

void NvidiaPciePortCdrErrors::processLaneResponse(
    uint8_t lane, const std::error_code& ec, std::span<const uint8_t> response)
{
    if (ec)
    {
        lg2::error(
            "Error updating PCIe lane CDR errors: sending message failed, rc={RC}, EID={EID}, PortType={PT}, PortNumber={PN}, Lane={LANE}",
            "RC", ec.message(), "EID", eid, "PT",
            static_cast<uint8_t>(portType), "PN", portNumber, "LANE", lane);
        return;
    }

    ocp::accelerator_management::CompletionCode cc{};
    uint16_t reasonCode = 0;
    size_t numValues = 0;
    const int rc = gpu::decodeQueryVectorDataSourcesV2Response(
        response, cc, reasonCode, numValues, values);
    if (rc != 0 || cc != ocp::accelerator_management::CompletionCode::SUCCESS ||
        numValues < 1)
    {
        lg2::error(
            "Error updating PCIe lane CDR errors: decode failed, rc={RC}, cc={CC}, reasonCode={RESC}, EID={EID}, PortType={PT}, PortNumber={PN}, Lane={LANE}",
            "RC", rc, "CC", static_cast<uint8_t>(cc), "RESC", reasonCode, "EID",
            eid, "PT", static_cast<uint8_t>(portType), "PN", portNumber, "LANE",
            lane);
        return;
    }

    auto it = lanes.find(lane);
    if (it == lanes.end())
    {
        return;
    }

    it->second.value->set_property("Value", static_cast<double>(values[0]));
}
