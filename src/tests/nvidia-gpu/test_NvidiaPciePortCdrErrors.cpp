/*
 * SPDX-FileCopyrightText: Copyright OpenBMC Authors
 * SPDX-License-Identifier: Apache-2.0
 */

#include "MctpMockTestBase.hpp"
#include "MessagePackUnpackUtils.hpp"
#include "MockMctpRequester.hpp"
#include "NvidiaGpuMctpVdm.hpp"
#include "NvidiaPciePortCdrErrors.hpp"
#include "OcpMctpVdm.hpp"
#include "TestUtils.hpp"

#include <sdbusplus/exception.hpp>

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <span>
#include <string>
#include <system_error>
#include <vector>

#include <gmock/gmock.h>
#include <gtest/gtest.h>

namespace
{

constexpr uint32_t gen5 = 5;
constexpr uint32_t widthX1 = 1;
constexpr uint32_t widthX2 = 2;

std::vector<uint8_t> buildLinkResponse(uint32_t speed, uint32_t width)
{
    return test_utils::buildPcieScalarTelemetryResponse({speed, width});
}

std::vector<uint8_t> buildLaneResponse(uint32_t value)
{
    std::vector<uint8_t> buf(
        ocp::accelerator_management::commonResponseSize + sizeof(uint32_t));
    PackBuffer pack(buf);
    ocp::accelerator_management::packHeader(
        pack, gpu::nvidiaPciVendorId,
        ocp::accelerator_management::MessageType::RESPONSE, 0,
        static_cast<uint8_t>(gpu::MessageType::PCIE_LINK));
    pack.pack(
        static_cast<uint8_t>(gpu::PcieLinkCommands::QueryVectorDataSourcesV2));
    pack.pack(static_cast<uint8_t>(
        ocp::accelerator_management::CompletionCode::SUCCESS));
    pack.pack(static_cast<uint16_t>(0));
    pack.pack(static_cast<uint16_t>(sizeof(uint32_t)));
    pack.pack(value);
    return buf;
}

class NvidiaPciePortCdrErrorsTest : public MctpMockTestBase
{
  protected:
    static std::shared_ptr<NvidiaPciePortCdrErrors> create(
        const std::string& pcieDeviceName)
    {
        return std::make_shared<NvidiaPciePortCdrErrors>(
            requester(), "Port_0", pcieDeviceName, test_utils::defaultEid,
            gpu::PciePortType::DOWNSTREAM, 0, 0, objects());
    }

    static std::string lanePath(const std::string& pcieDeviceName, size_t lane)
    {
        return "/xyz/openbmc_project/metric/port_" + pcieDeviceName +
               "_Port_0/pcie/cdr_error_count/lane_" + std::to_string(lane);
    }

    static double laneValue(const std::string& pcieDeviceName, size_t lane)
    {
        return getProperty<double>(lanePath(pcieDeviceName, lane),
                                   "xyz.openbmc_project.Metric.Value", "Value");
    }
};

TEST_F(NvidiaPciePortCdrErrorsTest, UpdatePublishesEveryLane)
{
    EXPECT_CALL(mctpMock, sendRecvMsg)
        .WillOnce(mock_mctp::respondWith({}, buildLinkResponse(gen5, widthX2)))
        .WillOnce(mock_mctp::respondWith({}, buildLaneResponse(42)))
        .WillOnce(mock_mctp::respondWith({}, buildLaneResponse(43)));

    const std::string dev = "cdr_publish";
    const std::shared_ptr<NvidiaPciePortCdrErrors> cdr = create(dev);
    cdr->update();

    EXPECT_EQ(laneValue(dev, 0), 42.0);
    EXPECT_EQ(laneValue(dev, 1), 43.0);
    EXPECT_EQ(getProperty<std::string>(
                  lanePath(dev, 0), "xyz.openbmc_project.Metric.Value", "Unit"),
              "xyz.openbmc_project.Metric.Value.Unit.Count");
    EXPECT_THROW(laneValue(dev, 2), sdbusplus::exception_t);
}

TEST_F(NvidiaPciePortCdrErrorsTest, UpdateRequestsEachLaneAtLinkSpeed)
{
    std::vector<std::vector<uint8_t>> laneRequests;
    auto captureLane =
        [&laneRequests](uint8_t /*eid*/, std::span<const uint8_t> reqMsg,
                        auto callback) {
            laneRequests.emplace_back(reqMsg.begin(), reqMsg.end());
            callback(std::error_code{}, buildLaneResponse(0));
        };
    EXPECT_CALL(mctpMock, sendRecvMsg)
        .WillOnce(mock_mctp::respondWith({}, buildLinkResponse(gen5, widthX2)))
        .WillOnce(captureLane)
        .WillOnce(captureLane);

    const std::shared_ptr<NvidiaPciePortCdrErrors> cdr = create("cdr_req");
    cdr->update();

    ASSERT_EQ(laneRequests.size(), 2U);
    for (size_t i = 0; i < laneRequests.size(); ++i)
    {
        const std::vector<uint8_t>& req = laneRequests[i];
        ASSERT_EQ(req.size(), gpu::queryVectorDataSourcesV2RequestSize);
        EXPECT_EQ(req[req.size() - 3],
                  static_cast<uint8_t>(gpu::PcieVectorGroupId::CdrErrorCounts));
        EXPECT_EQ(req[req.size() - 2], gen5);
        EXPECT_EQ(req[req.size() - 1], i);
    }
}

TEST_F(NvidiaPciePortCdrErrorsTest, LaneErrorLeavesValueUnknown)
{
    EXPECT_CALL(mctpMock, sendRecvMsg)
        .WillOnce(mock_mctp::respondWith({}, buildLinkResponse(gen5, widthX1)))
        .WillOnce(mock_mctp::respondWith(
            std::make_error_code(std::errc::timed_out), {}));

    const std::string dev = "cdr_lane_error";
    const std::shared_ptr<NvidiaPciePortCdrErrors> cdr = create(dev);
    cdr->update();

    EXPECT_TRUE(std::isnan(laneValue(dev, 0)));
}

TEST_F(NvidiaPciePortCdrErrorsTest, NarrowerLinkRemovesLanes)
{
    EXPECT_CALL(mctpMock, sendRecvMsg)
        .WillOnce(mock_mctp::respondWith({}, buildLinkResponse(gen5, widthX2)))
        .WillOnce(mock_mctp::respondWith({}, buildLaneResponse(1)))
        .WillOnce(mock_mctp::respondWith({}, buildLaneResponse(2)))
        .WillOnce(mock_mctp::respondWith({}, buildLinkResponse(gen5, widthX1)))
        .WillOnce(mock_mctp::respondWith({}, buildLaneResponse(3)));

    const std::string dev = "cdr_narrow";
    const std::shared_ptr<NvidiaPciePortCdrErrors> cdr = create(dev);
    cdr->update();
    EXPECT_EQ(laneValue(dev, 1), 2.0);

    cdr->update();
    drainPendingAsync();

    EXPECT_EQ(laneValue(dev, 0), 3.0);
    EXPECT_THROW(laneValue(dev, 1), sdbusplus::exception_t);
}

TEST_F(NvidiaPciePortCdrErrorsTest, LinkDownKeepsLanes)
{
    EXPECT_CALL(mctpMock, sendRecvMsg)
        .WillOnce(mock_mctp::respondWith({}, buildLinkResponse(gen5, widthX1)))
        .WillOnce(mock_mctp::respondWith({}, buildLaneResponse(5)))
        .WillOnce(mock_mctp::respondWith({}, buildLinkResponse(gen5, 0)));

    const std::string dev = "cdr_link_down";
    const std::shared_ptr<NvidiaPciePortCdrErrors> cdr = create(dev);
    cdr->update();
    cdr->update();

    EXPECT_EQ(laneValue(dev, 0), 5.0);
}

TEST_F(NvidiaPciePortCdrErrorsTest, InvalidWidthCodeIsIgnored)
{
    constexpr uint32_t invalidWidthCode = 7;
    EXPECT_CALL(mctpMock, sendRecvMsg)
        .WillOnce(mock_mctp::respondWith(
            {}, buildLinkResponse(gen5, invalidWidthCode)));

    const std::string dev = "cdr_bad_width";
    const std::shared_ptr<NvidiaPciePortCdrErrors> cdr = create(dev);
    cdr->update();

    EXPECT_THROW(laneValue(dev, 0), sdbusplus::exception_t);
}

TEST_F(NvidiaPciePortCdrErrorsTest, DestructorRemovesLanes)
{
    EXPECT_CALL(mctpMock, sendRecvMsg)
        .WillOnce(mock_mctp::respondWith({}, buildLinkResponse(gen5, widthX1)))
        .WillOnce(mock_mctp::respondWith({}, buildLaneResponse(5)));

    const std::string dev = "cdr_dtor";
    {
        const std::shared_ptr<NvidiaPciePortCdrErrors> cdr = create(dev);
        cdr->update();
        EXPECT_EQ(laneValue(dev, 0), 5.0);
    }
    drainPendingAsync();

    EXPECT_THROW(laneValue(dev, 0), sdbusplus::exception_t);
}

} // namespace
