/*
 * SPDX-FileCopyrightText: Copyright OpenBMC Authors
 * SPDX-License-Identifier: Apache-2.0
 */

#include "MctpMockTestBase.hpp"
#include "MessagePackUnpackUtils.hpp"
#include "MockMctpRequester.hpp"
#include "NvidiaGpuMctpVdm.hpp"
#include "NvidiaPciePortMetrics.hpp"
#include "OcpMctpVdm.hpp"
#include "TestUtils.hpp"

#include <sdbusplus/exception.hpp>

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

constexpr uint8_t defaultPortNumber = 0;
constexpr uint8_t defaultUpstreamPortNumber = 0;

// QueryScalarGroupTelemetryV2 response: CommonResponse(11) + N*uint32_t
// For PCIe port errors (scalar group 2): indices [0..3] map to
// non_fatal_error_count, fatal_error_count, unsupported_request_count,
// correctable_error_count
std::vector<uint8_t> buildMetricsTelemetryResponse(
    const std::vector<uint32_t>& values)
{
    return test_utils::buildPcieScalarTelemetryResponse(values);
}

class NvidiaPciePortMetricsTest : public MctpMockTestBase
{
  protected:
    static std::shared_ptr<NvidiaPciePortMetrics> createPciePortMetrics(
        const std::string& name = "Port_0",
        const std::string& pcieDeviceName = "PCIE_DEV_METRICS",
        uint8_t eid = test_utils::defaultEid)
    {
        const std::string path = "/test/pcie/" + pcieDeviceName;
        return makeNvidiaPciePortErrors(
            bus(), requester(), name, pcieDeviceName, path, eid,
            gpu::PciePortType::DOWNSTREAM, defaultUpstreamPortNumber,
            defaultPortNumber, objects(),
            gpu::DeviceIdentification::DEVICE_PCIE);
    }
};

// Constructor — D-Bus interface creation

TEST_F(NvidiaPciePortMetricsTest, ConstructorCreatesMetricInterfaces)
{
    const std::shared_ptr<NvidiaPciePortMetrics> metrics =
        createPciePortMetrics("Port_0", "pcie_metrics_ctor");
    ASSERT_NE(metrics, nullptr);
}

TEST_F(NvidiaPciePortMetricsTest, ConstructorPublishesMetricUnit)
{
    const std::string pcieDeviceName = "pcie_metrics_unit";
    const std::shared_ptr<NvidiaPciePortMetrics> metrics =
        createPciePortMetrics("Port_0", pcieDeviceName);

    EXPECT_EQ(getProperty<std::string>(
                  "/xyz/openbmc_project/metric/port_" + pcieDeviceName +
                      "_Port_0/pcie/fatal_error_count",
                  "xyz.openbmc_project.Metric.Value", "Unit"),
              "xyz.openbmc_project.Metric.Value.Unit.Count");
}

// Update — successful response updates D-Bus metric values

TEST_F(NvidiaPciePortMetricsTest, UpdateSuccessUpdatesMetricValues)
{
    // non_fatal=10, fatal=2, unsupported=5, correctable=100
    EXPECT_CALL(mctpMock, sendRecvMsg)
        .WillOnce(mock_mctp::respondWith(
            {}, buildMetricsTelemetryResponse({10, 2, 5, 100})));

    const std::string pcieDeviceName = "pcie_metrics_upd";
    const std::shared_ptr<NvidiaPciePortMetrics> metrics =
        createPciePortMetrics("Port_0", pcieDeviceName);
    metrics->update();

    const std::string metricsBase =
        "/xyz/openbmc_project/metric/port_" + pcieDeviceName + "_Port_0";
    EXPECT_EQ(getProperty<double>(metricsBase + "/pcie/non_fatal_error_count",
                                  "xyz.openbmc_project.Metric.Value", "Value"),
              10.0);
    EXPECT_EQ(getProperty<double>(metricsBase + "/pcie/fatal_error_count",
                                  "xyz.openbmc_project.Metric.Value", "Value"),
              2.0);
    EXPECT_EQ(
        getProperty<double>(metricsBase + "/pcie/unsupported_request_count",
                            "xyz.openbmc_project.Metric.Value", "Value"),
        5.0);
    EXPECT_EQ(getProperty<double>(metricsBase + "/pcie/correctable_error_count",
                                  "xyz.openbmc_project.Metric.Value", "Value"),
              100.0);
}

// Update — request encoding verification

TEST_F(NvidiaPciePortMetricsTest, UpdateVerifiesRequestEncoding)
{
    // Copy the request bytes before completing the call: the reqMsg span is
    // a view into caller-owned memory, valid only during the call.
    std::vector<uint8_t> lastRequest;
    const std::vector<uint8_t> response;
    EXPECT_CALL(mctpMock, sendRecvMsg)
        .WillOnce([&](uint8_t /*eid*/, std::span<const uint8_t> reqMsg,
                      auto callback) {
            lastRequest.assign(reqMsg.begin(), reqMsg.end());
            callback(std::error_code{}, response);
        });

    const std::shared_ptr<NvidiaPciePortMetrics> metrics =
        createPciePortMetrics("Port_0", "pcie_metrics_req_enc");
    metrics->update();

    ASSERT_FALSE(lastRequest.empty());

    UnpackBuffer unpack(lastRequest);
    ocp::accelerator_management::MessageType ocpMsgType{};
    uint8_t instanceId = 0;
    uint8_t msgType = 0;
    const int rc = ocp::accelerator_management::unpackHeader(
        unpack, gpu::nvidiaPciVendorId, ocpMsgType, instanceId, msgType);
    EXPECT_EQ(rc, 0);
    EXPECT_EQ(ocpMsgType, ocp::accelerator_management::MessageType::REQUEST);
    EXPECT_EQ(msgType, static_cast<uint8_t>(gpu::MessageType::PCIE_LINK));

    uint8_t command = 0;
    unpack.unpack(command);
    EXPECT_EQ(command, static_cast<uint8_t>(
                           gpu::PcieLinkCommands::QueryScalarGroupTelemetryV2));

    EXPECT_EQ(unpack.getError(), 0);
}

// Update — sends request

TEST_F(NvidiaPciePortMetricsTest, UpdateSendsRequest)
{
    EXPECT_CALL(mctpMock, sendRecvMsg)
        .Times(testing::AtLeast(1))
        .WillRepeatedly(mock_mctp::respondWith({}, {}));

    const std::shared_ptr<NvidiaPciePortMetrics> metrics =
        createPciePortMetrics("Port_0", "pcie_metrics_sends");
    metrics->update();
}

TEST_F(NvidiaPciePortMetricsTest, UpdateRequestContainsCorrectEid)
{
    constexpr uint8_t testEid = 42;
    EXPECT_CALL(mctpMock, sendRecvMsg(testEid, testing::_, testing::_))
        .WillOnce(mock_mctp::respondWith({}, {}));

    const std::shared_ptr<NvidiaPciePortMetrics> metrics =
        createPciePortMetrics("Port_0", "pcie_metrics_eid", testEid);
    metrics->update();
}

// Error handling

TEST_F(NvidiaPciePortMetricsTest, UpdateMctpTransportErrorNoCrash)
{
    EXPECT_CALL(mctpMock, sendRecvMsg)
        .WillOnce(mock_mctp::respondWith(
            std::make_error_code(std::errc::timed_out), {}));

    const std::shared_ptr<NvidiaPciePortMetrics> metrics =
        createPciePortMetrics("Port_0", "pcie_metrics_mctp_err");
    EXPECT_NO_THROW(metrics->update());
}

TEST_F(NvidiaPciePortMetricsTest, UpdateEmptyBufferNoCrash)
{
    EXPECT_CALL(mctpMock, sendRecvMsg).WillOnce(mock_mctp::respondWith({}, {}));

    const std::shared_ptr<NvidiaPciePortMetrics> metrics =
        createPciePortMetrics("Port_0", "pcie_metrics_empty");
    EXPECT_NO_THROW(metrics->update());
}

// Destructor

TEST_F(NvidiaPciePortMetricsTest, DestructorRemovesInterfaces)
{
    const std::string pcieDeviceName = "pcie_metrics_dtor";
    const std::string metricPath =
        "/xyz/openbmc_project/metric/port_" + pcieDeviceName +
        "_Port_0/pcie/fatal_error_count";
    {
        const std::shared_ptr<NvidiaPciePortMetrics> metrics =
            createPciePortMetrics("Port_0", pcieDeviceName);
        ASSERT_NE(metrics, nullptr);
        EXPECT_NO_THROW(getProperty<double>(
            metricPath, "xyz.openbmc_project.Metric.Value", "Value"));
    }
    drainPendingAsync();

    EXPECT_THROW(getProperty<double>(
                     metricPath, "xyz.openbmc_project.Metric.Value", "Value"),
                 sdbusplus::exception_t);
}

class NvidiaPciePortTlpCountersTest : public MctpMockTestBase
{
  protected:
    static std::shared_ptr<NvidiaPciePortMetrics> createCounters(
        const std::string& pcieDeviceName)
    {
        return makeNvidiaPciePortTlpCounters(
            bus(), requester(), "Port_0", pcieDeviceName,
            "/test/pcie/" + pcieDeviceName, test_utils::defaultEid,
            gpu::PciePortType::DOWNSTREAM, defaultUpstreamPortNumber,
            defaultPortNumber, objects(),
            gpu::DeviceIdentification::DEVICE_PCIE);
    }

    static double metricValue(const std::string& pcieDeviceName,
                              const std::string& metric)
    {
        return getProperty<double>(
            "/xyz/openbmc_project/metric/port_" + pcieDeviceName +
                "_Port_0/pcie/" + metric,
            "xyz.openbmc_project.Metric.Value", "Value");
    }

    static std::string metricUnit(const std::string& pcieDeviceName,
                                  const std::string& metric)
    {
        return getProperty<std::string>(
            "/xyz/openbmc_project/metric/port_" + pcieDeviceName +
                "_Port_0/pcie/" + metric,
            "xyz.openbmc_project.Metric.Value", "Unit");
    }
};

TEST_F(NvidiaPciePortTlpCountersTest, UpdatePublishesCounters)
{
    EXPECT_CALL(mctpMock, sendRecvMsg)
        .WillOnce(mock_mctp::respondWith(
            {}, buildMetricsTelemetryResponse(
                    {100, 1, 2, 300, 0, 5, 700, 8, 9, 10, 11})));

    const std::string dev = "pcie_tlp_upd";
    const std::shared_ptr<NvidiaPciePortMetrics> metrics = createCounters(dev);
    metrics->update();

    EXPECT_EQ(metricValue(dev, "outbound_read_tlp_count"), 100.0);
    EXPECT_EQ(metricValue(dev, "outbound_read_tlp_bytes"),
              static_cast<double>(((uint64_t{1} << 32) | 2) * 4));
    EXPECT_EQ(metricValue(dev, "outbound_write_tlp_count"), 300.0);
    EXPECT_EQ(metricValue(dev, "outbound_write_tlp_bytes"), 20.0);
    EXPECT_EQ(metricValue(dev, "outbound_completion_tlp_count"), 700.0);
    EXPECT_EQ(metricValue(dev, "outbound_completion_tlp_bytes"), 32.0);
    EXPECT_EQ(metricValue(dev, "tag_unavailability_drops"), 9.0);
    EXPECT_EQ(metricValue(dev, "completion_credit_exhaustion_drops"), 10.0);
    EXPECT_EQ(metricValue(dev, "np_credit_exhaustion_drops"), 11.0);
}

TEST_F(NvidiaPciePortTlpCountersTest, UpdatePublishesInboundCounters)
{
    EXPECT_CALL(mctpMock, sendRecvMsg)
        .WillOnce(mock_mctp::respondWith(
            {}, buildMetricsTelemetryResponse(
                    {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 500, 1, 3})));

    const std::string dev = "pcie_tlp_inbound";
    const std::shared_ptr<NvidiaPciePortMetrics> metrics = createCounters(dev);
    metrics->update();

    EXPECT_EQ(metricValue(dev, "inbound_completion_tlp_count"), 500.0);
    EXPECT_EQ(metricValue(dev, "inbound_completion_tlp_bytes"),
              static_cast<double>(((uint64_t{1} << 32) | 3) * 4));
    EXPECT_EQ(metricUnit(dev, "inbound_completion_tlp_bytes"),
              "xyz.openbmc_project.Metric.Value.Unit.Bytes");
}

TEST_F(NvidiaPciePortTlpCountersTest, ConstructorPublishesUnits)
{
    const std::string dev = "pcie_tlp_unit";
    const std::shared_ptr<NvidiaPciePortMetrics> metrics = createCounters(dev);

    EXPECT_EQ(metricUnit(dev, "outbound_read_tlp_bytes"),
              "xyz.openbmc_project.Metric.Value.Unit.Bytes");
    EXPECT_EQ(metricUnit(dev, "outbound_read_tlp_count"),
              "xyz.openbmc_project.Metric.Value.Unit.Count");
    EXPECT_EQ(metricUnit(dev, "np_credit_exhaustion_drops"),
              "xyz.openbmc_project.Metric.Value.Unit.Count");
}

TEST_F(NvidiaPciePortTlpCountersTest, ShortResponseSkipsMissingValues)
{
    EXPECT_CALL(mctpMock, sendRecvMsg)
        .WillOnce(mock_mctp::respondWith(
            {}, buildMetricsTelemetryResponse({100, 1})));

    const std::string dev = "pcie_tlp_short";
    const std::shared_ptr<NvidiaPciePortMetrics> metrics = createCounters(dev);
    metrics->update();

    EXPECT_EQ(metricValue(dev, "outbound_read_tlp_count"), 100.0);
    EXPECT_EQ(metricValue(dev, "outbound_read_tlp_bytes"), 0.0);
}

TEST_F(NvidiaPciePortTlpCountersTest, UpdateRequestsOutboundTlpGroup)
{
    std::vector<uint8_t> lastRequest;
    EXPECT_CALL(mctpMock, sendRecvMsg)
        .WillOnce([&](uint8_t /*eid*/, std::span<const uint8_t> reqMsg,
                      auto callback) {
            lastRequest.assign(reqMsg.begin(), reqMsg.end());
            callback(std::error_code{}, std::span<const uint8_t>{});
        });

    const std::shared_ptr<NvidiaPciePortMetrics> metrics =
        createCounters("pcie_tlp_req");
    metrics->update();

    ASSERT_FALSE(lastRequest.empty());
    EXPECT_EQ(
        lastRequest.back(),
        static_cast<uint8_t>(gpu::PcieScalarGroupId::OutboundTlpCounters));
}

class NvidiaPciePortErrorCountersTest : public MctpMockTestBase
{
  protected:
    static std::string metricPath(const std::string& pcieDeviceName,
                                  const std::string& metric)
    {
        return "/xyz/openbmc_project/metric/port_" + pcieDeviceName +
               "_Port_0/pcie/" + metric;
    }

    static double metricValue(const std::string& pcieDeviceName,
                              const std::string& metric)
    {
        return getProperty<double>(metricPath(pcieDeviceName, metric),
                                   "xyz.openbmc_project.Metric.Value", "Value");
    }
};

TEST_F(NvidiaPciePortErrorCountersTest, RecoveryCountersUpdatePcieMetrics)
{
    EXPECT_CALL(mctpMock, sendRecvMsg)
        .WillOnce(mock_mctp::respondWith(
            {}, buildMetricsTelemetryResponse({5, 6, 7, 8, 9})));

    const std::string dev = "pcie_recovery_upd";
    const std::shared_ptr<NvidiaPciePortMetrics> metrics =
        makeNvidiaPciePortRecoveryCounters(
            bus(), requester(), "Port_0", dev, "/test/pcie/" + dev,
            test_utils::defaultEid, gpu::PciePortType::DOWNSTREAM,
            defaultUpstreamPortNumber, defaultPortNumber, objects(),
            gpu::DeviceIdentification::DEVICE_PCIE);
    metrics->update();

    EXPECT_EQ(metricValue(dev, "l0_to_recovery_count"), 5.0);
    EXPECT_EQ(metricValue(dev, "training_sequence_error_count"), 7.0);
    EXPECT_EQ(metricValue(dev, "framing_error_count"), 8.0);
    EXPECT_EQ(metricValue(dev, "link_down_count"), 9.0);
}

TEST_F(NvidiaPciePortErrorCountersTest, RecoveryCountersGpuOmitsPcieMetrics)
{
    const std::string dev = "gpu_recovery";
    const std::shared_ptr<NvidiaPciePortMetrics> metrics =
        makeNvidiaPciePortRecoveryCounters(
            bus(), requester(), "Port_0", dev, "/test/gpu/" + dev,
            test_utils::defaultEid, gpu::PciePortType::UPSTREAM,
            defaultUpstreamPortNumber, defaultPortNumber, objects(),
            gpu::DeviceIdentification::DEVICE_GPU);

    EXPECT_NO_THROW(metricValue(dev, "l0_to_recovery_count"));
    EXPECT_THROW(metricValue(dev, "training_sequence_error_count"),
                 sdbusplus::exception_t);
    EXPECT_THROW(metricValue(dev, "framing_error_count"),
                 sdbusplus::exception_t);
    EXPECT_THROW(metricValue(dev, "link_down_count"), sdbusplus::exception_t);
}

TEST_F(NvidiaPciePortErrorCountersTest, DetailedCountersUpdateDllpCrcErrors)
{
    EXPECT_CALL(mctpMock, sendRecvMsg)
        .WillOnce(mock_mctp::respondWith(
            {}, buildMetricsTelemetryResponse({0, 1, 2, 3, 4, 5, 6, 70})));

    const std::string dev = "pcie_detailed_upd";
    const std::shared_ptr<NvidiaPciePortMetrics> metrics =
        makeNvidiaPciePortCounters(
            bus(), requester(), "Port_0", dev, "/test/pcie/" + dev,
            test_utils::defaultEid, gpu::PciePortType::DOWNSTREAM,
            defaultUpstreamPortNumber, defaultPortNumber, objects(),
            gpu::DeviceIdentification::DEVICE_PCIE);
    metrics->update();

    EXPECT_EQ(metricValue(dev, "replay_count"), 6.0);
    EXPECT_EQ(metricValue(dev, "dllp_crc_error_count"), 70.0);
}

TEST_F(NvidiaPciePortErrorCountersTest, DetailedCountersGpuOmitsDllpCrcErrors)
{
    const std::string dev = "gpu_detailed";
    const std::shared_ptr<NvidiaPciePortMetrics> metrics =
        makeNvidiaPciePortCounters(
            bus(), requester(), "Port_0", dev, "/test/gpu/" + dev,
            test_utils::defaultEid, gpu::PciePortType::UPSTREAM,
            defaultUpstreamPortNumber, defaultPortNumber, objects(),
            gpu::DeviceIdentification::DEVICE_GPU);

    EXPECT_NO_THROW(metricValue(dev, "replay_count"));
    EXPECT_THROW(metricValue(dev, "dllp_crc_error_count"),
                 sdbusplus::exception_t);
}

} // namespace
