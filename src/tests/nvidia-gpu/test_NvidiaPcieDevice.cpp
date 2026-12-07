/*
 * SPDX-FileCopyrightText: Copyright OpenBMC Authors
 * SPDX-License-Identifier: Apache-2.0
 */

#include "MctpMockTestBase.hpp"
#include "MessagePackUnpackUtils.hpp"
#include "MockMctpRequester.hpp"
#include "NvidiaGpuMctpVdm.hpp"
#include "NvidiaPcieDevice.hpp"
#include "NvidiaSensorConfig.hpp"
#include "OcpMctpVdm.hpp"
#include "TestUtils.hpp"

#include <sdbusplus/exception.hpp>

#include <cstdint>
#include <initializer_list>
#include <memory>
#include <span>
#include <string>
#include <system_error>
#include <vector>

#include <gmock/gmock.h>
#include <gtest/gtest.h>

namespace
{

constexpr uint8_t queryVectorDataSourcesV2 =
    static_cast<uint8_t>(gpu::PcieLinkCommands::QueryVectorDataSourcesV2);

std::vector<uint8_t> buildOneUpstreamPortResponse()
{
    constexpr uint16_t dataSize = sizeof(uint16_t) + 2;
    std::vector<uint8_t> buf(
        ocp::accelerator_management::commonResponseSize + dataSize);
    PackBuffer pack(buf);
    ocp::accelerator_management::packHeader(
        pack, gpu::nvidiaPciVendorId,
        ocp::accelerator_management::MessageType::RESPONSE, 0,
        static_cast<uint8_t>(gpu::MessageType::PCIE_LINK));
    pack.pack(static_cast<uint8_t>(gpu::PcieLinkCommands::ListPCIePorts));
    pack.pack(static_cast<uint8_t>(
        ocp::accelerator_management::CompletionCode::SUCCESS));
    pack.pack(static_cast<uint16_t>(0));
    pack.pack(dataSize);
    pack.pack(static_cast<uint16_t>(1));
    pack.pack(static_cast<uint8_t>(0));
    pack.pack(static_cast<uint8_t>(0));
    return buf;
}

std::vector<uint8_t> buildLaneResponse()
{
    std::vector<uint8_t> buf(
        ocp::accelerator_management::commonResponseSize + sizeof(uint32_t));
    PackBuffer pack(buf);
    ocp::accelerator_management::packHeader(
        pack, gpu::nvidiaPciVendorId,
        ocp::accelerator_management::MessageType::RESPONSE, 0,
        static_cast<uint8_t>(gpu::MessageType::PCIE_LINK));
    pack.pack(queryVectorDataSourcesV2);
    pack.pack(static_cast<uint8_t>(
        ocp::accelerator_management::CompletionCode::SUCCESS));
    pack.pack(static_cast<uint16_t>(0));
    pack.pack(static_cast<uint16_t>(sizeof(uint32_t)));
    pack.pack(static_cast<uint32_t>(0));
    return buf;
}

class NvidiaPcieDeviceTest : public MctpMockTestBase
{
  protected:
    static std::shared_ptr<PcieDevice> createDevice(
        const std::string& name = "PCIE_DEV",
        uint8_t eid = test_utils::defaultEid, uint64_t pollRate = 1000,
        uint64_t networkPortCount = 0)
    {
        const std::string path = "/test/pcie/" + name;
        const NvidiaMctpVdmConfig config{.path = path, .pollRate = pollRate};
        const PcieDeviceConfigs pcieConfig{
            .networkPortCount = networkPortCount};
        return std::make_shared<PcieDevice>(config, pcieConfig, name, bus(),
                                            eid, ioContext(), requester(),
                                            objects());
    }

    // Answers discovery with the given PCIe command codes, reports one
    // upstream port at Gen5 x1 and counts the CDR lane requests.
    void answerWithPcieCommands(std::initializer_list<uint8_t> pcieCommands)
    {
        const auto typeBits = test_utils::bitsOf(
            {static_cast<uint8_t>(
                 gpu::MessageType::DEVICE_CAPABILITY_DISCOVERY),
             static_cast<uint8_t>(gpu::MessageType::PCIE_LINK)});
        const auto commandBits = test_utils::bitsOf(pcieCommands);
        ON_CALL(mctpMock, sendRecvMsg)
            .WillByDefault([this, typeBits,
                            commandBits](uint8_t /*eid*/,
                                         std::span<const uint8_t> request,
                                         auto callback) {
                UnpackBuffer buffer(request);
                ocp::accelerator_management::MessageType ocpType{};
                uint8_t instanceId = 0;
                uint8_t messageType = 0;
                ocp::accelerator_management::unpackHeader(
                    buffer, gpu::nvidiaPciVendorId, ocpType, instanceId,
                    messageType);
                uint8_t command = 0;
                buffer.unpack(command);

                using Discovery = gpu::DeviceCapabilityDiscoveryCommands;
                if (messageType ==
                    static_cast<uint8_t>(
                        gpu::MessageType::DEVICE_CAPABILITY_DISCOVERY))
                {
                    if (command == static_cast<uint8_t>(
                                       Discovery::GET_SUPPORTED_MESSAGE_TYPES))
                    {
                        callback({}, test_utils::buildSupportedListResponse(
                                         Discovery::GET_SUPPORTED_MESSAGE_TYPES,
                                         typeBits));
                        return;
                    }
                    callback({}, test_utils::buildSupportedListResponse(
                                     Discovery::GET_SUPPORTED_COMMAND_CODES,
                                     commandBits));
                    return;
                }
                if (command ==
                    static_cast<uint8_t>(gpu::PcieLinkCommands::ListPCIePorts))
                {
                    callback({}, buildOneUpstreamPortResponse());
                    return;
                }
                if (command ==
                    static_cast<uint8_t>(
                        gpu::PcieLinkCommands::QueryScalarGroupTelemetryV2))
                {
                    callback({}, test_utils::buildPcieScalarTelemetryResponse(
                                     {5, 1}));
                    return;
                }
                if (command == queryVectorDataSourcesV2)
                {
                    ++laneRequests;
                    callback({}, buildLaneResponse());
                    return;
                }
                callback(std::make_error_code(std::errc::timed_out), {});
            });
    }

    int laneRequests = 0;
};

// Constructor

TEST_F(NvidiaPcieDeviceTest, ConstructorDoesNotCrash)
{
    const std::shared_ptr<PcieDevice> device = createDevice("pciedev_ctor");
    EXPECT_NE(device, nullptr);
}

TEST_F(NvidiaPcieDeviceTest, GetPathReturnsConfiguredPath)
{
    const std::string name = "pciedev_path";
    const std::shared_ptr<PcieDevice> device = createDevice(name);
    EXPECT_EQ(device->getPath(), "/test/pcie/" + name);
}

// Init

TEST_F(NvidiaPcieDeviceTest, InitSendsAtLeastOneRequest)
{
    // Error response keeps init() from cascading into per-sensor requests.
    EXPECT_CALL(mctpMock, sendRecvMsg)
        .Times(testing::AtLeast(1))
        .WillRepeatedly(mock_mctp::respondWith(
            std::make_error_code(std::errc::timed_out), {}));

    const std::shared_ptr<PcieDevice> device = createDevice("pciedev_init");
    device->init();
}

// ReadLoop

TEST_F(NvidiaPcieDeviceTest, ReadLoopStopsOnTimerCancel)
{
    ON_CALL(mctpMock, sendRecvMsg)
        .WillByDefault(mock_mctp::respondWith(
            std::make_error_code(std::errc::timed_out), {}));

    {
        const std::shared_ptr<PcieDevice> device =
            createDevice("pciedev_readloop");
        device->init();
    }

    EXPECT_NO_THROW(drainPendingAsync());
}

// Supported command gating

TEST_F(NvidiaPcieDeviceTest, CdrErrorsPolledWhenVectorQuerySupported)
{
    answerWithPcieCommands(
        {static_cast<uint8_t>(gpu::PcieLinkCommands::ListPCIePorts),
         static_cast<uint8_t>(
             gpu::PcieLinkCommands::QueryScalarGroupTelemetryV2),
         queryVectorDataSourcesV2});

    {
        const std::shared_ptr<PcieDevice> device =
            createDevice("pciedev_cdr_supported");
        device->init();
        EXPECT_EQ(laneRequests, 1);
    }
    drainPendingAsync();
}

TEST_F(NvidiaPcieDeviceTest, CdrErrorsSkippedWhenVectorQueryUnsupported)
{
    answerWithPcieCommands(
        {static_cast<uint8_t>(gpu::PcieLinkCommands::ListPCIePorts),
         static_cast<uint8_t>(
             gpu::PcieLinkCommands::QueryScalarGroupTelemetryV2)});

    {
        const std::shared_ptr<PcieDevice> device =
            createDevice("pciedev_cdr_unsupported");
        device->init();
        EXPECT_EQ(laneRequests, 0);
    }
    drainPendingAsync();
}

// Destructor

TEST_F(NvidiaPcieDeviceTest, DestructorRemovesInterfaces)
{
    ON_CALL(mctpMock, sendRecvMsg)
        .WillByDefault(mock_mctp::respondWith(
            std::make_error_code(std::errc::timed_out), {}));

    const std::string name = "pciedev_dtor";
    const std::string adapterPath =
        "/xyz/openbmc_project/inventory/" + name + "_NIC";
    {
        const std::shared_ptr<PcieDevice> device = createDevice(name);
        device->init();
        EXPECT_NO_THROW(getProperty<std::string>(
            adapterPath, "xyz.openbmc_project.Inventory.Decorator.LocationCode",
            "LocationCode"));
    }
    drainPendingAsync();

    EXPECT_THROW(getProperty<std::string>(
                     adapterPath,
                     "xyz.openbmc_project.Inventory.Decorator.LocationCode",
                     "LocationCode"),
                 sdbusplus::exception_t);
}

} // namespace
