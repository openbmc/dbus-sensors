/*
 * SPDX-FileCopyrightText: Copyright OpenBMC Authors
 * SPDX-License-Identifier: Apache-2.0
 */

#include "MctpMockTestBase.hpp"
#include "MessagePackUnpackUtils.hpp"
#include "MockMctpRequester.hpp"
#include "NvidiaEventReporting.hpp"
#include "NvidiaGpuDevice.hpp"
#include "NvidiaGpuMctpVdm.hpp"
#include "NvidiaSensorConfig.hpp"
#include "OcpMctpVdm.hpp"
#include "TestUtils.hpp"
#include "Utils.hpp"

#include <sdbusplus/exception.hpp>

#include <chrono>
#include <cstddef>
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

constexpr uint8_t defaultEid = 20;

constexpr const char* dimmIface = "xyz.openbmc_project.Inventory.Item.Dimm";

constexpr const char* versionIface = "xyz.openbmc_project.Software.Version";

constexpr const char* portIface =
    "xyz.openbmc_project.Inventory.Connector.Port";

// How many NVLink ports the mocked device reports as available.
constexpr uint8_t nvLinkPortCount = 2;

// Short enough that a second poll round lands well inside pollTimeout.
constexpr uint64_t fastPollMs = 10;

// Upper bound on how long the read loop may take to poll again.
constexpr std::chrono::seconds pollTimeout{5};

// Several fastPollMs intervals, so a loop that kept running would be caught.
constexpr std::chrono::seconds quietWindow{1};

// Query Ports Available (Nvidia MCTP VDM 0x41): the number of NVLink ports.
std::vector<uint8_t> buildPortsAvailableResponse(uint8_t numberNvPorts)
{
    std::vector<uint8_t> buf(ocp::accelerator_management::commonResponseSize +
                             sizeof(numberNvPorts));
    PackBuffer pack(buf);
    ocp::accelerator_management::packHeader(
        pack, gpu::nvidiaPciVendorId,
        ocp::accelerator_management::MessageType::RESPONSE, 0,
        static_cast<uint8_t>(gpu::MessageType::NETWORK_PORT));
    pack.pack(
        static_cast<uint8_t>(gpu::NetworkPortCommands::QueryPortsAvailable));
    pack.pack(static_cast<uint8_t>(
        ocp::accelerator_management::CompletionCode::SUCCESS));
    pack.pack(static_cast<uint16_t>(0)); // reserved
    pack.pack(static_cast<uint16_t>(sizeof(numberNvPorts)));
    pack.pack(numberNvPorts);
    return buf;
}

// True when the request is the given NETWORK_PORT command.
bool isNetworkPortCommand(std::span<const uint8_t> request,
                          gpu::NetworkPortCommands expected)
{
    UnpackBuffer unpack(request);
    ocp::accelerator_management::MessageType ocpMsgType{};
    uint8_t instanceId = 0;
    uint8_t msgType = 0;
    if (ocp::accelerator_management::unpackHeader(
            unpack, gpu::nvidiaPciVendorId, ocpMsgType, instanceId, msgType) !=
        0)
    {
        return false;
    }
    uint8_t command = 0;
    unpack.unpack(command);
    return msgType == static_cast<uint8_t>(gpu::MessageType::NETWORK_PORT) &&
           command == static_cast<uint8_t>(expected);
}

// True when the request is the NETWORK_PORT Query Ports Available command.
bool isQueryPortsAvailable(std::span<const uint8_t> request)
{
    return isNetworkPortCommand(request,
                                gpu::NetworkPortCommands::QueryPortsAvailable);
}

using DiscoveryCommands = gpu::DeviceCapabilityDiscoveryCommands;

struct DecodedRequest
{
    uint8_t messageType{};
    uint8_t command{};
};

DecodedRequest decodeRequest(std::span<const uint8_t> request)
{
    UnpackBuffer buffer(request);
    ocp::accelerator_management::MessageType messageType{};
    uint8_t instanceId = 0;
    uint8_t nvidiaMessageType = 0;
    ocp::accelerator_management::unpackHeader(
        buffer, gpu::nvidiaPciVendorId, messageType, instanceId,
        nvidiaMessageType);

    DecodedRequest decoded{};
    decoded.messageType = nvidiaMessageType;
    buffer.unpack(decoded.command);
    return decoded;
}

std::vector<uint8_t> buildRediscoveryEvent()
{
    std::vector<uint8_t> buf(ocp::accelerator_management::eventHeaderSize);
    PackBuffer pack(buf);
    ocp::accelerator_management::packHeader(
        pack, gpu::nvidiaPciVendorId,
        ocp::accelerator_management::MessageType::REQUEST, 0,
        static_cast<uint8_t>(gpu::MessageType::DEVICE_CAPABILITY_DISCOVERY));
    constexpr uint8_t eventVersion = 1;
    pack.pack(static_cast<uint8_t>(
        eventVersion & ocp::accelerator_management::eventVersionBitMask));
    pack.pack(static_cast<uint8_t>(
        gpu::DeviceCapabilityDiscoveryEvents::REDISCOVERY));
    pack.pack(static_cast<uint8_t>(0));  // event class
    pack.pack(static_cast<uint16_t>(0)); // event state
    pack.pack(static_cast<uint8_t>(0));  // no trailing event data
    return buf;
}

class NvidiaGpuDeviceTest : public MctpMockTestBase
{
  protected:
    static std::shared_ptr<GpuDevice> createDevice(
        const std::string& name = "GPU_DEV", uint8_t eid = defaultEid,
        uint64_t pollRate = sensorPollRate.count())
    {
        const std::string path = "/test/gpu/" + name;
        const NvidiaMctpVdmConfig config{.path = path, .pollRate = pollRate};
        return std::make_shared<GpuDevice>(config, name, bus(), eid,
                                           ioContext(), requester(), objects());
    }

    static std::string dramPath(const std::string& name)
    {
        return "/xyz/openbmc_project/inventory/" + name + "_DRAM_0";
    }

    static std::string firmwarePath(const std::string& name)
    {
        return "/xyz/openbmc_project/software/" + name + "_Firmware";
    }

    static std::string inventoryPath(const std::string& name)
    {
        return "/xyz/openbmc_project/inventory/" + name;
    }

    static std::string nvLinkPortPath(const std::string& name,
                                      uint8_t portIndex)
    {
        return "/xyz/openbmc_project/inventory/" + name + "/NVLink_" +
               std::to_string(portIndex);
    }

    // Report nvLinkPortCount NVLink ports, and complete every other request
    // with an empty response so the rest of init() still makes progress.
    void expectNvLinkPortCount()
    {
        EXPECT_CALL(mctpMock, sendRecvMsg)
            .Times(testing::AtLeast(1))
            .WillRepeatedly([](uint8_t /*eid*/, std::span<const uint8_t> reqMsg,
                               auto callback) {
                if (isQueryPortsAvailable(reqMsg))
                {
                    const std::vector<uint8_t> response =
                        buildPortsAvailableResponse(nvLinkPortCount);
                    callback(std::error_code{}, response);
                    return;
                }
                callback(std::error_code{}, std::span<const uint8_t>{});
            });
    }
};

// Constructor

TEST_F(NvidiaGpuDeviceTest, ConstructorDoesNotCrash)
{
    const std::shared_ptr<GpuDevice> device = createDevice("gpudev_ctor");
    EXPECT_NE(device, nullptr);
}

TEST_F(NvidiaGpuDeviceTest, GetPathReturnsConfiguredPath)
{
    const std::string name = "gpudev_path";
    const std::shared_ptr<GpuDevice> device = createDevice(name);
    EXPECT_EQ(device->getPath(), "/test/gpu/" + name);
}

// The firmware object is published by the constructor, before any device
// response is decoded, so Version starts empty and Purpose is Other.
TEST_F(NvidiaGpuDeviceTest, ConstructorCreatesFirmwareVersionInterface)
{
    const std::string name = "gpudev_fw";
    const std::shared_ptr<GpuDevice> device = createDevice(name);

    EXPECT_EQ(
        getProperty<std::string>(firmwarePath(name), versionIface, "Version"),
        "");
    EXPECT_EQ(
        getProperty<std::string>(firmwarePath(name), versionIface, "Purpose"),
        "xyz.openbmc_project.Software.Version.VersionPurpose.Other");
}

TEST_F(NvidiaGpuDeviceTest, ConstructorAssociatesFirmwareToInventoryItem)
{
    const std::string name = "gpudev_fw_assoc";
    const std::shared_ptr<GpuDevice> device = createDevice(name);

    const std::vector<Association> associations =
        getProperty<std::vector<Association>>(
            firmwarePath(name), association::interface, "Associations");

    ASSERT_EQ(associations.size(), 1U);
    EXPECT_EQ(std::get<0>(associations.front()), "running");
    EXPECT_EQ(std::get<1>(associations.front()), "ran_on");
    EXPECT_EQ(std::get<2>(associations.front()), inventoryPath(name));
}

// Init

TEST_F(NvidiaGpuDeviceTest, InitSendsAtLeastOneRequest)
{
    // init() sends one request per sensor/metric; complete each with an
    // empty response so any chained requests still make progress.
    EXPECT_CALL(mctpMock, sendRecvMsg)
        .Times(testing::AtLeast(1))
        .WillRepeatedly(mock_mctp::respondWith({}, {}));

    const std::shared_ptr<GpuDevice> device = createDevice("gpudev_init");
    device->init();
}

// ReadLoop

TEST_F(NvidiaGpuDeviceTest, ReadLoopStopsAfterDeviceIsDestroyed)
{
    int requests = 0;
    ON_CALL(mctpMock, sendRecvMsg)
        .WillByDefault(
            [&requests](uint8_t /*eid*/, std::span<const uint8_t> /*reqMsg*/,
                        auto callback) {
                ++requests;
                callback(std::error_code{}, std::span<const uint8_t>{});
            });

    {
        const std::shared_ptr<GpuDevice> device =
            createDevice("gpudev_readloop", defaultEid, fastPollMs);
        device->init();

        // While the device is alive the poll timer keeps re-arming the loop,
        // so a later round has to produce more requests.
        const int afterInit = requests;
        ASSERT_TRUE(
            pumpIoUntil([&] { return requests > afterInit; }, pollTimeout));
    }

    // Once the device is gone the loop must stop: no further request may be
    // issued even after several more poll intervals have elapsed.
    const int afterDestroy = requests;
    EXPECT_FALSE(
        pumpIoUntil([&] { return requests > afterDestroy; }, quietWindow));
}

// Rediscovery

TEST_F(NvidiaGpuDeviceTest, RediscoveryEventRequeriesSupportedCommandCodes)
{
    int commandCodeQueries = 0;

    ON_CALL(mctpMock, sendRecvMsg)
        .WillByDefault([&commandCodeQueries](uint8_t /*eid*/,
                                             std::span<const uint8_t> request,
                                             auto callback) {
            const DecodedRequest decoded = decodeRequest(request);
            if (decoded.messageType !=
                static_cast<uint8_t>(
                    gpu::MessageType::DEVICE_CAPABILITY_DISCOVERY))
            {
                callback(std::error_code{}, std::span<const uint8_t>{});
                return;
            }
            if (decoded.command ==
                static_cast<uint8_t>(
                    DiscoveryCommands::GET_SUPPORTED_MESSAGE_TYPES))
            {
                callback(
                    std::error_code{},
                    test_utils::buildSupportedListResponse(
                        DiscoveryCommands::GET_SUPPORTED_MESSAGE_TYPES,
                        test_utils::bitsOf({static_cast<uint8_t>(
                            gpu::MessageType::DEVICE_CAPABILITY_DISCOVERY)})));
                return;
            }
            ++commandCodeQueries;
            callback(std::error_code{},
                     test_utils::buildSupportedListResponse(
                         DiscoveryCommands::GET_SUPPORTED_COMMAND_CODES,
                         test_utils::bitsOf({})));
        });

    const std::shared_ptr<GpuDevice> device =
        createDevice("gpudev_requery", defaultEid, fastPollMs);
    device->init();

    // The rediscovery handler is only registered once the initial read of the
    // supported command codes has completed.
    ASSERT_TRUE(
        pumpIoUntil([&] { return commandCodeQueries > 0; }, pollTimeout));
    const int afterInit = commandCodeQueries;

    NvidiaEventHandler::handleEvent(defaultEid, buildRediscoveryEvent());

    EXPECT_TRUE(pumpIoUntil([&] { return commandCodeQueries > afterInit; },
                            pollTimeout));
}

TEST_F(NvidiaGpuDeviceTest, RediscoveryStartsInventoryReadOnceItIsSupported)
{
    bool inventorySupported = false;
    bool commandCodeQueryFails = false;
    int commandCodeQueries = 0;
    int inventoryQueries = 0;

    ON_CALL(mctpMock, sendRecvMsg)
        .WillByDefault([&](uint8_t /*eid*/, std::span<const uint8_t> request,
                           auto callback) {
            const DecodedRequest decoded = decodeRequest(request);
            if (decoded.messageType ==
                    static_cast<uint8_t>(
                        gpu::MessageType::PLATFORM_ENVIRONMENTAL) &&
                decoded.command ==
                    static_cast<uint8_t>(gpu::PlatformEnvironmentalCommands::
                                             GET_INVENTORY_INFORMATION))
            {
                ++inventoryQueries;
            }
            if (decoded.messageType !=
                static_cast<uint8_t>(
                    gpu::MessageType::DEVICE_CAPABILITY_DISCOVERY))
            {
                callback(std::error_code{}, std::span<const uint8_t>{});
                return;
            }
            if (decoded.command ==
                static_cast<uint8_t>(
                    DiscoveryCommands::GET_SUPPORTED_MESSAGE_TYPES))
            {
                callback(std::error_code{},
                         test_utils::buildSupportedListResponse(
                             DiscoveryCommands::GET_SUPPORTED_MESSAGE_TYPES,
                             test_utils::bitsOf({static_cast<uint8_t>(
                                 gpu::MessageType::PLATFORM_ENVIRONMENTAL)})));
                return;
            }
            ++commandCodeQueries;
            if (commandCodeQueryFails)
            {
                callback(std::make_error_code(std::errc::timed_out),
                         std::span<const uint8_t>{});
                return;
            }
            callback(std::error_code{},
                     test_utils::buildSupportedListResponse(
                         DiscoveryCommands::GET_SUPPORTED_COMMAND_CODES,
                         inventorySupported
                             ? test_utils::bitsOf({static_cast<uint8_t>(
                                   gpu::PlatformEnvironmentalCommands::
                                       GET_INVENTORY_INFORMATION)})
                             : test_utils::bitsOf({})));
        });

    const std::shared_ptr<GpuDevice> device =
        createDevice("gpudev_inventory_gain", defaultEid, fastPollMs);
    device->init();

    ASSERT_TRUE(
        pumpIoUntil([&] { return commandCodeQueries > 0; }, pollTimeout));
    EXPECT_FALSE(
        pumpIoUntil([&] { return inventoryQueries > 0; }, quietWindow));

    inventorySupported = true;
    commandCodeQueryFails = true;
    NvidiaEventHandler::handleEvent(defaultEid, buildRediscoveryEvent());
    EXPECT_EQ(inventoryQueries, 0);

    commandCodeQueryFails = false;
    NvidiaEventHandler::handleEvent(defaultEid, buildRediscoveryEvent());
    const int started = inventoryQueries;
    EXPECT_GT(started, 0);

    NvidiaEventHandler::handleEvent(defaultEid, buildRediscoveryEvent());
    EXPECT_EQ(inventoryQueries, started);
}

TEST_F(NvidiaGpuDeviceTest, RediscoveryDoesNotRestartInventoryReadStartedAtInit)
{
    int messageTypeQueries = 0;
    int inventoryQueries = 0;

    ON_CALL(mctpMock, sendRecvMsg)
        .WillByDefault([&](uint8_t /*eid*/, std::span<const uint8_t> request,
                           auto callback) {
            const DecodedRequest decoded = decodeRequest(request);
            if (decoded.messageType ==
                    static_cast<uint8_t>(
                        gpu::MessageType::DEVICE_CAPABILITY_DISCOVERY) &&
                decoded.command ==
                    static_cast<uint8_t>(
                        DiscoveryCommands::GET_SUPPORTED_MESSAGE_TYPES))
            {
                ++messageTypeQueries;
            }
            if (decoded.messageType ==
                    static_cast<uint8_t>(
                        gpu::MessageType::PLATFORM_ENVIRONMENTAL) &&
                decoded.command ==
                    static_cast<uint8_t>(gpu::PlatformEnvironmentalCommands::
                                             GET_INVENTORY_INFORMATION))
            {
                ++inventoryQueries;
            }
            callback(std::make_error_code(std::errc::timed_out),
                     std::span<const uint8_t>{});
        });

    const std::shared_ptr<GpuDevice> device =
        createDevice("gpudev_inventory_once");
    device->init();

    const int started = inventoryQueries;
    ASSERT_GT(started, 0);
    const int afterInit = messageTypeQueries;

    NvidiaEventHandler::handleEvent(defaultEid, buildRediscoveryEvent());

    ASSERT_GT(messageTypeQueries, afterInit);
    EXPECT_EQ(inventoryQueries, started);
}

TEST_F(NvidiaGpuDeviceTest, RediscoverySetsEventSourcesOnceTheyAreSupported)
{
    bool eventSourcesSupported = false;
    int commandCodeQueries = 0;
    int eventSourceRequests = 0;

    ON_CALL(mctpMock, sendRecvMsg)
        .WillByDefault([&](uint8_t /*eid*/, std::span<const uint8_t> request,
                           auto callback) {
            const DecodedRequest decoded = decodeRequest(request);
            if (decoded.messageType !=
                static_cast<uint8_t>(
                    gpu::MessageType::DEVICE_CAPABILITY_DISCOVERY))
            {
                callback(std::error_code{}, std::span<const uint8_t>{});
                return;
            }
            if (decoded.command ==
                static_cast<uint8_t>(
                    DiscoveryCommands::GET_SUPPORTED_MESSAGE_TYPES))
            {
                callback(
                    std::error_code{},
                    test_utils::buildSupportedListResponse(
                        DiscoveryCommands::GET_SUPPORTED_MESSAGE_TYPES,
                        test_utils::bitsOf({static_cast<uint8_t>(
                            gpu::MessageType::DEVICE_CAPABILITY_DISCOVERY)})));
                return;
            }
            if (decoded.command ==
                static_cast<uint8_t>(
                    DiscoveryCommands::GET_SUPPORTED_COMMAND_CODES))
            {
                ++commandCodeQueries;
                const auto subscription = static_cast<uint8_t>(
                    DiscoveryCommands::SET_EVENT_SUBSCRIPTION);
                const auto sources = static_cast<uint8_t>(
                    DiscoveryCommands::SET_CURRENT_EVENT_SOURCES);
                callback(std::error_code{},
                         test_utils::buildSupportedListResponse(
                             DiscoveryCommands::GET_SUPPORTED_COMMAND_CODES,
                             eventSourcesSupported
                                 ? test_utils::bitsOf({subscription, sources})
                                 : test_utils::bitsOf({subscription})));
                return;
            }
            if (decoded.command ==
                static_cast<uint8_t>(
                    DiscoveryCommands::SET_CURRENT_EVENT_SOURCES))
            {
                ++eventSourceRequests;
            }
            callback(std::error_code{},
                     test_utils::buildCapabilityDiscoverySuccessResponse(
                         decoded.command));
        });

    const std::shared_ptr<GpuDevice> device =
        createDevice("gpudev_event_sources_gain", defaultEid, fastPollMs);
    device->init();

    ASSERT_TRUE(
        pumpIoUntil([&] { return commandCodeQueries > 0; }, pollTimeout));
    EXPECT_FALSE(
        pumpIoUntil([&] { return eventSourceRequests > 0; }, quietWindow));

    eventSourcesSupported = true;
    NvidiaEventHandler::handleEvent(defaultEid, buildRediscoveryEvent());

    EXPECT_TRUE(
        pumpIoUntil([&] { return eventSourceRequests > 0; }, pollTimeout));
}

// NVLink ports

TEST_F(NvidiaGpuDeviceTest, InitPublishesNvLinkPortObjects)
{
    expectNvLinkPortCount();

    const std::string name = "gpudev_nvlink";
    const std::shared_ptr<GpuDevice> device = createDevice(name);
    device->init();

    // The device owns the port object: the properties no telemetry command
    // reports are published with the port, seeded with their defaults.
    for (uint8_t i = 0; i < nvLinkPortCount; ++i)
    {
        const std::string path = nvLinkPortPath(name, i);

        EXPECT_EQ(getProperty<std::string>(path, portIface, "PortProtocol"),
                  "xyz.openbmc_project.Inventory.Connector.Port.PortProtocol."
                  "NVLink");
        EXPECT_EQ(getProperty<std::string>(path, portIface, "PortType"),
                  "xyz.openbmc_project.Inventory.Connector.Port.PortType."
                  "Bidirectional");
        EXPECT_EQ(
            getProperty<std::string>(path, portIface, "LinkStatus"),
            "xyz.openbmc_project.Inventory.Connector.Port.LinkStatus.Unknown");
        EXPECT_EQ(
            getProperty<std::string>(path, portIface, "LinkState"),
            "xyz.openbmc_project.Inventory.Connector.Port.LinkState.Unknown");
    }
}

TEST_F(NvidiaGpuDeviceTest, InitPublishesNvLinkPortControlObjects)
{
    expectNvLinkPortCount();

    const std::string name = "gpudev_nvlink_ctrl";
    const std::shared_ptr<GpuDevice> device = createDevice(name);
    device->init();

    // Every NVLink port gets a link state control object, which stays Unknown
    // until the device reports the requested state.
    for (uint8_t i = 0; i < nvLinkPortCount; ++i)
    {
        EXPECT_EQ(getProperty<std::string>(
                      "/xyz/openbmc_project/control/port/" + name + "/NVLink_" +
                          std::to_string(i),
                      "xyz.openbmc_project.Control.Port.LinkState",
                      "RequestedLinkState"),
                  "xyz.openbmc_project.Inventory.Connector.Port.LinkState."
                  "Unknown");
    }
}

TEST_F(NvidiaGpuDeviceTest, InitWithoutNvLinkPortsPollsNoLinkState)
{
    std::vector<std::vector<uint8_t>> sent;
    EXPECT_CALL(mctpMock, sendRecvMsg)
        .Times(testing::AtLeast(1))
        .WillRepeatedly(
            [&sent](uint8_t /*eid*/, std::span<const uint8_t> reqMsg,
                    auto callback) {
                sent.emplace_back(reqMsg.begin(), reqMsg.end());
                if (isQueryPortsAvailable(reqMsg))
                {
                    const std::vector<uint8_t> response =
                        buildPortsAvailableResponse(0);
                    callback(std::error_code{}, response);
                    return;
                }
                callback(std::error_code{}, std::span<const uint8_t>{});
            });

    const std::string name = "gpudev_no_nvlink";
    const std::shared_ptr<GpuDevice> device =
        createDevice(name, defaultEid, fastPollMs);
    device->init();

    // Let a few poll rounds run: with no NVLink ports there is no link state
    // mask to read.
    const size_t afterInit = sent.size();
    ASSERT_TRUE(
        pumpIoUntil([&] { return sent.size() > afterInit; }, pollTimeout));
    for (const std::vector<uint8_t>& request : sent)
    {
        EXPECT_FALSE(isNetworkPortCommand(
            request, gpu::NetworkPortCommands::GetPortDisableFuture));
    }
    EXPECT_THROW(getProperty<std::string>(
                     "/xyz/openbmc_project/control/port/" + name + "/NVLink_0",
                     "xyz.openbmc_project.Control.Port.LinkState",
                     "RequestedLinkState"),
                 sdbusplus::exception_t);
}

// Destructor

TEST_F(NvidiaGpuDeviceTest, DestructorRemovesNvLinkPortInterfaces)
{
    const std::string name = "gpudev_nvlink_dtor";
    {
        expectNvLinkPortCount();

        const std::shared_ptr<GpuDevice> device = createDevice(name);
        device->init();
        EXPECT_NO_THROW(getProperty<std::string>(nvLinkPortPath(name, 0),
                                                 portIface, "PortProtocol"));
    }
    drainPendingAsync();
    EXPECT_THROW(getProperty<std::string>(nvLinkPortPath(name, 0), portIface,
                                          "PortProtocol"),
                 sdbusplus::exception_t);
}

TEST_F(NvidiaGpuDeviceTest, DestructorRemovesInterfaces)
{
    const std::string name = "gpudev_dtor";
    {
        const std::shared_ptr<GpuDevice> device = createDevice(name);
        ASSERT_NE(device, nullptr);
        // The DRAM Item.Dimm interface is published by the constructor.
        EXPECT_NO_THROW(
            getProperty<std::string>(dramPath(name), dimmIface, "MemoryType"));
    }
    drainPendingAsync();
    EXPECT_THROW(
        getProperty<std::string>(dramPath(name), dimmIface, "MemoryType"),
        sdbusplus::exception_t);
}

TEST_F(NvidiaGpuDeviceTest, DestructorRemovesFirmwareInterfaces)
{
    const std::string name = "gpudev_fw_dtor";
    {
        const std::shared_ptr<GpuDevice> device = createDevice(name);
        ASSERT_NE(device, nullptr);
        EXPECT_NO_THROW(getProperty<std::string>(firmwarePath(name),
                                                 versionIface, "Version"));
    }
    drainPendingAsync();
    EXPECT_THROW(
        getProperty<std::string>(firmwarePath(name), versionIface, "Version"),
        sdbusplus::exception_t);
    EXPECT_THROW(
        getProperty<std::vector<Association>>(
            firmwarePath(name), association::interface, "Associations"),
        sdbusplus::exception_t);
}

} // namespace
