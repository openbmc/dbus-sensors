/*
 * SPDX-FileCopyrightText: Copyright OpenBMC Authors
 * SPDX-License-Identifier: Apache-2.0
 */

#include "MctpMockTestBase.hpp"
#include "MockMctpRequester.hpp"
#include "NvidiaDeviceSupportedCommandCodes.hpp"
#include "NvidiaGpuMctpVdm.hpp"
#include "OcpMctpVdm.hpp"
#include "TestUtils.hpp"

#include <MessagePackUnpackUtils.hpp>

#include <array>
#include <cstdint>
#include <functional>
#include <initializer_list>
#include <map>
#include <memory>
#include <span>
#include <system_error>
#include <vector>

#include <gmock/gmock.h>
#include <gtest/gtest.h>

namespace
{

using DiscoveryCommands = gpu::DeviceCapabilityDiscoveryCommands;

struct DecodedRequest
{
    uint8_t command{};
    uint8_t payloadType{};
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
    buffer.unpack(decoded.command);
    uint8_t dataSize = 0;
    buffer.unpack(dataSize);
    if (dataSize == 1)
    {
        buffer.unpack(decoded.payloadType);
    }
    return decoded;
}

std::vector<uint8_t> buildErrorResponse(DiscoveryCommands command)
{
    std::vector<uint8_t> buf(test_utils::errorResponseSize);
    PackBuffer pack(buf);
    ocp::accelerator_management::packHeader(
        pack, gpu::nvidiaPciVendorId,
        ocp::accelerator_management::MessageType::RESPONSE, 0,
        static_cast<uint8_t>(gpu::MessageType::DEVICE_CAPABILITY_DISCOVERY));
    pack.pack(static_cast<uint8_t>(command));
    pack.pack(static_cast<uint8_t>(ocp::accelerator_management::CompletionCode::
                                       ERR_UNSUPPORTED_COMMAND_CODE));
    pack.pack(static_cast<uint16_t>(0));
    return buf;
}

class DeviceSupportedCommandCodesTest : public MctpMockTestBase
{
  protected:
    void answerWith(std::initializer_list<uint8_t> types,
                    std::initializer_list<uint8_t> commands)
    {
        const auto typeBits = test_utils::bitsOf(types);
        const auto commandBits = test_utils::bitsOf(commands);
        ON_CALL(mctpMock, sendRecvMsg)
            .WillByDefault([this, typeBits,
                            commandBits](uint8_t /*eid*/,
                                         std::span<const uint8_t> request,
                                         auto callback) {
                const DecodedRequest decoded = decodeRequest(request);
                if (decoded.command ==
                    static_cast<uint8_t>(
                        DiscoveryCommands::GET_SUPPORTED_MESSAGE_TYPES))
                {
                    callback(std::error_code{},
                             test_utils::buildSupportedListResponse(
                                 DiscoveryCommands::GET_SUPPORTED_MESSAGE_TYPES,
                                 typeBits));
                    return;
                }
                queriedTypes.push_back(decoded.payloadType);
                callback(std::error_code{},
                         test_utils::buildSupportedListResponse(
                             DiscoveryCommands::GET_SUPPORTED_COMMAND_CODES,
                             commandBits));
            });
    }

    static std::shared_ptr<gpu::DeviceSupportedCommandCodes> makeCodes()
    {
        return std::make_shared<gpu::DeviceSupportedCommandCodes>(
            test_utils::defaultEid, requester());
    }

    static void refresh(
        const std::shared_ptr<gpu::DeviceSupportedCommandCodes>& codes)
    {
        bool done = false;
        codes->refresh([&done]() { done = true; });
        EXPECT_TRUE(done);
    }

    void parkCommandCodeQueries(std::initializer_list<uint8_t> types)
    {
        const auto typeBits = test_utils::bitsOf(types);
        ON_CALL(mctpMock, sendRecvMsg)
            .WillByDefault([this, typeBits](uint8_t /*eid*/,
                                            std::span<const uint8_t> request,
                                            auto callback) {
                const DecodedRequest decoded = decodeRequest(request);
                if (decoded.command ==
                    static_cast<uint8_t>(
                        DiscoveryCommands::GET_SUPPORTED_MESSAGE_TYPES))
                {
                    ++messageTypeQueries;
                    callback(std::error_code{},
                             test_utils::buildSupportedListResponse(
                                 DiscoveryCommands::GET_SUPPORTED_MESSAGE_TYPES,
                                 typeBits));
                    return;
                }
                queriedTypes.push_back(decoded.payloadType);
                EXPECT_TRUE(
                    parkedQueries
                        .emplace(decoded.payloadType, std::move(callback))
                        .second);
            });
    }

    void completeParked(gpu::MessageType type, const std::error_code& ec,
                        const std::vector<uint8_t>& response)
    {
        auto query = parkedQueries.extract(static_cast<uint8_t>(type));
        ASSERT_FALSE(query.empty());
        query.mapped()(ec, response);
    }

    void answerParked(gpu::MessageType type,
                      std::initializer_list<uint8_t> commands)
    {
        completeParked(type, std::error_code{},
                       test_utils::buildSupportedListResponse(
                           DiscoveryCommands::GET_SUPPORTED_COMMAND_CODES,
                           test_utils::bitsOf(commands)));
    }

    void expectOneFailedQueryKeepsThePreviousSet(
        const std::error_code& ec, const std::vector<uint8_t>& response)
    {
        using enum gpu::MessageType;
        using enum gpu::PlatformEnvironmentalCommands;

        answerWith({3}, {static_cast<uint8_t>(GET_TEMPERATURE_READING)});
        const auto codes = makeCodes();
        refresh(codes);

        parkCommandCodeQueries({0, 1, 2, 3});
        int completions = 0;
        codes->refresh([&completions]() { ++completions; });
        ASSERT_EQ(parkedQueries.size(), 4U);

        answerParked(DEVICE_CAPABILITY_DISCOVERY, {});
        completeParked(NETWORK_PORT, ec, response);
        answerParked(PCIE_LINK, {});
        EXPECT_EQ(completions, 0);
        answerParked(PLATFORM_ENVIRONMENTAL,
                     {static_cast<uint8_t>(GET_VOLTAGE)});
        EXPECT_EQ(completions, 1);

        EXPECT_TRUE(codes->supports(GET_TEMPERATURE_READING));
        EXPECT_FALSE(codes->supports(GET_VOLTAGE));

        answerWith({3}, {static_cast<uint8_t>(GET_VOLTAGE)});
        refresh(codes);

        EXPECT_FALSE(codes->supports(GET_TEMPERATURE_READING));
        EXPECT_TRUE(codes->supports(GET_VOLTAGE));
    }

    std::vector<uint8_t> queriedTypes;
    std::map<uint8_t, std::move_only_function<void(const std::error_code&,
                                                   std::span<const uint8_t>)>>
        parkedQueries;
    int messageTypeQueries{0};
};

TEST_F(DeviceSupportedCommandCodesTest, QueriesTheDeviceCapabilityDiscoveryType)
{
    answerWith({0, 1, 2, 3}, {static_cast<uint8_t>(
                                 DiscoveryCommands::SET_EVENT_SUBSCRIPTION)});

    const auto codes = makeCodes();
    refresh(codes);

    EXPECT_THAT(queriedTypes,
                testing::Contains(static_cast<uint8_t>(
                    gpu::MessageType::DEVICE_CAPABILITY_DISCOVERY)));
    EXPECT_TRUE(codes->supports(DiscoveryCommands::SET_EVENT_SUBSCRIPTION));
    EXPECT_FALSE(codes->supports(DiscoveryCommands::SET_CURRENT_EVENT_SOURCES));
}

TEST_F(DeviceSupportedCommandCodesTest, QueriesEveryMessageTypeTheDeviceReports)
{
    answerWith({0, 1, 2, 3}, {0});

    refresh(makeCodes());

    EXPECT_THAT(queriedTypes, testing::UnorderedElementsAre(0, 1, 2, 3));
}

TEST_F(DeviceSupportedCommandCodesTest, SkipsMessageTypesTheDeviceDoesNotReport)
{
    answerWith({0}, {0});

    refresh(makeCodes());

    EXPECT_THAT(queriedTypes, testing::ElementsAre(0));
}

TEST_F(DeviceSupportedCommandCodesTest,
       TreatsEverythingAsSupportedOnQueryFailure)
{
    ON_CALL(mctpMock, sendRecvMsg)
        .WillByDefault(mock_mctp::respondWith(
            std::make_error_code(std::errc::timed_out), {}));

    const auto codes = makeCodes();
    refresh(codes);

    EXPECT_TRUE(codes->supports(DiscoveryCommands::SET_EVENT_SUBSCRIPTION));
    EXPECT_TRUE(codes->supports(DiscoveryCommands::SET_CURRENT_EVENT_SOURCES));
}

TEST_F(DeviceSupportedCommandCodesTest,
       DropsPartialResultWhenACommandCodeQueryFails)
{
    ON_CALL(mctpMock, sendRecvMsg)
        .WillByDefault([](uint8_t /*eid*/, std::span<const uint8_t> request,
                          auto callback) {
            const DecodedRequest decoded = decodeRequest(request);
            if (decoded.command ==
                static_cast<uint8_t>(
                    DiscoveryCommands::GET_SUPPORTED_MESSAGE_TYPES))
            {
                callback(std::error_code{},
                         test_utils::buildSupportedListResponse(
                             DiscoveryCommands::GET_SUPPORTED_MESSAGE_TYPES,
                             test_utils::bitsOf({0, 1, 2, 3})));
                return;
            }
            callback(std::error_code{},
                     buildErrorResponse(
                         DiscoveryCommands::GET_SUPPORTED_COMMAND_CODES));
        });

    const auto codes = makeCodes();
    refresh(codes);

    EXPECT_TRUE(codes->supports(DiscoveryCommands::SET_EVENT_SUBSCRIPTION));
    EXPECT_TRUE(codes->supports(
        gpu::PlatformEnvironmentalCommands::GET_TEMPERATURE_READING));
}

TEST_F(DeviceSupportedCommandCodesTest, BeforeAnyRefreshEverythingIsSupported)
{
    const auto codes = makeCodes();

    EXPECT_TRUE(codes->supports(DiscoveryCommands::SET_EVENT_SUBSCRIPTION));
    EXPECT_TRUE(codes->supports(
        gpu::PlatformEnvironmentalCommands::GET_TEMPERATURE_READING));
    EXPECT_TRUE(
        codes->supports(gpu::PcieLinkCommands::QueryScalarGroupTelemetryV1));
    EXPECT_TRUE(codes->supports(
        gpu::NetworkPortCommands::GetEthernetPortTelemetryCounters));
}

TEST_F(DeviceSupportedCommandCodesTest, SupportIsScopedToItsMessageType)
{
    answerWith(
        {3}, {static_cast<uint8_t>(
                 gpu::PlatformEnvironmentalCommands::GET_TEMPERATURE_READING)});

    const auto codes = makeCodes();
    refresh(codes);

    EXPECT_TRUE(codes->supports(
        gpu::PlatformEnvironmentalCommands::GET_TEMPERATURE_READING));
    EXPECT_FALSE(
        codes->supports(gpu::PlatformEnvironmentalCommands::GET_VOLTAGE));
    EXPECT_FALSE(
        codes->supports(gpu::PcieLinkCommands::QueryScalarGroupTelemetryV1));
}

TEST_F(DeviceSupportedCommandCodesTest, AFailedRefreshKeepsThePreviousSet)
{
    answerWith(
        {3}, {static_cast<uint8_t>(
                 gpu::PlatformEnvironmentalCommands::GET_TEMPERATURE_READING)});

    const auto codes = makeCodes();
    refresh(codes);
    ASSERT_FALSE(
        codes->supports(gpu::PlatformEnvironmentalCommands::GET_VOLTAGE));

    ON_CALL(mctpMock, sendRecvMsg)
        .WillByDefault(mock_mctp::respondWith(
            std::make_error_code(std::errc::timed_out), {}));
    refresh(codes);

    EXPECT_TRUE(codes->supports(
        gpu::PlatformEnvironmentalCommands::GET_TEMPERATURE_READING));
    EXPECT_FALSE(
        codes->supports(gpu::PlatformEnvironmentalCommands::GET_VOLTAGE));
}

TEST_F(DeviceSupportedCommandCodesTest,
       ASuccessfulRefreshReplacesThePreviousSet)
{
    using enum gpu::PlatformEnvironmentalCommands;

    answerWith({3}, {static_cast<uint8_t>(GET_TEMPERATURE_READING)});
    const auto codes = makeCodes();
    refresh(codes);
    ASSERT_TRUE(codes->supports(GET_TEMPERATURE_READING));
    ASSERT_FALSE(codes->supports(GET_VOLTAGE));

    answerWith({3}, {static_cast<uint8_t>(GET_VOLTAGE)});
    refresh(codes);

    EXPECT_FALSE(codes->supports(GET_TEMPERATURE_READING));
    EXPECT_TRUE(codes->supports(GET_VOLTAGE));
}

TEST_F(DeviceSupportedCommandCodesTest, ARefreshWhileOneIsInFlightIsDeferred)
{
    const auto typeBits = test_utils::bitsOf({0, 1, 2, 3});
    const auto commandBits = test_utils::bitsOf(
        {static_cast<uint8_t>(DiscoveryCommands::SET_EVENT_SUBSCRIPTION)});

    std::move_only_function<void(const std::error_code&,
                                 std::span<const uint8_t>)>
        parked;
    std::vector<uint8_t> parkedResponse;
    int commandCodeQueries = 0;

    ON_CALL(mctpMock, sendRecvMsg)
        .WillByDefault([&](uint8_t /*eid*/, std::span<const uint8_t> request,
                           auto callback) {
            if (decodeRequest(request).command ==
                static_cast<uint8_t>(
                    DiscoveryCommands::GET_SUPPORTED_MESSAGE_TYPES))
            {
                callback(std::error_code{},
                         test_utils::buildSupportedListResponse(
                             DiscoveryCommands::GET_SUPPORTED_MESSAGE_TYPES,
                             typeBits));
                return;
            }
            ++commandCodeQueries;
            if (commandCodeQueries == 1)
            {
                parkedResponse = test_utils::buildSupportedListResponse(
                    DiscoveryCommands::GET_SUPPORTED_COMMAND_CODES,
                    commandBits);
                parked = std::move(callback);
                return;
            }
            callback(std::error_code{},
                     test_utils::buildSupportedListResponse(
                         DiscoveryCommands::GET_SUPPORTED_COMMAND_CODES,
                         commandBits));
        });

    const auto codes = makeCodes();
    codes->refresh(nullptr);
    ASSERT_TRUE(parked);

    codes->refresh(nullptr);

    parked(std::error_code{}, parkedResponse);

    EXPECT_TRUE(codes->supports(DiscoveryCommands::SET_EVENT_SUBSCRIPTION));
    EXPECT_FALSE(codes->supports(DiscoveryCommands::SET_CURRENT_EVENT_SOURCES));
}

TEST_F(DeviceSupportedCommandCodesTest, CommandCodeAnswersMayArriveInAnyOrder)
{
    using enum gpu::MessageType;

    parkCommandCodeQueries({0, 1, 2, 3});

    const auto codes = makeCodes();
    bool done = false;
    codes->refresh([&done]() { done = true; });

    ASSERT_THAT(queriedTypes, testing::ElementsAre(0, 1, 2, 3));

    answerParked(
        PLATFORM_ENVIRONMENTAL,
        {static_cast<uint8_t>(
            gpu::PlatformEnvironmentalCommands::GET_TEMPERATURE_READING)});
    answerParked(PCIE_LINK,
                 {static_cast<uint8_t>(
                     gpu::PcieLinkCommands::QueryScalarGroupTelemetryV1)});
    answerParked(
        NETWORK_PORT,
        {static_cast<uint8_t>(
            gpu::NetworkPortCommands::GetEthernetPortTelemetryCounters)});
    EXPECT_FALSE(done);
    EXPECT_TRUE(codes->supports(DiscoveryCommands::SET_CURRENT_EVENT_SOURCES));

    answerParked(
        DEVICE_CAPABILITY_DISCOVERY,
        {static_cast<uint8_t>(DiscoveryCommands::SET_EVENT_SUBSCRIPTION)});
    EXPECT_TRUE(done);

    EXPECT_TRUE(codes->supports(DiscoveryCommands::SET_EVENT_SUBSCRIPTION));
    EXPECT_FALSE(codes->supports(DiscoveryCommands::SET_CURRENT_EVENT_SOURCES));
    EXPECT_TRUE(codes->supports(
        gpu::NetworkPortCommands::GetEthernetPortTelemetryCounters));
    EXPECT_FALSE(
        codes->supports(gpu::NetworkPortCommands::GetPortNetworkAddresses));
    EXPECT_TRUE(
        codes->supports(gpu::PcieLinkCommands::QueryScalarGroupTelemetryV1));
    EXPECT_FALSE(codes->supports(gpu::PcieLinkCommands::ListPCIePorts));
    EXPECT_TRUE(codes->supports(
        gpu::PlatformEnvironmentalCommands::GET_TEMPERATURE_READING));
    EXPECT_FALSE(
        codes->supports(gpu::PlatformEnvironmentalCommands::GET_VOLTAGE));
}

TEST_F(DeviceSupportedCommandCodesTest,
       ATransportErrorOnOneCommandCodeQueryKeepsThePreviousSet)
{
    expectOneFailedQueryKeepsThePreviousSet(
        std::make_error_code(std::errc::timed_out), {});
}

TEST_F(DeviceSupportedCommandCodesTest,
       ADecodeErrorOnOneCommandCodeQueryKeepsThePreviousSet)
{
    std::vector<uint8_t> truncated = test_utils::buildSupportedListResponse(
        DiscoveryCommands::GET_SUPPORTED_COMMAND_CODES, test_utils::bitsOf({}));
    truncated.pop_back();

    expectOneFailedQueryKeepsThePreviousSet(std::error_code{}, truncated);
}

TEST_F(DeviceSupportedCommandCodesTest,
       AnErrorCompletionCodeOnOneCommandCodeQueryKeepsThePreviousSet)
{
    expectOneFailedQueryKeepsThePreviousSet(
        std::error_code{},
        buildErrorResponse(DiscoveryCommands::GET_SUPPORTED_COMMAND_CODES));
}

TEST_F(DeviceSupportedCommandCodesTest,
       ADeviceReportingNoMessageTypeSupportsNothing)
{
    answerWith({}, {0});

    const auto codes = makeCodes();
    refresh(codes);

    EXPECT_THAT(queriedTypes, testing::IsEmpty());
    EXPECT_FALSE(codes->supports(DiscoveryCommands::SET_EVENT_SUBSCRIPTION));
    EXPECT_FALSE(codes->supports(
        gpu::NetworkPortCommands::GetEthernetPortTelemetryCounters));
    EXPECT_FALSE(
        codes->supports(gpu::PcieLinkCommands::QueryScalarGroupTelemetryV1));
    EXPECT_FALSE(codes->supports(
        gpu::PlatformEnvironmentalCommands::GET_TEMPERATURE_READING));
}

TEST_F(DeviceSupportedCommandCodesTest,
       ARefreshDropsTheCommandsOfATypeNoLongerReported)
{
    using enum gpu::PlatformEnvironmentalCommands;

    answerWith({0, 3}, {static_cast<uint8_t>(GET_TEMPERATURE_READING)});
    const auto codes = makeCodes();
    refresh(codes);
    ASSERT_TRUE(codes->supports(GET_TEMPERATURE_READING));

    answerWith({0}, {static_cast<uint8_t>(GET_TEMPERATURE_READING)});
    refresh(codes);

    EXPECT_FALSE(codes->supports(GET_TEMPERATURE_READING));
}

TEST_F(DeviceSupportedCommandCodesTest,
       TheCompletionHandlerRunsOnceWithTheNewSet)
{
    using enum gpu::PlatformEnvironmentalCommands;

    answerWith({0, 1, 2, 3}, {static_cast<uint8_t>(GET_TEMPERATURE_READING)});

    const auto codes = makeCodes();
    int completions = 0;
    std::vector<uint8_t> queriedAtCompletion;
    bool temperatureSupported = false;
    bool voltageSupported = true;
    codes->refresh([&]() {
        ++completions;
        queriedAtCompletion = queriedTypes;
        temperatureSupported = codes->supports(GET_TEMPERATURE_READING);
        voltageSupported = codes->supports(GET_VOLTAGE);
    });

    EXPECT_EQ(completions, 1);
    EXPECT_THAT(queriedAtCompletion, testing::ElementsAre(0, 1, 2, 3));
    EXPECT_TRUE(temperatureSupported);
    EXPECT_FALSE(voltageSupported);
}

TEST_F(DeviceSupportedCommandCodesTest,
       ThePreviousSetIsKeptUntilEveryAnswerHasArrived)
{
    using enum gpu::MessageType;
    using enum gpu::PlatformEnvironmentalCommands;

    answerWith({3}, {static_cast<uint8_t>(GET_TEMPERATURE_READING)});
    const auto codes = makeCodes();
    refresh(codes);

    parkCommandCodeQueries({0, 3});
    codes->refresh(nullptr);
    answerParked(PLATFORM_ENVIRONMENTAL, {static_cast<uint8_t>(GET_VOLTAGE)});

    EXPECT_TRUE(codes->supports(GET_TEMPERATURE_READING));
    EXPECT_FALSE(codes->supports(GET_VOLTAGE));

    answerParked(DEVICE_CAPABILITY_DISCOVERY, {});

    EXPECT_FALSE(codes->supports(GET_TEMPERATURE_READING));
    EXPECT_TRUE(codes->supports(GET_VOLTAGE));
}

TEST_F(DeviceSupportedCommandCodesTest,
       ADeferredRefreshWaitsForEveryOutstandingAnswer)
{
    using enum gpu::MessageType;
    using enum gpu::PlatformEnvironmentalCommands;

    parkCommandCodeQueries({0, 3});

    const auto codes = makeCodes();
    int completions = 0;
    codes->refresh([&completions]() { ++completions; });
    ASSERT_EQ(parkedQueries.size(), 2U);

    codes->refresh(nullptr);

    answerParked(PLATFORM_ENVIRONMENTAL,
                 {static_cast<uint8_t>(GET_TEMPERATURE_READING)});
    EXPECT_EQ(completions, 0);
    EXPECT_EQ(messageTypeQueries, 1);

    answerParked(DEVICE_CAPABILITY_DISCOVERY, {});
    EXPECT_EQ(completions, 1);
    EXPECT_EQ(messageTypeQueries, 2);
    ASSERT_EQ(parkedQueries.size(), 2U);

    answerParked(DEVICE_CAPABILITY_DISCOVERY, {});
    answerParked(PLATFORM_ENVIRONMENTAL, {static_cast<uint8_t>(GET_VOLTAGE)});

    EXPECT_EQ(completions, 1);
    EXPECT_FALSE(codes->supports(GET_TEMPERATURE_READING));
    EXPECT_TRUE(codes->supports(GET_VOLTAGE));
}

TEST_F(DeviceSupportedCommandCodesTest, ADeferredRefreshRunsAfterAFailedOne)
{
    using enum gpu::MessageType;

    parkCommandCodeQueries({0, 3});

    const auto codes = makeCodes();
    codes->refresh(nullptr);
    ASSERT_EQ(parkedQueries.size(), 2U);

    codes->refresh(nullptr);

    completeParked(DEVICE_CAPABILITY_DISCOVERY,
                   std::make_error_code(std::errc::timed_out), {});
    EXPECT_EQ(messageTypeQueries, 1);

    answerParked(PLATFORM_ENVIRONMENTAL, {});
    EXPECT_EQ(messageTypeQueries, 2);
}

TEST_F(DeviceSupportedCommandCodesTest,
       ADeferredRefreshCallsItsCompletionHandler)
{
    using enum gpu::MessageType;

    parkCommandCodeQueries({3});

    const auto codes = makeCodes();
    int firstCompletions = 0;
    int deferredCompletions = 0;
    codes->refresh([&firstCompletions]() { ++firstCompletions; });
    codes->refresh([&deferredCompletions]() { ++deferredCompletions; });
    codes->refresh(nullptr);

    answerParked(PLATFORM_ENVIRONMENTAL, {});
    EXPECT_EQ(firstCompletions, 1);
    EXPECT_EQ(deferredCompletions, 0);

    codes->refresh(nullptr);

    answerParked(PLATFORM_ENVIRONMENTAL, {});
    EXPECT_EQ(firstCompletions, 1);
    EXPECT_EQ(deferredCompletions, 1);

    answerParked(PLATFORM_ENVIRONMENTAL, {});
    EXPECT_EQ(firstCompletions, 1);
    EXPECT_EQ(deferredCompletions, 1);
}

TEST_F(DeviceSupportedCommandCodesTest,
       ADeferredRefreshCallsItsCompletionHandlerAfterAFailedOne)
{
    using enum gpu::MessageType;
    using enum gpu::PlatformEnvironmentalCommands;

    parkCommandCodeQueries({3});

    const auto codes = makeCodes();
    int firstCompletions = 0;
    int deferredCompletions = 0;
    codes->refresh([&firstCompletions]() { ++firstCompletions; });
    codes->refresh([&deferredCompletions]() { ++deferredCompletions; });

    completeParked(PLATFORM_ENVIRONMENTAL,
                   std::make_error_code(std::errc::timed_out), {});
    EXPECT_EQ(firstCompletions, 1);
    EXPECT_EQ(deferredCompletions, 0);

    answerParked(PLATFORM_ENVIRONMENTAL, {static_cast<uint8_t>(GET_VOLTAGE)});
    EXPECT_EQ(firstCompletions, 1);
    EXPECT_EQ(deferredCompletions, 1);
    EXPECT_TRUE(codes->supports(GET_VOLTAGE));
    EXPECT_FALSE(codes->supports(GET_TEMPERATURE_READING));
}

TEST_F(DeviceSupportedCommandCodesTest,
       ARefreshFromTheCompletionHandlerReadsTheSetAgain)
{
    using enum gpu::MessageType;
    using enum gpu::PlatformEnvironmentalCommands;

    parkCommandCodeQueries({3});

    const auto codes = makeCodes();
    int firstCompletions = 0;
    int secondCompletions = 0;
    codes->refresh([&]() {
        ++firstCompletions;
        codes->refresh([&secondCompletions]() { ++secondCompletions; });
    });
    ASSERT_EQ(parkedQueries.size(), 1U);

    answerParked(PLATFORM_ENVIRONMENTAL,
                 {static_cast<uint8_t>(GET_TEMPERATURE_READING)});
    EXPECT_EQ(firstCompletions, 1);
    EXPECT_EQ(secondCompletions, 0);
    ASSERT_EQ(parkedQueries.size(), 1U);

    answerParked(PLATFORM_ENVIRONMENTAL, {static_cast<uint8_t>(GET_VOLTAGE)});
    EXPECT_EQ(firstCompletions, 1);
    EXPECT_EQ(secondCompletions, 1);
    EXPECT_FALSE(codes->supports(GET_TEMPERATURE_READING));
    EXPECT_TRUE(codes->supports(GET_VOLTAGE));
}

TEST_F(DeviceSupportedCommandCodesTest,
       AnswersArrivingAfterDestructionAreIgnored)
{
    using enum gpu::MessageType;

    parkCommandCodeQueries({0, 3});

    auto codes = makeCodes();
    bool done = false;
    codes->refresh([&done]() { done = true; });
    ASSERT_EQ(parkedQueries.size(), 2U);

    codes.reset();

    answerParked(DEVICE_CAPABILITY_DISCOVERY, {});
    answerParked(PLATFORM_ENVIRONMENTAL, {});
    EXPECT_FALSE(done);
}

} // namespace
