/*
 * SPDX-FileCopyrightText: Copyright OpenBMC Authors
 * SPDX-License-Identifier: Apache-2.0
 */

#include "MctpMockTestBase.hpp"
#include "MockMctpRequester.hpp"
#include "NvidiaGpuMctpVdm.hpp"
#include "NvidiaSensorConfig.hpp"
#include "NvidiaSmaDevice.hpp"
#include "OcpMctpVdm.hpp"
#include "TestUtils.hpp"
#include "Thresholds.hpp"
#include "Utils.hpp"

#include <MessagePackUnpackUtils.hpp>
#include <sdbusplus/exception.hpp>
#include <sdbusplus/message/native_types.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <system_error>
#include <utility>
#include <vector>

#include <gmock/gmock.h>
#include <gtest/gtest.h>

namespace
{

constexpr uint8_t defaultEid = 20;

constexpr uint8_t smaInternalSensorId = 17;

// Short enough that a second poll round lands well inside pollTimeout.
constexpr uint64_t fastPollMs = 10;

// Upper bound on how long the read loop may take to poll again.
constexpr std::chrono::seconds pollTimeout{5};

// Several fastPollMs intervals, so a loop that kept running would be caught.
constexpr std::chrono::seconds quietWindow{1};

// A read of dynamic thresholds that timed out is sent again as soon as the
// io_context runs.
constexpr std::chrono::milliseconds noRetryDelay{0};

// A GetLeakDetectionInfo response reporting one leak sensor, so the device
// creates one.
std::vector<uint8_t> buildOneLeakSensorResponse()
{
    // numSensors + numThresholdLevels + one sensor of sensorId, leakState and
    // adcReadingMv, with no thresholds
    const uint16_t dataSize = 1 + 1 + (1 + 1 + 2);

    std::vector<uint8_t> buf(
        ocp::accelerator_management::commonResponseSize + dataSize);
    PackBuffer pack(buf);
    ocp::accelerator_management::packHeader(
        pack, gpu::nvidiaPciVendorId,
        ocp::accelerator_management::MessageType::RESPONSE, 0,
        static_cast<uint8_t>(gpu::MessageType::PLATFORM_ENVIRONMENTAL));
    pack.pack(static_cast<uint8_t>(
        gpu::PlatformEnvironmentalCommands::GET_LEAK_DETECTION_INFO));
    pack.pack(static_cast<uint8_t>(
        ocp::accelerator_management::CompletionCode::SUCCESS));
    pack.pack(static_cast<uint16_t>(0)); // reserved
    pack.pack(dataSize);
    pack.pack(static_cast<uint8_t>(1));  // numSensors
    pack.pack(static_cast<uint8_t>(0));  // numThresholdLevels
    pack.pack(static_cast<uint8_t>(0));  // sensorId
    pack.pack(static_cast<uint8_t>(0));  // leakState
    pack.pack(static_cast<uint16_t>(0)); // adcReadingMv
    return buf;
}

bool isLeakDetectionInfo(std::span<const uint8_t> request)
{
    return request[ocp::accelerator_management::messageHeaderSize] ==
           static_cast<uint8_t>(
               gpu::PlatformEnvironmentalCommands::GET_LEAK_DETECTION_INFO);
}

// The reading an SMA answers with for a sensor it cannot read.
constexpr uint32_t noReading = 0xFFFFFFFF;

// The command and sensor id of a request reading one of an SMA's sensors, or
// nullopt for any other request.
std::optional<std::pair<gpu::PlatformEnvironmentalCommands, uint8_t>>
    requestedSensor(std::span<const uint8_t> request)
{
    UnpackBuffer unpack(request);
    ocp::accelerator_management::MessageType ocpMsgType{};
    uint8_t instanceId = 0;
    uint8_t msgType = 0;
    if (ocp::accelerator_management::unpackHeader(
            unpack, gpu::nvidiaPciVendorId, ocpMsgType, instanceId, msgType) !=
        0)
    {
        return std::nullopt;
    }

    uint8_t command = 0;
    uint8_t dataSize = 0;
    uint8_t sensorId = 0;
    unpack.unpack(command);
    unpack.unpack(dataSize);
    unpack.unpack(sensorId);

    if (unpack.getError() != 0 ||
        msgType !=
            static_cast<uint8_t>(gpu::MessageType::PLATFORM_ENVIRONMENTAL))
    {
        return std::nullopt;
    }

    const auto readingCommand =
        static_cast<gpu::PlatformEnvironmentalCommands>(command);
    switch (readingCommand)
    {
        case gpu::PlatformEnvironmentalCommands::GET_TEMPERATURE_READING:
        case gpu::PlatformEnvironmentalCommands::GET_CURRENT_POWER_DRAW:
        case gpu::PlatformEnvironmentalCommands::GET_VOLTAGE:
            return std::make_pair(readingCommand, sensorId);
        default:
            return std::nullopt;
    }
}

// Answer each sensor request with the id it asked for as the reading, in
// degrees, watts or volts, so a sensor's reading shows which id it polled.
// The ids in rejectedIds are rejected the way an SMA rejects a sensor it does
// not have, and the ids in noReadingIds are answered without a reading.
auto answerSensorRequests(std::vector<uint8_t> rejectedIds = {},
                          std::vector<uint8_t> noReadingIds = {})
{
    return [rejectedIds = std::move(rejectedIds),
            noReadingIds = std::move(noReadingIds)](
               uint8_t /*eid*/, std::span<const uint8_t> reqMsg,
               auto callback) {
        const auto sensor = requestedSensor(reqMsg);
        if (!sensor)
        {
            callback(std::error_code{}, std::span<const uint8_t>{});
            return;
        }
        const auto [command, sensorId] = *sensor;
        if (std::ranges::find(rejectedIds, sensorId) != rejectedIds.end())
        {
            const std::vector<uint8_t> response =
                test_utils::buildPlatformEnvErrorResponse(
                    command,
                    static_cast<uint8_t>(ocp::accelerator_management::
                                             CompletionCode::ERR_INVALID_DATA),
                    0);
            callback(std::error_code{}, response);
            return;
        }
        if (std::ranges::find(noReadingIds, sensorId) != noReadingIds.end())
        {
            const std::vector<uint8_t> response =
                test_utils::buildPlatformEnvSuccessResponse(command, noReading);
            callback(std::error_code{}, response);
            return;
        }

        std::vector<uint8_t> response;
        switch (command)
        {
            case gpu::PlatformEnvironmentalCommands::GET_CURRENT_POWER_DRAW:
                response = test_utils::buildPlatformEnvSuccessResponse(
                    command, static_cast<uint32_t>(sensorId) * 1000);
                break;
            case gpu::PlatformEnvironmentalCommands::GET_VOLTAGE:
                response = test_utils::buildPlatformEnvSuccessResponse(
                    command, static_cast<uint32_t>(sensorId) * 1000000);
                break;
            default:
                response = test_utils::buildPlatformEnvSuccessResponse(
                    command, static_cast<int32_t>(sensorId) * 256);
                break;
        }
        callback(std::error_code{}, response);
    };
}

class NvidiaSmaDeviceTest : public MctpMockTestBase
{
  protected:
    static std::shared_ptr<SmaDevice> createDevice(
        const std::string& name = "SMA", uint8_t eid = defaultEid,
        uint64_t pollRate = sensorPollRate.count(),
        const std::vector<SmaSensorConfig>& sensors = {
            {.kind = SmaSensorKind::Temperature,
             .id = smaInternalSensorId,
             .name = "SMA_Internal"}})
    {
        const std::string path = "/test/chassis/" + name;
        const NvidiaMctpVdmConfig config{
            .path = path, .name = name, .pollRate = pollRate};
        const SmaDeviceConfigs smaConfig{.sensors = sensors};
        return std::make_shared<SmaDevice>(config, smaConfig, bus(), eid,
                                           ioContext(), requester(), objects(),
                                           noRetryDelay);
    }

    static double sensorValue(const std::string& type,
                              const std::string& sensorName)
    {
        return getProperty<double>(
            "/xyz/openbmc_project/sensors/" + type + "/" + sensorName,
            "xyz.openbmc_project.Sensor.Value", "Value");
    }

    static std::string sensorUnit(const std::string& type,
                                  const std::string& sensorName)
    {
        return getProperty<std::string>(
            "/xyz/openbmc_project/sensors/" + type + "/" + sensorName,
            "xyz.openbmc_project.Sensor.Value", "Unit");
    }

    static double temperatureValue(const std::string& sensorName)
    {
        return sensorValue("temperature", sensorName);
    }

    static std::string temperatureUnit(const std::string& sensorName)
    {
        return sensorUnit("temperature", sensorName);
    }

    static std::vector<Association> sensorAssociations(
        const std::string& type, const std::string& sensorName)
    {
        return getProperty<std::vector<Association>>(
            "/xyz/openbmc_project/sensors/" + type + "/" + sensorName,
            "xyz.openbmc_project.Association.Definitions", "Associations");
    }
};

TEST_F(NvidiaSmaDeviceTest, ConstructorSetsPath)
{
    const std::string name = "sma_path";
    const std::shared_ptr<SmaDevice> device = createDevice(name);
    ASSERT_NE(device, nullptr);
    EXPECT_EQ(device->getPath(), "/test/chassis/" + name);
}

TEST_F(NvidiaSmaDeviceTest, InitSendsAtLeastOneRequest)
{
    EXPECT_CALL(mctpMock, sendRecvMsg)
        .Times(testing::AtLeast(1))
        .WillRepeatedly(mock_mctp::respondWith(
            std::make_error_code(std::errc::timed_out), {}));

    const std::shared_ptr<SmaDevice> device = createDevice();
    device->init();
    device->setOnline();
}

TEST_F(NvidiaSmaDeviceTest, SetOnlineBeforeSupportedCommandsAreRead)
{
    // No request is answered, so the supported command code refresh is
    // still in flight when DeviceManager marks the endpoint online.
    EXPECT_CALL(mctpMock, sendRecvMsg).Times(testing::AtLeast(1));

    const std::shared_ptr<SmaDevice> device = createDevice("sma_set_online");
    device->init();
    device->setOnline();
}

TEST_F(NvidiaSmaDeviceTest, ReadLoopStopsAfterDeviceIsDestroyed)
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
        const std::shared_ptr<SmaDevice> device =
            createDevice("sma_readloop", defaultEid, fastPollMs);
        device->init();
        device->setOnline();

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

// A device re-enumerated at a new EID keeps its sensors, so every one of them
// has to follow it there, the leak sensors included.
TEST_F(NvidiaSmaDeviceTest, SetEidRetargetsLeakSensors)
{
    constexpr uint8_t newEid = 30;
    std::vector<uint8_t> leakEids;
    ON_CALL(mctpMock, sendRecvMsg)
        .WillByDefault([&leakEids](uint8_t eid, std::span<const uint8_t> req,
                                   auto callback) {
            if (!isLeakDetectionInfo(req))
            {
                callback(std::make_error_code(std::errc::timed_out), {});
                return;
            }
            leakEids.push_back(eid);
            const std::vector<uint8_t> response = buildOneLeakSensorResponse();
            callback(std::error_code{}, response);
        });

    const std::shared_ptr<SmaDevice> device =
        createDevice("sma_set_eid", defaultEid, fastPollMs);
    device->init();
    ASSERT_TRUE(pumpIoUntil([&] { return !leakEids.empty(); }, pollTimeout));

    device->setEid(newEid);
    leakEids.clear();
    device->setOnline();

    ASSERT_TRUE(pumpIoUntil([&] { return !leakEids.empty(); }, pollTimeout));
    EXPECT_THAT(leakEids, testing::Each(newEid));
}

TEST_F(NvidiaSmaDeviceTest, PublishesEachConfiguredTemperatureSensorByName)
{
    ON_CALL(mctpMock, sendRecvMsg).WillByDefault(answerSensorRequests());

    const std::shared_ptr<SmaDevice> device = createDevice(
        "sma_temps", defaultEid, sensorPollRate.count(),
        {{.kind = SmaSensorKind::Temperature, .id = 16, .name = "SMA_Ext"},
         {.kind = SmaSensorKind::Temperature,
          .id = smaInternalSensorId,
          .name = "SMA_Internal"},
         {.kind = SmaSensorKind::Temperature, .id = 200, .name = "Board"}});
    device->init();
    device->setOnline();

    const std::string degrees =
        "xyz.openbmc_project.Sensor.Value.Unit.DegreesC";
    EXPECT_EQ(temperatureUnit("sma_temps_SMA_Ext"), degrees);
    EXPECT_EQ(temperatureUnit("sma_temps_SMA_Internal"), degrees);
    EXPECT_EQ(temperatureUnit("sma_temps_Board"), degrees);
}

TEST_F(NvidiaSmaDeviceTest, EachTemperatureSensorReadsItsOwnId)
{
    ON_CALL(mctpMock, sendRecvMsg).WillByDefault(answerSensorRequests());

    const std::shared_ptr<SmaDevice> device = createDevice(
        "sma_poll", defaultEid, sensorPollRate.count(),
        {{.kind = SmaSensorKind::Temperature, .id = 16, .name = "SMA_Ext"},
         {.kind = SmaSensorKind::Temperature, .id = 100, .name = "Board"}});
    device->init();
    device->setOnline();

    EXPECT_EQ(temperatureValue("sma_poll_SMA_Ext"), 16.0);
    EXPECT_EQ(temperatureValue("sma_poll_Board"), 100.0);
}

TEST_F(NvidiaSmaDeviceTest, PublishesNoSensorWhenNoneConfigured)
{
    std::vector<uint8_t> requestedIds;
    ON_CALL(mctpMock, sendRecvMsg)
        .WillByDefault(
            [&requestedIds](uint8_t /*eid*/, std::span<const uint8_t> reqMsg,
                            auto callback) {
                const auto sensor = requestedSensor(reqMsg);
                if (sensor)
                {
                    requestedIds.push_back(sensor->second);
                }
                callback(std::error_code{}, std::span<const uint8_t>{});
            });

    const std::shared_ptr<SmaDevice> device =
        createDevice("sma_no_temps", defaultEid, sensorPollRate.count(), {});
    device->init();
    device->setOnline();

    EXPECT_TRUE(requestedIds.empty());
    EXPECT_THROW(temperatureUnit("sma_no_temps_SMA_Internal"),
                 sdbusplus::exception_t);
}

TEST_F(NvidiaSmaDeviceTest, PublishesTemperatureSensorTheSmaRejects)
{
    ON_CALL(mctpMock, sendRecvMsg).WillByDefault(answerSensorRequests({19}));

    const std::shared_ptr<SmaDevice> device = createDevice(
        "sma_reject", defaultEid, sensorPollRate.count(),
        {{.kind = SmaSensorKind::Temperature, .id = 16, .name = "SMA_Ext"},
         {.kind = SmaSensorKind::Temperature, .id = 19, .name = "BusBar"},
         {.kind = SmaSensorKind::Temperature, .id = 217, .name = "CPU1_SoC"}});
    device->init();
    device->setOnline();

    EXPECT_EQ(temperatureValue("sma_reject_SMA_Ext"), 16.0);
    EXPECT_TRUE(std::isnan(temperatureValue("sma_reject_BusBar")));
    EXPECT_EQ(temperatureValue("sma_reject_CPU1_SoC"), 217.0);
}

TEST_F(NvidiaSmaDeviceTest, PublishesPowerAndVoltageSensorsTheSmaReports)
{
    ON_CALL(mctpMock, sendRecvMsg).WillByDefault(answerSensorRequests());

    const std::shared_ptr<SmaDevice> device = createDevice(
        "sma_hsc", defaultEid, sensorPollRate.count(),
        {{.kind = SmaSensorKind::Temperature, .id = 192, .name = "HSC"},
         {.kind = SmaSensorKind::Power, .id = 128, .name = "HSC"},
         {.kind = SmaSensorKind::Voltage, .id = 208, .name = "HSCC_Vout"}});
    device->init();
    device->setOnline();

    EXPECT_EQ(sensorValue("temperature", "sma_hsc_HSC"), 192.0);
    EXPECT_EQ(sensorUnit("power", "sma_hsc_HSC"),
              "xyz.openbmc_project.Sensor.Value.Unit.Watts");
    EXPECT_EQ(sensorValue("power", "sma_hsc_HSC"), 128.0);
    EXPECT_EQ(sensorUnit("voltage", "sma_hsc_HSCC_Vout"),
              "xyz.openbmc_project.Sensor.Value.Unit.Volts");
    EXPECT_EQ(sensorValue("voltage", "sma_hsc_HSCC_Vout"), 208.0);
}

TEST_F(NvidiaSmaDeviceTest, PublishesPowerAndVoltageSensorsWithoutAReading)
{
    ON_CALL(mctpMock, sendRecvMsg).WillByDefault(answerSensorRequests({}, {9}));

    const std::shared_ptr<SmaDevice> device = createDevice(
        "sma_unread", defaultEid, sensorPollRate.count(),
        {{.kind = SmaSensorKind::Power, .id = 128, .name = "HSC"},
         {.kind = SmaSensorKind::Power, .id = 9, .name = "Aux"},
         {.kind = SmaSensorKind::Voltage, .id = 9, .name = "Aux_Vin"}});
    device->init();
    device->setOnline();

    EXPECT_EQ(sensorValue("power", "sma_unread_HSC"), 128.0);
    EXPECT_TRUE(std::isnan(sensorValue("power", "sma_unread_Aux")));
    EXPECT_TRUE(std::isnan(sensorValue("voltage", "sma_unread_Aux_Vin")));
}

// An offline device stops polling, so every one of its sensors has to say so
// rather than keep its last reading, the leak sensors included.
TEST_F(NvidiaSmaDeviceTest, OfflineMarksLeakSensorsNonFunctional)
{
    bool leakQueried = false;
    ON_CALL(mctpMock, sendRecvMsg)
        .WillByDefault([&leakQueried](uint8_t /*eid*/,
                                      std::span<const uint8_t> req,
                                      auto callback) {
            if (!isLeakDetectionInfo(req))
            {
                callback(std::make_error_code(std::errc::timed_out), {});
                return;
            }
            leakQueried = true;
            const std::vector<uint8_t> response = buildOneLeakSensorResponse();
            callback(std::error_code{}, response);
        });

    const std::shared_ptr<SmaDevice> device =
        createDevice("sma_offline", defaultEid, fastPollMs);
    device->init();
    ASSERT_TRUE(pumpIoUntil([&] { return leakQueried; }, pollTimeout));

    const std::string leakPath =
        "/xyz/openbmc_project/sensors/voltage/sma_offline_LEAKDETECTOR_0";
    const std::string operationalStatus =
        "xyz.openbmc_project.State.Decorator.OperationalStatus";

    device->setOffline();
    EXPECT_FALSE(getProperty<bool>(leakPath, operationalStatus, "Functional"));

    device->setOnline();
    EXPECT_TRUE(getProperty<bool>(leakPath, operationalStatus, "Functional"));
}

TEST_F(NvidiaSmaDeviceTest, PublishesTemperatureSensorThresholdsAsConfigured)
{
    ON_CALL(mctpMock, sendRecvMsg).WillByDefault(answerSensorRequests());

    const std::shared_ptr<SmaDevice> device = createDevice(
        "sma_thresholds", defaultEid, sensorPollRate.count(),
        {{.kind = SmaSensorKind::Temperature,
          .id = 18,
          .name = "GPU_VR",
          .thresholds = {{thresholds::Level::WARNING,
                          thresholds::Direction::HIGH, 120.0},
                         {thresholds::Level::CRITICAL,
                          thresholds::Direction::HIGH, 130.0},
                         {thresholds::Level::HARDSHUTDOWN,
                          thresholds::Direction::HIGH, 135.0}}},
         {.kind = SmaSensorKind::Temperature, .id = 16, .name = "SMA_Ext"}});
    device->init();
    device->setOnline();

    const std::string configured =
        "/xyz/openbmc_project/sensors/temperature/sma_thresholds_GPU_VR";
    EXPECT_EQ(getProperty<double>(
                  configured, "xyz.openbmc_project.Sensor.Threshold.Warning",
                  "WarningHigh"),
              120.0);
    EXPECT_EQ(getProperty<double>(
                  configured, "xyz.openbmc_project.Sensor.Threshold.Critical",
                  "CriticalHigh"),
              130.0);
    EXPECT_EQ(
        getProperty<double>(configured,
                            "xyz.openbmc_project.Sensor.Threshold.HardShutdown",
                            "HardShutdownHigh"),
        135.0);

    const std::string unconfigured =
        "/xyz/openbmc_project/sensors/temperature/sma_thresholds_SMA_Ext";
    EXPECT_EQ(temperatureValue("sma_thresholds_SMA_Ext"), 16.0);
    EXPECT_THROW(
        getProperty<double>(unconfigured,
                            "xyz.openbmc_project.Sensor.Threshold.Warning",
                            "WarningHigh"),
        sdbusplus::exception_t);
    EXPECT_THROW(
        getProperty<double>(unconfigured,
                            "xyz.openbmc_project.Sensor.Threshold.Critical",
                            "CriticalHigh"),
        sdbusplus::exception_t);
    EXPECT_THROW(
        getProperty<double>(unconfigured,
                            "xyz.openbmc_project.Sensor.Threshold.HardShutdown",
                            "HardShutdownHigh"),
        sdbusplus::exception_t);
}

bool isReadThermalParameters(std::span<const uint8_t> request)
{
    return request.size() > ocp::accelerator_management::messageHeaderSize &&
           request[ocp::accelerator_management::messageHeaderSize] ==
               static_cast<uint8_t>(
                   gpu::PlatformEnvironmentalCommands::READ_THERMAL_PARAMETERS);
}

// Answer sensor requests as answerSensorRequests does, and Read Thermal
// Parameters with thermalParameter, or with an error when it is nullopt.
auto answerWithThermalParameter(std::optional<int32_t> thermalParameter)
{
    return [thermalParameter, answerSensors = answerSensorRequests()](
               uint8_t eid, std::span<const uint8_t> reqMsg, auto callback) {
        if (!isReadThermalParameters(reqMsg))
        {
            answerSensors(eid, reqMsg, std::move(callback));
            return;
        }
        const auto command =
            gpu::PlatformEnvironmentalCommands::READ_THERMAL_PARAMETERS;
        const std::vector<uint8_t> response =
            thermalParameter
                ? test_utils::buildPlatformEnvSuccessResponse(command,
                                                              *thermalParameter)
                : test_utils::buildPlatformEnvErrorResponse(
                      command,
                      static_cast<uint8_t>(
                          ocp::accelerator_management::CompletionCode::
                              ERR_INVALID_DATA),
                      0);
        callback(std::error_code{}, response);
    };
}

SmaSensorConfig dynamicWarningSensor()
{
    return {.kind = SmaSensorKind::Temperature,
            .id = 16,
            .name = "SMA_Ext",
            .dynamicThresholds = {
                {thresholds::Level::WARNING, thresholds::Direction::HIGH,
                 std::numeric_limits<double>::quiet_NaN()}}};
}

TEST_F(NvidiaSmaDeviceTest, PublishesDynamicThresholdsTheSmaHolds)
{
    ON_CALL(mctpMock, sendRecvMsg)
        .WillByDefault(answerWithThermalParameter(120));

    const std::shared_ptr<SmaDevice> device =
        createDevice("sma_dynamic", defaultEid, sensorPollRate.count(),
                     {dynamicWarningSensor()});
    device->init();
    device->setOnline();

    EXPECT_EQ(temperatureValue("sma_dynamic_SMA_Ext"), 16.0);
    EXPECT_EQ(
        getProperty<double>(
            "/xyz/openbmc_project/sensors/temperature/sma_dynamic_SMA_Ext",
            "xyz.openbmc_project.Sensor.Threshold.Warning", "WarningHigh"),
        120.0);
}

using ThermalParameterAnswer = std::move_only_function<void(
    const std::error_code&, std::span<const uint8_t>)>;

// Answer sensor requests as answerSensorRequests(rejectedIds) does, and leave
// Read Thermal Parameters unanswered: its callback is kept in held, and each
// one is counted in reads.
auto holdThermalParameter(ThermalParameterAnswer& held, int& reads,
                          std::vector<uint8_t> rejectedIds = {})
{
    return [&held, &reads,
            answerSensors = answerSensorRequests(std::move(rejectedIds))](
               uint8_t eid, std::span<const uint8_t> reqMsg, auto callback) {
        if (isReadThermalParameters(reqMsg))
        {
            ++reads;
            held = std::move(callback);
            return;
        }
        answerSensors(eid, reqMsg, std::move(callback));
    };
}

// The answer to a read in flight when the device goes offline still publishes
// the sensor, which has to be in the state setOffline() leaves the others in.
TEST_F(NvidiaSmaDeviceTest, PublishesASensorNonFunctionalWhileOffline)
{
    int thermalReads = 0;
    ThermalParameterAnswer answerThermalParameter;
    ON_CALL(mctpMock, sendRecvMsg)
        .WillByDefault(
            holdThermalParameter(answerThermalParameter, thermalReads));

    const std::shared_ptr<SmaDevice> device =
        createDevice("sma_dynamic_late", defaultEid, sensorPollRate.count(),
                     {dynamicWarningSensor()});
    device->init();
    device->setOnline();
    device->setOffline();
    ASSERT_TRUE(answerThermalParameter);
    EXPECT_EQ(thermalReads, 1);

    const std::vector<uint8_t> response =
        test_utils::buildPlatformEnvSuccessResponse(
            gpu::PlatformEnvironmentalCommands::READ_THERMAL_PARAMETERS,
            int32_t{120});
    answerThermalParameter(std::error_code{}, response);

    const std::string sensorPath =
        "/xyz/openbmc_project/sensors/temperature/sma_dynamic_late_SMA_Ext";
    const std::string operationalStatus =
        "xyz.openbmc_project.State.Decorator.OperationalStatus";
    EXPECT_EQ(getProperty<double>(
                  sensorPath, "xyz.openbmc_project.Sensor.Threshold.Warning",
                  "WarningHigh"),
              120.0);
    EXPECT_FALSE(
        getProperty<bool>(sensorPath, operationalStatus, "Functional"));

    device->setOnline();
    EXPECT_TRUE(getProperty<bool>(sensorPath, operationalStatus, "Functional"));
}

// A read still in flight when the device is back online is not sent again,
// and its answer publishes the sensor functional. The SMA rejects the
// sensor's own reading here, so that no poll marks it functional instead.
TEST_F(NvidiaSmaDeviceTest, PublishesASensorFunctionalWhenBackOnline)
{
    int thermalReads = 0;
    ThermalParameterAnswer answerThermalParameter;
    ON_CALL(mctpMock, sendRecvMsg)
        .WillByDefault(
            holdThermalParameter(answerThermalParameter, thermalReads, {16}));

    const std::shared_ptr<SmaDevice> device =
        createDevice("sma_dynamic_return", defaultEid, sensorPollRate.count(),
                     {dynamicWarningSensor()});
    device->init();
    device->setOnline();
    device->setOffline();
    device->setOnline();
    ASSERT_TRUE(answerThermalParameter);
    EXPECT_EQ(thermalReads, 1);

    const std::vector<uint8_t> response =
        test_utils::buildPlatformEnvSuccessResponse(
            gpu::PlatformEnvironmentalCommands::READ_THERMAL_PARAMETERS,
            int32_t{120});
    answerThermalParameter(std::error_code{}, response);

    const std::string sensorPath =
        "/xyz/openbmc_project/sensors/temperature/sma_dynamic_return_SMA_Ext";
    EXPECT_EQ(getProperty<double>(
                  sensorPath, "xyz.openbmc_project.Sensor.Threshold.Warning",
                  "WarningHigh"),
              120.0);
    EXPECT_TRUE(getProperty<bool>(
        sensorPath, "xyz.openbmc_project.State.Decorator.OperationalStatus",
        "Functional"));
}

// Answer as holdThermalParameter(held, reads) does, except that the first
// timeouts Read Thermal Parameters requests time out.
auto timeOutThermalParameter(int timeouts, ThermalParameterAnswer& held,
                             int& reads)
{
    return [timeouts, &reads, hold = holdThermalParameter(held, reads)](
               uint8_t eid, std::span<const uint8_t> reqMsg, auto callback) {
        if (isReadThermalParameters(reqMsg) && reads < timeouts)
        {
            ++reads;
            callback(std::make_error_code(std::errc::timed_out), {});
            return;
        }
        hold(eid, reqMsg, std::move(callback));
    };
}

// A read that timed out is sent again, and the answer to that one publishes
// the sensor with its dynamic thresholds. The device is never taken online,
// and the sensors that wait for no read are published meanwhile.
TEST_F(NvidiaSmaDeviceTest, PublishesDynamicThresholdsReadAfterATimeout)
{
    int thermalReads = 0;
    ThermalParameterAnswer answerThermalParameter;
    ON_CALL(mctpMock, sendRecvMsg)
        .WillByDefault(
            timeOutThermalParameter(1, answerThermalParameter, thermalReads));

    const std::shared_ptr<SmaDevice> device = createDevice(
        "sma_dynamic_retry", defaultEid, sensorPollRate.count(),
        {dynamicWarningSensor(),
         {.kind = SmaSensorKind::Temperature, .id = 100, .name = "Board"}});
    device->init();
    EXPECT_EQ(thermalReads, 1);

    ASSERT_TRUE(pumpIoUntil([&] { return thermalReads >= 2; }, pollTimeout));
    ASSERT_TRUE(answerThermalParameter);
    EXPECT_THROW(temperatureUnit("sma_dynamic_retry_SMA_Ext"),
                 sdbusplus::exception_t);
    EXPECT_NO_THROW(temperatureUnit("sma_dynamic_retry_Board"));

    const std::vector<uint8_t> response =
        test_utils::buildPlatformEnvSuccessResponse(
            gpu::PlatformEnvironmentalCommands::READ_THERMAL_PARAMETERS,
            int32_t{120});
    answerThermalParameter(std::error_code{}, response);

    EXPECT_EQ(
        getProperty<double>(
            "/xyz/openbmc_project/sensors/temperature/sma_dynamic_retry_SMA_Ext",
            "xyz.openbmc_project.Sensor.Threshold.Warning", "WarningHigh"),
        120.0);
    EXPECT_EQ(thermalReads, 2);
}

// The SMA answers none of the attempts: each sensor is published without its
// dynamic thresholds after its last one, and no read follows it.
TEST_F(NvidiaSmaDeviceTest,
       PublishesWithoutDynamicThresholdsAfterTheLastAttempt)
{
    constexpr int unansweredReads = 2 * maxDynamicThresholdAttempts;
    int thermalReads = 0;
    ThermalParameterAnswer answerThermalParameter;
    ON_CALL(mctpMock, sendRecvMsg)
        .WillByDefault(timeOutThermalParameter(
            unansweredReads, answerThermalParameter, thermalReads));

    SmaSensorConfig second = dynamicWarningSensor();
    second.id = 216;
    second.name = "CPU1_Die";
    const std::shared_ptr<SmaDevice> device =
        createDevice("sma_dynamic_unanswered", defaultEid,
                     sensorPollRate.count(), {dynamicWarningSensor(), second});
    device->init();
    EXPECT_EQ(thermalReads, 2);

    ASSERT_TRUE(pumpIoUntil([&] { return thermalReads >= unansweredReads; },
                            pollTimeout));

    const std::string warning = "xyz.openbmc_project.Sensor.Threshold.Warning";
    EXPECT_NO_THROW(temperatureUnit("sma_dynamic_unanswered_SMA_Ext"));
    EXPECT_THROW(
        getProperty<double>(
            "/xyz/openbmc_project/sensors/temperature/sma_dynamic_unanswered_SMA_Ext",
            warning, "WarningHigh"),
        sdbusplus::exception_t);
    EXPECT_NO_THROW(temperatureUnit("sma_dynamic_unanswered_CPU1_Die"));
    EXPECT_THROW(
        getProperty<double>(
            "/xyz/openbmc_project/sensors/temperature/sma_dynamic_unanswered_CPU1_Die",
            warning, "WarningHigh"),
        sdbusplus::exception_t);
    EXPECT_EQ(thermalReads, unansweredReads);
    EXPECT_FALSE(answerThermalParameter);
}

// A read the SMA refuses publishes the sensor without its dynamic thresholds
// and is not sent again.
TEST_F(NvidiaSmaDeviceTest, ReadsDynamicThresholdsTheSmaRefusesOnce)
{
    int thermalReads = 0;
    ThermalParameterAnswer answerThermalParameter;
    ON_CALL(mctpMock, sendRecvMsg)
        .WillByDefault(
            holdThermalParameter(answerThermalParameter, thermalReads));

    const std::shared_ptr<SmaDevice> device =
        createDevice("sma_dynamic_once", defaultEid, sensorPollRate.count(),
                     {dynamicWarningSensor()});
    device->init();
    ASSERT_TRUE(answerThermalParameter);

    const std::vector<uint8_t> refusal =
        test_utils::buildPlatformEnvErrorResponse(
            gpu::PlatformEnvironmentalCommands::READ_THERMAL_PARAMETERS,
            static_cast<uint8_t>(
                ocp::accelerator_management::CompletionCode::ERR_INVALID_DATA),
            0);
    answerThermalParameter(std::error_code{}, refusal);

    EXPECT_NO_THROW(temperatureUnit("sma_dynamic_once_SMA_Ext"));
    EXPECT_THROW(
        getProperty<double>(
            "/xyz/openbmc_project/sensors/temperature/sma_dynamic_once_SMA_Ext",
            "xyz.openbmc_project.Sensor.Threshold.Warning", "WarningHigh"),
        sdbusplus::exception_t);
    EXPECT_EQ(thermalReads, 1);
}

// A read the SMA refuses after one that timed out publishes the sensor
// without its dynamic thresholds, and no read follows it.
TEST_F(NvidiaSmaDeviceTest,
       PublishesWithoutDynamicThresholdsRefusedAfterATimeout)
{
    int thermalReads = 0;
    ThermalParameterAnswer answerThermalParameter;
    ON_CALL(mctpMock, sendRecvMsg)
        .WillByDefault(
            timeOutThermalParameter(1, answerThermalParameter, thermalReads));

    const std::shared_ptr<SmaDevice> device =
        createDevice("sma_dynamic_retry_refused", defaultEid,
                     sensorPollRate.count(), {dynamicWarningSensor()});
    device->init();
    ASSERT_TRUE(pumpIoUntil([&] { return thermalReads >= 2; }, pollTimeout));
    ASSERT_TRUE(answerThermalParameter);

    const std::vector<uint8_t> refusal =
        test_utils::buildPlatformEnvErrorResponse(
            gpu::PlatformEnvironmentalCommands::READ_THERMAL_PARAMETERS,
            static_cast<uint8_t>(
                ocp::accelerator_management::CompletionCode::ERR_INVALID_DATA),
            0);
    answerThermalParameter(std::error_code{}, refusal);

    EXPECT_NO_THROW(temperatureUnit("sma_dynamic_retry_refused_SMA_Ext"));
    EXPECT_THROW(
        getProperty<double>(
            "/xyz/openbmc_project/sensors/temperature/sma_dynamic_retry_refused_SMA_Ext",
            "xyz.openbmc_project.Sensor.Threshold.Warning", "WarningHigh"),
        sdbusplus::exception_t);
    EXPECT_EQ(thermalReads, 2);
}

// A device that goes offline while a read waits to be sent again still gets
// the read, and its answer publishes the sensor in the state the device is
// in. Neither setOnline() nor setOffline() sends the read.
TEST_F(NvidiaSmaDeviceTest, ReadsDynamicThresholdsAgainWhileOffline)
{
    int thermalReads = 0;
    ThermalParameterAnswer answerThermalParameter;
    ON_CALL(mctpMock, sendRecvMsg)
        .WillByDefault(
            timeOutThermalParameter(1, answerThermalParameter, thermalReads));

    const std::shared_ptr<SmaDevice> device =
        createDevice("sma_dynamic_offline", defaultEid, sensorPollRate.count(),
                     {dynamicWarningSensor()});
    device->init();
    device->setOnline();
    device->setOffline();
    EXPECT_EQ(thermalReads, 1);

    ASSERT_TRUE(pumpIoUntil([&] { return thermalReads >= 2; }, pollTimeout));
    ASSERT_TRUE(answerThermalParameter);
    const std::vector<uint8_t> response =
        test_utils::buildPlatformEnvSuccessResponse(
            gpu::PlatformEnvironmentalCommands::READ_THERMAL_PARAMETERS,
            int32_t{120});
    answerThermalParameter(std::error_code{}, response);

    const std::string sensorPath =
        "/xyz/openbmc_project/sensors/temperature/sma_dynamic_offline_SMA_Ext";
    const std::string operationalStatus =
        "xyz.openbmc_project.State.Decorator.OperationalStatus";
    EXPECT_EQ(getProperty<double>(
                  sensorPath, "xyz.openbmc_project.Sensor.Threshold.Warning",
                  "WarningHigh"),
              120.0);
    EXPECT_FALSE(
        getProperty<bool>(sensorPath, operationalStatus, "Functional"));
    EXPECT_EQ(thermalReads, 2);

    device->setOnline();
    EXPECT_TRUE(getProperty<bool>(sensorPath, operationalStatus, "Functional"));
}

// A device destroyed while a read waits to be sent again takes the retry
// with it.
TEST_F(NvidiaSmaDeviceTest, SendsNoDynamicThresholdRetryForADestroyedDevice)
{
    int thermalReads = 0;
    ThermalParameterAnswer answerThermalParameter;
    ON_CALL(mctpMock, sendRecvMsg)
        .WillByDefault(
            timeOutThermalParameter(1, answerThermalParameter, thermalReads));

    std::weak_ptr<SmaDevice> destroyed;
    {
        const std::shared_ptr<SmaDevice> device =
            createDevice("sma_dynamic_gone", defaultEid, sensorPollRate.count(),
                         {dynamicWarningSensor()});
        device->init();
        destroyed = device;
    }
    EXPECT_EQ(destroyed.lock(), nullptr);

    drainPendingAsync();
    EXPECT_EQ(thermalReads, 1);
    EXPECT_FALSE(answerThermalParameter);
}

TEST_F(NvidiaSmaDeviceTest, PublishesWithoutDynamicThresholdsTheSmaRefuses)
{
    ON_CALL(mctpMock, sendRecvMsg)
        .WillByDefault(answerWithThermalParameter(std::nullopt));

    const std::shared_ptr<SmaDevice> device =
        createDevice("sma_dynamic_refused", defaultEid, sensorPollRate.count(),
                     {dynamicWarningSensor()});
    device->init();
    device->setOnline();

    EXPECT_EQ(temperatureValue("sma_dynamic_refused_SMA_Ext"), 16.0);
    EXPECT_THROW(
        getProperty<double>(
            "/xyz/openbmc_project/sensors/temperature/sma_dynamic_refused_SMA_Ext",
            "xyz.openbmc_project.Sensor.Threshold.Warning", "WarningHigh"),
        sdbusplus::exception_t);
}

constexpr const char* cpuItemPath = "/test/inventory/cpu/CPU_0";
constexpr const char* boardItemPath = "/test/inventory/board/Board";

// createDevice() puts the configuration of the device under this path.
const Association chassisAssociation{"chassis", "all_sensors", "/test/chassis"};

Association inventoryAssociation(const std::string& itemPath)
{
    return {"inventory", "sensors", itemPath};
}

TEST_F(NvidiaSmaDeviceTest, AssociatesEachSensorWithTheInventoryItNames)
{
    ON_CALL(mctpMock, sendRecvMsg)
        .WillByDefault(answerWithThermalParameter(120));

    SmaSensorConfig dynamic = dynamicWarningSensor();
    dynamic.inventory = "Board";
    const std::shared_ptr<SmaDevice> device = createDevice(
        "sma_inventory", defaultEid, sensorPollRate.count(),
        {{.kind = SmaSensorKind::Temperature,
          .id = 216,
          .name = "CPU1_Die",
          .inventory = "CPU_0"},
         dynamic,
         {.kind = SmaSensorKind::Power,
          .id = 128,
          .name = "HSC",
          .inventory = "Board"},
         {.kind = SmaSensorKind::Voltage,
          .id = 208,
          .name = "HSC_Vout",
          .inventory = "Board"},
         {.kind = SmaSensorKind::Temperature,
          .id = smaInternalSensorId,
          .name = "SMA_Internal"}});
    device->associateInventory("CPU_0", sdbusplus::object_path{cpuItemPath});
    device->associateInventory("Board", sdbusplus::object_path{boardItemPath});
    device->init();

    EXPECT_THAT(device->unassociatedInventory(), testing::IsEmpty());
    EXPECT_THAT(sensorAssociations("temperature", "sma_inventory_CPU1_Die"),
                testing::UnorderedElementsAre(
                    chassisAssociation, inventoryAssociation(cpuItemPath)));
    EXPECT_THAT(sensorAssociations("temperature", "sma_inventory_SMA_Ext"),
                testing::UnorderedElementsAre(
                    chassisAssociation, inventoryAssociation(boardItemPath)));
    EXPECT_THAT(sensorAssociations("power", "sma_inventory_HSC"),
                testing::UnorderedElementsAre(
                    chassisAssociation, inventoryAssociation(boardItemPath)));
    EXPECT_THAT(sensorAssociations("voltage", "sma_inventory_HSC_Vout"),
                testing::UnorderedElementsAre(
                    chassisAssociation, inventoryAssociation(boardItemPath)));
    EXPECT_THAT(sensorAssociations("temperature", "sma_inventory_SMA_Internal"),
                testing::ElementsAre(chassisAssociation));
}

TEST_F(NvidiaSmaDeviceTest, PublishesASensorWhoseInventoryIsNotFound)
{
    ON_CALL(mctpMock, sendRecvMsg).WillByDefault(answerSensorRequests());

    const std::shared_ptr<SmaDevice> device = createDevice(
        "sma_no_inventory", defaultEid, sensorPollRate.count(),
        {{.kind = SmaSensorKind::Temperature,
          .id = 216,
          .name = "CPU1_Die",
          .inventory = "CPU_0"}});
    device->init();
    device->setOnline();

    EXPECT_THAT(device->unassociatedInventory(), testing::ElementsAre("CPU_0"));
    EXPECT_EQ(temperatureValue("sma_no_inventory_CPU1_Die"), 216.0);
    EXPECT_THAT(sensorAssociations("temperature", "sma_no_inventory_CPU1_Die"),
                testing::ElementsAre(chassisAssociation));
}

TEST_F(NvidiaSmaDeviceTest, AssociatesPublishedSensorsOnceTheirInventoryIsFound)
{
    ON_CALL(mctpMock, sendRecvMsg).WillByDefault(answerSensorRequests());

    const std::shared_ptr<SmaDevice> device = createDevice(
        "sma_late", defaultEid, sensorPollRate.count(),
        {{.kind = SmaSensorKind::Temperature,
          .id = 216,
          .name = "CPU1_Die",
          .inventory = "CPU_0"},
         {.kind = SmaSensorKind::Temperature,
          .id = 217,
          .name = "CPU1_SoC",
          .inventory = "CPU_0"},
         {.kind = SmaSensorKind::Power,
          .id = 128,
          .name = "HSC",
          .inventory = "Board"},
         {.kind = SmaSensorKind::Temperature,
          .id = smaInternalSensorId,
          .name = "SMA_Internal"}});
    device->init();

    EXPECT_THAT(device->unassociatedInventory(),
                testing::UnorderedElementsAre("CPU_0", "Board"));
    EXPECT_THAT(sensorAssociations("temperature", "sma_late_CPU1_Die"),
                testing::ElementsAre(chassisAssociation));

    device->associateInventory("CPU_0", sdbusplus::object_path{cpuItemPath});

    EXPECT_THAT(device->unassociatedInventory(), testing::ElementsAre("Board"));
    EXPECT_THAT(sensorAssociations("temperature", "sma_late_CPU1_Die"),
                testing::UnorderedElementsAre(
                    chassisAssociation, inventoryAssociation(cpuItemPath)));
    EXPECT_THAT(sensorAssociations("temperature", "sma_late_CPU1_SoC"),
                testing::UnorderedElementsAre(
                    chassisAssociation, inventoryAssociation(cpuItemPath)));
    EXPECT_THAT(sensorAssociations("power", "sma_late_HSC"),
                testing::ElementsAre(chassisAssociation));
    EXPECT_THAT(sensorAssociations("temperature", "sma_late_SMA_Internal"),
                testing::ElementsAre(chassisAssociation));
}

// A sensor with a dynamic threshold is only published once the SMA has
// answered, which can be after its inventory was found.
TEST_F(NvidiaSmaDeviceTest, AssociatesASensorPublishedAfterItsInventoryIsFound)
{
    std::move_only_function<void(const std::error_code&,
                                 std::span<const uint8_t>)>
        thermalParameterReply;
    ON_CALL(mctpMock, sendRecvMsg)
        .WillByDefault([&thermalParameterReply](uint8_t /*eid*/,
                                                std::span<const uint8_t> reqMsg,
                                                auto callback) {
            if (isReadThermalParameters(reqMsg))
            {
                thermalParameterReply = std::move(callback);
                return;
            }
            callback(std::make_error_code(std::errc::timed_out), {});
        });

    SmaSensorConfig dynamic = dynamicWarningSensor();
    dynamic.inventory = "Board";
    const std::shared_ptr<SmaDevice> device = createDevice(
        "sma_pending", defaultEid, sensorPollRate.count(), {dynamic});
    device->init();
    ASSERT_TRUE(thermalParameterReply);
    EXPECT_THROW(sensorAssociations("temperature", "sma_pending_SMA_Ext"),
                 sdbusplus::exception_t);

    device->associateInventory("Board", sdbusplus::object_path{boardItemPath});
    const std::vector<uint8_t> response =
        test_utils::buildPlatformEnvSuccessResponse(
            gpu::PlatformEnvironmentalCommands::READ_THERMAL_PARAMETERS,
            int32_t{120});
    thermalParameterReply(std::error_code{}, response);

    EXPECT_THAT(sensorAssociations("temperature", "sma_pending_SMA_Ext"),
                testing::UnorderedElementsAre(
                    chassisAssociation, inventoryAssociation(boardItemPath)));
}

} // namespace
