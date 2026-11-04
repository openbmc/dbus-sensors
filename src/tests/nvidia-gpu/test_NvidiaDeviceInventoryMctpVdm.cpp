#include "MessagePackUnpackUtils.hpp"
#include "NvidiaGpuMctpVdm.hpp"
#include "OcpMctpVdm.hpp"

#include <array>
#include <cerrno>
#include <cstdint>
#include <span>
#include <string>
#include <variant>
#include <vector>

#include <gtest/gtest.h>

using namespace gpu;

namespace
{

std::vector<uint8_t> buildInventoryResponse(uint16_t dataSize,
                                            std::span<const uint8_t> data)
{
    std::vector<uint8_t> buf(
        ocp::accelerator_management::commonResponseSize + data.size());
    PackBuffer pbuf(buf);
    ocp::accelerator_management::packHeader(
        pbuf, gpu::nvidiaPciVendorId,
        ocp::accelerator_management::MessageType::RESPONSE, 1,
        static_cast<uint8_t>(MessageType::PLATFORM_ENVIRONMENTAL));
    pbuf.pack(static_cast<uint8_t>(
        PlatformEnvironmentalCommands::GET_INVENTORY_INFORMATION));
    pbuf.pack(static_cast<uint8_t>(
        ocp::accelerator_management::CompletionCode::SUCCESS));
    pbuf.pack(static_cast<uint16_t>(0)); // reserved
    pbuf.pack(dataSize);
    for (const uint8_t byte : data)
    {
        pbuf.pack(byte);
    }
    EXPECT_EQ(pbuf.getError(), 0);
    return buf;
}

int decodeInventory(std::span<const uint8_t> buf, InventoryPropertyId id,
                    InventoryValue& info)
{
    ocp::accelerator_management::CompletionCode cc =
        ocp::accelerator_management::CompletionCode::ERROR;
    uint16_t reasonCode = 0;
    return decodeGetInventoryInformationResponse(buf, cc, reasonCode, id, info);
}

} // namespace

TEST(NvidiaGpuMctpVdmTest, EncodeGetInventoryInformationRequest)
{
    std::array<uint8_t, 256> buf{};
    uint8_t instanceId = 1;
    uint8_t propertyId =
        static_cast<uint8_t>(InventoryPropertyId::BOARD_PART_NUMBER);

    auto rc = encodeGetInventoryInformationRequest(instanceId, propertyId, buf);
    EXPECT_EQ(rc, 0);

    UnpackBuffer ubuf(std::span<const uint8_t>(buf.data(), buf.size()));
    ocp::accelerator_management::MessageType msgType{};
    uint8_t recvInstanceId = 0;
    uint8_t recvMsgType = 0;
    EXPECT_EQ(ocp::accelerator_management::unpackHeader(
                  ubuf, gpu::nvidiaPciVendorId, msgType, recvInstanceId,
                  recvMsgType),
              0);

    uint8_t command = 0;
    ubuf.unpack(command);
    EXPECT_EQ(command,
              static_cast<uint8_t>(
                  PlatformEnvironmentalCommands::GET_INVENTORY_INFORMATION));
    uint8_t dataSize = 0;
    ubuf.unpack(dataSize);
    EXPECT_EQ(dataSize, sizeof(propertyId));
    uint8_t recvPropertyId = 0;
    ubuf.unpack(recvPropertyId);
    EXPECT_EQ(recvPropertyId, propertyId);
    EXPECT_EQ(ubuf.getError(), 0);
}

TEST(NvidiaGpuMctpVdmTest, DecodeInventoryString)
{
    const std::array<uint8_t, 5> data = {'T', 'E', 'S', 'T', '1'};
    const std::vector<uint8_t> buf = buildInventoryResponse(data.size(), data);
    InventoryValue info;

    EXPECT_EQ(
        decodeInventory(buf, InventoryPropertyId::BOARD_PART_NUMBER, info), 0);
    ASSERT_TRUE(std::holds_alternative<std::string>(info));
    EXPECT_EQ(std::get<std::string>(info), "TEST1");
}

TEST(NvidiaGpuMctpVdmTest, DecodeInventoryDeviceGuid)
{
    const std::vector<uint8_t> guid = {0xDE, 0xAD, 0xBE, 0xEF,
                                       0x01, 0x23, 0x45, 0x67};
    const std::vector<uint8_t> buf = buildInventoryResponse(guid.size(), guid);
    InventoryValue info;

    EXPECT_EQ(decodeInventory(buf, InventoryPropertyId::DEVICE_GUID, info), 0);
    ASSERT_TRUE(std::holds_alternative<std::vector<uint8_t>>(info));
    EXPECT_EQ(std::get<std::vector<uint8_t>>(info), guid);
}

TEST(NvidiaGpuMctpVdmTest, DecodeInventoryStringDataSizeExceedsBuffer)
{
    const std::array<uint8_t, 1> data = {'T'};
    const std::vector<uint8_t> buf = buildInventoryResponse(200, data);
    InventoryValue info;

    EXPECT_EQ(decodeInventory(buf, InventoryPropertyId::BOARD_PART_NUMBER,
                              info),
              EINVAL);
}

TEST(NvidiaGpuMctpVdmTest, DecodeInventoryDeviceGuidDataSizeExceedsBuffer)
{
    const std::array<uint8_t, 1> data = {0xDE};
    const std::vector<uint8_t> buf = buildInventoryResponse(200, data);
    InventoryValue info;

    EXPECT_EQ(decodeInventory(buf, InventoryPropertyId::DEVICE_GUID, info),
              EINVAL);
}

TEST(NvidiaGpuMctpVdmTest, DecodeInventoryDataSizeOneByteShort)
{
    const std::array<uint8_t, 5> data = {'T', 'E', 'S', 'T', '1'};
    const std::vector<uint8_t> buf = buildInventoryResponse(6, data);
    InventoryValue info;

    EXPECT_EQ(decodeInventory(buf, InventoryPropertyId::SERIAL_NUMBER, info),
              EINVAL);
}

TEST(NvidiaGpuMctpVdmTest, DecodeInventoryDataSizeOutOfRange)
{
    const std::array<uint8_t, 1> data = {'T'};
    InventoryValue info;

    EXPECT_EQ(decodeInventory(buildInventoryResponse(0, data),
                              InventoryPropertyId::BOARD_PART_NUMBER, info),
              EINVAL);
    EXPECT_EQ(decodeInventory(
                  buildInventoryResponse(
                      static_cast<uint16_t>(maxInventoryDataSize + 1), data),
                  InventoryPropertyId::BOARD_PART_NUMBER, info),
              EINVAL);
}
