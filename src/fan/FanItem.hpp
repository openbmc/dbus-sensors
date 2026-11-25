#pragma once

#include "PresenceGpio.hpp"

#include <boost/asio/io_context.hpp>
#include <boost/asio/steady_timer.hpp>
#include <sdbusplus/asio/object_server.hpp>
#include <sdbusplus/message/native_types.hpp>

#include <memory>
#include <string>

// Inventory item of a fan with a presence GPIO, published at
// /xyz/openbmc_project/inventory/<name> and associated with the board that
// configures the fan.
class FanItem : public std::enable_shared_from_this<FanItem>
{
  public:
    FanItem(sdbusplus::asio::object_server& objectServer,
            boost::asio::io_context& io, const std::string& name,
            const sdbusplus::object_path& configPath,
            const std::string& sensorPath,
            std::shared_ptr<PresenceGpio> presenceGpio);
    FanItem(const FanItem&) = delete;
    FanItem& operator=(const FanItem&) = delete;
    ~FanItem();

    void start();

  private:
    sdbusplus::asio::object_server& objServer;
    boost::asio::steady_timer pollTimer;
    std::shared_ptr<PresenceGpio> presence;
    std::shared_ptr<sdbusplus::asio::dbus_interface> itemIface;
    std::shared_ptr<sdbusplus::asio::dbus_interface> fanIface;
    std::shared_ptr<sdbusplus::asio::dbus_interface> itemAssoc;

    void update();
};
