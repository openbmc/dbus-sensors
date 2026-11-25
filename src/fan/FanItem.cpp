#include "FanItem.hpp"

#include "PresenceGpio.hpp"
#include "Utils.hpp"

#include <boost/asio/error.hpp>
#include <boost/asio/io_context.hpp>
#include <sdbusplus/asio/object_server.hpp>

#include <chrono>
#include <memory>
#include <string>
#include <utility>
#include <vector>

static constexpr unsigned int pollIntervalMs = 1000;

FanItem::FanItem(sdbusplus::asio::object_server& objectServer,
                 boost::asio::io_context& io, const std::string& name,
                 const std::string& sensorPath,
                 std::shared_ptr<PresenceGpio> presenceGpio) :
    objServer(objectServer), pollTimer(io), presence(std::move(presenceGpio))
{
    std::string path = "/xyz/openbmc_project/inventory/" + escapeName(name);

    itemIface =
        objectServer.add_interface(path, "xyz.openbmc_project.Inventory.Item");
    itemIface->register_property("PrettyName",
                                 std::string()); // unused property
    itemIface->register_property("Present", presence->isPresent());
    itemIface->initialize();

    itemAssoc = objectServer.add_interface(path, association::interface);
    itemAssoc->register_property(
        "Associations",
        std::vector<Association>{{"sensors", "inventory", sensorPath}});
    itemAssoc->initialize();
}

FanItem::~FanItem()
{
    pollTimer.cancel();
    objServer.remove_interface(itemIface);
    objServer.remove_interface(itemAssoc);
}

void FanItem::start()
{
    update();
}

void FanItem::update()
{
    itemIface->set_property("Present", presence->isPresent());

    std::weak_ptr<FanItem> weakRef = weak_from_this();
    pollTimer.expires_after(std::chrono::milliseconds(pollIntervalMs));
    pollTimer.async_wait([weakRef](const boost::system::error_code& ec) {
        if (ec == boost::asio::error::operation_aborted)
        {
            return;
        }
        std::shared_ptr<FanItem> self = weakRef.lock();
        if (self)
        {
            self->update();
        }
    });
}
