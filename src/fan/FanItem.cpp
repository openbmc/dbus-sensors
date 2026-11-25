#include "FanItem.hpp"

#include "PresenceGpio.hpp"
#include "Utils.hpp"

#include <boost/asio/error.hpp>
#include <boost/asio/io_context.hpp>
#include <sdbusplus/asio/object_server.hpp>
#include <sdbusplus/message/native_types.hpp>
#include <xyz/openbmc_project/Inventory/Item/Fan/common.hpp>
#include <xyz/openbmc_project/Inventory/Item/common.hpp>

#include <chrono>
#include <memory>
#include <string>
#include <utility>
#include <vector>

using ItemIntf = sdbusplus::common::xyz::openbmc_project::inventory::Item;
using ItemFanIntf =
    sdbusplus::common::xyz::openbmc_project::inventory::item::Fan;

static constexpr unsigned int pollIntervalMs = 1000;

FanItem::FanItem(sdbusplus::asio::object_server& objectServer,
                 boost::asio::io_context& io, const std::string& name,
                 const sdbusplus::object_path& configPath,
                 const std::string& sensorPath,
                 std::shared_ptr<PresenceGpio> presenceGpio) :
    objServer(objectServer), pollTimer(io), presence(std::move(presenceGpio))
{
    std::string path = "/xyz/openbmc_project/inventory/" + escapeName(name);

    itemIface = objectServer.add_interface(path, ItemIntf::interface);
    itemIface->register_property(ItemIntf::property_names::pretty_name, name);
    itemIface->register_property(ItemIntf::property_names::present,
                                 presence->isPresent());
    itemIface->initialize();

    fanIface = objectServer.add_interface(path, ItemFanIntf::interface);
    fanIface->initialize();

    itemAssoc = objectServer.add_interface(path, association::interface);
    itemAssoc->register_property(
        "Associations", std::vector<Association>{
                            {"sensors", "inventory", sensorPath},
                            {"cooling", "cooled_by", configPath.parent_path()},
                        });
    itemAssoc->initialize();
}

FanItem::~FanItem()
{
    pollTimer.cancel();
    objServer.remove_interface(itemIface);
    objServer.remove_interface(fanIface);
    objServer.remove_interface(itemAssoc);
}

void FanItem::start()
{
    update();
}

void FanItem::update()
{
    itemIface->set_property(ItemIntf::property_names::present,
                            presence->isPresent());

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
