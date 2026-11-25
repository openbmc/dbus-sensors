#include "FanItem.hpp"

#include "PresenceGpio.hpp"
#include "Utils.hpp"

#include <boost/asio/error.hpp>
#include <boost/asio/io_context.hpp>
#include <phosphor-logging/lg2.hpp>
#include <sdbusplus/asio/object_server.hpp>
#include <sdbusplus/message/native_types.hpp>
#include <xyz/openbmc_project/Inventory/Item/Fan/common.hpp>
#include <xyz/openbmc_project/Inventory/Item/common.hpp>
#include <xyz/openbmc_project/State/Decorator/OperationalStatus/common.hpp>

#include <chrono>
#include <filesystem>
#include <fstream>
#include <memory>
#include <string>
#include <utility>
#include <vector>

using ItemIntf = sdbusplus::common::xyz::openbmc_project::inventory::Item;
using ItemFanIntf =
    sdbusplus::common::xyz::openbmc_project::inventory::item::Fan;
using OperationalStatusIntf = sdbusplus::common::xyz::openbmc_project::state::
    decorator::OperationalStatus;

static constexpr unsigned int pollIntervalMs = 1000;

FanItem::FanItem(sdbusplus::asio::object_server& objectServer,
                 boost::asio::io_context& io, const std::string& name,
                 const sdbusplus::object_path& configPath,
                 const std::string& sensorPath,
                 std::shared_ptr<PresenceGpio> presenceGpio,
                 const std::filesystem::path& faultPath) :
    objServer(objectServer), pollTimer(io), presence(std::move(presenceGpio)),
    faultPath(faultPath), name(name)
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

    if (!faultPath.empty())
    {
        statusIface =
            objectServer.add_interface(path, OperationalStatusIntf::interface);
        statusIface->register_property(
            OperationalStatusIntf::property_names::functional, functional);
        statusIface->initialize();
    }
}

FanItem::~FanItem()
{
    pollTimer.cancel();
    objServer.remove_interface(itemIface);
    objServer.remove_interface(fanIface);
    objServer.remove_interface(itemAssoc);
    objServer.remove_interface(statusIface);
}

void FanItem::start()
{
    update();
}

void FanItem::update()
{
    bool present = presence->isPresent();
    itemIface->set_property(ItemIntf::property_names::present, present);
    if (statusIface)
    {
        updateFunctional(present);
    }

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

// fanN_fault is only read while the fan is present. Some controllers
// also flag empty slots, reporting both motors of an empty slot as
// failed, so without the presence check every absent fan would be
// reported as failed.
void FanItem::updateFunctional(bool present)
{
    bool newFunctional = true;
    if (present)
    {
        std::ifstream faultFile(faultPath);
        int fault = 0;
        if (!(faultFile >> fault))
        {
            if (!faultReadFailed)
            {
                lg2::error("Failed to read '{PATH}'", "PATH", faultPath);
                faultReadFailed = true;
            }
            return;
        }
        faultReadFailed = false;
        newFunctional = fault == 0;
    }

    if (newFunctional == functional)
    {
        return;
    }
    functional = newFunctional;
    statusIface->set_property(OperationalStatusIntf::property_names::functional,
                              functional);

    // A failed fan that is pulled becomes functional again. PresenceGpio
    // already logs the removal, so do not report it as recovered.
    if (!present)
    {
        return;
    }

    if (functional)
    {
        lg2::info("{NAME} health status changed to OK", "NAME", name,
                  "REDFISH_MESSAGE_ID",
                  std::string("ResourceEvent.1.0.ResourceStatusChangedOK"),
                  "REDFISH_MESSAGE_ARGS", name + ",OK");
    }
    else
    {
        lg2::error(
            "{NAME} health status changed to Critical", "NAME", name,
            "REDFISH_MESSAGE_ID",
            std::string("ResourceEvent.1.0.ResourceStatusChangedCritical"),
            "REDFISH_MESSAGE_ARGS", name + ",Critical");
    }
}
