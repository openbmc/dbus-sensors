#pragma once

#include <boost/asio/io_context.hpp>
#include <boost/asio/posix/stream_descriptor.hpp>
#include <boost/asio/steady_timer.hpp>
#include <gpiod.hpp>
#include <phosphor-logging/commit.hpp>
#include <phosphor-logging/lg2.hpp>
#include <xyz/openbmc_project/State/Fan/event.hpp>

#include <memory>
#include <string>

class PresenceGpio
{
  public:
    PresenceGpio(const std::string& deviceType, const std::string& deviceName,
                 const std::string& gpioName, const std::string& inventoryPath);
    PresenceGpio(const PresenceGpio&) = delete;
    PresenceGpio& operator=(const PresenceGpio&) = delete;
    virtual ~PresenceGpio() = 0;

    virtual void monitorPresence() = 0;
    bool isPresent() const
    {
        return status;
    }

  protected:
    gpiod::line gpioLine;
    bool status = false;
    std::string deviceType;
    std::string deviceName;
    std::string gpioName;
    sdbusplus::object_path inventoryPath;

    void logPresent(const std::string& device, bool init)
    {
        if (init)
        {
            std::string summary = deviceType + " " + deviceName + " is present";
            lg2::info(summary.c_str());
        }
        else
        {
            std::string summary = deviceType + " " + deviceName + " Inserted";
            std::string msg = "OpenBMC.0.1." + deviceType + "Inserted";
            lg2::info(summary.c_str(), "REDFISH_MESSAGE_ID", msg.c_str(),
                      "REDFISH_MESSAGE_ARGS", device);
            lg2::commit(
                sdbusplus::event::xyz::openbmc_project::state::Fan::FanInserted(
                    "FAN_NAME", inventoryPath));
        }
    }

    void logRemoved(const std::string& device, bool init)
    {
        if (init)
        {
            std::string summary = deviceType + " " + deviceName + " is absent";
            lg2::error(summary.c_str());
        }
        else
        {
            std::string summary = deviceType + " " + deviceName + " Removed";
            std::string msg = "OpenBMC.0.1." + deviceType + "Removed";
            lg2::error(summary.c_str(), "REDFISH_MESSAGE_ID", msg.c_str(),
                       "REDFISH_MESSAGE_ARGS", device);
            lg2::commit(
                sdbusplus::event::xyz::openbmc_project::state::Fan::FanRemoved(
                    "FAN_NAME", inventoryPath));
        }
    }

    void updateAndTracePresence(int newValue, bool init = false);
};

class EventPresenceGpio :
    public PresenceGpio,
    public std::enable_shared_from_this<EventPresenceGpio>
{
  public:
    EventPresenceGpio(const std::string& deviceType,
                      const std::string& deviceName,
                      const std::string& gpioName,
                      const std::string& inventoryPath, bool inverted,
                      boost::asio::io_context& io);

    void monitorPresence() override;

  private:
    boost::asio::posix::stream_descriptor gpioFd;

    void read();
};

class PollingPresenceGpio :
    public PresenceGpio,
    public std::enable_shared_from_this<PollingPresenceGpio>
{
  public:
    PollingPresenceGpio(const std::string& deviceType,
                        const std::string& deviceName,
                        const std::string& gpioName,
                        const std::string& inventoryPath, bool inverted,
                        boost::asio::io_context& io);
    ~PollingPresenceGpio() override
    {
        // GPIO no longer being used so release/remove
        gpioLine.release();
    }
    void monitorPresence() override;

  private:
    boost::asio::steady_timer pollTimer;

    static inline void pollTimerHandler(
        const std::weak_ptr<PollingPresenceGpio>& weakRef,
        const boost::system::error_code& ec);
};
