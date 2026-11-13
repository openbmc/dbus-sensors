#include "GPIInterface.hpp"

#include <fcntl.h>

#include <gpiod.hpp>
#include <phosphor-logging/lg2.hpp>
#include <sdbusplus/async.hpp>

#include <cerrno>
#include <chrono>
#include <exception>
#include <memory>
#include <stdexcept>
#include <string>
#include <system_error>
#include <utility>

namespace gpio
{

PHOSPHOR_LOG2_USING;

GPIInterface::GPIInterface(
    sdbusplus::async::context& ctx, const std::string& consumerName,
    const std::string& pinName, bool activeLow, Callback_t updateStateCallback,
    std::chrono::microseconds timeout) :
    ctx(ctx), pinName(pinName),
    updateStateCallback(std::move(updateStateCallback)), timeout(timeout)
{
    if (!this->updateStateCallback)
    {
        throw std::runtime_error("updateStateCallback is not set");
    }
    line = gpiod::find_line(pinName);
    if (!line)
    {
        throw std::runtime_error("Failed to find GPI line for " + pinName);
    }
    try
    {
        line.request({consumerName, gpiod::line_request::EVENT_BOTH_EDGES,
                      activeLow ? gpiod::line_request::FLAG_ACTIVE_LOW : 0});
    }
    catch (std::exception& e)
    {
        throw std::runtime_error("Failed to request line for " + pinName +
                                 " with error " + e.what());
    }

    int lineFd = line.event_get_fd();
    if (lineFd < 0)
    {
        throw std::runtime_error(
            "Failed to get event fd for GPI line " + pinName);
    }

    // NOLINTNEXTLINE(cppcoreguidelines-pro-type-vararg)
    const auto flags = fcntl(lineFd, F_GETFL);
    if (flags < 0)
    {
        throw std::system_error(errno, std::system_category(),
                                "Failed to get GPI event fd flags");
    }
    // NOLINTNEXTLINE(cppcoreguidelines-pro-type-vararg)
    if (fcntl(lineFd, F_SETFL, flags | O_NONBLOCK) < 0)
    {
        throw std::system_error(errno, std::system_category(),
                                "Failed to set GPI event fd flags");
    }

    fdioInstance =
        std::make_unique<sdbusplus::async::fdio>(ctx, lineFd, timeout);
}

auto GPIInterface::start() -> sdbusplus::async::task<>
{
    // Read the initial GPI value
    co_await readGPIAsync();

    // Monitor the line for state changes
    co_await readGPIAsyncEvent();
}

auto GPIInterface::requestStop() -> void
{
    if (timeout == std::chrono::microseconds::zero())
    {
        throw std::logic_error(
            "requestStop() requires a non-zero timeout for GPI line " +
            pinName);
    }
    stopRequested = true;
}

auto GPIInterface::waitForEvent() -> sdbusplus::async::task<bool>
{
    while (true)
    {
        try
        {
            co_await fdioInstance->next();
            co_return true;
        }
        catch (const sdbusplus::async::fdio_timeout_exception&)
        {
            if (isStopRequested())
            {
                co_return false;
            }
        }
    }
}

auto GPIInterface::readGPIAsync() -> sdbusplus::async::task<>
{
    if (isStopRequested())
    {
        co_return;
    }

    auto lineValue = line.get_value();
    if (lineValue < 0)
    {
        error("Failed to read GPI line {LINENAME}", "LINENAME", pinName);
        co_return;
    }

    if (isStopRequested())
    {
        co_return;
    }
    co_await updateStateCallback(lineValue == gpiod::line_event::RISING_EDGE);

    co_return;
}

auto GPIInterface::readGPIAsyncEvent() -> sdbusplus::async::task<>
{
    while (!isStopRequested())
    {
        // Wait for the fd event for the line to change
        if (!co_await waitForEvent())
        {
            co_return;
        }

        if (isStopRequested())
        {
            co_return;
        }

        try
        {
            line.event_read();
        }
        catch (const std::system_error& e)
        {
            if (e.code().value() == EINTR || e.code().value() == EAGAIN ||
                e.code().value() == EWOULDBLOCK)
            {
                continue;
            }

            error("Failed to read GPI event for {LINENAME}: {ERR}", "LINENAME",
                  pinName, "ERR", e);
            throw;
        }

        if (isStopRequested())
        {
            co_return;
        }

        auto lineValue = line.get_value();
        if (isStopRequested())
        {
            co_return;
        }

        co_await updateStateCallback(
            lineValue == gpiod::line_event::RISING_EDGE);
    }

    co_return;
}

} // namespace gpio
