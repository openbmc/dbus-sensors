#pragma once

#include <gpiod.hpp>
#include <sdbusplus/async.hpp>

#include <chrono>
#include <functional>
#include <memory>
#include <string>

namespace gpio
{

/** @brief Class to handle General Purpose Input interface */
class GPIInterface
{
  public:
    using Callback_t = std::function<sdbusplus::async::task<>(bool)>;

    GPIInterface() = delete;

    /**
     * @brief Constructor to configure the GPI interface in read event mode
     *
     * @param[in] timeout - fdio wait timeout. Must be non-zero if
     * requestStop() is used; zero waits without a timeout and suits
     * monitors that are never stopped.
     */
    GPIInterface(
        sdbusplus::async::context& ctx, const std::string& consumerName,
        const std::string& pinName, bool activeLow,
        Callback_t updateStateCallback,
        std::chrono::microseconds timeout = std::chrono::microseconds(0));

    /**
     * @brief Start the GPI Interface
     *
     * Reads the initial state and then monitors line events until the
     * context stops or requestStop() is called.
     */
    auto start() -> sdbusplus::async::task<>;

    /**
     * @brief Request the monitoring started by start() to stop
     *
     * The request is observed when the fdio wait wakes up, within one
     * timeout period on an idle line. Requires a non-zero timeout,
     * because an idle line without one never wakes.
     *
     * @throw std::logic_error if constructed with a zero timeout
     */
    auto requestStop() -> void;

  private:
    /** @brief Read the gpi state asynchronously */
    auto readGPIAsync() -> sdbusplus::async::task<>;

    /** @brief Read the gpi state asynchronously based on gpi event */
    auto readGPIAsyncEvent() -> sdbusplus::async::task<>;

    /**
     * @brief Wait for a line event
     *
     * With a timeout configured, wakes periodically to observe requestStop().
     *
     * @return true if the line became readable, false if a stop was requested
     */
    auto waitForEvent() -> sdbusplus::async::task<bool>;

    /** @brief Check whether monitoring has been asked to stop */
    auto isStopRequested() const -> bool
    {
        return stopRequested || ctx.stop_requested();
    }

    sdbusplus::async::context& ctx;
    std::string pinName;
    Callback_t updateStateCallback;
    std::chrono::microseconds timeout;
    gpiod::line line;
    bool stopRequested = false;
    /** File descriptor based async event handler */
    std::unique_ptr<sdbusplus::async::fdio> fdioInstance;
};

} // namespace gpio
