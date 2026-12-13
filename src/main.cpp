#include "config.hpp"
#include "drone_runner.hpp"
#include "gs_runner.hpp"

#include <atomic>
#include <csignal>
#include <exception>
#include <iostream>

namespace wfb_ts::app
{

    static std::atomic<bool> g_running{ true };

    static void handle_signal(int /*signum*/)
    {
        g_running.store(false, std::memory_order_relaxed);
    }

}  // namespace wfb_ts::app

int main(int argc, char* argv[])
{
    std::signal(SIGINT, wfb_ts::app::handle_signal);
    std::signal(SIGTERM, wfb_ts::app::handle_signal);
    std::signal(SIGPIPE, SIG_IGN);

    try
    {
        wfb_ts::cli::AppConfig config;
        if (!wfb_ts::cli::parse_args(argc, argv, config))
        {
            return 0;
        }

        if (config.role == wfb_ts::cli::AppRole::GroundStation)
        {
            wfb_ts::runner::GroundStationRunner runner(config);
            runner.run(wfb_ts::app::g_running);
        }
        else
        {
            wfb_ts::runner::DroneRunner runner(config);
            runner.run(wfb_ts::app::g_running);
        }
    }
    catch (const std::exception& ex)
    {
        std::cerr << "Fatal error: " << ex.what() << "\n";
        return 1;
    }

    return 0;
}
