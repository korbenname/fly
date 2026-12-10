#pragma once

#include <cstdint>
#include <chrono>


struct FlightState
{
    bool received =false;

    std::uint8_t arming_state = 0;
    std::uint8_t nav_state = 0;

    bool failsafe = false;

    std::uint64_t timestamp = 0;

    std::chrono::steady_clock::time_point last_received{};


};










