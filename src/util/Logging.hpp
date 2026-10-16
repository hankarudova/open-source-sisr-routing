#pragma once

#include <chrono>

#ifdef LOG_DEBUG
    #define LOGD(x) std::cout << "[DEBUG] " << x << std::endl
#else
    #define LOGD(x)
#endif

#ifdef LOG_INFO
    #define LOGI(x) std::cout << "[INFO] " << x << std::endl
#else
    #define LOGI(x)
#endif

// Unconditional — fatal errors where the program cannot continue
#define LOGE(x) std::cerr << "[ERROR] " << x << std::endl

// Auto-enable LOG_BUG when validation is on — no point validating if bugs aren't reported
#if defined(VALIDATION_ENABLED) && !defined(LOG_BUG)
    #define LOG_BUG
#endif

#ifdef LOG_BUG
    #define LOGB(x) std::cerr << "[BUG] " << x << std::endl
#else
    #define LOGB(x)
#endif

#ifdef LOG_TIMING
    #define TIMER_START(name) \
        auto _timer_start_##name = std::chrono::high_resolution_clock::now()

    #define TIMER_END(name) \
        do { \
            auto _timer_end_##name = std::chrono::high_resolution_clock::now(); \
            auto _timer_duration_##name = std::chrono::duration_cast<std::chrono::microseconds>( \
                _timer_end_##name - _timer_start_##name).count(); \
            std::cout << "[TIMING] " << #name << ": " << _timer_duration_##name << " us" << std::endl; \
        } while(0)

    #define TIMER_END_MS(name) \
        do { \
            auto _timer_end_##name = std::chrono::high_resolution_clock::now(); \
            auto _timer_duration_##name = std::chrono::duration_cast<std::chrono::milliseconds>( \
                _timer_end_##name - _timer_start_##name).count(); \
            std::cout << "[TIMING] " << #name << ": " << _timer_duration_##name << " ms" << std::endl; \
        } while(0)

    // Accumulating timer for measuring total time across multiple calls
    #define TIMER_ACCUM_DECLARE(name) \
        static long long _timer_accum_##name = 0; \
        static int _timer_accum_count_##name = 0

    #define TIMER_ACCUM_START(name) \
        auto _timer_accum_start_##name = std::chrono::high_resolution_clock::now()

    #define TIMER_ACCUM_END(name) \
        do { \
            auto _timer_accum_end_##name = std::chrono::high_resolution_clock::now(); \
            _timer_accum_##name += std::chrono::duration_cast<std::chrono::microseconds>( \
                _timer_accum_end_##name - _timer_accum_start_##name).count(); \
            _timer_accum_count_##name++; \
        } while(0)

    #define TIMER_ACCUM_REPORT(name) \
        std::cout << "[TIMING] " << #name << " total: " << _timer_accum_##name << " us over " \
                  << _timer_accum_count_##name << " calls (avg: " \
                  << (_timer_accum_count_##name > 0 ? _timer_accum_##name / _timer_accum_count_##name : 0) \
                  << " us)" << std::endl

    #define TIMER_ACCUM_RESET(name) \
        do { _timer_accum_##name = 0; _timer_accum_count_##name = 0; } while(0)

#else
    #define TIMER_START(name)
    #define TIMER_END(name)
    #define TIMER_END_MS(name)
    #define TIMER_ACCUM_DECLARE(name)
    #define TIMER_ACCUM_START(name)
    #define TIMER_ACCUM_END(name)
    #define TIMER_ACCUM_REPORT(name)
    #define TIMER_ACCUM_RESET(name)
#endif


