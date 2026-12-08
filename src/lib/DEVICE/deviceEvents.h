#pragma once

#include <stdint.h>

#if defined(PLATFORM_ESP8266)
#include <Arduino.h>
#else
#include <atomic>
#endif

/**
 * @brief Pending device events, one slot per consumer.
 *
 * post() adds events to every slot and may be called from any task or ISR.
 * take() returns the events pending in one slot and clears them; each slot has exactly one consumer.
 *
 * Both are atomic with respect to each other, so an event posted while a consumer is taking is neither
 * lost nor delivered twice.
 */
class DeviceEventMailbox
{
public:
    enum { SLOTS = 2 };

    void post(uint32_t events)
    {
        for (unsigned slot = 0; slot < SLOTS; slot++)
        {
#if defined(PLATFORM_ESP8266)
            const uint32_t savedPS = xt_rsil(15);
            pending[slot] |= events;
            xt_wsr_ps(savedPS);
#else
            pending[slot].fetch_or(events);
#endif
        }
    }

    uint32_t take(unsigned slot)
    {
#if defined(PLATFORM_ESP8266)
        const uint32_t savedPS = xt_rsil(15);
        const uint32_t events = pending[slot];
        pending[slot] = 0;
        xt_wsr_ps(savedPS);
        return events;
#else
        return pending[slot].exchange(0);
#endif
    }

private:
#if defined(PLATFORM_ESP8266)
    // No std::atomic here: the ESP8266 toolchain has no library for the __atomic_* calls the compiler emits for
    // fetch_or/exchange. Interrupts are the only other context, so masking them is enough. The interrupt level is
    // saved and restored (not noInterrupts()/interrupts()) because post() is also called from ISRs.
    volatile uint32_t pending[SLOTS] = {};
#else
    std::atomic<uint32_t> pending[SLOTS] = {};
#endif
};
