#pragma once

#include "targets.h"
#include "common.h"

/**
 * @brief The serial protocol in force on the receiver's primary UART.
 *
 * The config holds the protocol the user chose. A TX in MAVLink link mode says so in every
 * SYNC packet, and the receiver then runs MAVLink on the UART until the TX says otherwise.
 *
 * What the TX announces is kept here, in RAM, and never written to the config. Written there
 * it is committed to flash, and after a power cycle nothing remembers what the user had chosen:
 * an SBUS receiver that met a MAVLink mode TX once came back as a CRSF receiver.
 *
 * CONFIG is RxConfig. It is a template parameter so the host tests, where RxConfig is not
 * built, can run this with a stand-in.
 */
template <class CONFIG>
class RxSerialProtocol
{
public:
    explicit RxSerialProtocol(const CONFIG &config) : config(config) {}

    /**
     * @brief Take the link mode from a SYNC packet. Called from the radio ISR.
     * @param txLinkIsMavlink true if the TX is in MAVLink link mode
     * @return true if this changed the protocol in force, the serial port then has to be set up again
     */
    bool ICACHE_RAM_ATTR syncReceived(bool txLinkIsMavlink)
    {
        const eSerialProtocol before = inForce();
        txLinkMode = txLinkIsMavlink ? TxLinkMode::mavlink : TxLinkMode::normal;
        return inForce() != before;
    }

    /**
     * @brief true if the last SYNC packet came from a TX in MAVLink link mode
     */
    bool ICACHE_RAM_ATTR txIsMavlink() const
    {
        return txLinkMode == TxLinkMode::mavlink;
    }

    /**
     * @brief The protocol the UART has to run now
     */
    eSerialProtocol ICACHE_RAM_ATTR inForce() const
    {
        const eSerialProtocol configured = config.GetSerialProtocol();
        switch (txLinkMode)
        {
        case TxLinkMode::mavlink:
            return PROTOCOL_MAVLINK;
        case TxLinkMode::normal:
            // MAVLink runs only while the TX asks for it
            return configured == PROTOCOL_MAVLINK ? PROTOCOL_CRSF : configured;
        case TxLinkMode::unknown:
        default:
            // No TX heard since boot. A config that says MAVLink keeps the flight controller
            // on MAVLink while waiting, as it did when the TX's mode was stored in the config
            return configured;
        }
    }

private:
    enum class TxLinkMode : uint8_t
    {
        unknown, // no SYNC packet since boot
        normal,
        mavlink,
    };

    const CONFIG &config;
    // Written in the radio ISR, read in the main loop and by the devices
    volatile TxLinkMode txLinkMode = TxLinkMode::unknown;
};
