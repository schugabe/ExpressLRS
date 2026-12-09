#include <unity.h>

#include "rxSerialProtocol.h"

// Stands in for RxConfig, which is not built for the host. The object outlives a
// "power cycle" in the tests below, as the config in flash does.
struct FakeConfig
{
    eSerialProtocol protocol = PROTOCOL_CRSF;
    unsigned writes = 0;

    eSerialProtocol GetSerialProtocol() const { return protocol; }
    void SetSerialProtocol(eSerialProtocol newProtocol)
    {
        protocol = newProtocol;
        writes++;
    }
};

constexpr bool TX_NORMAL = false;
constexpr bool TX_MAVLINK = true;

// A receiver set to SBUS flies a session with the TX in MAVLink mode, is power cycled,
// and then meets the TX in normal mode: it must output SBUS again
void test_power_cycle_in_mavlink_mode_keeps_the_configured_protocol()
{
    FakeConfig config;
    config.protocol = PROTOCOL_SBUS;

    {
        RxSerialProtocol<FakeConfig> beforePowerCycle(config);
        beforePowerCycle.syncReceived(TX_MAVLINK);
        TEST_ASSERT_EQUAL(PROTOCOL_MAVLINK, beforePowerCycle.inForce());
    }

    RxSerialProtocol<FakeConfig> afterPowerCycle(config);
    afterPowerCycle.syncReceived(TX_NORMAL);

    TEST_ASSERT_EQUAL(PROTOCOL_SBUS, afterPowerCycle.inForce());
    TEST_ASSERT_EQUAL(PROTOCOL_SBUS, config.protocol);
}

// What the TX announces is not a config change, whatever the order of the SYNC packets
void test_sync_never_writes_the_config()
{
    FakeConfig config;
    config.protocol = PROTOCOL_SUMD;
    RxSerialProtocol<FakeConfig> serialProtocol(config);

    serialProtocol.syncReceived(TX_NORMAL);
    serialProtocol.syncReceived(TX_MAVLINK);
    serialProtocol.syncReceived(TX_MAVLINK);
    serialProtocol.syncReceived(TX_NORMAL);

    TEST_ASSERT_EQUAL(0, config.writes);
    TEST_ASSERT_EQUAL(PROTOCOL_SUMD, config.protocol);
}

void test_protocol_in_force_follows_the_tx_link_mode()
{
    FakeConfig config;
    config.protocol = PROTOCOL_HOTT_TLM;
    RxSerialProtocol<FakeConfig> serialProtocol(config);

    // The first SYNC of a normal mode TX changes nothing
    TEST_ASSERT_FALSE(serialProtocol.syncReceived(TX_NORMAL));
    TEST_ASSERT_EQUAL(PROTOCOL_HOTT_TLM, serialProtocol.inForce());
    TEST_ASSERT_FALSE(serialProtocol.txIsMavlink());

    // The return value reports a change once, not on every SYNC
    TEST_ASSERT_TRUE(serialProtocol.syncReceived(TX_MAVLINK));
    TEST_ASSERT_EQUAL(PROTOCOL_MAVLINK, serialProtocol.inForce());
    TEST_ASSERT_TRUE(serialProtocol.txIsMavlink());
    TEST_ASSERT_FALSE(serialProtocol.syncReceived(TX_MAVLINK));

    TEST_ASSERT_TRUE(serialProtocol.syncReceived(TX_NORMAL));
    TEST_ASSERT_EQUAL(PROTOCOL_HOTT_TLM, serialProtocol.inForce());
    TEST_ASSERT_FALSE(serialProtocol.txIsMavlink());
    TEST_ASSERT_FALSE(serialProtocol.syncReceived(TX_NORMAL));
}

// Until a TX has been heard the receiver runs what is configured. A config that says MAVLink
// (chosen by the user, or left there by firmware that wrote the TX's mode to the config)
// keeps talking MAVLink to the flight controller while waiting for the TX
void test_configured_protocol_is_in_force_before_the_first_sync()
{
    FakeConfig config;

    config.protocol = PROTOCOL_SBUS;
    TEST_ASSERT_EQUAL(PROTOCOL_SBUS, RxSerialProtocol<FakeConfig>(config).inForce());

    config.protocol = PROTOCOL_MAVLINK;
    TEST_ASSERT_EQUAL(PROTOCOL_MAVLINK, RxSerialProtocol<FakeConfig>(config).inForce());
}

// MAVLink runs only while the TX asks for it: with a normal mode TX a receiver configured
// for MAVLink outputs CRSF. Only the output changes, the config keeps saying MAVLink
void test_configured_mavlink_falls_back_to_crsf_with_a_normal_tx()
{
    FakeConfig config;
    config.protocol = PROTOCOL_MAVLINK;
    RxSerialProtocol<FakeConfig> serialProtocol(config);

    TEST_ASSERT_TRUE(serialProtocol.syncReceived(TX_NORMAL));
    TEST_ASSERT_EQUAL(PROTOCOL_CRSF, serialProtocol.inForce());
    TEST_ASSERT_FALSE(serialProtocol.txIsMavlink());
    TEST_ASSERT_EQUAL(PROTOCOL_MAVLINK, config.protocol);

    TEST_ASSERT_TRUE(serialProtocol.syncReceived(TX_MAVLINK));
    TEST_ASSERT_EQUAL(PROTOCOL_MAVLINK, serialProtocol.inForce());
    TEST_ASSERT_EQUAL(0, config.writes);
}

// The user picks another protocol (Lua, web UI) while the TX is in MAVLink mode:
// it is stored, and comes into force when the TX leaves MAVLink mode
void test_protocol_chosen_during_mavlink_mode_applies_afterwards()
{
    FakeConfig config;
    config.protocol = PROTOCOL_SBUS;
    RxSerialProtocol<FakeConfig> serialProtocol(config);
    serialProtocol.syncReceived(TX_MAVLINK);

    config.protocol = PROTOCOL_SUMD;
    TEST_ASSERT_FALSE(serialProtocol.syncReceived(TX_MAVLINK));
    TEST_ASSERT_EQUAL(PROTOCOL_MAVLINK, serialProtocol.inForce());

    TEST_ASSERT_TRUE(serialProtocol.syncReceived(TX_NORMAL));
    TEST_ASSERT_EQUAL(PROTOCOL_SUMD, serialProtocol.inForce());
    TEST_ASSERT_EQUAL(PROTOCOL_SUMD, config.protocol);
}

// Unity setup/teardown
void setUp() {}
void tearDown() {}

int main(int argc, char **argv)
{
    UNITY_BEGIN();
    RUN_TEST(test_power_cycle_in_mavlink_mode_keeps_the_configured_protocol);
    RUN_TEST(test_sync_never_writes_the_config);
    RUN_TEST(test_protocol_in_force_follows_the_tx_link_mode);
    RUN_TEST(test_configured_protocol_is_in_force_before_the_first_sync);
    RUN_TEST(test_configured_mavlink_falls_back_to_crsf_with_a_normal_tx);
    RUN_TEST(test_protocol_chosen_during_mavlink_mode_applies_afterwards);
    UNITY_END();

    return 0;
}
