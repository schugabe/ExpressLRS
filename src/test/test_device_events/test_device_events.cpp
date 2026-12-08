#include <cstdint>
#include <atomic>
#include <chrono>
#include <thread>
#include <unity.h>

#include <deviceEvents.h>

static DeviceEventMailbox mailbox;

void test_post_reaches_every_slot(void)
{
    mailbox.post(0x5);
    mailbox.post(0x10);
    for (unsigned slot = 0; slot < DeviceEventMailbox::SLOTS; slot++)
    {
        TEST_ASSERT_EQUAL_HEX32(0x15, mailbox.take(slot));
        TEST_ASSERT_EQUAL_HEX32(0, mailbox.take(slot));
    }
}

// Each producer owns one event bit. It posts the bit, then waits until every consumer has seen it before posting
// again, so each post must show up in exactly one take() per slot:
//  - a lost event leaves the producer waiting, which trips the deadline
//  - an event that is delivered again after it was taken makes a consumer count more takes than posts
// Run under env:native-tsan this also fails on any unsynchronized access inside the mailbox.
void test_concurrent_post_and_take(void)
{
    enum { PRODUCERS = 2, POSTS = 5000 };
    static std::atomic<int> seen[DeviceEventMailbox::SLOTS][PRODUCERS];
    static std::atomic<bool> producersDone;
    static std::atomic<bool> stalled;
    static std::chrono::steady_clock::time_point deadline;

    for (unsigned slot = 0; slot < DeviceEventMailbox::SLOTS; slot++)
    {
        mailbox.take(slot);
        for (unsigned p = 0; p < PRODUCERS; p++)
            seen[slot][p] = 0;
    }
    producersDone = false;
    stalled = false;
    deadline = std::chrono::steady_clock::now() + std::chrono::seconds(30);

    std::thread consumers[DeviceEventMailbox::SLOTS];
    for (unsigned slot = 0; slot < DeviceEventMailbox::SLOTS; slot++)
    {
        consumers[slot] = std::thread([slot]() {
            while (!producersDone && !stalled)
            {
                const uint32_t events = mailbox.take(slot);
                for (unsigned p = 0; p < PRODUCERS; p++)
                {
                    if (events & (1U << p))
                        seen[slot][p]++;
                }
                if (events == 0)
                    std::this_thread::yield();
            }
        });
    }

    std::thread producers[PRODUCERS];
    for (unsigned p = 0; p < PRODUCERS; p++)
    {
        producers[p] = std::thread([p]() {
            for (int post = 1; post <= POSTS && !stalled; post++)
            {
                mailbox.post(1U << p);
                for (unsigned slot = 0; slot < DeviceEventMailbox::SLOTS; slot++)
                {
                    while (seen[slot][p] < post && !stalled)
                    {
                        if (std::chrono::steady_clock::now() > deadline)
                            stalled = true;
                        else
                            std::this_thread::yield();
                    }
                }
            }
        });
    }

    for (unsigned p = 0; p < PRODUCERS; p++)
        producers[p].join();
    producersDone = true;
    for (unsigned slot = 0; slot < DeviceEventMailbox::SLOTS; slot++)
        consumers[slot].join();

    TEST_ASSERT_FALSE_MESSAGE(stalled, "an event was lost: a producer never saw its post taken");
    for (unsigned slot = 0; slot < DeviceEventMailbox::SLOTS; slot++)
    {
        for (unsigned p = 0; p < PRODUCERS; p++)
        {
            TEST_ASSERT_EQUAL_MESSAGE(POSTS, seen[slot][p], "an event was delivered more often than it was posted");
        }
        TEST_ASSERT_EQUAL_HEX32(0, mailbox.take(slot));
    }
}

void setUp() {}
void tearDown() {}

int main(int argc, char **argv)
{
    UNITY_BEGIN();
    RUN_TEST(test_post_reaches_every_slot);
    RUN_TEST(test_concurrent_post_and_take);
    UNITY_END();

    return 0;
}
