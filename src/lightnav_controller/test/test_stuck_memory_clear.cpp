#include <gtest/gtest.h>

#include "lightnav_controller/stuck_memory_clear.hpp"

using lightnav_controller::StuckMemoryClearPolicy;

namespace {
constexpr double kMinIntervalSeconds = 30.0;
}  // namespace

TEST(StuckMemoryClearPolicy, RequestsOnceWhenStuckStarts) {
  StuckMemoryClearPolicy policy(kMinIntervalSeconds);
  EXPECT_FALSE(policy.shouldRequest(false, 0.0, true));
  EXPECT_TRUE(policy.shouldRequest(true, 1.0, true));
  EXPECT_TRUE(policy.hasRequestedInEpisode());
  // The same episode never requests again, however long it lasts.
  for (double now_s = 1.05; now_s < 100.0; now_s += 0.05) {
    ASSERT_FALSE(policy.shouldRequest(true, now_s, true)) << now_s;
  }
}

TEST(StuckMemoryClearPolicy, NewEpisodeWithinIntervalWaitsThenRequestsOnce) {
  StuckMemoryClearPolicy policy(kMinIntervalSeconds);
  ASSERT_TRUE(policy.shouldRequest(true, 0.0, true));
  EXPECT_FALSE(policy.shouldRequest(false, 5.0, true));
  EXPECT_FALSE(policy.hasRequestedInEpisode());
  // A new episode before the interval has passed waits inside the episode.
  EXPECT_FALSE(policy.shouldRequest(true, 12.0, true));
  EXPECT_FALSE(policy.shouldRequest(true, kMinIntervalSeconds - 0.01, true));
  EXPECT_TRUE(policy.shouldRequest(true, kMinIntervalSeconds, true));
  EXPECT_FALSE(policy.shouldRequest(true, kMinIntervalSeconds + 1.0, true));
}

TEST(StuckMemoryClearPolicy, NewEpisodeAfterIntervalRequestsAgain) {
  StuckMemoryClearPolicy policy(kMinIntervalSeconds);
  ASSERT_TRUE(policy.shouldRequest(true, 0.0, true));
  policy.shouldRequest(false, 1.0, true);
  EXPECT_TRUE(policy.shouldRequest(true, kMinIntervalSeconds + 1.0, true));
}

TEST(StuckMemoryClearPolicy, UnavailableServiceIsRetriedInTheSameEpisode) {
  StuckMemoryClearPolicy policy(kMinIntervalSeconds);
  EXPECT_FALSE(policy.shouldRequest(true, 0.0, false));
  EXPECT_FALSE(policy.hasRequestedInEpisode());
  EXPECT_TRUE(policy.shouldRequest(true, 0.5, true));
}

TEST(StuckMemoryClearPolicy, ClockGoingBackwardsDoesNotRequest) {
  StuckMemoryClearPolicy policy(kMinIntervalSeconds);
  ASSERT_TRUE(policy.shouldRequest(true, 100.0, true));
  policy.shouldRequest(false, 101.0, true);
  EXPECT_FALSE(policy.shouldRequest(true, 50.0, true));
}
