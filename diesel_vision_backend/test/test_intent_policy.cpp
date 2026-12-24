#include "diesel_vision_backend/armor/intent_policy.hpp"

#include <gtest/gtest.h>

namespace be = diesel_vision_backend;

TEST(IntentPolicy, ExpiresAfterTimeout) {
    EXPECT_FALSE(be::intent_expired(10.0, 10.49, 0.5));
    EXPECT_TRUE(be::intent_expired(10.0, 10.51, 0.5));
}

TEST(IntentPolicy, RejectsInvalidOrBackwardClock) {
    EXPECT_TRUE(be::intent_expired(10.0, 9.9, 0.5));
    EXPECT_TRUE(be::intent_expired(NAN, 10.0, 0.5));
    EXPECT_TRUE(be::intent_expired(10.0, 10.0, 0.0));
}
