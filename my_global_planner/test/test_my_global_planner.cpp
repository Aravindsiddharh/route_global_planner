#include <gtest/gtest.h>

TEST(MyGlobalPlannerTest, basic_test)
{
  EXPECT_EQ(1, 1);  // dummy test
}

int main(int argc, char **argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
