#include "../geometry.hpp"
#include <gtest/gtest.h>

TEST(GeneralTest, CoplanarityTest) {
  {
    Segment3D s1{"0 0 0", "1 0 0"};
    Segment3D s2{"0 1 0", "1 1 0"};
    ASSERT_TRUE(coplanar(s1, s2));
  }

  {
    Segment3D s1{"0 0 0", "1 1 1"};
    Segment3D s2{"1 0 0", "0 1 1"};
    ASSERT_TRUE(coplanar(s1, s2));
  }

  {
    Segment3D s1{"0 0 0", "1 0 0"};
    Segment3D s2{"0 1 0", "0 0 1"};
    ASSERT_FALSE(coplanar(s1, s2));
  }

  {
    Segment3D s1{"0 0 0", "2 2 2"};
    Segment3D s2{"1 1 1", "3 3 3"};
    ASSERT_TRUE(coplanar(s1, s2));
  }

  {
    Segment3D s1{"0 0 0", "2 2 2"};
    Segment3D s2{"2 2 2", "0 0 2"};
    ASSERT_TRUE(coplanar(s1, s2));
  }

  {
    Segment3D s1{"0 0 0", "1 0 0"};
    Segment3D s2{"0 0 1", "1 0 1"};
    ASSERT_TRUE(coplanar(s1, s2));
  }

  {
    Segment3D s1{"0 0 0", "0 0 0"};
    Segment3D s2{"1 0 0", "0 1 0"};
    ASSERT_TRUE(coplanar(s1, s2));
  }

  {
    Segment3D s1{"0 0 0", "0 0 0"};
    Segment3D s2{"1 1 1", "1 1 1"};
    ASSERT_TRUE(coplanar(s1, s2));
  }

  {
    Segment3D s1{"0 0 0", "0 1 0"};
    Segment3D s2{"0 0 1", "0 1 1"};
    ASSERT_TRUE(coplanar(s1, s2));
  }
}

TEST(GeneralTest, ParallelTest) {
  {
    Segment3D s1{"0 0 0", "2 2 2"};
    Segment3D s2{"0 0 0", "4 4 4"};
    ASSERT_TRUE(cross(s1.dir(), s2.dir()).is_zero());
  }
  {
    Segment3D s1{"0 0 0", "2 2 1"};
    Segment3D s2{"0 0 0", "4 4 4"};
    ASSERT_FALSE(cross(s1.dir(), s2.dir()).is_zero());
  }
  {
    Segment3D s1{"0 0 0", "3 0 3"};
    Segment3D s2{"3 2 1", "6 2 4"};
    ASSERT_TRUE(cross(s1.dir(), s2.dir()).is_zero());
  }
  {
    Segment3D s1{"0 0 0", "0 0 0"};
    Segment3D s2{"0 0 0", "0 0 0"};
    ASSERT_TRUE(cross(s1.dir(), s2.dir()).is_zero());
  }
}
TEST(GeneralTest, ContainsTest) {
  { // Non collinear
    Segment3D s1{"0 0 0", "5 5 0"};
    Point p{"2 3 0"};
    ASSERT_FALSE(s1.contains2d(p));
  }
  {
    Segment3D s1{"0 0 0", "5 5 0"};
    Point p{"0 0 0"};
    ASSERT_TRUE(s1.contains2d(p));
  }
  {
    Segment3D s1{"1 1 1", "1 1 1"};
    Point p{"1 1 1"};
    ASSERT_TRUE(s1.contains2d(p));
  }
  {
    Segment3D s1{"0 0 0", "5 5 0"};
    Point p{"2 2 0"};
    ASSERT_TRUE(s1.contains2d(p));
  }
}

TEST(GeneralTest, IntersectionTest) {
  {
    Segment3D s1{"0 0 0", "2 2 2"};
    Segment3D s2{"2 2 2", "0 0 2"};
    auto p = Intersect(s1, s2);
    EXPECT_TRUE(p == Point(2, 2, 2));
  }
  { // XY (https://www.geogebra.org/calculator/ntauu9wb)
    Segment3D s1{"-1 -3 0", "-2 3 2"};
    Segment3D s2{"2.5 -2 2", "-2.06 -1.04 0.32"};
    auto p = Intersect(s1, s2);
    EXPECT_TRUE(p == Point(-1.3, -1.2, 0.6));
  }
  { // YZ (https://www.geogebra.org/3d/jtuahftm)
    std::string A = "-3 0 0";
    std::string B = "0 0 4";
    std::string C = "0 -6 0";
    std::string D = "1.5 0 6";
    Segment3D s1{A, D};
    Segment3D s2{C, B};
    auto p = Intersect(s1, s2);
    EXPECT_TRUE(p == Point(B));
  }
  { // Parallel
    std::string A = "-1 2 0";
    std::string B = "1.6 5.9 6.5";
    std::string C = "5 -3 2";
    std::string D = "8 1.5 9.5";
    Segment3D s1{A, B};
    Segment3D s2{C, D};
    auto p = Intersect(s1, s2);
    EXPECT_TRUE(p->is_inf);
  }
}
