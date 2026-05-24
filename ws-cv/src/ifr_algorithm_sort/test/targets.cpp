#include "ifr_algorithm_sort/targets.hpp"
#include <gtest/gtest.h>

TEST(TARGETS, box_cvt) {
    {
        using namespace ifr_algorithm_sort;
        BoundingBox<float, 2> b1({1, 1, 0.5, 0.7});
        CenterBox<float, 2> c1(b1);
        BoundingBox<float, 2> b2(c1);
        EXPECT_EQ(b1, b2);
    }
    {
        using namespace ifr_algorithm_sort;
        CenterBox<float, 2> c1({1, 5, 0.5, 0.7});
        BoundingBox<float, 2> b1(c1);
        CenterBox<float, 2> c2(b1);
        EXPECT_EQ(c1, c2);
    }
}
TEST(TARGETS, box_build) {
    using namespace ifr_algorithm_sort;
    using BBoxF2 = BoundingBox<float, 2>;
    using BBoxF3 = BoundingBox<float, 3>;
    using CBoxF2 = CenterBox<float, 2>;
    using CBoxF3 = CenterBox<float, 3>;
    EXPECT_NO_THROW(BBoxF2());
    EXPECT_NO_THROW(BBoxF2({0, 0}, {0, 0}));
    EXPECT_NO_THROW(BBoxF2({0, 0, 0, 0}));
    EXPECT_ANY_THROW(BBoxF2({0, 0, 0}));
    EXPECT_ANY_THROW(BBoxF2({0, 0, 0, 0, 0}));
    EXPECT_NO_THROW(BBoxF2(0, 0, 0, 0));

    EXPECT_NO_THROW(BBoxF3());
    EXPECT_NO_THROW(BBoxF3({0, 0, 0}, {0, 0, 0}));
    EXPECT_NO_THROW(BBoxF3({0, 0, 0, 0, 0, 0}));
    EXPECT_ANY_THROW(BBoxF2({0, 0, 0, 0, 0}));
    EXPECT_ANY_THROW(BBoxF2({0, 0, 0, 0, 0, 0, 0}));
    EXPECT_NO_THROW(BBoxF3(0, 0, 0, 0, 0, 0));

    EXPECT_NO_THROW(CBoxF2());
    EXPECT_NO_THROW(CBoxF2({0, 0}, 0, {0}));
    EXPECT_NO_THROW(CBoxF2({0, 0, 0, 0}));
    EXPECT_ANY_THROW(BBoxF2({0, 0, 0}));
    EXPECT_ANY_THROW(BBoxF2({0, 0, 0, 0, 0}));

    EXPECT_NO_THROW(CBoxF3());
    EXPECT_NO_THROW(CBoxF3({0, 0, 0}, 0, {0, 0}));
    EXPECT_NO_THROW(CBoxF3({0, 0, 0, 0, 0, 0}));
    EXPECT_ANY_THROW(BBoxF2({0, 0, 0, 0, 0}));
    EXPECT_ANY_THROW(BBoxF2({0, 0, 0, 0, 0, 0, 0}));
}
int main(int argc, char **argv) {
    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
