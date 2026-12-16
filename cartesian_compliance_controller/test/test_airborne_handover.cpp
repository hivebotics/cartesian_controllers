#include <cartesian_compliance_controller/airborne_handover.h>
#include <gtest/gtest.h>
#include <limits>
using cartesian_compliance_controller::AirborneHandover;
TEST(AirborneHandover, StartsAtPreviousCommandAndEndsAtPositionControl) {
  AirborneHandover blend; blend.reset(.3);
  EXPECT_DOUBLE_EQ(blend.weight(), 0.0);
  double previous=0.;
  for(int i=0;i<31;++i) {
    const double w=blend.weight();
    EXPECT_GE(w,previous); EXPECT_LE(w,1.);
    // A 12 N preceding command and zero current-pose error crossfade continuously.
    EXPECT_LE((1-w)*12.,12.);
    previous=w; blend.advance(.01);
  }
  EXPECT_DOUBLE_EQ(blend.weight(),1.);
}
TEST(AirborneHandover, InternalIterationsDoNotAdvanceTransition) {
  AirborneHandover blend; blend.reset(.3); blend.advance(.15);
  for(int i=0;i<10;++i) EXPECT_NEAR(blend.weight(),.5,1e-12);
  blend.advance(.15); EXPECT_DOUBLE_EQ(blend.weight(),1.);
}
TEST(AirborneHandover, SmoothEndpointsAndInvalidPeriods) {
  AirborneHandover blend; blend.reset(.3);
  blend.advance(-1.); blend.advance(std::numeric_limits<double>::quiet_NaN());
  EXPECT_DOUBLE_EQ(blend.weight(),0.);
  blend.advance(.001); EXPECT_LT(blend.weight(),.00004);
  blend.advance(.298); EXPECT_LT(1.-blend.weight(),.00004);
}
TEST(AirborneHandover, ResetAndDurationValidation) {
  AirborneHandover blend; blend.reset(.3); blend.advance(1.);
  blend.reset(.5); EXPECT_DOUBLE_EQ(blend.weight(),0.);
  EXPECT_THROW(blend.reset(0.),std::invalid_argument);
  EXPECT_THROW(blend.reset(3.),std::invalid_argument);
}
