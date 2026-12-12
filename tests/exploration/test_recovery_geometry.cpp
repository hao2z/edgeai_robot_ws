#include <gtest/gtest.h>
#include "recovery_geometry.hpp"
#include "recovery_history.hpp"
#include "recovery_tf_timing.hpp"
#include "nav2_costmap_2d/footprint_collision_checker.hpp"
using namespace edgeai_navigation;

TEST(RecoveryTfTiming, ToleratesSmallClockLeadAndConfiguredAge)
{
  RecoveryTfTiming timing;
  timing.max_age = .75; timing.future_tolerance = .15;
  EXPECT_TRUE(timing.fresh(-.1));
  EXPECT_TRUE(timing.fresh(.6));
  EXPECT_FALSE(timing.fresh(-.2));
  EXPECT_FALSE(timing.fresh(.8));
  EXPECT_FALSE(timing.fresh(std::numeric_limits<double>::quiet_NaN()));
  timing.max_age = .2; timing.future_tolerance = .01;
  EXPECT_FALSE(timing.fresh(.3));
  EXPECT_FALSE(timing.fresh(-.02));
}

TEST(RecoveryTfTiming, InterruptionExpiresAndFreshDataResetsGrace)
{
  RecoveryTfTiming timing;
  timing.wait_timeout = 2.;
  EXPECT_FALSE(timing.expired(10.));
  EXPECT_FALSE(timing.expired(11.9));
  EXPECT_TRUE(timing.expired(12.));
  timing.reset();
  EXPECT_FALSE(timing.expired(20.));
  EXPECT_TRUE(timing.expired(22.));
}

static Polygon body()
{
  Polygon p(4);
  p[0].x=.1225; p[0].y=.175; p[1].x=-.3225; p[1].y=.175;
  p[2].x=-.3225; p[2].y=-.175; p[3].x=.1225; p[3].y=-.175;
  return p;
}

TEST(RecoveryGeometry, NativeCollisionCheckMustUseCostmapFrameRatherThanRawOdom)
{
  nav2_costmap_2d::Costmap2D map(120,120,.05,0.,0.,0);
  // map->odom is a 1 m translation. A wall cell is beside the *wrong* odom coordinates.
  map.setCost(42,40,254);
  const RecoveryPose map_pose{3.,2.,0.}, odom_pose{2.,2.,0.};
  nav2_costmap_2d::FootprintCollisionChecker<nav2_costmap_2d::Costmap2D *> native(&map);
  EXPECT_TRUE(motionFree(map,body(),map_pose,{"backup",.10}));
  EXPECT_TRUE(motionFree(map,body(),map_pose,{"spin",.35}));
  EXPECT_GE(native.footprintCostAtPose(odom_pose.x,odom_pose.y,odom_pose.yaw,body()),254.);
  EXPECT_LT(native.footprintCostAtPose(map_pose.x,map_pose.y,map_pose.yaw,body()),254.);
}

TEST(RecoveryGeometry, NarrowCorridorRejectsLargeButAllowsShortExit)
{
  nav2_costmap_2d::Costmap2D map(500,500,.01,0,0,0);
  for (unsigned y=0;y<500;++y) {
    for (unsigned x=0;x<500;++x) {
      double wx,wy;map.mapToWorld(x,y,wx,wy);
      if ((wx<=2.2 && wy>=3.05 && wy<=3.15) ||
        (wx>=1.9 && wx<=2.5 && wy>=1.5 && wy<=2.5)) {map.setCost(x,y,254);}
    }
  }
  RecoveryPose pose{1.9490441186,2.7669287444,-.2407589578};
  ASSERT_TRUE(poseFree(map,body(),pose));
  EXPECT_TRUE(motionFree(map,body(),pose,{"backup",.05}));
  EXPECT_TRUE(motionFree(map,body(),pose,{"backup",.10}));
  EXPECT_FALSE(motionFree(map,body(),pose,{"backup",.20}));
  EXPECT_FALSE(motionFree(map,body(),pose,{"spin",1.}));
  EXPECT_FALSE(motionFree(map,body(),pose,{"spin",-1.}));
  EXPECT_TRUE(motionFree(map,body(),pose,{"spin",.20}));
}

TEST(RecoveryGeometry, MatchesNativeRasterizerForInteriorEdgeUnknownAndBounds)
{
  nav2_costmap_2d::Costmap2D map(100,100,.05,0,0,0);
  const RecoveryPose pose{2.,2.,0.};
  ASSERT_TRUE(poseFree(map,body(),pose));
  nav2_costmap_2d::FootprintCollisionChecker<nav2_costmap_2d::Costmap2D *> native(&map);
  for (const auto cost : {0, 100, 253, 254, 255}) {
    for (const auto cell : {std::make_pair(40,40), std::make_pair(42,40), std::make_pair(40,43)}) {
      map.setCost(cell.first,cell.second,cost);
      for (const auto yaw : {0.,.2,-.5,1.57}) {
        const double expected=native.footprintCostAtPose(2.,2.,yaw,body());
        EXPECT_EQ(poseFree(map,body(),{2.,2.,yaw}),expected>=0. && expected<254.);
      }
      map.setCost(cell.first,cell.second,0);
    }
  }
  EXPECT_FALSE(poseFree(map,body(),{.1,2.,0.}));
}

TEST(RecoveryGeometry, InflationRanksEndpointsWithoutBecomingHardCollision)
{
  nav2_costmap_2d::Costmap2D map(100,100,.05,0,0,0);
  const RecoveryPose pose{2.,2.,0.};
  const double free_score=footprintPreference(map,body(),pose);
  map.setCost(42,40,253);
  EXPECT_TRUE(poseFree(map,body(),pose));
  EXPECT_LT(footprintPreference(map,body(),pose),free_score);
  map.setCost(42,40,254);EXPECT_FALSE(poseFree(map,body(),pose));
  map.setCost(42,40,255);EXPECT_FALSE(poseFree(map,body(),pose));
}

TEST(RecoveryGeometry, KnownBodyAndPaddingOverlapCanExitButNewObstaclesCannot)
{
  nav2_costmap_2d::Costmap2D map(1000,1000,.005,0,0,0);
  const RecoveryPose pose{2.,2.,0.};
  auto actual=body();for(auto & p:actual){p.x-=std::copysign(.01,p.x);p.y-=std::copysign(.01,p.y);}
  for(unsigned y=0;y<1000;++y){map.setCost(423,y,254);}
  ASSERT_FALSE(poseFree(map,body(),pose));ASSERT_TRUE(poseFree(map,actual,pose));
  const auto overlap=occupiedOverlap(map,body(),pose);
  ASSERT_TRUE(overlap.valid);ASSERT_GT(overlap.area,0.);
  EXPECT_TRUE(occupiedEscapeFree(map,actual,body(),pose,{"backup",.05},overlap));
  EXPECT_FALSE(occupiedEscapeFree(map,actual,body(),pose,{"forward",.05},overlap));
  EXPECT_FALSE(occupiedEscapeFree(map,actual,body(),pose,{"spin",.2},overlap));
  for(unsigned y=0;y<1000;++y){map.setCost(329,y,254);}
  EXPECT_FALSE(occupiedEscapeFree(map,actual,body(),pose,{"backup",.05},overlap));
  for(unsigned y=0;y<1000;++y){map.setCost(329,y,0);map.setCost(421,y,254);}
  ASSERT_FALSE(poseFree(map,actual,pose));
  const auto body_overlap=occupiedOverlap(map,body(),pose);
  EXPECT_TRUE(occupiedEscapeFree(map,actual,body(),pose,{"backup",.05},body_overlap));
  EXPECT_FALSE(occupiedEscapeFree(map,actual,body(),pose,{"forward",.05},body_overlap));
  for(unsigned y=0;y<1000;++y){map.setCost(421,y,0);map.setCost(423,y,255);}
  EXPECT_FALSE(occupiedOverlap(map,body(),pose).valid);
}

TEST(RecoveryGeometry, RotationCanReduceOccupiedCornerAndRejectsUnknown)
{
  nav2_costmap_2d::Costmap2D map(600, 600, .005, 0, 0, 0);
  const RecoveryPose pose{2., 2., 0.};
  // A rear-left corner cell is released by counterclockwise rotation.
  map.setCost(337, 433, 254);
  const auto initial = occupiedOverlap(map, body(), pose);
  ASSERT_GT(initial.area, 0.);
  EXPECT_FALSE(motionFree(map, body(), pose, {"spin", .35}));
  EXPECT_TRUE(occupiedEscapeFree(map, body(), body(), pose, {"spin", .35}, initial));
  // Clockwise rotation sweeps into this new rear-right corner cell.
  for (unsigned x = 330; x <= 333; ++x) {
    for (unsigned y = 387; y <= 390; ++y) {map.setCost(x, y, 254);}
  }
  EXPECT_FALSE(occupiedEscapeFree(map, body(), body(), pose, {"spin", -.35}, initial));
  map.setCost(332, 389, 255);
  EXPECT_FALSE(occupiedEscapeFree(map, body(), body(), pose, {"spin", -.35}, initial));
}

TEST(RecoveryHistory, SmallRecoveryTranslationDoesNotForgetAttempt)
{
  RecoveryHistory history;history.add({2.,2.,0.},{"backup",.1});
  EXPECT_TRUE(history.tried({1.99,2.,.2},{"backup",.1}));
  EXPECT_FALSE(history.tried({1.9,2.,.2},{"backup",.1}));
  EXPECT_FALSE(history.tried({1.9,2.,.2},{"backup",.05}));
  EXPECT_FALSE(history.tried({1.5,2.,.2},{"backup",.1}));
  EXPECT_EQ(history.size(),1u);
  history.clear();EXPECT_FALSE(history.tried({2.,2.,0.},{"backup",.1}));
}

TEST(RecoveryGeometry, PaddingOnlyExitCanCrossAnotherPaddingCellButNotTouchTheBody)
{
  nav2_costmap_2d::Costmap2D map(600,600,.005,0,0,0);
  const RecoveryPose pose{2.,2.,0.};
  const auto padded = body();
  auto actual = padded;
  for (auto & p : actual) {p.x -= std::copysign(.01,p.x); p.y -= std::copysign(.01,p.y);}
  map.setCost(337,434,254);
  map.setCost(338,434,254);
  map.setCost(428,434,254);
  const auto overlap = occupiedOverlap(map,padded,pose);
  ASSERT_TRUE(overlap.valid);
  ASSERT_GT(overlap.area,0.);
  ASSERT_TRUE(occupiedOverlap(map,actual,pose).cells.empty());
  EXPECT_TRUE(occupiedEscapeFree(map,actual,padded,pose,{"forward",.20},overlap));
  map.setCost(428,432,254);
  EXPECT_FALSE(occupiedEscapeFree(map,actual,padded,pose,{"forward",.20},overlap));
  map.setCost(428,432,0);
  map.setCost(428,434,255);
  EXPECT_FALSE(occupiedEscapeFree(map,actual,padded,pose,{"forward",.20},overlap));
}

TEST(RecoveryGeometry, EscapeCanSlideAlongUnchangedPaddingContact)
{
  nav2_costmap_2d::Costmap2D map(600, 600, .005, 0, 0, 0);
  const RecoveryPose pose{2., 2., 0.};
  const auto padded = body();
  auto actual = padded;
  for (auto & p : actual) {p.x -= std::copysign(.01, p.x); p.y -= std::copysign(.01, p.y);}
  map.setCost(390, 434, 254);
  const auto initial = occupiedOverlap(map, padded, pose);
  ASSERT_GT(initial.area, 0.);
  ASSERT_TRUE(occupiedOverlap(map, actual, pose).cells.empty());
  EXPECT_TRUE(occupiedEscapeFree(map, actual, padded, pose, {"forward", .05}, initial));
  map.setCost(430, 432, 254);
  EXPECT_FALSE(occupiedEscapeFree(map, actual, padded, pose, {"forward", .05}, initial));
}

TEST(RecoveryGeometry, EscapeAllowsIncreasedContactWithNewCellsAlongTheSweep)
{
  nav2_costmap_2d::Costmap2D map(600, 600, .005, 0, 0, 0);
  const RecoveryPose pose{2., 2., 0.};
  auto actual = body();
  for (auto & p : actual) {p.x = std::copysign(.01, p.x); p.y = std::copysign(.01, p.y);}
  map.setCost(400, 400, 254);
  map.setCost(406, 399, 254);
  map.setCost(406, 400, 254);
  const auto initial = occupiedOverlap(map, actual, pose);
  ASSERT_EQ(initial.cells.size(), 1u);
  EXPECT_TRUE(occupiedEscapeFree(map, actual, actual, pose, {"forward", .06}, initial));
  map.setCost(406, 401, 255);
  EXPECT_FALSE(occupiedEscapeFree(map, actual, actual, pose, {"forward", .06}, initial));
}

TEST(RecoveryGeometry, BodyOverlapAllowsPartialProgressAndRejectsUnknown)
{
  nav2_costmap_2d::Costmap2D map(600,600,.005,0,0,0);
  const RecoveryPose pose{2.,2.,0.};
  auto actual=body();for(auto & p:actual){p.x-=std::copysign(.01,p.x);p.y-=std::copysign(.01,p.y);}
  for(unsigned y=0;y<600;++y){for(unsigned x=411;x<=424;++x){map.setCost(x,y,254);}}
  const auto overlap=occupiedOverlap(map,body(),pose);
  ASSERT_FALSE(poseFree(map,actual,pose));
  EXPECT_TRUE(occupiedEscapeFree(map,actual,body(),pose,{"backup",.05},overlap));
  EXPECT_TRUE(occupiedEscapeFree(map,actual,body(),pose,{"backup",.10},overlap));
  EXPECT_TRUE(occupiedEscapeFree(map,actual,body(),pose,{"spin",.20},overlap));
  for(unsigned y=0;y<600;++y){map.setCost(411,y,255);}
  EXPECT_FALSE(occupiedEscapeFree(map,actual,body(),pose,{"backup",.10},overlap));
}

TEST(RecoveryHistory, SustainedActualTranslationRequiredForProgressEpoch)
{
  TrackingProgress progress;
  for(int i=0;i<=25;++i){progress.observe(i*.1,{i*.015,0.,0.},true);}
  EXPECT_EQ(progress.epoch(),1u);
  progress.failed();
  for(int i=30;i<=55;++i){progress.observe(i*.1,{.4,0.,i*.1},false);}
  EXPECT_EQ(progress.epoch(),1u);
  // A controller gap cannot count as continuous tracking.
  progress.observe(7.,{.4,0.,0.},true);progress.observe(10.,{1.,0.,0.},true);
  EXPECT_EQ(progress.epoch(),1u);
}

TEST(RecoveryGeometry, RppShortArcDistinguishesBlockedAndRetreatedPose)
{
  nav2_costmap_2d::Costmap2D map(100,100,.05,0,0,0);
  for(unsigned y=0;y<100;++y){map.setCost(44,y,254);}
  EXPECT_FALSE(rppConnectionFree(map,body(),{2.,2.,0.},2.5,2.,true));
  EXPECT_TRUE(rppConnectionFree(map,body(),{1.9,2.,0.},2.5,2.,true));
  EXPECT_FALSE(rppConnectionFree(map,body(),{2.,2.,0.},1.5,2.,false));
}

TEST(AdaptiveRecovery, PreservesUsefulMotionAndPenalizesImmediateReverse)
{
  AdaptiveRecovery adaptive;
  adaptive.selected({2.,2.,0.},{"spin",.35});
  adaptive.observe({2.,2.,.30},.01,.005,0.,.1,.005,.05,.00005,.01);
  ASSERT_TRUE(adaptive.progress);
  EXPECT_GT(adaptive.preference({"spin",.20},3,.1,.2),0.);
  EXPECT_LT(adaptive.preference({"spin",-.20},3,.1,.2),0.);
  // Translation is not forbidden while useful rotation is preferred.
  EXPECT_DOUBLE_EQ(adaptive.preference({"forward",.1},3,.1,.2),0.);
}

TEST(AdaptiveRecovery, StoppedWrongDirectionAndWorseningMotionDoNotEarnContinuation)
{
  AdaptiveRecovery adaptive;
  adaptive.selected({2.,2.,0.},{"forward",.1});
  adaptive.observe({2.,2.,0.},.01,.01,0.,0.,.005,.05,.00005,.01);
  EXPECT_FALSE(adaptive.progress);
  adaptive.observe({1.95,2.,0.},.01,.005,0.,.1,.005,.05,.00005,.01);
  EXPECT_FALSE(adaptive.progress);
  adaptive.observe({2.05,2.,0.},.01,.02,0.,0.,.005,.05,.00005,.01);
  EXPECT_FALSE(adaptive.progress);
  adaptive.observe({2.05,2.,0.},.01,.005,.2,0.,.005,.05,.00005,.01);
  EXPECT_FALSE(adaptive.progress);
  EXPECT_DOUBLE_EQ(adaptive.preference({"backup",.1},3,.1,.2),0.);
}

TEST(AdaptiveRecovery, ContinuousMotionIsBoundedAndRotationRefreshesHistory)
{
  AdaptiveRecovery adaptive;
  for (int i=0;i<3;++i) {
    adaptive.selected({2.+i*.01,2.,0.},{"forward",.1});
    adaptive.observe({2.+(i+1)*.01,2.,0.},0.,0.,1.,1.,.005,.05,.00005,.01);
    EXPECT_EQ(adaptive.continuationLimited({"forward",.05},3),i==2);
  }
  adaptive.selected({2.03,2.,0.},{"spin",.2});
  EXPECT_EQ(adaptive.consecutive,1u);
  RecoveryHistory history;
  history.add({2.,2.,0.},{"spin",.2});
  EXPECT_TRUE(history.tried({2.,2.,.04},{"spin",.2},.03,.08));
  EXPECT_FALSE(history.tried({2.,2.,.12},{"spin",.2},.03,.08));
}
