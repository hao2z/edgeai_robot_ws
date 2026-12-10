# Local Nav2 RPP boundary fix

Source: ros-navigation/navigation2 tag 1.3.13, package
nav2_regulated_pure_pursuit_controller (Apache-2.0).

This workspace overlay preserves the upstream API and package version.
The only production source change guards PathHandler::transformGlobalPlan
against moving its iterator before the first path pose when the bounded
nearest-pose search contains one point. Controller parameters are unchanged.

Build this package together with edgeai_navigation. Source the workspace
install so MatchedRPP and native RPP load the patched library. This overlay
can be removed after adopting an upstream release verified to fix this case.

The added test_path_handler_bounds regression covers sparse and dense paths,
repeated pruning, and empty/single-point behavior.
