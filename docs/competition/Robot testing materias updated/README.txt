KTH robot student release — verified 11 December 2026

Read KTH_Robot_Deployment_Guide_Verified_2026-12-11.docx first.
The extracted root directory must be named student_release_20261211.
Transfer the complete directory to the assigned robot home. Keep scripts/, locks/ and examples/ together.
Verify: cd ~/student_release_20261211 && sha256sum -c SHA256SUMS

Supported tested accounts: grumpy (Domain 5), bashful (0), happy-wheels (2).
Dopey (3) was not accessed; no accepted Dopey lock is provided. Setup refuses it.
Do not overwrite a team's active workspace. Do not copy .pixi directories between robots.

Fresh setup ONLY when ~/student_ws is absent:
  bash ~/student_release_20261211/scripts/setup_student_v2.sh
The script installs the supplied per-robot lock using ~/.pixi/bin/pixi install --locked.
Use a fresh shell without the public CUDA override. Happy's public hardware wrapper is separate.
If student_ws already exists, inspect/reuse it after handover. Setup intentionally refuses replacement.
Partial setup recovery with unchanged release files: cd ~/student_ws && ~/.pixi/bin/pixi install --locked

Read-only example (hardware must be publishing /odom):
  R="$HOME/student_release_20261211"
  bash "$R/scripts/deploy_student_v2.sh" "$R/examples/student_test"
In a fresh robot shell:
  source ~/student_ws/env.sh
  ros2 run student_test odom_node
Ctrl+C stops the example. It only subscribes to /odom.

Add a dependency only in ~/student_ws, using ~/.pixi/bin/pixi add PACKAGE.
The harmless humanize dependency was tested and then removed by the final full reset.
It is not preinstalled in the final release environment.
Deployment uses --no-deps and --no-build-isolation: install dependencies first.
One ordinary ament_python package is supported; generic native/colcon builds are not covered.

Cleanup after stopping ALL team robot/Edge/laptop programs and confirming standstill:
  cd ~/student_ws
  ~/.pixi/bin/pixi run --frozen ros2 daemon stop
  cd ~
Also leave student_ws in every other shell.
  R="$HOME/student_release_20261211"
  bash "$R/scripts/cleanup_student_v2.sh" --code-only --dry-run
  bash "$R/scripts/cleanup_student_v2.sh" --code-only
This keeps dependencies but removes deployed code and env.sh. Recheck public /odom separately.
For deployment failure, save deploy.log first, correct source/dependencies, then use code-only cleanup.
Full reset is optional: --all --dry-run, then --all; type DELETE only for the verified target after backup.
Full reset deletes the entire student environment. Re-run release setup afterward.
Never use the old V1 cleanup script with a V2 environment.

Current tested robots retain the verified student environment and this release directory.
Old home-directory scripts are left unchanged; use the script paths shown here.
The organizer hardware and communication files were not overwritten by this release.
Existing approved team workflows may remain if they preserve shared files and allow reliable handover.

Limits:
- SLAM/Nav2 package and launch-argument checks passed; physical navigation was not tested.
- Standard odom, LiDAR, RGB, depth and IMU messages work in student Pixi.
- Raw motor encoders require robp_interfaces, absent from student Pixi. Use /odom or arrange a verified interface build.
- Dependency installation requires working DNS/network; a cached locked install does not test fresh downloads.
- Separate dependencies do not isolate control permissions or create separate robot accounts.

The archive contains no login passwords or private SSH keys.
