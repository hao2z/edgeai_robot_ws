# SLAM Toolbox multi-robot backport

Source: https://github.com/SteveMacenski/slam_toolbox
Pinned revision: 565be75207a94c531e8756df58725874f9772117 (ros2, 2.10.0).
Upstream license and copyright headers are retained; see LICENSE.

Only the decentralized multi-robot class is backported. The installed SLAM Toolbox,
Karto and Ceres remain in use; no replacement ROS distribution is required.
Local changes: transport message lives in edgeai_mapping_msgs; separate publication
and subscription topics; explicit external-laser calibration for 2.8.5;
peer base TF is not broadcast because local odometry owns that child frame;
frame prefixes are not duplicated; external scans are retained in the Dataset
for serialization; inclusive 360-degree scans match the installed laser helper.
The wrapper adds source-tagged graph snapshots, full freeze, bounded startup
queue, duplicate suppression and public-map alignment. R1 replays the last
source sample for late lifecycle activation; it is never reinserted twice.
Older Pixi releases still require compilation against their own dependencies.
