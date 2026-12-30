# Copyright (c) 2025-present WATonomous. All rights reserved.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""Run Eidos SLAM and Eidos Transform on simulated LiDAR and IMU messages.

The lane map is generated in the stationary start frame. The bridge owns a
single static identity map -> odom transform. Eidos Transform owns the dynamic
odom -> base_footprint transform. No initial or subsequent vehicle pose is
supplied to either filter. This exercises relative localization on a short
route. Long routes require a prior map or another absolute correction source.
"""

from __future__ import annotations

CLOUD = "/lidar/all/points_merged"
ROOF = "/lidar_cc/velodyne_points"
IMU = "/novatel/oem7/imu/data"
LISO = "/world_modeling/liso/odometry_incremental"
ODOM = "/world_modeling/slam/odometry"
GRAPH_ODOM = "/world_modeling/slam/graph_odometry"
STATUS = "/world_modeling/slam/status"


def _node(package, params):
    name = f"{package}_node"
    args = []
    for key, value in params.items():
        args.extend(["-p", f"{key}:={value}"])
    return package, name, name, "/world_modeling", args


def localization_nodes(metadata):
    """Return lifecycle node specifications. Map metadata is deliberately unused.

    Wait for fresh LISO output before trusting filtered odometry. The EKF
    publishes predictions even when no scan has matched a submap yet.
    """
    # Keep EVE's LISO plugin and optimizer. Scans and IMU measurements are
    # already expressed in base_footprint. Accumulate a short level, stationary
    # warmup at 60 Hz before accepting the first submap.
    slam = _node(
        "eidos",
        {
            "factor_plugins": "[liso_factor]",
            "liso_factor.plugin": "eidos::LisoFactor",
            "liso_factor.submap_source": "recent_keyframes",
            "liso_factor.lidar_topic": CLOUD,
            "liso_factor.lidar_frame": "base_footprint",
            "liso_factor.imu_topic": IMU,
            "liso_factor.imu_frame": "base_footprint",
            "liso_factor.initialization.warmup_samples": 8,
            "liso_factor.initialization.stationary_gyr_threshold": 0.05,
            "liso_factor.num_threads": 2,
            "liso_factor.scan_ds_resolution": 0.25,
            "liso_factor.submap_ds_resolution": 0.25,
            "liso_factor.max_correspondence_distance": 1.0,
            "liso_factor.max_iterations": 48,
            "liso_factor.min_scan_distance": 2.0,
            "liso_factor.odometry_incremental_topic": LISO,
            # The graph publishes the latest keyframe in map, with no twist.
            # Keep this distinct from the odometry used by the controllers.
            "topics.odom": GRAPH_ODOM,
            "topics.status": STATUS,
        },
    )
    # Both filters are instantiated by Eidos Transform. With no map_sources
    # there is no competing dynamic map -> odom publisher. Fuse yaw, planar
    # position and body velocity from incremental GICP with the measured gyro.
    # GTSAM orders the six coordinates as rotations followed by translations.
    transform = _node(
        "eidos_transform",
        {
            "topics.odom": ODOM,
            "odom_sources": "[liso_odom, imu_raw]",
            "liso_odom.type": "odom",
            "liso_odom.topic": LISO,
            "liso_odom.pose_mask": "[false,false,true,true,true,false]",
            "liso_odom.twist_mask": "[false,false,false,true,true,false]",
            "liso_odom.pose_noise": "[0.001,0.001,0.001,0.001,0.001,0.001]",
            "liso_odom.twist_noise": "[0.05,0.05,0.05,0.1,0.03,0.03]",
            "imu_raw.type": "imu",
            "imu_raw.topic": IMU,
            "imu_raw.imu_frame": "base_footprint",
            "imu_raw.use_orientation": "false",
            "imu_raw.use_angular_velocity": "true",
            "imu_raw.use_linear_acceleration": "false",
            "imu_raw.angular_velocity_noise": "[0.001,0.001,0.001,1.0,1.0,1.0]",
        },
    )
    return [slam, transform]
