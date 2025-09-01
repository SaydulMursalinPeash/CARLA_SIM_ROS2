# Complete Guide: Autonomous Navigation with CARLA and ROS2

## Overview
This guide covers implementing autonomous navigation using your RTABMAP-generated 3D point cloud map in two ways:
1. **Method 1**: Using Nav2 stack with AMCL
2. **Method 2**: Custom implementation from scratch

## Prerequisites
- CARLA simulator running
- ROS2 bridge connected to CARLA
- RTABMAP SLAM database file (.db)
- Basic understanding of ROS2 concepts

## Method 1: Using Nav2 Stack with AMCL

### Step 1: Convert Point Cloud to Occupancy Grid Map

#### 1.1 Extract Map from RTABMAP Database

First, we need to convert your RTABMAP database to a usable format:

```bash
# Extract 2D occupancy grid from RTABMAP database
rtabmap-export --format 1 --poses --2d --proj --dir ~/maps database.db

# Or extract point cloud
rtabmap-export --format 9 --poses --dir ~/maps database.db
```

#### 1.2 Convert Point Cloud to Occupancy Grid

Create a launch file to convert point cloud to occupancy grid:

```xml
<!-- pointcloud_to_grid.launch.py -->
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='rtabmap_util',
            executable='point_cloud_xyz',
            name='point_cloud_xyz',
            parameters=[
                {'database_path': '~/maps/database.db'},
                {'decimation': 4},
                {'voxel_size': 0.05}
            ]
        ),
        Node(
            package='rtabmap_util', 
            executable='pointcloud_to_depthimage',
            name='pointcloud_to_depthimage'
        )
    ])
```

#### 1.3 Generate 2D Occupancy Grid Map

```bash
# Install map_server if not already installed
sudo apt install ros-humble-map-server

# Convert point cloud to occupancy grid
ros2 run rtabmap_util pointcloud_to_depthimage \
  --ros-args -p database_path:=~/maps/database.db
```

### Step 2: Setup Nav2 Configuration

#### 2.1 Create Nav2 Parameter File

Create `nav2_params.yaml`:

```yaml
# nav2_params.yaml
amcl:
  ros__parameters:
    use_sim_time: True
    alpha1: 0.2
    alpha2: 0.2
    alpha3: 0.2
    alpha4: 0.2
    alpha5: 0.2
    base_frame_id: "base_link"
    beam_skip_distance: 0.5
    beam_skip_error_threshold: 0.9
    beam_skip_threshold: 0.3
    do_beamskip: false
    global_frame_id: "map"
    lambda_short: 0.1
    laser_likelihood_max_dist: 2.0
    laser_max_range: 100.0
    laser_min_range: -1.0
    laser_model_type: "likelihood_field"
    max_beams: 60
    max_particles: 2000
    min_particles: 500
    odom_frame_id: "odom"
    pf_err: 0.05
    pf_z: 0.99
    recovery_alpha_fast: 0.0
    recovery_alpha_slow: 0.0
    resample_interval: 1
    robot_model_type: "nav2_amcl::DifferentialMotionModel"
    save_pose_rate: 0.5
    sigma_hit: 0.2
    tf_broadcast: true
    transform_tolerance: 1.0
    update_min_a: 0.2
    update_min_d: 0.25
    z_hit: 0.5
    z_max: 0.05
    z_rand: 0.5
    z_short: 0.05

bt_navigator:
  ros__parameters:
    use_sim_time: True
    global_frame: map
    robot_base_frame: base_link
    odom_topic: /odom
    bt_loop_duration: 10
    default_server_timeout: 20
    plugin_lib_names:
    - nav2_compute_path_to_pose_action_bt_node
    - nav2_compute_path_through_poses_action_bt_node
    - nav2_follow_path_action_bt_node
    - nav2_back_up_action_bt_node
    - nav2_spin_action_bt_node
    - nav2_wait_action_bt_node
    - nav2_clear_costmap_service_bt_node
    - nav2_is_stuck_condition_bt_node
    - nav2_goal_reached_condition_bt_node
    - nav2_goal_updated_condition_bt_node
    - nav2_initial_pose_received_condition_bt_node
    - nav2_reinitialize_global_localization_service_bt_node
    - nav2_rate_controller_bt_node
    - nav2_distance_controller_bt_node
    - nav2_speed_controller_bt_node
    - nav2_truncate_path_action_bt_node
    - nav2_goal_updater_node_bt_node
    - nav2_recovery_node_bt_node
    - nav2_pipeline_sequence_bt_node
    - nav2_round_robin_node_bt_node
    - nav2_transform_available_condition_bt_node
    - nav2_time_expired_condition_bt_node
    - nav2_distance_traveled_condition_bt_node
    - nav2_single_trigger_bt_node
    - nav2_goal_updated_controller_bt_node
    - nav2_is_battery_low_condition_bt_node
    - nav2_navigate_through_poses_action_bt_node
    - nav2_navigate_to_pose_action_bt_node
    - nav2_remove_passed_goals_action_bt_node
    - nav2_planner_selector_bt_node
    - nav2_controller_selector_bt_node
    - nav2_goal_checker_selector_bt_node

controller_server:
  ros__parameters:
    use_sim_time: True
    controller_frequency: 20.0
    min_x_velocity_threshold: 0.001
    min_y_velocity_threshold: 0.5
    min_theta_velocity_threshold: 0.001
    failure_tolerance: 0.3
    progress_checker_plugin: "progress_checker"
    goal_checker_plugins: ["general_goal_checker"]
    controller_plugins: ["FollowPath"]

    progress_checker:
      plugin: "nav2_controller::SimpleProgressChecker"
      required_movement_radius: 0.5
      movement_time_allowance: 10.0
    
    general_goal_checker:
      stateful: True
      plugin: "nav2_controller::SimpleGoalChecker"
      xy_goal_tolerance: 0.25
      yaw_goal_tolerance: 0.25
    
    FollowPath:
      plugin: "nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController"
      desired_linear_vel: 0.5
      lookahead_dist: 0.6
      min_lookahead_dist: 0.3
      max_lookahead_dist: 0.9
      lookahead_time: 1.5
      rotate_to_heading_angular_vel: 0.8
      transform_tolerance: 0.1
      use_velocity_scaled_lookahead_dist: false
      min_approach_linear_velocity: 0.05
      approach_velocity_scaling_dist: 0.6
      use_collision_detection: true
      max_allowed_time_to_collision_up_to_carrot: 1.0
      use_regulated_linear_velocity_scaling: true
      use_cost_regulated_linear_velocity_scaling: false
      regulated_linear_scaling_min_radius: 0.9
      regulated_linear_scaling_min_speed: 0.25
      use_rotate_to_heading: true
      allow_reversing: false
      rotate_to_heading_min_angle: 0.785
      max_angular_accel: 3.2
      max_robot_pose_search_dist: 10.0
      use_interpolation: false

local_costmap:
  local_costmap:
    ros__parameters:
      update_frequency: 5.0
      publish_frequency: 2.0
      global_frame: odom
      robot_base_frame: base_link
      use_sim_time: True
      rolling_window: true
      width: 3
      height: 3
      resolution: 0.05
      robot_radius: 0.22
      plugins: ["voxel_layer", "inflation_layer"]
      inflation_layer:
        plugin: "nav2_costmap_2d::InflationLayer"
        cost_scaling_factor: 3.0
        inflation_radius: 0.55
      voxel_layer:
        plugin: "nav2_costmap_2d::VoxelLayer"
        enabled: True
        publish_voxel_map: True
        origin_z: 0.0
        z_resolution: 0.05
        z_voxels: 16
        max_obstacle_height: 2.0
        mark_threshold: 0
        observation_sources: scan
        scan:
          topic: /scan
          max_obstacle_height: 2.0
          clearing: True
          marking: True
          data_type: "LaserScan"
          raytrace_max_range: 3.0
          raytrace_min_range: 0.0
          obstacle_max_range: 2.5
          obstacle_min_range: 0.0
      static_layer:
        map_subscribe_transient_local: True
      always_send_full_costmap: True

global_costmap:
  global_costmap:
    ros__parameters:
      update_frequency: 1.0
      publish_frequency: 1.0
      global_frame: map
      robot_base_frame: base_link
      use_sim_time: True
      robot_radius: 0.22
      resolution: 0.05
      track_unknown_space: true
      plugins: ["static_layer", "obstacle_layer", "inflation_layer"]
      obstacle_layer:
        plugin: "nav2_costmap_2d::ObstacleLayer"
        enabled: True
        observation_sources: scan
        scan:
          topic: /scan
          max_obstacle_height: 2.0
          clearing: True
          marking: True
          data_type: "LaserScan"
          raytrace_max_range: 3.0
          raytrace_min_range: 0.0
          obstacle_max_range: 2.5
          obstacle_min_range: 0.0
      static_layer:
        plugin: "nav2_costmap_2d::StaticLayer"
        map_subscribe_transient_local: True
      inflation_layer:
        plugin: "nav2_costmap_2d::InflationLayer"
        cost_scaling_factor: 3.0
        inflation_radius: 0.55
      always_send_full_costmap: True

map_server:
  ros__parameters:
    use_sim_time: True
    yaml_filename: "map.yaml"

map_saver:
  ros__parameters:
    use_sim_time: True
    save_map_timeout: 5.0
    free_thresh_default: 0.25
    occupied_thresh_default: 0.65
    map_subscribe_transient_local: True

planner_server:
  ros__parameters:
    expected_planner_frequency: 20.0
    use_sim_time: True
    planner_plugins: ["GridBased"]
    GridBased:
      plugin: "nav2_navfn_planner/NavfnPlanner"
      tolerance: 0.5
      use_astar: false
      allow_unknown: true

smoother_server:
  ros__parameters:
    use_sim_time: True
    smoother_plugins: ["simple_smoother"]
    simple_smoother:
      plugin: "nav2_smoother::SimpleSmoother"
      tolerance: 1.0e-10
      max_its: 1000
      do_refinement: True

behavior_server:
  ros__parameters:
    costmap_topic: local_costmap/costmap_raw
    footprint_topic: local_costmap/published_footprint
    cycle_frequency: 10.0
    behavior_plugins: ["spin", "backup", "drive_on_heading", "wait"]
    spin:
      plugin: "nav2_behaviors/Spin"
    backup:
      plugin: "nav2_behaviors/BackUp"
    drive_on_heading:
      plugin: "nav2_behaviors/DriveOnHeading"
    wait:
      plugin: "nav2_behaviors/Wait"
    global_frame: odom
    robot_base_frame: base_link
    transform_tolerance: 0.1
    use_sim_time: true
    simulate_ahead_time: 2.0
    max_rotational_vel: 1.0
    min_rotational_vel: 0.4
    rotational_acc_lim: 3.2

robot_state_publisher:
  ros__parameters:
    use_sim_time: True

waypoint_follower:
  ros__parameters:
    use_sim_time: True
    loop_rate: 20
    stop_on_failure: false
    waypoint_task_executor_plugin: "wait_at_waypoint"
    wait_at_waypoint:
      plugin: "nav2_waypoint_follower::WaitAtWaypoint"
      enabled: True
      waypoint_pause_duration: 200
```

#### 2.2 Create Launch File for Nav2

Create `nav2_bringup.launch.py`:

```python
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml

def generate_launch_description():
    # Get the launch directory
    bringup_dir = get_package_share_directory('nav2_bringup')
    
    # Create the launch configuration variables
    namespace = LaunchConfiguration('namespace')
    use_sim_time = LaunchConfiguration('use_sim_time')
    autostart = LaunchConfiguration('autostart')
    params_file = LaunchConfiguration('params_file')
    map_yaml_file = LaunchConfiguration('map')
    
    # Create our own temporary YAML files that include substitutions
    param_substitutions = {
        'use_sim_time': use_sim_time,
        'yaml_filename': map_yaml_file}
    
    configured_params = RewrittenYaml(
        source_file=params_file,
        root_key=namespace,
        param_rewrites=param_substitutions,
        convert_types=True)
    
    return LaunchDescription([
        # Set env var to print messages to stdout immediately
        SetEnvironmentVariable('RCUTILS_LOGGING_BUFFERED_STREAM', '1'),
        
        DeclareLaunchArgument(
            'namespace',
            default_value='',
            description='Top-level namespace'),
        
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use simulation (Gazebo) clock if true'),
        
        DeclareLaunchArgument(
            'autostart',
            default_value='true',
            description='Automatically startup the nav2 stack'),
        
        DeclareLaunchArgument(
            'params_file',
            default_value=os.path.join(bringup_dir, 'params', 'nav2_params.yaml'),
            description='Full path to the ROS2 parameters file to use'),
        
        DeclareLaunchArgument(
            'map',
            default_value=os.path.join(bringup_dir, 'maps', 'map.yaml'),
            description='Full path to map yaml file to load'),
        
        Node(
            package='nav2_map_server',
            executable='map_server',
            name='map_server',
            output='screen',
            parameters=[configured_params],
            remappings=[('/tf', 'tf'),
                       ('/tf_static', 'tf_static')]),
        
        Node(
            package='nav2_amcl',
            executable='amcl',
            name='amcl',
            output='screen',
            parameters=[configured_params],
            remappings=[('/tf', 'tf'),
                       ('/tf_static', 'tf_static')]),
        
        Node(
            package='nav2_controller',
            executable='controller_server',
            output='screen',
            parameters=[configured_params],
            remappings=[('/tf', 'tf'),
                       ('/tf_static', 'tf_static')]),
        
        Node(
            package='nav2_planner',
            executable='planner_server',
            name='planner_server',
            output='screen',
            parameters=[configured_params],
            remappings=[('/tf', 'tf'),
                       ('/tf_static', 'tf_static')]),
        
        Node(
            package='nav2_behaviors',
            executable='behavior_server',
            name='behavior_server',
            output='screen',
            parameters=[configured_params],
            remappings=[('/tf', 'tf'),
                       ('/tf_static', 'tf_static')]),
        
        Node(
            package='nav2_bt_navigator',
            executable='bt_navigator',
            name='bt_navigator',
            output='screen',
            parameters=[configured_params],
            remappings=[('/tf', 'tf'),
                       ('/tf_static', 'tf_static')]),
        
        Node(
            package='nav2_waypoint_follower',
            executable='waypoint_follower',
            name='waypoint_follower',
            output='screen',
            parameters=[configured_params],
            remappings=[('/tf', 'tf'),
                       ('/tf_static', 'tf_static')]),
        
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_navigation',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time},
                       {'autostart': autostart},
                       {'node_names': ['map_server',
                                     'amcl',
                                     'controller_server',
                                     'planner_server',
                                     'behavior_server',
                                     'bt_navigator',
                                     'waypoint_follower']}])
    ])
```

### Step 3: Setup CARLA Bridge Integration

#### 3.1 Create CARLA Bridge Launch File

Create `carla_nav2_bridge.launch.py`:

```python
import os
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    return LaunchDescription([
        # CARLA ROS Bridge
        Node(
            package='carla_ros_bridge',
            executable='bridge',
            name='carla_ros_bridge',
            output='screen',
            parameters=[
                {'use_sim_time': True},
                {'host': '127.0.0.1'},
                {'port': 2000},
                {'timeout': 10.0},
                {'town': 'Town01'},
                {'synchronous_mode': True},
                {'synchronous_mode_wait_for_vehicle_control_command': True},
                {'fixed_delta_seconds': 0.05}
            ]
        ),
        
        # Spawn CARLA ego vehicle
        Node(
            package='carla_spawn_objects',
            executable='carla_spawn_objects',
            name='carla_spawn_objects',
            output='screen',
            parameters=[
                {'objects_definition_file': '/opt/carla-ros-bridge/src/carla_spawn_objects/config/objects.json'}
            ]
        ),
        
        # Transform from base_link to sensors
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='base_link_to_lidar',
            arguments=['0', '0', '2.4', '0', '0', '0', 'ego_vehicle', 'ego_vehicle/lidar']
        ),
        
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='base_link_map',
            arguments=['0', '0', '0', '0', '0', '0', 'base_link', 'ego_vehicle']
        ),
        
        # Convert CARLA point cloud to laser scan
        Node(
            package='pointcloud_to_laserscan',
            executable='pointcloud_to_laserscan_node',
            name='pointcloud_to_laserscan',
            remappings=[
                ('cloud_in', '/carla/ego_vehicle/lidar'),
                ('scan', '/scan')
            ],
            parameters=[
                {'transform_tolerance': 0.01},
                {'min_height': 0.0},
                {'max_height': 1.0},
                {'angle_min': -1.5708},  # -90 degrees
                {'angle_max': 1.5708},   # 90 degrees
                {'angle_increment': 0.0087},  # 0.5 degrees
                {'scan_time': 0.3333},
                {'range_min': 0.45},
                {'range_max': 4.0},
                {'use_inf': True},
                {'inf_epsilon': 1.0}
            ]
        )
    ])
```

### Step 4: Run the Complete System

#### 4.1 Launch CARLA
```bash
# Start CARLA server
cd /opt/carla-simulator
./CarlaUE4.sh
```

#### 4.2 Launch ROS2 Navigation Stack
```bash
# Terminal 1: Launch CARLA bridge
ros2 launch carla_nav2_bridge.launch.py

# Terminal 2: Launch Nav2
ros2 launch nav2_bringup.launch.py \
    params_file:=nav2_params.yaml \
    map:=map.yaml \
    use_sim_time:=True

# Terminal 3: Launch RViz2 for visualization
ros2 run rviz2 rviz2 -d nav2_default_view.rviz
```

#### 4.3 Set Initial Pose and Navigate

In RViz2:
1. Click "2D Pose Estimate" button
2. Click on map where robot is located and drag to set orientation
3. Click "2D Nav Goal" button  
4. Click destination on map

---

## Method 2: Custom Implementation from Scratch

### Step 1: Map Processing and Conversion

#### 1.1 Create Point Cloud Processor

Create `map_processor.py`:

```python
import numpy as np
import open3d as o3d
from sklearn.cluster import DBSCAN
from scipy.spatial import cKDTree
import cv2

class MapProcessor:
    def __init__(self, pcd_file):
        self.point_cloud = o3d.io.read_point_cloud(pcd_file)
        self.grid_resolution = 0.1  # 10cm resolution
        self.occupancy_grid = None
        self.bounds = None
        
    def preprocess_pointcloud(self):
        """Clean and filter point cloud"""
        # Remove statistical outliers
        self.point_cloud, _ = self.point_cloud.remove_statistical_outlier(
            nb_neighbors=20, std_ratio=2.0)
        
        # Downsample
        self.point_cloud = self.point_cloud.voxel_down_sample(
            voxel_size=self.grid_resolution/2)
        
        # Filter by height (assuming ground plane)
        points = np.asarray(self.point_cloud.points)
        height_filter = (points[:, 2] > -1.0) & (points[:, 2] < 3.0)
        self.point_cloud.points = o3d.utility.Vector3dVector(
            points[height_filter])
    
    def generate_occupancy_grid(self):
        """Convert point cloud to 2D occupancy grid"""
        points = np.asarray(self.point_cloud.points)
        
        # Get bounds
        min_bound = points.min(axis=0)
        max_bound = points.max(axis=0)
        self.bounds = (min_bound, max_bound)
        
        # Create grid
        x_size = int((max_bound[0] - min_bound[0]) / self.grid_resolution)
        y_size = int((max_bound[1] - min_bound[1]) / self.grid_resolution)
        
        # Initialize grid (0 = free, 100 = occupied, -1 = unknown)
        self.occupancy_grid = np.full((y_size, x_size), -1, dtype=np.int8)
        
        # Project points to 2D grid
        for point in points:
            grid_x = int((point[0] - min_bound[0]) / self.grid_resolution)
            grid_y = int((point[1] - min_bound[1]) / self.grid_resolution)
            
            if 0 <= grid_x < x_size and 0 <= grid_y < y_size:
                self.occupancy_grid[grid_y, grid_x] = 100
        
        # Fill free space using ray casting
        self._fill_free_space()
        
        return self.occupancy_grid
    
    def _fill_free_space(self):
        """Use ray casting to fill free space"""
        # This is a simplified version - in practice you'd want more sophisticated ray casting
        kernel = np.ones((3,3), np.uint8)
        occupied = (self.occupancy_grid == 100).astype(np.uint8)
        dilated = cv2.dilate(occupied, kernel, iterations=2)
        
        # Set areas near obstacles as free if not already occupied
        free_areas = (dilated == 0) & (self.occupancy_grid == -1)
        self.occupancy_grid[free_areas] = 0
    
    def save_map(self, filename):
        """Save occupancy grid as image and yaml"""
        # Save as PGM image
        map_img = np.zeros_like(self.occupancy_grid, dtype=np.uint8)
        map_img[self.occupancy_grid == 0] = 255    # Free = white
        map_img[self.occupancy_grid == 100] = 0    # Occupied = black
        map_img[self.occupancy_grid == -1] = 128   # Unknown = gray
        
        cv2.imwrite(f"{filename}.pgm", map_img)
        
        # Create YAML file
        yaml_content = f"""image: {filename}.pgm
resolution: {self.grid_resolution}
origin: [{self.bounds[0][0]}, {self.bounds[0][1]}, 0.0]
negate: 0
occupied_thresh: 0.65
free_thresh: 0.196
"""
        with open(f"{filename}.yaml", 'w') as f:
            f.write(yaml_content)

# Usage
processor = MapProcessor("your_pointcloud.pcd")
processor.preprocess_pointcloud()
processor.generate_occupancy_grid()
processor.save_map("my_map")
```

### Step 2: Localization Implementation

#### 2.1 Monte Carlo Localization (MCL)

Create `mcl_localizer.py`:

```python
import numpy as np
import cv2
from scipy.stats import norm
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import PoseWithCovarianceStamped, PoseStamped
from tf2_ros import TransformBroadcaster
import tf_transformations

class MCLLocalizer(Node):
    def __init__(self, map_file):
        super().__init__('mcl_localizer')
        
        # Load map
        self.occupancy_grid = cv2.imread(map_file, cv2.IMREAD_GRAYSCALE)
        self.map_resolution = 0.1  # From your map YAML
        self.map_origin = [0, 0]   # From your map YAML
        
        # MCL parameters
        self.num_particles = 500
        self.particles = self._initialize_particles()
        self.weights = np.ones(self.num_particles) / self.num_particles
        
        # ROS setup
        self.scan_subscriber = self.create_subscription(
            LaserScan, '/scan', self.scan_callback, 10)
        self.pose_publisher = self.create_publisher(
            PoseWithCovarianceStamped, '/amcl_pose', 10)
        self.tf_broadcaster = TransformBroadcaster(self)
        
        # Sensor model parameters
        self.laser_sigma_hit = 0.2
        self.laser_lambda_short = 0.1
        self.laser_z_hit = 0.5
        self.laser_z_short = 0.05
        self.laser_z_max = 0.05
        self.laser_z_rand = 0.4
        
    def _initialize_particles(self):
        """Initialize particles randomly in free space"""
        particles = []
        height, width = self.occupancy_grid.shape
        
        while len(particles) < self.num_particles:
            x = np.random.randint(0, width)
            y = np.random.randint(0, height)
            
            # Check if position is free space (white pixels)
            if self.occupancy_grid[y, x] > 200:
                # Convert to world coordinates
                world_x = x * self.map_resolution + self.map_origin[0]
                world_y = y * self.map_resolution + self.map_origin[1]
                theta = np.random.uniform(0, 2*np.pi)
                
                particles.append([world_x, world_y, theta])
        
        return np.array(particles)
    
    def motion_model(self, odometry_delta):
        """Apply motion model to particles"""
        dx, dy, dtheta = odometry_delta
        
        # Add noise to motion
        noise_std = [0.1, 0.1, 0.1]  # Adjust based on your robot
        
        for i in range(self.num_particles):
            # Add noise to odometry
            noisy_dx = dx + np.random.normal(0, noise_std[0])
            noisy_dy = dy + np.random.normal(0, noise_std[1]) 
            noisy_dtheta = dtheta + np.random.normal(0, noise_std[2])
            
            # Update particle pose
            self.particles[i][0] += noisy_dx
            self.particles[i][1] += noisy_dy
            self.particles[i][2] += noisy_dtheta
            
            # Normalize angle
            self.particles[i][2] = np.arctan2(
                np.sin(self.particles[i][2]), 
                np.cos(self.particles[i][2]))
    
    def sensor_model(self, laser_scan):
        """Update particle weights based on laser scan"""
        for i in range(self.num_particles):
            particle = self.particles[i]
            weight = 1.0
            
            # Sample some laser beams for efficiency
            beam_indices = np.arange(0, len(laser_scan.ranges), 10)
            
            for beam_idx in beam_indices:
                if laser_scan.ranges[beam_idx] == float('inf'):
                    continue
                    
                measured_range = laser_scan.ranges[beam_idx]
                beam_angle = laser_scan.angle_min + beam_idx * laser_scan.angle_increment
                
                # Calculate expected range using ray casting
                expected_range = self._ray_cast(particle, beam_angle)
                
                # Calculate beam weight using sensor model
                beam_weight = self._beam_range_finder_model(
                    measured_range, expected_range, laser_scan.range_max)
                weight *= beam_weight
            
            self.weights[i] = weight
        
        # Normalize weights
        self.weights = self.weights / np.sum(self.weights)
    
    def _ray_cast(self, particle, beam_angle):
        """Cast ray from particle to find expected laser range"""
        x, y, theta = particle
        ray_angle = theta + beam_angle
        
        # Ray casting parameters
        step_size = self.map_resolution / 2
        max_range = 10.0  # Maximum laser range
        
        # Cast ray
        for r in np.arange(0, max_range, step_size):
            ray_x = x + r * np.cos(ray_angle)
            ray_y = y + r * np.sin(ray_angle)
            
            # Convert to grid coordinates
            grid_x = int((ray_x - self.map_origin[0]) / self.map_resolution)
            grid_y = int((ray_y - self.map_origin[1]) / self.map_resolution)
            
            # Check bounds
            height, width = self.occupancy_grid.shape
            if (grid_x < 0 or grid_x >= width or 
                grid_y < 0 or grid_y >= height):
                return max_range
            
            # Check if hit obstacle (black pixels)
            if self.occupancy_grid[grid_y, grid_x] < 100:
                return r
        
        return max_range
    
    def _beam_range_finder_model(self, measured, expected, max_range):
        """Beam range finder sensor model"""
        if measured >= max_range:
            return self.laser_z_max
        
        # Hit probability
        prob_hit = self.laser_z_hit * norm.pdf(measured, expected, self.laser_sigma_hit)
        
        # Short reading probability  
        prob_short = 0
        if measured <= expected:
            prob_short = self.laser_z_short * self.laser_lambda_short * \
                        np.exp(-self.laser_lambda_short * measured)
        
        # Random probability
        prob_rand = self.laser_z_rand / max_range if measured < max_range else 0
        
        # Max range probability
        prob_max = self.laser_z_max if measured >= max_range else 0
        
        return prob_hit + prob_short + prob_rand + prob_max
    
    def resample(self):
        """Resample particles based on weights"""
        # Low variance resampling
        cumulative_weights = np.cumsum(self.weights)
        new_particles = []
        
        r = np.random.uniform(0, 1/self.num_particles)
        i = 0
        
        for m in range(self.num_particles):
            u = r + m / self.num_particles
            while u > cumulative_weights[i]:
                i += 1
            new_particles.append(self.particles[i].copy())
        
        self.particles = np.array(new_particles)
        self.weights = np.ones(self.num_particles) / self.num_particles
    
    def get_pose_estimate(self):
        """Get current pose estimate from particles"""
        # Weighted average of particles
        x = np.average(self.particles[:, 0], weights=self.weights)
        y = np.average(self.particles[:, 1], weights=self.weights)
        
        # Circular mean for angle
        sin_sum = np.sum(self.weights * np.sin(self.particles[:, 2]))
        cos_sum = np.sum(self.weights * np.cos(self.particles[:, 2]))
        theta = np.arctan2(sin_sum, cos_sum)
        
        return x, y, theta
    
    def scan_callback(self, msg):
        """Process laser scan for localization"""
        # Apply sensor model
        self.sensor_model(msg)
        
        # Resample if effective sample size is low
        effective_sample_size = 1.0 / np.sum(self.weights**2)
        if effective_sample_size < self.num_particles / 2:
            self.resample()
        
        # Publish pose estimate
        pose_msg = PoseWithCovarianceStamped()
        pose_msg.header.stamp = self.get_clock().now().to_msg()
        pose_msg.header.frame_id = 'map'
        
        x, y, theta = self.get_pose_estimate()
        pose_msg.pose.pose.position.x = x
        pose_msg.pose.pose.position.y = y
        pose_msg.pose.pose.position.z = 0.0
        
        quat = tf_transformations.quaternion_from_euler(0, 0, theta)
        pose_msg.pose.pose.orientation.x = quat[0]
        pose_msg.pose.pose.orientation.y = quat[1] 
        pose_msg.pose.pose.orientation.z = quat[2]
        pose_msg.pose.pose.orientation.w = quat[3]
        
        self.pose_publisher.publish(pose_msg)
```

### Step 3: Path Planning Implementation

#### 3.1 A* Path Planner

Create `astar_planner.py`:

```python
import numpy as np
import heapq
from typing import List, Tuple, Optional
import cv2
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path, OccupancyGrid
import math

class AStarPlanner(Node):
    def __init__(self, map_file):
        super().__init__('astar_planner')
        
        # Load map
        self.occupancy_grid = cv2.imread(map_file, cv2.IMREAD_GRAYSCALE)
        self.map_resolution = 0.1
        self.map_origin = [0, 0]
        self.robot_radius = 0.3  # Robot radius in meters
        
        # Inflate obstacles for robot radius
        self._inflate_obstacles()
        
        # ROS setup
        self.goal_subscriber = self.create_subscription(
            PoseStamped, '/move_base_simple/goal', self.goal_callback, 10)
        self.path_publisher = self.create_publisher(Path, '/planned_path', 10)
        
        self.current_pose = None
    
    def _inflate_obstacles(self):
        """Inflate obstacles by robot radius"""
        kernel_size = int(self.robot_radius / self.map_resolution)
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, 
                                         (kernel_size*2, kernel_size*2))
        
        # Obstacles are black pixels (low values)
        obstacles = (self.occupancy_grid < 100).astype(np.uint8) * 255
        inflated = cv2.dilate(obstacles, kernel, iterations=1)
        
        # Update occupancy grid
        self.occupancy_grid[inflated > 0] = 0  # Mark as obstacle
    
    def world_to_grid(self, world_x: float, world_y: float) -> Tuple[int, int]:
        """Convert world coordinates to grid coordinates"""
        grid_x = int((world_x - self.map_origin[0]) / self.map_resolution)
        grid_y = int((world_y - self.map_origin[1]) / self.map_resolution)
        return grid_x, grid_y
    
    def grid_to_world(self, grid_x: int, grid_y: int) -> Tuple[float, float]:
        """Convert grid coordinates to world coordinates"""
        world_x = grid_x * self.map_resolution + self.map_origin[0]
        world_y = grid_y * self.map_resolution + self.map_origin[1]
        return world_x, world_y
    
    def is_valid(self, x: int, y: int) -> bool:
        """Check if grid cell is valid and free"""
        height, width = self.occupancy_grid.shape
        if x < 0 or x >= width or y < 0 or y >= height:
            return False
        
        # Free space is represented by white pixels (high values)
        return self.occupancy_grid[y, x] > 200
    
    def heuristic(self, a: Tuple[int, int], b: Tuple[int, int]) -> float:
        """Euclidean distance heuristic"""
        return math.sqrt((a[0] - b[0])**2 + (a[1] - b[1])**2)
    
    def get_neighbors(self, node: Tuple[int, int]) -> List[Tuple[Tuple[int, int], float]]:
        """Get valid neighboring nodes with costs"""
        x, y = node
        neighbors = []
        
        # 8-connected grid
        directions = [
            (-1, -1, math.sqrt(2)), (-1, 0, 1), (-1, 1, math.sqrt(2)),
            (0, -1, 1),                         (0, 1, 1),
            (1, -1, math.sqrt(2)),  (1, 0, 1),  (1, 1, math.sqrt(2))
        ]
        
        for dx, dy, cost in directions:
            new_x, new_y = x + dx, y + dy
            if self.is_valid(new_x, new_y):
                neighbors.append(((new_x, new_y), cost))
        
        return neighbors
    
    def astar(self, start: Tuple[int, int], goal: Tuple[int, int]) -> Optional[List[Tuple[int, int]]]:
        """A* path planning algorithm"""
        if not self.is_valid(*start) or not self.is_valid(*goal):
            self.get_logger().error("Start or goal position is invalid")
            return None
        
        # Priority queue: (f_score, g_score, node)
        open_list = [(0, 0, start)]
        came_from = {}
        g_score = {start: 0}
        f_score = {start: self.heuristic(start, goal)}
        closed_set = set()
        
        while open_list:
            current_f, current_g, current = heapq.heappop(open_list)
            
            if current in closed_set:
                continue
            
            closed_set.add(current)
            
            if current == goal:
                # Reconstruct path
                path = []
                while current in came_from:
                    path.append(current)
                    current = came_from[current]
                path.append(start)
                return path[::-1]
            
            for neighbor, move_cost in self.get_neighbors(current):
                if neighbor in closed_set:
                    continue
                
                tentative_g = g_score[current] + move_cost
                
                if neighbor not in g_score or tentative_g < g_score[neighbor]:
                    came_from[neighbor] = current
                    g_score[neighbor] = tentative_g
                    f_score[neighbor] = tentative_g + self.heuristic(neighbor, goal)
                    
                    heapq.heappush(open_list, (f_score[neighbor], tentative_g, neighbor))
        
        self.get_logger().error("No path found")
        return None
    
    def smooth_path(self, path: List[Tuple[int, int]]) -> List[Tuple[int, int]]:
        """Smooth path using line-of-sight checks"""
        if len(path) <= 2:
            return path
        
        smoothed = [path[0]]
        current_idx = 0
        
        while current_idx < len(path) - 1:
            # Find furthest visible point
            furthest_idx = current_idx + 1
            
            for i in range(current_idx + 2, len(path)):
                if self._line_of_sight(path[current_idx], path[i]):
                    furthest_idx = i
                else:
                    break
            
            smoothed.append(path[furthest_idx])
            current_idx = furthest_idx
        
        return smoothed
    
    def _line_of_sight(self, start: Tuple[int, int], end: Tuple[int, int]) -> bool:
        """Check if line of sight exists between two points"""
        x0, y0 = start
        x1, y1 = end
        
        # Bresenham's line algorithm
        dx = abs(x1 - x0)
        dy = abs(y1 - y0)
        x_step = 1 if x0 < x1 else -1
        y_step = 1 if y0 < y1 else -1
        error = dx - dy
        
        x, y = x0, y0
        
        while True:
            if not self.is_valid(x, y):
                return False
            
            if x == x1 and y == y1:
                break
            
            error2 = error * 2
            if error2 > -dy:
                error -= dy
                x += x_step
            if error2 < dx:
                error += dx
                y += y_step
        
        return True
    
    def goal_callback(self, msg: PoseStamped):
        """Handle new goal request"""
        if self.current_pose is None:
            self.get_logger().warning("Current pose unknown, cannot plan path")
            return
        
        # Convert to grid coordinates
        start_grid = self.world_to_grid(
            self.current_pose.position.x, 
            self.current_pose.position.y
        )
        goal_grid = self.world_to_grid(
            msg.pose.position.x, 
            msg.pose.position.y
        )
        
        self.get_logger().info(f"Planning path from {start_grid} to {goal_grid}")
        
        # Plan path
        grid_path = self.astar(start_grid, goal_grid)
        
        if grid_path is None:
            self.get_logger().error("Path planning failed")
            return
        
        # Smooth path
        smoothed_path = self.smooth_path(grid_path)
        
        # Convert to ROS Path message
        path_msg = Path()
        path_msg.header.stamp = self.get_clock().now().to_msg()
        path_msg.header.frame_id = 'map'
        
        for grid_x, grid_y in smoothed_path:
            world_x, world_y = self.grid_to_world(grid_x, grid_y)
            
            pose = PoseStamped()
            pose.header = path_msg.header
            pose.pose.position.x = world_x
            pose.pose.position.y = world_y
            pose.pose.position.z = 0.0
            pose.pose.orientation.w = 1.0  # No orientation for now
            
            path_msg.poses.append(pose)
        
        self.path_publisher.publish(path_msg)
        self.get_logger().info(f"Published path with {len(smoothed_path)} waypoints")
```

### Step 4: Motion Planning and Control

#### 4.1 Pure Pursuit Controller

Create `pure_pursuit_controller.py`:

```python
import numpy as np
import math
from typing import List, Tuple, Optional
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, PoseStamped
from nav_msgs.msg import Path
from sensor_msgs.msg import LaserScan
from carla_msgs.msg import CarlaEgoVehicleControl
import tf2_ros
import tf2_geometry_msgs

class PurePursuitController(Node):
    def __init__(self):
        super().__init__('pure_pursuit_controller')
        
        # Control parameters
        self.lookahead_distance = 2.0  # Lookahead distance
        self.min_lookahead = 1.0
        self.max_lookahead = 5.0
        self.speed_lookahead_ratio = 2.0
        self.wheelbase = 2.875  # CARLA vehicle wheelbase
        
        # Speed parameters
        self.target_speed = 5.0  # m/s
        self.max_speed = 10.0
        self.min_speed = 0.5
        
        # Safety parameters
        self.safety_distance = 2.0
        self.emergency_brake_distance = 1.5
        
        # State
        self.current_path = None
        self.current_pose = None
        self.current_speed = 0.0
        self.goal_reached = False
        
        # TF
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        
        # ROS setup
        self.path_subscriber = self.create_subscription(
            Path, '/planned_path', self.path_callback, 10)
        self.scan_subscriber = self.create_subscription(
            LaserScan, '/scan', self.scan_callback, 10)
        
        self.cmd_publisher = self.create_publisher(
            CarlaEgoVehicleControl, '/carla/ego_vehicle/vehicle_control_cmd', 10)
        
        # Control timer
        self.control_timer = self.create_timer(0.1, self.control_callback)
        
        # Obstacle detection
        self.obstacle_detected = False
        self.min_obstacle_distance = float('inf')
    
    def path_callback(self, msg: Path):
        """Receive new path"""
        self.current_path = msg
        self.goal_reached = False
        self.get_logger().info(f"Received new path with {len(msg.poses)} poses")
    
    def scan_callback(self, msg: LaserScan):
        """Process laser scan for obstacle detection"""
        if not msg.ranges:
            return
        
        # Check front sector (±45 degrees)
        front_ranges = []
        total_beams = len(msg.ranges)
        front_sector_width = int(total_beams * 0.25)  # 45 degrees on each side
        start_idx = total_beams // 2 - front_sector_width // 2
        end_idx = total_beams // 2 + front_sector_width // 2
        
        for i in range(start_idx, end_idx):
            if 0 <= i < len(msg.ranges) and not math.isinf(msg.ranges[i]):
                front_ranges.append(msg.ranges[i])
        
        if front_ranges:
            self.min_obstacle_distance = min(front_ranges)
            self.obstacle_detected = self.min_obstacle_distance < self.safety_distance
        else:
            self.obstacle_detected = False
            self.min_obstacle_distance = float('inf')
    
    def get_current_pose(self) -> Optional[PoseStamped]:
        """Get current robot pose"""
        try:
            transform = self.tf_buffer.lookup_transform(
                'map', 'base_link', rclpy.time.Time())
            
            pose = PoseStamped()
            pose.header.stamp = self.get_clock().now().to_msg()
            pose.header.frame_id = 'map'
            pose.pose.position.x = transform.transform.translation.x
            pose.pose.position.y = transform.transform.translation.y
            pose.pose.position.z = transform.transform.translation.z
            pose.pose.orientation = transform.transform.rotation
            
            return pose
            
        except tf2_ros.LookupException:
            return None
    
    def find_lookahead_point(self, path: List[PoseStamped], 
                           current_pose: PoseStamped) -> Optional[Tuple[float, float]]:
        """Find lookahead point on path"""
        if not path:
            return None
        
        current_x = current_pose.pose.position.x
        current_y = current_pose.pose.position.y
        
        # Adjust lookahead distance based on speed
        adaptive_lookahead = max(
            self.min_lookahead,
            min(self.max_lookahead, 
                self.current_speed * self.speed_lookahead_ratio)
        )
        
        # Find closest point on path
        min_distance = float('inf')
        closest_idx = 0
        
        for i, pose in enumerate(path):
            distance = math.sqrt(
                (pose.pose.position.x - current_x)**2 + 
                (pose.pose.position.y - current_y)**2
            )
            if distance < min_distance:
                min_distance = distance
                closest_idx = i
        
        # Find lookahead point starting from closest point
        for i in range(closest_idx, len(path)):
            pose = path[i]
            distance = math.sqrt(
                (pose.pose.position.x - current_x)**2 + 
                (pose.pose.position.y - current_y)**2
            )
            
            if distance >= adaptive_lookahead:
                return pose.pose.position.x, pose.pose.position.y
        
        # If no lookahead point found, use last point
        if path:
            last_pose = path[-1]
            return last_pose.pose.position.x, last_pose.pose.position.y
        
        return None
    
    def calculate_steering_angle(self, current_pose: PoseStamped, 
                               lookahead_point: Tuple[float, float]) -> float:
        """Calculate steering angle using pure pursuit"""
        current_x = current_pose.pose.position.x
        current_y = current_pose.pose.position.y
        
        # Get current heading
        orientation = current_pose.pose.orientation
        _, _, yaw = self.euler_from_quaternion(orientation)
        
        # Calculate angle to lookahead point
        target_x, target_y = lookahead_point
        dx = target_x - current_x
        dy = target_y - current_y
        
        target_angle = math.atan2(dy, dx)
        angle_diff = self.normalize_angle(target_angle - yaw)
        
        # Calculate distance to lookahead point
        lookahead_dist = math.sqrt(dx**2 + dy**2)
        
        # Pure pursuit formula
        steering_angle = math.atan2(2.0 * self.wheelbase * math.sin(angle_diff), 
                                  lookahead_dist)
        
        # Limit steering angle (CARLA uses radians)
        max_steering = math.radians(30)  # 30 degrees max
        steering_angle = max(-max_steering, min(max_steering, steering_angle))
        
        return steering_angle
    
    def calculate_target_speed(self, steering_angle: float) -> float:
        """Calculate target speed based on curvature and obstacles"""
        # Reduce speed on sharp turns
        curvature_factor = 1.0 - abs(steering_angle) / math.radians(30)
        speed = self.target_speed * curvature_factor
        
        # Obstacle avoidance speed adjustment
        if self.obstacle_detected:
            if self.min_obstacle_distance < self.emergency_brake_distance:
                speed = 0.0  # Emergency stop
            else:
                # Gradual speed reduction
                obstacle_factor = (self.min_obstacle_distance - self.emergency_brake_distance) / \
                                (self.safety_distance - self.emergency_brake_distance)
                speed *= max(0.1, obstacle_factor)
        
        return max(0.0, min(self.max_speed, speed))
    
    def check_goal_reached(self, current_pose: PoseStamped) -> bool:
        """Check if goal is reached"""
        if not self.current_path or not self.current_path.poses:
            return False
        
        goal_pose = self.current_path.poses[-1]
        distance = math.sqrt(
            (goal_pose.pose.position.x - current_pose.pose.position.x)**2 + 
            (goal_pose.pose.position.y - current_pose.pose.position.y)**2
        )
        
        return distance < 0.5  # 50cm tolerance
    
    def control_callback(self):
        """Main control loop"""
        if not self.current_path or self.goal_reached:
            return
        
        # Get current pose
        current_pose = self.get_current_pose()
        if not current_pose:
            return
        
        # Check if goal reached
        if self.check_goal_reached(current_pose):
            self.goal_reached = True
            self.get_logger().info("Goal reached!")
            
            # Send stop command
            control_msg = CarlaEgoVehicleControl()
            control_msg.throttle = 0.0
            control_msg.brake = 1.0
            control_msg.steer = 0.0
            self.cmd_publisher.publish(control_msg)
            return
        
        # Find lookahead point
        lookahead_point = self.find_lookahead_point(
            self.current_path.poses, current_pose)
        
        if not lookahead_point:
            return
        
        # Calculate steering angle
        steering_angle = self.calculate_steering_angle(current_pose, lookahead_point)
        
        # Calculate target speed
        target_speed = self.calculate_target_speed(steering_angle)
        
        # Create control message
        control_msg = CarlaEgoVehicleControl()
        
        if target_speed > 0:
            control_msg.throttle = min(1.0, target_speed / self.max_speed)
            control_msg.brake = 0.0
        else:
            control_msg.throttle = 0.0
            control_msg.brake = 1.0
        
        control_msg.steer = steering_angle / math.radians(30)  # Normalize to [-1, 1]
        control_msg.hand_brake = False
        control_msg.reverse = False
        
        self.cmd_publisher.publish(control_msg)
        
        # Update current speed (simplified)
        self.current_speed = target_speed
    
    def euler_from_quaternion(self, quaternion):
        """Convert quaternion to euler angles"""
        x, y, z, w = quaternion.x, quaternion.y, quaternion.z, quaternion.w
        
        sinr_cosp = 2 * (w * x + y * z)
        cosr_cosp = 1 - 2 * (x * x + y * y)
        roll = math.atan2(sinr_cosp, cosr_cosp)
        
        sinp = 2 * (w * y - z * x)
        if abs(sinp) >= 1:
            pitch = math.copysign(math.pi / 2, sinp)
        else:
            pitch = math.asin(sinp)
        
        siny_cosp = 2 * (w * z + x * y)
        cosy_cosp = 1 - 2 * (y * y + z * z)
        yaw = math.atan2(siny_cosp, cosy_cosp)
        
        return roll, pitch, yaw
    
    def normalize_angle(self, angle):
        """Normalize angle to [-pi, pi]"""
        while angle > math.pi:
            angle -= 2 * math.pi
        while angle < -math.pi:
            angle += 2 * math.pi
        return angle
```

### Step 5: Launch Files and Integration

#### 5.1 Custom Navigation Launch File

Create `custom_navigation.launch.py`:

```python
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'map_file',
            default_value='my_map.pgm',
            description='Path to map file'
        ),
        
        # Localization
        Node(
            package='your_navigation_package',
            executable='mcl_localizer',
            name='mcl_localizer',
            output='screen',
            parameters=[
                {'map_file': LaunchConfiguration('map_file')},
                {'use_sim_time': True}
            ]
        ),
        
        # Path Planning
        Node(
            package='your_navigation_package', 
            executable='astar_planner',
            name='astar_planner',
            output='screen',
            parameters=[
                {'map_file': LaunchConfiguration('map_file')},
                {'use_sim_time': True}
            ]
        ),
        
        # Motion Control
        Node(
            package='your_navigation_package',
            executable='pure_pursuit_controller', 
            name='pure_pursuit_controller',
            output='screen',
            parameters=[
                {'use_sim_time': True}
            ]
        ),
        
        # Map server for visualization
        Node(
            package='nav2_map_server',
            executable='map_server',
            name='map_server',
            output='screen',
            parameters=[
                {'yaml_filename': 'my_map.yaml'},
                {'use_sim_time': True}
            ]
        )
    ])
```

### Step 6: Running the Complete System

#### 6.1 Build and Setup

```bash
# Create workspace
mkdir -p ~/carla_nav_ws/src
cd ~/carla_nav_ws/src

# Create package
ros2 pkg create --build-type ament_python carla_navigation \
    --dependencies rclpy geometry_msgs nav_msgs sensor_msgs tf2_ros carla_msgs

# Copy all Python files to package
# Build workspace
cd ~/carla_nav_ws
colcon build

# Source workspace
source install/setup.bash
```

#### 6.2 Run Step by Step

```bash
# Terminal 1: Start CARLA
cd /opt/carla-simulator
./CarlaUE4.sh

# Terminal 2: Process your map
python3 map_processor.py

# Terminal 3: Start CARLA bridge
ros2 launch carla_nav2_bridge.launch.py

# Terminal 4: Launch custom navigation stack
ros2 launch carla_navigation custom_navigation.launch.py \
    map_file:=my_map.pgm

# Terminal 5: Launch RViz for visualization
rviz2 -d custom_nav_config.rviz
```

#### 6.3 RViz Configuration

Create `custom_nav_config.rviz` with these displays:
- Map (topic: /map)
- LaserScan (topic: /scan) 
- PoseArray for particles (topic: /particlecloud)
- Path for planned path (topic: /planned_path)
- Pose for robot pose (topic: /amcl_pose or current pose)

### Step 7: Advanced Features

#### 7.1 Dynamic Obstacle Avoidance

Create `dynamic_obstacle_avoidance.py`:

```python
import numpy as np
import math
from typing import List, Tuple
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, Point
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Path
from visualization_msgs.msg import Marker, MarkerArray

class DynamicObstacleAvoidance(Node):
    def __init__(self):
        super().__init__('dynamic_obstacle_avoidance')
        
        # DWA parameters
        self.max_speed = 3.0
        self.min_speed = 0.0
        self.max_yaw_rate = math.radians(40.0)
        self.max_accel = 0.2
        self.max_delta_yaw_rate = math.radians(40.0)
        self.v_resolution = 0.1
        self.yaw_rate_resolution = math.radians(1.0)
        self.dt = 0.1
        self.predict_time = 3.0
        self.to_goal_cost_gain = 0.15
        self.speed_cost_gain = 1.0
        self.obstacle_cost_gain = 1.0
        
        # Robot config
        self.robot_radius = 0.5
        
        # State
        self.current_vel = [0.0, 0.0]  # [v, omega]
        self.obstacles = []
        self.goal = None
        
        # ROS setup
        self.scan_subscriber = self.create_subscription(
            LaserScan, '/scan', self.scan_callback, 10)
        self.goal_subscriber = self.create_subscription(
            Point, '/dwa_goal', self.goal_callback, 10)
        
        self.cmd_publisher = self.create_publisher(Twist, '/cmd_vel', 10)
        self.trajectory_publisher = self.create_publisher(
            MarkerArray, '/dwa_trajectories', 10)
        
        # Control timer
        self.control_timer = self.create_timer(0.1, self.control_callback)
    
    def scan_callback(self, msg: LaserScan):
        """Convert laser scan to obstacle points"""
        self.obstacles = []
        
        for i, range_val in enumerate(msg.ranges):
            if math.isinf(range_val) or math.isnan(range_val):
                continue
            
            angle = msg.angle_min + i * msg.angle_increment
            x = range_val * math.cos(angle)
            y = range_val * math.sin(angle)
            
            self.obstacles.append([x, y])
    
    def goal_callback(self, msg: Point):
        """Set new goal"""
        self.goal = [msg.x, msg.y]
    
    def motion_model(self, state: List[float], control: List[float]) -> List[float]:
        """Robot motion model"""
        x, y, yaw, v, omega = state
        dt = self.dt
        
        # Simple bicycle model
        new_x = x + v * math.cos(yaw) * dt
        new_y = y + v * math.sin(yaw) * dt
        new_yaw = yaw + omega * dt
        new_v = control[0]
        new_omega = control[1]
        
        return [new_x, new_y, new_yaw, new_v, new_omega]
    
    def generate_trajectory(self, state: List[float], control: List[float]) -> List[List[float]]:
        """Generate trajectory for given control input"""
        trajectory = [state[:]]
        current_state = state[:]
        
        time = 0
        while time <= self.predict_time:
            current_state = self.motion_model(current_state, control)
            trajectory.append(current_state[:])
            time += self.dt
        
        return trajectory
    
    def calc_obstacle_cost(self, trajectory: List[List[float]]) -> float:
        """Calculate obstacle cost for trajectory"""
        min_dist = float('inf')
        
        for state in trajectory:
            for obstacle in self.obstacles:
                dist = math.sqrt((state[0] - obstacle[0])**2 + 
                               (state[1] - obstacle[1])**2)
                if dist < min_dist:
                    min_dist = dist
        
        if min_dist <= self.robot_radius:
            return float('inf')  # Collision
        
        if min_dist <= self.robot_radius * 2:
            return 1.0 / min_dist
        
        return 0.0
    
    def calc_to_goal_cost(self, trajectory: List[List[float]]) -> float:
        """Calculate cost to goal"""
        if not self.goal:
            return 0.0
        
        final_state = trajectory[-1]
        dist = math.sqrt((final_state[0] - self.goal[0])**2 + 
                        (final_state[1] - self.goal[1])**2)
        
        return dist
    
    def calc_speed_cost(self, trajectory: List[List[float]]) -> float:
        """Calculate speed cost (prefer higher speeds)"""
        final_state = trajectory[-1]
        return self.max_speed - final_state[3]
    
    def calc_dynamic_window(self, current_vel: List[float]) -> List[float]:
        """Calculate dynamic window"""
        # Velocity limits
        v_min = max(self.min_speed, 
                   current_vel[0] - self.max_accel * self.dt)
        v_max = min(self.max_speed, 
                   current_vel[0] + self.max_accel * self.dt)
        
        # Angular velocity limits  
        omega_min = max(-self.max_yaw_rate,
                       current_vel[1] - self.max_delta_yaw_rate * self.dt)
        omega_max = min(self.max_yaw_rate,
                       current_vel[1] + self.max_delta_yaw_rate * self.dt)
        
        return [v_min, v_max, omega_min, omega_max]
    
    def dwa_control(self, state: List[float]) -> List[float]:
        """Dynamic Window Approach control"""
        dw = self.calc_dynamic_window(self.current_vel)
        best_control = [0.0, 0.0]
        min_cost = float('inf')
        best_trajectory = []
        trajectories = []
        
        # Search all possible control inputs
        v = dw[0]
        while v <= dw[1]:
            omega = dw[2]
            while omega <= dw[3]:
                control = [v, omega]
                trajectory = self.generate_trajectory(state, control)
                
                # Calculate costs
                obstacle_cost = self.calc_obstacle_cost(trajectory)
                to_goal_cost = self.calc_to_goal_cost(trajectory)
                speed_cost = self.calc_speed_cost(trajectory)
                
                if obstacle_cost == float('inf'):
                    omega += self.yaw_rate_resolution
                    continue
                
                # Total cost
                total_cost = (self.to_goal_cost_gain * to_goal_cost +
                            self.speed_cost_gain * speed_cost +
                            self.obstacle_cost_gain * obstacle_cost)
                
                trajectories.append((trajectory, total_cost))
                
                if total_cost < min_cost:
                    min_cost = total_cost
                    best_control = control
                    best_trajectory = trajectory
                
                omega += self.yaw_rate_resolution
            v += self.v_resolution
        
        # Publish trajectories for visualization
        self.publish_trajectories(trajectories, best_trajectory)
        
        return best_control
    
    def publish_trajectories(self, trajectories: List, best_trajectory: List):
        """Publish trajectories for visualization"""
        marker_array = MarkerArray()
        
        # Clear previous markers
        clear_marker = Marker()
        clear_marker.action = Marker.DELETEALL
        marker_array.markers.append(clear_marker)
        
        # Publish all trajectories in gray
        for i, (trajectory, cost) in enumerate(trajectories[:50]):  # Limit for performance
            marker = Marker()
            marker.header.frame_id = "base_link"
            marker.header.stamp = self.get_clock().now().to_msg()
            marker.ns = "trajectories"
            marker.id = i
            marker.type = Marker.LINE_STRIP
            marker.action = Marker.ADD
            marker.scale.x = 0.02
            marker.color.r = 0.5
            marker.color.g = 0.5
            marker.color.b = 0.5
            marker.color.a = 0.3
            
            for state in trajectory:
                point = Point()
                point.x = state[0]
                point.y = state[1]
                point.z = 0.0
                marker.points.append(point)
            
            marker_array.markers.append(marker)
        
        # Publish best trajectory in green
        if best_trajectory:
            marker = Marker()
            marker.header.frame_id = "base_link"
            marker.header.stamp = self.get_clock().now().to_msg()
            marker.ns = "best_trajectory"
            marker.id = 0
            marker.type = Marker.LINE_STRIP
            marker.action = Marker.ADD
            marker.scale.x = 0.05
            marker.color.r = 0.0
            marker.color.g = 1.0
            marker.color.b = 0.0
            marker.color.a = 1.0
            
            for state in best_trajectory:
                point = Point()
                point.x = state[0]
                point.y = state[1]
                point.z = 0.0
                marker.points.append(point)
            
            marker_array.markers.append(marker)
        
        self.trajectory_publisher.publish(marker_array)
    
    def control_callback(self):
        """Main control loop"""
        if not self.obstacles or not self.goal:
            return
        
        # Current state [x, y, yaw, v, omega] - simplified as robot at origin
        current_state = [0.0, 0.0, 0.0, self.current_vel[0], self.current_vel[1]]
        
        # Calculate best control
        best_control = self.dwa_control(current_state)
        
        # Update current velocity
        self.current_vel = best_control
        
        # Publish command
        cmd = Twist()
        cmd.linear.x = best_control[0]
        cmd.angular.z = best_control[1]
        self.cmd_publisher.publish(cmd)
```

#### 7.2 Behavior Tree for Decision Making

Create `behavior_tree_navigation.py`:

```python
import py_trees
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, Twist
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Path
from std_msgs.msg import Bool
import math

class NavigationBehaviorTree(Node):
    def __init__(self):
        super().__init__('navigation_bt')
        
        # State
        self.current_pose = None
        self.goal_pose = None
        self.current_path = None
        self.obstacle_detected = False
        self.goal_reached = False
        
        # ROS setup
        self.goal_subscriber = self.create_subscription(
            PoseStamped, '/move_base_simple/goal', self.goal_callback, 10)
        self.scan_subscriber = self.create_subscription(
            LaserScan, '/scan', self.scan_callback, 10)
        self.path_subscriber = self.create_subscription(
            Path, '/planned_path', self.path_callback, 10)
        
        self.cmd_publisher = self.create_publisher(Twist, '/cmd_vel', 10)
        
        # Build behavior tree
        self.root = self.build_tree()
        
        # Timer for tree execution
        self.tree_timer = self.create_timer(0.1, self.tick_tree)
    
    def build_tree(self):
        """Build the behavior tree"""
        # Root selector
        root = py_trees.composites.Selector("Navigation", memory=False)
        
        # Emergency stop sequence
        emergency_stop = py_trees.composites.Sequence("Emergency Stop", memory=False)
        emergency_stop.add_children([
            IsObstacleClose(self),
            EmergencyStop(self)
        ])
        
        # Normal navigation sequence
        navigate = py_trees.composites.Sequence("Navigate", memory=False)
        navigate.add_children([
            HasGoal(self),
            PlanPath(self),
            FollowPath(self)
        ])
        
        # Idle behavior
        idle = Idle(self)
        
        # Add to root
        root.add_children([emergency_stop, navigate, idle])
        
        return root
    
    def tick_tree(self):
        """Tick the behavior tree"""
        self.root.tick_once()
    
    def goal_callback(self, msg):
        self.goal_pose = msg
        self.goal_reached = False
    
    def scan_callback(self, msg):
        # Simple obstacle detection
        min_distance = min([r for r in msg.ranges if not math.isinf(r) and not math.isnan(r)] or [float('inf')])
        self.obstacle_detected = min_distance < 1.0
    
    def path_callback(self, msg):
        self.current_path = msg

# Behavior Tree Nodes
class HasGoal(py_trees.behaviour.Behaviour):
    def __init__(self, navigation_node):
        super().__init__("Has Goal")
        self.nav_node = navigation_node
    
    def update(self):
        if self.nav_node.goal_pose and not self.nav_node.goal_reached:
            return py_trees.common.Status.SUCCESS
        return py_trees.common.Status.FAILURE

class IsObstacleClose(py_trees.behaviour.Behaviour):
    def __init__(self, navigation_node):
        super().__init__("Is Obstacle Close")
        self.nav_node = navigation_node
    
    def update(self):
        if self.nav_node.obstacle_detected:
            return py_trees.common.Status.SUCCESS
        return py_trees.common.Status.FAILURE

class PlanPath(py_trees.behaviour.Behaviour):
    def __init__(self, navigation_node):
        super().__init__("Plan Path")
        self.nav_node = navigation_node
    
    def update(self):
        # In a real implementation, this would trigger path planning
        # For now, assume path exists if goal exists
        if self.nav_node.current_path:
            return py_trees.common.Status.SUCCESS
        return py_trees.common.Status.RUNNING

class FollowPath(py_trees.behaviour.Behaviour):
    def __init__(self, navigation_node):
        super().__init__("Follow Path")
        self.nav_node = navigation_node
    
    def update(self):
        # Simple path following - in reality this would be more complex
        if self.nav_node.goal_reached:
            return py_trees.common.Status.SUCCESS
        
        # Send movement command
        cmd = Twist()
        cmd.linear.x = 0.5
        self.nav_node.cmd_publisher.publish(cmd)
        
        return py_trees.common.Status.RUNNING

class EmergencyStop(py_trees.behaviour.Behaviour):
    def __init__(self, navigation_node):
        super().__init__("Emergency Stop")
        self.nav_node = navigation_node
    
    def update(self):
        # Send stop command
        cmd = Twist()
        cmd.linear.x = 0.0
        cmd.angular.z = 0.0
        self.nav_node.cmd_publisher.publish(cmd)
        
        return py_trees.common.Status.SUCCESS

class Idle(py_trees.behaviour.Behaviour):
    def __init__(self, navigation_node):
        super().__init__("Idle")
        self.nav_node = navigation_node
    
    def update(self):
        # Do nothing - robot is idle
        return py_trees.common.Status.SUCCESS
```

## Summary and Best Practices

### Key Points:

1. **Method 1 (Nav2)**: 
   - Easier to implement and debug
   - Well-tested and robust
   - Good for most applications
   - Extensive parameter tuning options

2. **Method 2 (Custom)**:
   - Full control over algorithms
   - Better understanding of internals
   - Can optimize for specific use cases
   - More development effort required

### Performance Tips:

1. **Map Quality**: Ensure your RTABMAP map is clean and accurate
2. **Parameter Tuning**: Start with conservative parameters and gradually optimize
3. **Sensor Fusion**: Combine multiple sensors for better localization
4. **Safety First**: Always implement emergency stop behaviors
5. **Testing**: Test extensively in simulation before real deployment

### Common Issues and Solutions:

1. **Localization Failure**: 
   - Check map quality
   - Tune AMCL/MCL parameters
   - Ensure good sensor data

2. **Path Planning Issues**:
   - Verify occupancy grid conversion
   - Check robot radius inflation
   - Tune planner parameters

3. **Control Oscillations**:
   - Reduce controller gains
   - Increase path smoothing
   - Check sensor noise

4. **Performance Issues**:
   - Reduce particle count for MCL
   - Optimize map resolution
   - Use efficient data structures

This comprehensive guide provides both high-level navigation using established libraries and low-level implementation for maximum control. Choose the approach that best fits your project requirements and expertise level.
