"""Serves the team's perception services from a wrist-mounted RealSense D435i.

Replaces ``grain_unloading``'s ``pallet_perception`` node and the detection part
of ``perception_sim``; the service and message definitions are the team's
(``grain_interfaces``) and are used unchanged.  See docs/INTERFACE.md.

Threads: camera callbacks, joint/info callbacks, services and the publish
timer run in separate callback groups of a MultiThreadedExecutor, so a
service can wait for fresh frames while new frames keep arriving.
"""
from __future__ import annotations

import threading
import time
from collections import deque
from dataclasses import dataclass
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import Pose, TransformStamped
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, JointState, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import UInt32
from tf2_ros import Buffer, StaticTransformBroadcaster, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from grain_interfaces.msg import Bag, BagArray
from grain_interfaces.srv import DetectBags, DetectPallet
from grain_unloading.common import parameters as scene_parameters
from grain_unloading.pallet_observation import PalletSample, assess_pallet

from ..core import (BagParams, PalletParams, PalletTracker, at_joint_target, depth_to_points,
                    detect_bags, measure_pallet, median_depth, split_targets,
                    transform_from_xyz_quat, transform_points)
from ..core.geometry import quat_from_matrix, rpy_matrix
from ..core.io import save_frame
from .convert import image_to_depth, stamp_seconds

# Vision-only parameters (config/vision.yaml).  Scene parameters (observation
# poses, pallet and bag sizes, ...) come from the team's scene YAML through
# grain_unloading.common.parameters, with the team's defaults.
VISION_DEFAULTS = {
    'depth_topic': '/camera/camera/depth/image_rect_raw',
    'depth_info_topic': '/camera/camera/depth/camera_info',
    'joint_states_topic': '/joint_states',
    'base_frame': 'base_link',
    'depth_scale': 0.001,
    'min_depth': 0.2,
    'max_depth': 3.0,
    'tf_timeout': 0.2,
    'pallet_rate_hz': 10.0,
    'pallet_pixel_stride': 2,
    'pallet_reference_yaw': 0.0,
    'pallet_grid_resolution': 0.005,
    'pallet_close_size': 0.06,
    'pallet_size_tolerance': 0.06,
    'pallet_top_band': 0.03,
    'pallet_empty_clearance': 0.03,
    'pallet_empty_margin': 0.03,
    'pallet_empty_max_area': 0.005,
    'pallet_id_jump_distance': 0.10,
    'pallet_id_jump_yaw': 0.2,
    'pallet_miss_limit': 5,
    'bags_per_layer': 5,
    'bag_frames': 3,
    'bag_frame_timeout': 1.0,
    'bag_pixel_stride': 1,
    'bag_grid_resolution': 0.005,
    'bag_floor_clearance': 0.03,
    'bag_view_margin': 0.15,
    'bag_seam_depth': 0.008,
    'bag_seam_kernel': 0.0,
    'bag_step_height': 0.03,
    'bag_marker_distance': 0.0,
    'bag_size_tolerance': 0.25,
    'bag_cover_height': 0.03,
    'bag_cover_fraction': 0.02,
    'bag_unknown_fraction': 0.25,
    'bag_max_plane_rms': 0.025,
    'max_result_age': 0.8,
    'obstacle_voxel': 0.02,
    'publish_camera_tf': False,
    'camera_parent_frame': 'tool0',
    'camera_child_frame': 'camera_link',
    'camera_mount_xyz': [0.0, 0.0, 0.0],
    'camera_mount_rpy': [0.0, 0.0, 0.0],
    'debug_dir': '',
}

PALLET_GATE = dict(max_age=0.5, speed_tolerance=0.02)   # as grain_unloading.pallet_observation
BAG_GATE = dict(max_age=1.0, speed_tolerance=0.025)     # as grain_unloading.sim_nodes


@dataclass
class Frame:
    depth: np.ndarray
    intrinsics: tuple
    frame_id: str
    stamp_msg: object
    stamp: float
    received: float


def make_pose(xyz, q) -> Pose:
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = (float(v) for v in xyz)
    pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = (float(v) for v in q)
    return pose


class VisionNode(Node):
    def __init__(self):
        super().__init__('vision_node')
        self.scene = scene_parameters(self)
        self.cfg = {key: self.declare_parameter(key, value).value for key, value in VISION_DEFAULTS.items()}
        cfg, scene = self.cfg, self.scene
        self.base = cfg['base_frame']

        self.views = split_targets(scene['observation_joint_targets'])
        centers = [float(v) for v in scene['observation_view_centers']]
        if len(centers) != 2 * len(self.views):
            raise ValueError('observation_view_centers must hold one XY pair per observation pose')
        self.view_centers = [centers[2 * i:2 * i + 2] for i in range(len(self.views))]
        self.view_half = [float(v) for v in scene['observation_view_half_extents']]
        self.pallet_view = [float(v) for v in scene['pallet_observation_joint_target']]

        self.pallet_params = PalletParams(
            size=tuple(float(v) for v in scene['pallet_size']), height=float(scene['pallet_height']),
            ground_z=float(scene['ground_z']),
            zone_center=tuple(float(v) for v in scene.get('pallet_zone_center', scene['pallet_xy'])),
            zone_size=tuple(float(v) for v in scene.get('pallet_zone_size', [1.10, 1.10])),
            bag_size=tuple(float(v) for v in scene['bag_size']), bags_per_layer=int(cfg['bags_per_layer']),
            reference_yaw=cfg['pallet_reference_yaw'], grid_resolution=cfg['pallet_grid_resolution'],
            close_size=cfg['pallet_close_size'], size_tolerance=cfg['pallet_size_tolerance'],
            top_band=cfg['pallet_top_band'], empty_clearance=cfg['pallet_empty_clearance'],
            empty_margin=cfg['pallet_empty_margin'], empty_max_area=cfg['pallet_empty_max_area'])
        self.bag_params = BagParams(
            size=tuple(float(v) for v in scene['bag_size']), truck_top=float(scene['truck_top']),
            grid_resolution=cfg['bag_grid_resolution'], floor_clearance=cfg['bag_floor_clearance'],
            view_margin=cfg['bag_view_margin'], seam_depth=cfg['bag_seam_depth'],
            seam_kernel=cfg['bag_seam_kernel'], step_height=cfg['bag_step_height'],
            marker_distance=cfg['bag_marker_distance'], size_tolerance=cfg['bag_size_tolerance'],
            cover_height=cfg['bag_cover_height'], cover_fraction=cfg['bag_cover_fraction'],
            unknown_fraction=cfg['bag_unknown_fraction'], max_plane_rms=cfg['bag_max_plane_rms'],
            obstacle_voxel=cfg['obstacle_voxel'])

        self.lock = threading.Lock()
        self.frames: deque[Frame] = deque(maxlen=15)
        self.intrinsics = None
        self.joints, self.joints_at = None, 0.0
        self.samples: deque = deque(maxlen=200)
        self.pallet_latest = None
        self.pallet_reason = '尚未收到深度图'
        self.tracker = PalletTracker(cfg['pallet_id_jump_distance'], cfg['pallet_id_jump_yaw'],
                                     int(cfg['pallet_miss_limit']))
        self.last_pallet_run = 0.0
        self.last_bags = None
        self.active_view = None
        self.sequence = 0

        camera_group = MutuallyExclusiveCallbackGroup()
        state_group = MutuallyExclusiveCallbackGroup()
        service_group = ReentrantCallbackGroup()
        publish_group = MutuallyExclusiveCallbackGroup()

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self, spin_thread=True)
        self.create_subscription(CameraInfo, cfg['depth_info_topic'], self.info_cb,
                                 qos_profile_sensor_data, callback_group=state_group)
        self.create_subscription(JointState, cfg['joint_states_topic'], self.joint_cb, 10,
                                 callback_group=state_group)
        self.create_subscription(Image, cfg['depth_topic'], self.depth_cb, qos_profile_sensor_data,
                                 callback_group=camera_group)
        self.bags_pub = self.create_publisher(BagArray, '/perception/bags', 10)
        self.view_pub = self.create_publisher(UInt32, '/perception/active_view', 10)
        self.cloud_pub = self.create_publisher(PointCloud2, '/perception/obstacle_cloud', 1)
        self.marker_pub = self.create_publisher(MarkerArray, '/perception/markers', 1)
        self.create_service(DetectPallet, '/perception/detect_pallet', self.detect_pallet,
                            callback_group=service_group)
        self.create_service(DetectBags, '/perception/detect_bags', self.detect_bags,
                            callback_group=service_group)
        self.create_timer(0.1, self.publish_tick, callback_group=publish_group)

        if cfg['publish_camera_tf']:
            self.static_tf = StaticTransformBroadcaster(self)
            tf = TransformStamped()
            tf.header.stamp = self.get_clock().now().to_msg()
            tf.header.frame_id, tf.child_frame_id = cfg['camera_parent_frame'], cfg['camera_child_frame']
            x, y, z = (float(v) for v in cfg['camera_mount_xyz'])
            tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = x, y, z
            q = quat_from_matrix(rpy_matrix(*(float(v) for v in cfg['camera_mount_rpy'])))
            (tf.transform.rotation.x, tf.transform.rotation.y,
             tf.transform.rotation.z, tf.transform.rotation.w) = q
            self.static_tf.sendTransform(tf)

        self.get_logger().info(
            f'grain_vision ready: {len(self.views)} bag views, depth {cfg["depth_topic"]}, '
            f'pallet {self.pallet_params.size}x{self.pallet_params.height} m, bag {self.bag_params.size} m')

    # ------------------------------------------------------------------ inputs
    def info_cb(self, msg: CameraInfo) -> None:
        k = msg.k
        with self.lock:
            self.intrinsics = (float(k[0]), float(k[4]), float(k[2]), float(k[5]))

    def joint_cb(self, msg: JointState) -> None:
        with self.lock:
            self.joints, self.joints_at = msg, time.monotonic()

    def at_target(self, target, max_age: float, speed_tolerance: float) -> bool:
        with self.lock:
            joints, received = self.joints, self.joints_at
        if joints is None:
            return False
        return at_joint_target(joints.name, joints.position, joints.velocity, target, received,
                               time.monotonic(), max_age, 0.025, speed_tolerance)

    def depth_cb(self, msg: Image) -> None:
        with self.lock:
            intrinsics = self.intrinsics
        if intrinsics is None:
            return
        try:
            depth = image_to_depth(msg, self.cfg['depth_scale'])
        except ValueError as exc:
            self.get_logger().warn(str(exc), throttle_duration_sec=5.0)
            return
        frame = Frame(depth, intrinsics, msg.header.frame_id, msg.header.stamp,
                      stamp_seconds(msg.header.stamp), time.monotonic())
        with self.lock:
            self.frames.append(frame)
        if not self.at_target(self.pallet_view, **PALLET_GATE):
            self.clear_pallet('机械臂不在托盘观察位')
            return
        if frame.received - self.last_pallet_run >= 1.0 / max(self.cfg['pallet_rate_hz'], 0.1):
            self.last_pallet_run = frame.received
            self.process_pallet(frame)

    # ----------------------------------------------------------------- helpers
    def lookup(self, frame: Frame):
        try:
            tf = self.tf_buffer.lookup_transform(self.base, frame.frame_id, Time.from_msg(frame.stamp_msg),
                                                 timeout=Duration(seconds=self.cfg['tf_timeout']))
        except TransformException as exc:
            return None, f'TF {self.base} <- {frame.frame_id} 在图像时刻不可用：{exc}'
        t, q = tf.transform.translation, tf.transform.rotation
        return transform_from_xyz_quat((t.x, t.y, t.z), (q.x, q.y, q.z, q.w)), ''

    def cloud(self, depth, intrinsics, transform, stride: int) -> np.ndarray:
        points = depth_to_points(depth, *intrinsics, stride=max(1, int(stride)),
                                 min_depth=self.cfg['min_depth'], max_depth=self.cfg['max_depth'])
        return transform_points(transform, points)

    def now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def dump(self, kind: str, index, depth, frame: Frame, transform, meta: dict) -> None:
        folder = self.cfg['debug_dir']
        if not folder:
            return
        try:
            save_frame(Path(folder) / f'{kind}_{index}_{self.sequence:04d}.npz', depth, frame.intrinsics,
                       T_base_cam=transform, meta={'stamp': frame.stamp, 'frame_id': frame.frame_id, **meta})
        except OSError as exc:
            self.get_logger().warn(f'debug dump failed: {exc}', throttle_duration_sec=10.0)

    # ------------------------------------------------------------------ pallet
    def clear_pallet(self, reason: str) -> None:
        with self.lock:
            self.samples.clear()
            self.pallet_latest = None
            self.pallet_reason = reason
        self.tracker.reset()

    def process_pallet(self, frame: Frame) -> None:
        transform, error = self.lookup(frame)
        if transform is None:
            self.clear_pallet(error)
            return
        m = measure_pallet(self.cloud(frame.depth, frame.intrinsics, transform, self.cfg['pallet_pixel_stride']),
                           self.pallet_params, reference_yaw=self.tracker.last_yaw)
        if not m.found:
            dropped = self.tracker.miss()
            with self.lock:
                self.pallet_reason = m.message
                if dropped:
                    self.samples.clear()
                    self.pallet_latest = None
            return
        pallet_id = self.tracker.update(m.position, m.yaw)
        sample = PalletSample(frame.stamp, frame.received, pallet_id, self.base, tuple(m.position),
                              tuple(m.orientation), 'READY' if m.loaded_bags == 0 else 'LOADING',
                              True, True, int(m.loaded_bags))
        keep = self.scene['pallet_stability_seconds'] + 2 * self.scene['pallet_detection_max_sample_gap']
        with self.lock:
            if self.samples and (sample.pallet_id != self.samples[-1].pallet_id
                                 or sample.stamp <= self.samples[-1].stamp):
                self.samples.clear()
            self.samples.append(sample)
            while len(self.samples) > 2 and self.samples[1].stamp < sample.stamp - keep:
                self.samples.popleft()
            self.pallet_latest = (m, sample, frame, transform)
            self.pallet_reason = m.message

    def detect_pallet(self, request, response):
        scene = self.scene
        size = [float(v) for v in scene['pallet_size']] + [float(scene['pallet_height'])]
        response.size.x, response.size.y, response.size.z = size
        if not self.at_target(self.pallet_view, **PALLET_GATE):
            response.message = 'Pallet detection requires fresh stationary pallet-observation joint feedback'
            return response
        with self.lock:
            samples, latest, reason = list(self.samples), self.pallet_latest, self.pallet_reason
        if latest is None or not samples:
            response.message = f'视觉未测到托盘：{reason}'
            return response
        m, sample, frame, transform = latest
        response.pallet_id = sample.pallet_id
        response.pose.header.frame_id = self.base
        response.pose.header.stamp = frame.stamp_msg
        response.pose.pose = make_pose(m.position, m.orientation)
        response.loaded_bags = int(m.loaded_bags)
        try:
            result = assess_pallet(
                samples, now_ros=self.now(), now_monotonic=time.monotonic(), size=size,
                zone_center=scene.get('pallet_zone_center', scene['pallet_xy']),
                zone_size=scene.get('pallet_zone_size', [1.10, 1.10]),
                require_empty=request.require_empty,
                stable_seconds=scene['pallet_stability_seconds'],
                minimum_samples=int(scene['pallet_detection_min_samples']),
                maximum_age=scene['pallet_detection_max_age'],
                maximum_sample_gap=scene['pallet_detection_max_sample_gap'],
                position_tolerance=scene['pallet_position_tolerance'],
                yaw_tolerance=scene['pallet_yaw_tolerance'],
                max_linear_speed=scene['pallet_max_linear_speed'],
                max_angular_speed=scene['pallet_max_angular_speed'],
                max_tilt=scene['pallet_max_tilt'], expected_top=scene['ground_z'] + scene['pallet_height'],
                height_tolerance=scene['pallet_height_tolerance'])
        except ValueError as exc:
            response.message = f'托盘判定参数无效：{exc}'
            return response
        response.success, response.message = bool(result.success), result.message
        response.stationary = bool(result.stationary)
        response.linear_speed, response.angular_speed = float(result.linear_speed), float(result.angular_speed)
        response.confidence = float(result.confidence * m.confidence)
        self.publish_pallet_marker(response)
        self.sequence += 1
        self.dump('pallet', 'p', frame.depth, frame, transform,
                  {'success': response.success, 'message': response.message, 'loaded_bags': m.loaded_bags,
                   'position': list(m.position), 'yaw': m.yaw})
        self.get_logger().info(
            f'PALLET_OBSERVATION id={response.pallet_id} success={response.success} '
            f'require_empty={request.require_empty} loaded={m.loaded_bags} layers={m.layers} '
            f'xyz=({m.position[0]:.3f},{m.position[1]:.3f},{m.position[2]:.3f}) yaw={m.yaw:.3f} '
            f'tilt={m.tilt:.3f} samples={result.sample_count} msg={response.message}')
        return response

    # -------------------------------------------------------------------- bags
    def wait_frames(self, after: float, count: int, timeout: float) -> list:
        deadline = after + timeout
        while True:
            with self.lock:
                fresh = [f for f in self.frames if f.received > after]
            if len(fresh) >= count or time.monotonic() >= deadline:
                return fresh[-count:]
            time.sleep(0.01)

    def empty_array(self, stamp=None) -> BagArray:
        array = BagArray()
        array.header.frame_id = self.base
        if stamp is not None:
            array.header.stamp = stamp
        return array

    def detect_bags(self, request, response):
        index = int(request.observation_id)
        response.observation = self.empty_array()
        if not 0 <= index < len(self.views):
            response.message = f'observation_id {index} 超出范围（共 {len(self.views)} 个观察位）'
            return response
        if not self.at_target(self.views[index], **BAG_GATE):
            response.message = 'Camera observation requires a valid, fresh, stationary configured view pose'
            return response
        frames = self.wait_frames(time.monotonic(), int(self.cfg['bag_frames']), self.cfg['bag_frame_timeout'])
        if not frames:
            response.message = '等待新深度图超时（相机是否在发布？）'
            return response
        if not self.at_target(self.views[index], **BAG_GATE):
            response.message = '检测期间机械臂离开了观察位'
            return response
        last = frames[-1]
        transform, error = self.lookup(last)
        if transform is None:
            response.message = error
            return response
        depth = median_depth([f.depth for f in frames]) if len(frames) > 1 else last.depth
        points = self.cloud(depth, last.intrinsics, transform, self.cfg['bag_pixel_stride'])
        scene = detect_bags(points, self.bag_params, self.view_centers[index], self.view_half)
        age = self.now() - last.stamp
        if not 0.0 <= age < self.cfg['max_result_age']:
            response.message = (f'深度图采集时刻与 ROS 时钟相差 {age:.2f} s'
                                '（相机时间戳不在系统时钟域，或处理过慢）')
            return response

        self.sequence += 1
        array = self.empty_array(last.stamp_msg)
        mass = float(self.scene['bag_mass'])
        for i, d in enumerate(scene.candidates):
            bag = Bag()
            bag.id = f'v{index}_{self.sequence:04d}_{i:02d}'
            bag.pose = make_pose(d.center, d.orientation)
            bag.size.x, bag.size.y, bag.size.z = (float(v) for v in d.size)
            bag.mass, bag.confidence, bag.visible = mass, float(d.confidence), True
            array.bags.append(bag)
        rejected = [d.reason for d in scene.detections if not d.candidate]
        response.observation, response.success = array, True
        response.message = (f'D435i view {index}: {len(array.bags)} candidate bags, '
                            f'{len(rejected)} rejected')
        with self.lock:
            self.last_bags, self.active_view = (index, array), index
        self.view_pub.publish(UInt32(data=index))
        self.publish_bag_scene(array.header, scene)
        self.dump('bags', f'v{index}', depth, last, transform,
                  {'candidates': [b.id for b in array.bags], 'rejected': rejected})
        self.get_logger().info(f'CAMERA_VIEW id={index} candidates={[b.id for b in array.bags]} '
                               f'rejected={rejected} age={age:.3f}s')
        return response

    # ---------------------------------------------------------------- outputs
    def publish_tick(self) -> None:
        with self.lock:
            last, active = self.last_bags, self.active_view
        if last is not None and self.at_target(self.views[last[0]], **BAG_GATE):
            self.bags_pub.publish(last[1])
        else:
            self.bags_pub.publish(self.empty_array(self.get_clock().now().to_msg()))
        if active is not None:
            self.view_pub.publish(UInt32(data=active))

    def publish_bag_scene(self, header, scene) -> None:
        if len(scene.obstacle_points):
            self.cloud_pub.publish(point_cloud2.create_cloud_xyz32(header, scene.obstacle_points.astype(np.float32)))
        markers = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        markers.markers.append(clear)
        for i, d in enumerate(scene.detections):
            box = Marker()
            box.header, box.ns, box.id, box.type, box.action = header, 'bags', i, Marker.CUBE, Marker.ADD
            box.pose = make_pose(d.center, d.orientation)
            box.scale.x, box.scale.y, box.scale.z = (float(v) for v in d.size)
            box.color.r, box.color.g, box.color.b, box.color.a = (
                (0.1, 0.8, 0.2, 0.6) if d.candidate else (0.9, 0.2, 0.1, 0.4))
            markers.markers.append(box)
            if not d.candidate:
                text = Marker()
                text.header, text.ns, text.id = header, 'bag_reasons', i
                text.type, text.action = Marker.TEXT_VIEW_FACING, Marker.ADD
                x, y, z = d.top_center
                text.pose = make_pose((x, y, z + 0.08), (0.0, 0.0, 0.0, 1.0))
                text.scale.z = 0.04
                text.color.r = text.color.g = text.color.b = text.color.a = 1.0
                text.text = d.reason
                markers.markers.append(text)
        self.marker_pub.publish(markers)

    def publish_pallet_marker(self, response) -> None:
        markers = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        markers.markers.append(clear)
        box = Marker()
        box.header = response.pose.header
        box.ns, box.id, box.type, box.action = 'pallet', 0, Marker.CUBE, Marker.ADD
        box.pose = Pose()
        box.pose.orientation = response.pose.pose.orientation
        box.pose.position.x = response.pose.pose.position.x
        box.pose.position.y = response.pose.pose.position.y
        box.pose.position.z = response.pose.pose.position.z - response.size.z / 2
        box.scale.x, box.scale.y, box.scale.z = response.size.x, response.size.y, response.size.z
        box.color.r, box.color.g, box.color.b, box.color.a = (
            (0.1, 0.4, 0.9, 0.6) if response.success else (0.9, 0.5, 0.1, 0.6))
        markers.markers.append(box)
        self.marker_pub.publish(markers)


def main(args=None):
    rclpy.init(args=args)
    node = VisionNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
