"""Run YOLO masks on Gazebo RGB images and lift each mask into 3D."""

import json
from pathlib import Path
import struct
import time

import cv2
from cv_bridge import CvBridge, CvBridgeError
import message_filters
import numpy as np
import rclpy
import torch
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, PointCloud2, PointField
from sensor_msgs_py import point_cloud2
from std_msgs.msg import String
from ultralytics import YOLO

from .geometry import points_in_mask, sampled_depth_points


FIELDS = [
    PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
    PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
    PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
    PointField(name='rgb', offset=12, datatype=PointField.FLOAT32, count=1),
    PointField(name='class_id', offset=16, datatype=PointField.UINT32, count=1),
    PointField(name='instance_id', offset=20, datatype=PointField.UINT32, count=1),
    PointField(name='confidence', offset=24, datatype=PointField.FLOAT32, count=1),
]


def packed_rgb(bgr):
    b, g, r = (int(value) for value in bgr)
    return struct.unpack('<f', struct.pack('<I', (r << 16) | (g << 8) | b))[0]


class RgbdYoloNode(Node):
    def __init__(self):
        super().__init__('rgbd_yolo')
        defaults = {
            'model_path': '', 'rgb_topic': '/car_drone/d435i/image',
            'depth_topic': '/car_drone/d435i/depth_image',
            'camera_info_topic': '/car_drone/d435i/camera_info',
            'confidence': 0.25, 'point_stride': 3,
            'min_depth': 0.2, 'max_depth': 5.0,
            'min_object_points': 20, 'sync_slop': 0.1,
            'device': 'auto',
        }
        for name, default in defaults.items():
            self.declare_parameter(name, default)
        get = lambda name: self.get_parameter(name).value
        model_path = Path(get('model_path')).expanduser()
        if not model_path.is_file():
            raise ValueError(f'model_path must point to an existing segmentation model: {model_path}')
        self.model = YOLO(str(model_path))
        if self.model.task != 'segment':
            raise ValueError(f'{model_path} is not a YOLO segmentation model')
        self.confidence = float(get('confidence'))
        self.stride = int(get('point_stride'))
        self.min_depth = float(get('min_depth'))
        self.max_depth = float(get('max_depth'))
        self.min_object_points = int(get('min_object_points'))
        self.device = 0 if get('device') == 'auto' and torch.cuda.is_available() else (
            'cpu' if get('device') == 'auto' else get('device'))
        self.sync_slop = float(get('sync_slop'))
        if not (0 < self.confidence <= 1 and self.stride >= 1 and
                0 < self.min_depth < self.max_depth and
                self.min_object_points >= 1 and self.sync_slop > 0):
            raise ValueError('invalid confidence, depth, sampling, or sync parameters')
        self.bridge = CvBridge()
        self.info = None
        self.create_subscription(CameraInfo, get('camera_info_topic'),
                                 self.on_camera_info, qos_profile_sensor_data)
        self.rgb_sub = message_filters.Subscriber(
            self, Image, get('rgb_topic'), qos_profile=qos_profile_sensor_data)
        self.depth_sub = message_filters.Subscriber(
            self, Image, get('depth_topic'), qos_profile=qos_profile_sensor_data)
        self.sync = message_filters.ApproximateTimeSynchronizer(
            [self.rgb_sub, self.depth_sub], queue_size=5, slop=self.sync_slop)
        self.sync.registerCallback(self.on_pair)
        self.raw_pub = self.create_publisher(PointCloud2, 'perception/points', 10)
        self.segmented_pub = self.create_publisher(PointCloud2, 'perception/segmented_points', 10)
        self.overlay_pub = self.create_publisher(Image, 'perception/overlay', 10)
        self.objects_pub = self.create_publisher(String, 'perception/objects', 10)
        self.get_logger().info('Waiting for aligned RGB, depth, and CameraInfo frames')

    def on_camera_info(self, msg):
        if msg.k[0] > 0 and msg.k[4] > 0:
            self.info = msg

    def on_pair(self, rgb_msg, depth_msg):
        info = self.info
        if info is None:
            return
        if (rgb_msg.width != depth_msg.width or rgb_msg.height != depth_msg.height or
                info.width != depth_msg.width or info.height != depth_msg.height):
            self.get_logger().warn('RGB, depth, and CameraInfo sizes differ; aligned images are required')
            return
        if (not rgb_msg.header.frame_id or
                rgb_msg.header.frame_id != depth_msg.header.frame_id):
            self.get_logger().warn('RGB and depth must use the same optical frame_id')
            return
        try:
            image = self.bridge.imgmsg_to_cv2(rgb_msg, desired_encoding='bgr8')
            depth = self.bridge.imgmsg_to_cv2(depth_msg, desired_encoding='passthrough')
        except CvBridgeError as exc:
            self.get_logger().warn(f'Image conversion failed: {exc}')
            return
        if depth_msg.encoding == '16UC1':
            depth_m = depth.astype(np.float32) * 0.001
        elif depth_msg.encoding == '32FC1':
            depth_m = depth.astype(np.float32)
        else:
            self.get_logger().warn(f'Unsupported depth encoding: {depth_msg.encoding}')
            return
        try:
            samples = sampled_depth_points(
                depth_m, info.k[0], info.k[4], info.k[2], info.k[5],
                self.stride, self.min_depth, self.max_depth)
            inference_start = time.perf_counter()
            prediction = self.model.predict(
                image, imgsz=640, conf=self.confidence,
                retina_masks=True, device=self.device, verbose=False)[0]
            inference_ms = (time.perf_counter() - inference_start) * 1000.0
        except (ValueError, RuntimeError) as exc:
            self.get_logger().error(f'Projection or YOLO inference failed: {exc}')
            return

        # All points and detections stay in the source optical camera frame.
        self.raw_pub.publish(point_cloud2.create_cloud_xyz32(
            rgb_msg.header, [(p[2], p[3], p[4]) for p in samples]))
        segmented = []
        objects = []
        if prediction.masks is not None:
            masks = prediction.masks.data.cpu().numpy()
            for instance_id, mask in enumerate(masks):
                if mask.shape != depth_m.shape:
                    mask = cv2.resize(mask.astype(np.uint8),
                                      (depth_msg.width, depth_msg.height),
                                      interpolation=cv2.INTER_NEAREST)
                selected = points_in_mask(samples, mask)
                if len(selected) < self.min_object_points:
                    continue
                class_id = int(prediction.boxes.cls[instance_id].item())
                confidence = float(prediction.boxes.conf[instance_id].item())
                xyz = np.asarray([p[2:] for p in selected], dtype=np.float32)
                low, high = np.percentile(xyz, [5, 95], axis=0)
                center = np.median(xyz, axis=0)
                objects.append({
                    'instance_id': instance_id,
                    'class_id': class_id,
                    'class_name': self.model.names[class_id],
                    'confidence': confidence,
                    'point_count': len(selected),
                    'center_xyz_m': center.tolist(),
                    'observed_extent_xyz_m': (high - low).tolist(),
                })
                for u, v, x, y, z in selected:
                    segmented.append((x, y, z, packed_rgb(image[v, u]),
                                      class_id, instance_id, confidence))
        self.segmented_pub.publish(point_cloud2.create_cloud(
            rgb_msg.header, FIELDS, segmented))
        overlay = self.bridge.cv2_to_imgmsg(prediction.plot(), encoding='bgr8')
        overlay.header = rgb_msg.header
        self.overlay_pub.publish(overlay)
        report = String()
        report.data = json.dumps({
            'frame_id': rgb_msg.header.frame_id,
            'stamp_sec': rgb_msg.header.stamp.sec,
            'stamp_nanosec': rgb_msg.header.stamp.nanosec,
            'inference_ms': round(inference_ms, 1),
            'raw_point_count': len(samples),
            'segmented_point_count': len(segmented),
            'objects': objects,
        })
        self.objects_pub.publish(report)


def main(args=None):
    rclpy.init(args=args)
    node = RgbdYoloNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
