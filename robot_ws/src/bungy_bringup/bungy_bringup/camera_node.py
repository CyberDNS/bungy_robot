#!/usr/bin/env python3
"""Raspberry Pi AI Camera (Sony IMX500) -> JPEG image + on-sensor object detections.

One node owns the camera (libcamera allows only one user), so the image and the AI results come
from the same frames. The neural network runs on the sensor itself; the Pi only encodes the JPEG
and converts the network output into messages.

Publishes (prefix ~ = /bungy/camera with the default namespace):
  ~/image/compressed  sensor_msgs/CompressedImage   JPEG, for Foxglove/Lichtblick and recording
  ~/detections        vision_msgs/Detection2DArray  boxes in image pixels, class_id = label
  ~/annotations       foxglove_msgs/ImageAnnotations boxes + labels drawn on the image in Foxglove

Parameters:
  model        .rpk network from imx500-models ('' = plain camera, no AI). Detection networks
               with on-sensor post-processing (*_pp.rpk) are supported.
  threshold    minimum detection score
  width/height output image size, fps frame rate, jpeg_quality 1-100
  rotation     0/90/180/270 degrees clockwise, applied to the image and the boxes (mounting)
  frame_id     frame of the image (header.frame_id)

Needs the Ubuntu packages python3-picamera2, python3-opencv and libcamera-ipa, and imx500-firmware/imx500-models
from the Raspberry Pi archive (see README).
"""
import threading

import numpy as np
import rclpy
import rclpy.executors
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage

DEFAULT_MODEL = '/usr/share/imx500-models/imx500_network_ssd_mobilenetv2_fpnlite_320x320_pp.rpk'


def _skip_root_only_debugfs(imx500_module):
    """picamera2 opens firmware-upload progress files in debugfs, which is root-only on Ubuntu.
    picamera2 treats them as optional (None), so return None instead of failing."""
    builtin_open = open

    def open_or_none(path, *args, **kwargs):
        try:
            return builtin_open(path, *args, **kwargs)
        except PermissionError:
            if str(path).startswith('/sys/kernel/debug/'):
                return None
            raise
    imx500_module.open = open_or_none


def rotate_box(box, rotation, width, height):
    """(x, y, w, h) in an unrotated width x height image -> the same box after rotating the image
    `rotation` degrees clockwise."""
    x, y, w, h = box
    if rotation == 90:
        return height - (y + h), x, h, w
    if rotation == 180:
        return width - (x + w), height - (y + h), w, h
    if rotation == 270:
        return y, width - (x + w), h, w
    return x, y, w, h


class CameraNode(Node):
    def __init__(self):
        super().__init__('camera')
        self.declare_parameter('model', DEFAULT_MODEL)
        self.declare_parameter('threshold', 0.5)
        self.declare_parameter('width', 640)
        self.declare_parameter('height', 480)
        self.declare_parameter('fps', 10.0)
        self.declare_parameter('jpeg_quality', 80)
        self.declare_parameter('rotation', 0)
        self.declare_parameter('frame_id', 'bungy/camera_optical_frame')
        g = lambda n: self.get_parameter(n).value
        self.threshold = g('threshold')
        self.size = (g('width'), g('height'))
        self.quality = int(g('jpeg_quality'))
        self.rotation = int(g('rotation')) % 360
        if self.rotation not in (0, 90, 180, 270):
            raise ValueError(f'rotation must be 0, 90, 180 or 270, not {self.rotation}')
        self.frame_id = g('frame_id')
        model = g('model')

        import simplejpeg  # noqa: F401  (fail early if missing)
        from picamera2 import Picamera2
        self.imx500 = None
        self.labels = []
        if model:
            from picamera2.devices import IMX500
            from picamera2.devices.imx500 import NetworkIntrinsics
            from picamera2.devices.imx500 import imx500 as imx500_module
            _skip_root_only_debugfs(imx500_module)
            self.get_logger().info(f'loading {model} onto the IMX500 (the first upload can take a while)')
            self.imx500 = IMX500(model)  # must exist before Picamera2 opens the camera
            self.intrinsics = self.imx500.network_intrinsics or NetworkIntrinsics()
            if self.intrinsics.task != 'object detection':
                raise ValueError(f'{model}: task "{self.intrinsics.task}", '
                                 'only object detection is supported')
            if self.intrinsics.postprocess:
                raise ValueError(f'{model}: needs CPU post-processing "{self.intrinsics.postprocess}", '
                                 'use a *_pp.rpk network')
            self.labels = list(self.intrinsics.labels or [])
            self.picam2 = Picamera2(self.imx500.camera_num)
        else:
            self.picam2 = Picamera2()

        config = self.picam2.create_video_configuration(
            main={'size': self.size, 'format': 'RGB888'},  # RGB888 = BGR byte order
            controls={'FrameRate': float(g('fps'))}, buffer_count=6)
        self.picam2.configure(config)

        self.image_pub = self.create_publisher(CompressedImage, '~/image/compressed', 5)
        if self.imx500:
            from foxglove_msgs.msg import ImageAnnotations
            from vision_msgs.msg import Detection2DArray
            self.det_pub = self.create_publisher(Detection2DArray, '~/detections', 5)
            self.ann_pub = self.create_publisher(ImageAnnotations, '~/annotations', 5)

        self.picam2.start()
        self.get_logger().info(
            f'camera {self.size[0]}x{self.size[1]} @ {g("fps")} fps, rotation {self.rotation}, '
            + (f'AI: {len(self.labels)} labels, threshold {self.threshold}' if self.imx500 else 'no AI'))
        self.running = True
        self.thread = threading.Thread(target=self.loop, daemon=True)
        self.thread.start()

    def loop(self):
        import simplejpeg
        while self.running and rclpy.ok():
            try:
                request = self.picam2.capture_request()
            except Exception as e:  # noqa: BLE001  camera stopped during shutdown
                if self.running:
                    self.get_logger().error(f'capture failed: {e}')
                return
            try:
                stamp = self.get_clock().now().to_msg()
                frame = request.make_array('main')
                metadata = request.get_metadata()
                detections = self.parse_detections(metadata) if self.imx500 else None
            finally:
                request.release()

            if self.rotation:
                frame = np.ascontiguousarray(np.rot90(frame, k=-self.rotation // 90))
            msg = CompressedImage()
            msg.header.stamp = stamp
            msg.header.frame_id = self.frame_id
            msg.format = 'jpeg'
            msg.data = simplejpeg.encode_jpeg(frame, quality=self.quality, colorspace='BGR')
            self.image_pub.publish(msg)
            if detections is not None:  # None: no network output for this frame
                self.publish_detections(detections, stamp)

    def parse_detections(self, metadata):
        """[(label, score, (x, y, w, h) in output pixels after rotation)], or None without output."""
        outputs = self.imx500.get_outputs(metadata, add_batch=True)
        if outputs is None:
            return None
        boxes, scores, classes = outputs[0][0], outputs[1][0], outputs[2][0]
        if self.intrinsics.bbox_normalization:
            boxes = boxes / self.imx500.get_input_size()[1]
        if self.intrinsics.bbox_order == 'xy':
            boxes = boxes[:, [1, 0, 3, 2]]
        result = []
        for box, score, cls in zip(boxes, scores, classes):
            if score < self.threshold:
                continue
            label = self.labels[int(cls)] if int(cls) < len(self.labels) else str(int(cls))
            if label == '-':  # unused COCO ids
                continue
            xywh = self.imx500.convert_inference_coords(tuple(box), metadata, self.picam2)
            result.append((label, float(score), rotate_box(xywh, self.rotation, *self.size)))
        return result

    def publish_detections(self, detections, stamp):
        from foxglove_msgs.msg import Color, ImageAnnotations, Point2, PointsAnnotation, TextAnnotation
        from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose
        arr = Detection2DArray()
        arr.header.stamp = stamp
        arr.header.frame_id = self.frame_id
        ann = ImageAnnotations()
        green = Color(r=0.1, g=0.9, b=0.2, a=1.0)
        for label, score, (x, y, w, h) in detections:
            det = Detection2D()
            det.header = arr.header
            det.bbox.center.position.x = x + w / 2.0
            det.bbox.center.position.y = y + h / 2.0
            det.bbox.size_x, det.bbox.size_y = float(w), float(h)
            hyp = ObjectHypothesisWithPose()
            hyp.hypothesis.class_id = label
            hyp.hypothesis.score = score
            det.results.append(hyp)
            arr.detections.append(det)

            ann.points.append(PointsAnnotation(
                timestamp=stamp, type=PointsAnnotation.LINE_LOOP, thickness=2.0, outline_color=green,
                points=[Point2(x=float(px), y=float(py))
                        for px, py in ((x, y), (x + w, y), (x + w, y + h), (x, y + h))]))
            ann.texts.append(TextAnnotation(
                timestamp=stamp, position=Point2(x=float(x), y=float(max(y - 4, 12))),
                text=f'{label} {score:.2f}', font_size=14.0,
                text_color=Color(r=0.0, g=0.0, b=0.0, a=1.0), background_color=green))
        self.det_pub.publish(arr)
        self.ann_pub.publish(ann)

    def destroy_node(self):
        self.running = False
        try:
            self.picam2.stop()
            self.picam2.close()
        except Exception:  # noqa: BLE001
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = CameraNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
