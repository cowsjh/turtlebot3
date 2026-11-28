"""Kit extension: the USB sensor drivers of the SBC (coin_d4_driver for the LDS-03, realsense2_camera for the D435).

On Play it finds the prims with a ros:topics attribute (robot asset payloads/sensors.usda) and publishes them every
render update with the Lyrical rclpy of the shell that started Isaac (source /opt/ros/lyrical/setup.bash first). Stamps are wall
clock, as the real drivers stamp, so the SBC runs without use_sim_time, like on the robot.

Prim attributes:
  string[] ros:topics     one per output; camera_info goes next to each image topic
  token[]  ros:encodings  cameras only: rgb8 (rgb), mono8 (IR), 16UC1 (depth mm), 32FC1 (depth m), one per topic
  int2     ros:resolution cameras only
  float    ros:rate       cameras only, Hz (the LiDAR follows omni:sensor:tickRate)
  string[] ros:frame_ids  cameras only, optional: frame_id per topic (default: the parent Xform name)
  float    ros:baseline_m cameras only, optional: right stereo camera, camera_info P Tx = -fx * baseline
  float    noise:depth_k_per_m  optional depth noise, sigma(z) = k * z^2
  string[] ros:tf_frames  optional TF chain to publish on /tf_static, as the camera driver does (e.g. camera_link,
                          camera_color_frame, camera_color_optical_frame); each frame is an Xform under the body
                          the prim sits in. Also read on plain frame Xforms (frames with no stream, e.g. the depth
                          frames)
LiDAR range noise is the prim's own omni:sensor:Core:rangeAccuracyM (applied by RTX).
frame_id is the parent Xform name (the URDF frame) unless ros:frame_ids says otherwise.
"""
import math
import time
from concurrent.futures import ThreadPoolExecutor

import carb
import numpy as np
import omni.ext
import omni.kit.app
import omni.timeline
import omni.usd
from pxr import Usd, UsdGeom

DEPTH = {'16UC1', '32FC1'}


class Camera:
    """Renders only while someone subscribes (a render product costs ~10 fps): the publishers always exist, the render
    product is made on the first subscriber and dropped 2 s after the last one leaves."""

    def __init__(self, prim, node, Image, CameraInfo):
        self.node, self.Image, self.CameraInfo, self.frame = node, Image, CameraInfo, prim.GetParent().GetName()
        self.path = str(prim.GetPath())
        w, h = prim.GetAttribute('ros:resolution').Get()
        self.size, self.period = (int(w), int(h)), 1.0 / prim.GetAttribute('ros:rate').Get()
        self.last, self.last_sub = 0.0, 0.0
        cam = UsdGeom.Camera(prim)
        f = cam.GetFocalLengthAttr().Get()
        fx, fy = f * w / cam.GetHorizontalApertureAttr().Get(), f * h / cam.GetVerticalApertureAttr().Get()
        self.k = [fx, 0.0, w / 2, 0.0, fy, h / 2, 0.0, 0.0, 1.0]
        tx = -fx * (prim.GetAttribute('ros:baseline_m').Get() or 0.0) if prim.HasAttribute('ros:baseline_m') else 0.0
        self.p = [fx, 0.0, w / 2, tx, 0.0, fy, h / 2, 0.0, 0.0, 0.0, 1.0, 0.0]  # right stereo camera: Tx = -fx * B
        # depth noise sigma(z) = k * z^2 (stereo matching error), none if not authored
        self.depth_k = float(prim.GetAttribute('noise:depth_k_per_m').Get() or 0.0) if prim.HasAttribute('noise:depth_k_per_m') else 0.0
        self.rng = np.random.default_rng()
        self.product, self.annotators, self.outputs = None, {}, []
        self.worker, self.job = ThreadPoolExecutor(max_workers=1, thread_name_prefix='camera'), None
        topics, encodings = prim.GetAttribute('ros:topics').Get(), prim.GetAttribute('ros:encodings').Get()
        frames = prim.GetAttribute('ros:frame_ids').Get() if prim.HasAttribute('ros:frame_ids') else None
        for topic, encoding, frame in zip(topics, encodings, frames or [self.frame] * len(topics)):
            kind = 'distance_to_image_plane' if encoding in DEPTH else 'rgb'
            info = topic.rsplit('/', 1)[0] + '/camera_info'
            self.outputs.append((kind, encoding, frame, node.create_publisher(Image, topic, 10),
                                 node.create_publisher(CameraInfo, info, 10)))

    def render(self, on):
        import omni.replicator.core as rep
        if on and self.product is None:
            self.product = rep.create.render_product(self.path, self.size)
            for kind in {o[0] for o in self.outputs}:
                self.annotators[kind] = rep.AnnotatorRegistry.get_annotator(kind)
                self.annotators[kind].attach(self.product)
        elif not on and self.product is not None:
            for a in self.annotators.values():
                a.detach()
            self.product.destroy()
            self.product, self.annotators = None, {}

    def publish(self, now, stamp):
        if now - self.last < self.period * 0.95:
            return
        self.last = now
        if any(i.get_subscription_count() or p.get_subscription_count() for _, _, _, i, p in self.outputs):
            self.last_sub = now
        self.render(now - self.last_sub < 2.0)
        if self.product is None or (self.job is not None and not self.job.done()):
            return  # the worker is still on the previous frame: drop this one, as a USB driver would
        frames = {k: a.get_data() for k, a in self.annotators.items()}
        frames = {k: np.array(d) for k, d in frames.items() if d is not None and d.size}  # own copy for the worker
        self.job = self.worker.submit(self.convert, frames, stamp)

    def convert(self, frames, stamp):
        """Worker thread: numpy and rclpy release the GIL, so this overlaps the next render."""
        for kind, encoding, frame, image_pub, info_pub in self.outputs:
            data = frames.get(kind)
            if data is None:
                continue
            if encoding == 'rgb8':
                pixels = np.ascontiguousarray(data[:, :, :3], dtype=np.uint8)
            elif encoding == 'mono8':  # IR imager: luminance of the render (emitter off, as in d435_stereo.yaml)
                r, g, b = (data[:, :, i].astype(np.uint16) for i in range(3))
                pixels = ((r * 77 + g * 150 + b * 29) >> 8).astype(np.uint8)  # 0.299, 0.587, 0.114 in 1/256
            else:  # no return (sky, beyond the clipping range) is 0, as the RealSense driver reports it
                metres = np.where(np.isfinite(data) & (data > 0), data, np.float32(0)).astype(np.float32, copy=False)
                if self.depth_k:  # float32 throughout: this runs on every depth frame
                    metres += (self.rng.standard_normal(metres.shape, dtype=np.float32)
                               * np.float32(self.depth_k) * metres * metres)
                pixels = (np.clip(metres * 1000, 0, 65535).astype('<u2') if encoding == '16UC1'
                          else np.maximum(metres, 0).astype('<f4'))
            h, w = pixels.shape[:2]
            msg = self.Image(height=h, width=w, encoding=encoding, step=pixels.strides[0], data=pixels.tobytes())
            msg.header.stamp, msg.header.frame_id = stamp, frame
            image_pub.publish(msg)
            info_pub.publish(self.CameraInfo(header=msg.header, width=w, height=h, distortion_model='plumb_bob',
                                             d=[0.0] * 5, k=self.k, r=[1.0, 0, 0, 0, 1.0, 0, 0, 0, 1.0], p=self.p))

    def close(self):
        self.worker.shutdown(wait=True)
        self.render(False)
        for _, _, _, image_pub, info_pub in self.outputs:
            self.node.destroy_publisher(image_pub), self.node.destroy_publisher(info_pub)


class Lidar:
    """RTX LiDAR -> LaserScan as coin_d4_driver publishes it: angle 0..2pi CCW, one bin per firing, 0 = no return."""

    def __init__(self, prim, node, LaserScan, qos):
        from isaacsim.sensors.experimental.rtx import LidarSensor, parse_generic_model_output_data
        self.node, self.parse, self.LaserScan = node, parse_generic_model_output_data, LaserScan
        self.frame = prim.GetParent().GetName()
        self.sensor = LidarSensor(str(prim.GetPath()), annotators=['generic-model-output'])
        rate = prim.GetAttribute('omni:sensor:Core:scanRateBaseHz').Get()
        self.bins = int(prim.GetAttribute('omni:sensor:Core:patternFiringRateHz').Get() // rate)
        self.scan_time = 1.0 / rate
        self.range = (prim.GetAttribute('omni:sensor:Core:nearRangeM').Get(),
                      prim.GetAttribute('omni:sensor:Core:farRangeM').Get())
        self.pubs = [node.create_publisher(LaserScan, t, qos) for t in prim.GetAttribute('ros:topics').Get()]
        self.last, self.last_pub = None, 0.0

    def publish(self, now, stamp):
        data, _ = self.sensor.get_data('generic-model-output')
        g = self.parse(data) if data is not None else None
        fresh = g is not None and g.numElements > 0 and g.timestampNs != self.last
        if not fresh and now - self.last_pub < self.scan_time:
            return  # nothing hit (open space) still gives an all-zero scan every revolution, like the real driver
        self.last_pub = now
        inc = 2 * math.pi / self.bins
        ranges = np.full(self.bins, np.inf, dtype=np.float32)
        if fresh:
            self.last = g.timestampNs
            az, r = np.radians(np.asarray(g.x, dtype=float)) % (2 * math.pi), np.asarray(g.z, dtype=np.float32)
            np.minimum.at(ranges, np.round(az / inc).astype(int) % self.bins, r)
        ranges[~np.isfinite(ranges)] = 0.0
        msg = self.LaserScan(angle_min=0.0, angle_max=2 * math.pi, angle_increment=inc, scan_time=self.scan_time,
                             time_increment=self.scan_time / (self.bins - 1), range_min=float(self.range[0]),
                             range_max=float(self.range[1]), ranges=ranges.tolist())
        msg.header.stamp, msg.header.frame_id = stamp, self.frame
        for p in self.pubs:
            p.publish(msg)

    def close(self):
        self.sensor = None
        for p in self.pubs:
            self.node.destroy_publisher(p)


class SensorDriversExtension(omni.ext.IExt):
    def on_startup(self, ext_id):
        self.node, self.drivers, self.searched, self.run, self.last_time = None, [], None, 0, -1.0
        self.tf = None
        try:
            import rclpy
            import rclpy.signals
            from rclpy.qos import qos_profile_sensor_data
            from sensor_msgs.msg import CameraInfo, Image, LaserScan
        except ImportError as e:
            carb.log_error(f'[turtlebot.sensors] no rclpy ({e}): start Isaac from a shell that sourced /opt/ros/lyrical/setup.bash')
            return
        if not rclpy.ok():  # Kit owns SIGINT/SIGTERM: rclpy must not shut its context down under the app
            rclpy.init(signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
        self.rclpy, self.node = rclpy, rclpy.create_node('isaac_sensor_drivers')
        self.msgs = dict(Image=Image, CameraInfo=CameraInfo, LaserScan=LaserScan, qos=qos_profile_sensor_data)
        self.timeline = omni.timeline.get_timeline_interface()
        self.sub = omni.kit.app.get_app().get_update_event_stream().create_subscription_to_pop(self.on_update)

    def on_update(self, _):
        try:
            if not self.timeline.is_playing() or not self.rclpy.ok():
                return
            t = self.timeline.get_current_time()
            if t < self.last_time:  # Stop -> Play: a new run
                self.run += 1
            self.last_time = t
            key = (omni.usd.get_context().get_stage_id(), self.run)
            if key != self.searched:
                self.attach(key)
            stamp = self.node.get_clock().now().to_msg()
            now = time.monotonic()
            for d in self.drivers:
                d.publish(now, stamp)
            for d in self.drivers:  # surface worker-thread errors here, where they are logged and detach
                job = getattr(d, 'job', None)
                if job is not None and job.done() and job.exception() is not None:
                    raise job.exception()
        except Exception as e:  # never break the app loop
            carb.log_error(f'[turtlebot.sensors] {e}')
            self.detach()

    def attach(self, key):
        self.detach()
        self.searched = key
        stage = omni.usd.get_context().get_stage()
        m = self.msgs
        for prim in Usd.PrimRange(stage.GetPseudoRoot()) if stage else []:
            if not prim.HasAttribute('ros:topics'):
                continue
            if prim.GetTypeName() == 'OmniLidar':
                self.drivers.append(Lidar(prim, self.node, m['LaserScan'], m['qos']))
            elif prim.IsA(UsdGeom.Camera):
                self.drivers.append(Camera(prim, self.node, m['Image'], m['CameraInfo']))
            else:
                continue
            print(f'[turtlebot.sensors] {prim.GetPath()} -> {list(prim.GetAttribute("ros:topics").Get())}', flush=True)
        self.publish_static_tf(stage)

    def publish_static_tf(self, stage):
        """The camera driver's own frames (realsense2_camera publish_tf), from the frame Xforms in the asset."""
        from geometry_msgs.msg import TransformStamped
        from tf2_ros import StaticTransformBroadcaster
        pairs = {}
        for prim in Usd.PrimRange(stage.GetPseudoRoot()) if stage else []:
            if prim.HasAttribute('ros:tf_frames'):
                chain, body = prim.GetAttribute('ros:tf_frames').Get(), prim.GetParent()
                while body and not body.GetChild(chain[0]):  # the body holding the frame Xforms
                    body = body.GetParent()
                pairs.update({(a, b): body for a, b in zip(chain, chain[1:])})
        if not pairs:
            return
        stamp, msgs = self.node.get_clock().now().to_msg(), []
        for (parent, child), body in pairs.items():
            local = lambda name: UsdGeom.Xformable(body.GetChild(name)).GetLocalTransformation()  # noqa: E731
            rel = local(child) * local(parent).GetInverse()  # child pose in parent (row-vector matrices)
            t, q = rel.ExtractTranslation(), rel.ExtractRotationQuat()
            msg = TransformStamped()
            msg.header.stamp, msg.header.frame_id, msg.child_frame_id = stamp, parent, child
            msg.transform.translation.x, msg.transform.translation.y, msg.transform.translation.z = t
            msg.transform.rotation.w = q.GetReal()
            msg.transform.rotation.x, msg.transform.rotation.y, msg.transform.rotation.z = q.GetImaginary()
            msgs.append(msg)
        if self.tf is None:
            self.tf = StaticTransformBroadcaster(self.node)
        self.tf.sendTransform(msgs)
        print(f'[turtlebot.sensors] /tf_static: {sorted(c for _, c in pairs)}', flush=True)

    def detach(self):
        for d in self.drivers:
            d.close()
        self.drivers = []

    def on_shutdown(self):
        self.sub = None
        if self.node is not None:
            self.detach()
            self.node.destroy_node()
            self.node = None
