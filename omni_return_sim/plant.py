
from array import array
from threading import Lock

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor

from geometry_msgs.msg import Twist, Point
from sensor_msgs.msg import Image
from visualization_msgs.msg import Marker, MarkerArray

from .math_core import render


class Plant(Node):

    def __init__(self):
        super().__init__('omni_plant')

        # パラメータ
        self.declare_parameter('slip', True)
        self.declare_parameter('camera_every_n_ticks', 1)

        # ロボットの位置
        # シミュレーション内部および表示専用
        self.xy = [0., 0.]
        self.command_xy = [0., 0.]

        # 速度指令
        self.cmd = Twist()
        self.last = None

        self.prev = self.get_clock().now()
        self.count = 0

        # 座標データの排他制御
        self.lock = Lock()

        # コールバックグループの分離
        self.control_group = MutuallyExclusiveCallbackGroup()
        self.camera_group = MutuallyExclusiveCallbackGroup()
        self.marker_group = MutuallyExclusiveCallbackGroup()

        # 速度指令の購読
        self.create_subscription(
            Twist,
            '/cmd_vel',
            self.command,
            10,
            callback_group=self.control_group
        )

        # カメラ画像の配信
        self.ip = self.create_publisher(
            Image,
            '/camera/image_raw',
            qos_profile_sensor_data
        )

        # RViz2用マーカーの配信
        self.mp = self.create_publisher(
            MarkerArray,
            '/scene/markers',
            10
        )

        # 移動計算：50Hz
        self.control_timer = self.create_timer(
            0.02,
            self.tick,
            callback_group=self.control_group
        )

        # カメラ画像生成：20Hz
        self.camera_timer = self.create_timer(
            0.05,
            self.camera_tick,
            callback_group=self.camera_group
        )

        # RViz2マーカー更新：10Hz
        self.marker_timer = self.create_timer(
            0.1,
            self.marker_tick,
            callback_group=self.marker_group
        )

        self.get_logger().info(
            'Omni plant started: '
            'control=50Hz, camera=20Hz, markers=10Hz'
        )

    # ==========================================
    # 速度指令の受信
    # ==========================================
    def command(self, msg):
        self.cmd = msg
        self.last = self.get_clock().now()

    # ==========================================
    # ロボットの移動計算：50Hz
    # ==========================================
    def tick(self):
        now = self.get_clock().now()

        dt = min(
            0.1,
            max(
                0.0,
                (now - self.prev).nanoseconds / 1e9
            )
        )

        self.prev = now

        # 速度指令のタイムアウト判定
        active = (
            self.last is not None
            and (now - self.last).nanoseconds < 500000000
        )

        if active:
            vx = self.cmd.linear.x
            vy = self.cmd.linear.y
        else:
            vx = 0.0
            vy = 0.0

        # 速度制限
        vx = max(-0.5, min(0.5, vx))
        vy = max(-0.5, min(0.5, vy))

        slip = self.get_parameter('slip').value

        # 座標の更新
        with self.lock:

            for i, v in enumerate((vx, vy)):

                # 速度指令を積算した参考位置
                self.command_xy[i] += v * dt

                # 移動誤差の再現
                if slip:
                    gain = 0.80 if v < 0 else 1.0
                else:
                    gain = 1.0

                # シミュレーション上の実際の位置
                self.xy[i] += v * dt * gain

    # ==========================================
    # 仮想カメラ画像の生成：20Hz
    # ==========================================
    def camera_tick(self):

        self.count += 1

        n = max(
            1,
            self.get_parameter(
                'camera_every_n_ticks'
            ).value
        )

        if self.count % n:
            return

        # 現在位置をコピーする
        # 画像生成中はロックを保持しない
        with self.lock:
            xy = tuple(self.xy)

        stamp = self.get_clock().now().to_msg()

        # 仮想カメラ画像の生成
        img = render(*xy)

        # ROS 2 Imageメッセージの生成
        m = Image()

        m.header.stamp = stamp
        m.header.frame_id = 'camera_optical_frame'

        m.height, m.width = img.shape[:2]

        m.encoding = 'bgr8'
        m.is_bigendian = 0
        m.step = m.width * 3

        # 画像データの効率的な格納
        m.data = array('B', img.tobytes())

        # カメラ画像の配信
        self.ip.publish(m)

    # ==========================================
    # RViz2用マーカーの生成：10Hz
    # ==========================================
    def marker_tick(self):

        stamp = self.get_clock().now().to_msg()

        # 表示用座標をコピー
        with self.lock:
            xy = tuple(self.xy)
            command_xy = tuple(self.command_xy)

        arr = MarkerArray()

        # --------------------------------------
        # マーカー生成用の共通関数
        # --------------------------------------
        def marker(
            i,
            kind,
            x,
            y,
            z,
            sx,
            sy,
            sz,
            color
        ):

            m = Marker()

            m.header.frame_id = 'home'
            m.header.stamp = stamp

            m.ns = 'simulation_visual_only'
            m.id = i
            m.type = kind
            m.action = Marker.ADD

            m.pose.position.x = x
            m.pose.position.y = y
            m.pose.position.z = z

            m.pose.orientation.w = 1.0

            m.scale.x = sx
            m.scale.y = sy
            m.scale.z = sz

            (
                m.color.r,
                m.color.g,
                m.color.b,
                m.color.a
            ) = color

            arr.markers.append(m)

        # --------------------------------------
        # 床面
        # --------------------------------------
        marker(
            0,
            Marker.CUBE,
            1.0, 0.0, -0.03,
            7.0, 5.0, 0.05,
            (0.35, 0.38, 0.42, 1.0)
        )

        # --------------------------------------
        # 白い2本のポール
        # --------------------------------------
        for i, y in enumerate((0.33, -0.33), 1):

            marker(
                i,
                Marker.CYLINDER,
                3.0, y, 0.825,
                0.07, 0.07, 1.65,
                (1.0, 1.0, 1.0, 1.0)
            )

        # --------------------------------------
        # ロボット本体：青色
        # --------------------------------------
        marker(
            3,
            Marker.CUBE,
            *xy,
            0.15,
            0.42, 0.36, 0.30,
            (0.1, 0.65, 1.0, 1.0)
        )

        # --------------------------------------
        # ロボット外形の描画関数
        # --------------------------------------
        def outline(i, position, z, color):

            marker(
                i,
                Marker.LINE_STRIP,
                0.0, 0.0, 0.0,
                0.012, 0.0, 0.0,
                color
            )

            m = arr.markers[-1]

            x, y = position

            corners = (
                (-0.21, -0.18),
                ( 0.21, -0.18),
                ( 0.21,  0.18),
                (-0.21,  0.18),
                (-0.21, -0.18)
            )

            for dx, dy in corners:

                m.points.append(
                    Point(
                        x=x + dx,
                        y=y + dy,
                        z=z
                    )
                )

        # --------------------------------------
        # 速度指令の積算位置：オレンジ色
        # --------------------------------------
        outline(
            4,
            command_xy,
            0.34,
            (1.0, 0.55, 0.1, 1.0)
        )

        # --------------------------------------
        # 初期位置：緑色
        # --------------------------------------
        outline(
            5,
            (0.0, 0.0),
            0.35,
            (0.1, 1.0, 0.2, 1.0)
        )

        # --------------------------------------
        # カメラ本体：黒色
        # --------------------------------------
        marker(
            6,
            Marker.CUBE,
            *xy,
            0.9,
            0.12, 0.12, 0.10,
            (0.1, 0.1, 0.1, 1.0)
        )

        # RViz2用マーカーの配信
        self.mp.publish(arr)


# ==============================================
# メイン処理
# ==============================================
def main():

    rclpy.init()

    node = Plant()

    # 3つのコールバックグループを並行実行
    executor = MultiThreadedExecutor(
        num_threads=3
    )

    executor.add_node(node)

    try:
        executor.spin()

    except KeyboardInterrupt:
        pass

    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
