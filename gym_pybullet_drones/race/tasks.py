import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32MultiArray  # или ваш кастомный тип сообщения для RC


class RCSubscriber(Node):
    """ROS2 узел для подписки на RC-каналы"""

    def __init__(self):
        super().__init__('rc_subscriber')
        self.subscription = self.create_subscription(
            Int32MultiArray,  # Используем массив целых чисел [throttle, roll, pitch, yaw]
            '/drone0/rc_channels',
            self.rc_callback,
            10
        )
        self.latest_rc = [1500, 1500, 1500, 1500]  # нейтральные значения по умолчанию
        self.get_logger().info('RC Subscriber initialized')

    def rc_callback(self, msg):
        """Callback для обработки RC-сообщений"""
        if len(msg.data) >= 4:
            self.latest_rc = msg.data
            self.get_logger().debug(f'RC received: {self.latest_rc}')
        print("RC: ", self.latest_rc)


# Глобальные переменные для ROS2
ros_initialized = False
rc_node = None


def initialize_ros():
    """Инициализация ROS2"""
    global ros_initialized, rc_node
    if not ros_initialized:
        # rclpy.init()
        rc_node = RCSubscriber()
        ros_initialized = True
        print("ROS2 initialized for RC control")


def ros2_rc_control_task(sim, step_i: int, obs, actions) -> None:
    """Управление дроном через RC-каналы из ROS2 топика"""
    global rc_node

    # Инициализация ROS2 при первом вызове
    if not ros_initialized:
        initialize_ros()

    # Обработка ROS2 сообщений
    rclpy.spin_once(rc_node, timeout_sec=0.01)

    # Преобразование RC-значений в управляющие сигналы
    for j in range(sim.cfg.num_drones):
        if j == 0:  # Для первого дрона используем данные из ROS2
            throttle, roll, pitch, yaw = rc_node.latest_rc
        else:  # Для остальных дронов - нейтральные значения
            throttle, roll, pitch, yaw = 1500, 1500, 1500, 1500

        # Преобразование RC [1000-2000] в физические величины
        MAX_THRUST = 40.9
        MAX_RATE = 360

        # Преобразование throttle [1000-2000] в thrust [0-MAX_THRUST]
        thrust = (throttle - 1000) / 1000 * MAX_THRUST

        # Преобразование roll/pitch/yaw [1000-2000] в угловые скорости [-MAX_RATE, +MAX_RATE]
        roll_rate = (roll - 1500) / 500 * (MAX_RATE * np.pi / 180)
        pitch_rate = (pitch - 1500) / 500 * (MAX_RATE * np.pi / 180)
        yaw_rate = -(yaw - 1500) / 500 * (MAX_RATE * np.pi / 180)  # знак минус из-специфики преобразования

        # Установка действий для дрона
        actions[j, :] = [thrust, roll_rate, pitch_rate, yaw_rate]


def circle_demo_task(sim, step_i: int, obs, actions) -> None:
    """XY circle at fixed Z using DSLPID controllers attached in sim."""
    if not hasattr(sim, "_circle_wp"):
        ctrl_freq = sim.cfg.ctrl_freq_hz
        period = 10  # seconds per revolution
        r = 0.3
        num_wp = ctrl_freq * period
        sim._circle_wp = np.zeros((num_wp, 3), dtype=float)
        cx, cy = sim.init_xyzs[0, 0], sim.init_xyzs[0, 1] - r
        for i in range(num_wp):
            theta = (i / num_wp) * (2 * np.pi) + np.pi / 2
            x = r * np.cos(theta) + cx
            y = r * np.sin(theta) + cy
            sim._circle_wp[i, :] = [x, y, 1.0]
        sim._circle_num = num_wp
        sim._circle_ptr = np.array([int((i * num_wp / max(1, sim.cfg.num_drones)) % num_wp)
                                    for i in range(sim.cfg.num_drones)])

    for j in range(sim.cfg.num_drones):
        target_xyz = np.hstack([sim._circle_wp[sim._circle_ptr[j], :2], sim.init_xyzs[j, 2]])
        actions[j, :], _, _ = sim.controllers[j].computeControlFromState(
            control_timestep=sim.env.CTRL_TIMESTEP,
            state=obs[j],
            target_pos=target_xyz,
            target_rpy=sim.init_rpys[j, :]
        )
        sim._circle_ptr[j] = (sim._circle_ptr[j] + 1) % sim._circle_num


# Функция для корректного завершения ROS2
def shutdown_ros():
    global ros_initialized, rc_node
    if ros_initialized:
        rc_node.destroy_node()
        rclpy.shutdown()
        ros_initialized = False
        print("ROS2 shutdown completed")