#!/usr/bin/env python3
"""
step_response_test.py
----------------------
Prueba de respuesta al escalon EN LAZO ABIERTO (sin fuzzy_control corriendo):
manda un esfuerzo (Nm) fijo a UN solo joint directamente a
'/arm_effort_controller/commands', deja los otros 3 en 0.0, y registra
/joint_states de los 4 joints en un CSV.

Requiere: torque_sim.launch.py corriendo (Gazebo + controller_manager) y
fuzzy_control.launch.py DETENIDO (si no, el effort_aggregator_node pelea
por el mismo topico y los resultados no sirven para identificar la planta).

Uso:
  ros2 run fuzzy_control step_response_test --ros-args \
      -p joint:=1 -p step_effort:=0.4 -p pre_step_s:=1.0 \
      -p duration_s:=4.0 -p csv_path:=step_joint1.csv

Seguridad:
  - Solo se energiza (comando != 0) el joint elegido; el resto se publica
    en 0.0 todo el tiempo.
  - |step_effort| se acota a SAFE_MAX_EFFORT.
  - Al terminar (o Ctrl+C) se publica 0.0 en los 4 canales antes de salir.
"""

import csv
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

JOINT_ORDER = ["joint1", "joint2", "joint3", "joint4"]
SAFE_MAX_EFFORT = 1.0  # Nm, tope conservador para pruebas de identificacion


class StepResponseTest(Node):
    def __init__(self):
        super().__init__("step_response_test")

        self.declare_parameter("joint", 1)                 # 1..4
        self.declare_parameter("step_effort", 0.4)          # Nm
        self.declare_parameter("pre_step_s", 1.0)           # tiempo en 0 antes del escalon
        self.declare_parameter("duration_s", 4.0)            # tiempo con el escalon aplicado
        self.declare_parameter("rate_hz", 100.0)             # tasa de publicacion del comando
        self.declare_parameter("csv_path", "step_response.csv")

        joint_num = int(self.get_parameter("joint").value)
        if joint_num < 1 or joint_num > 4:
            raise ValueError("joint debe estar en 1..4")
        self.joint_idx = joint_num - 1
        self.joint_name = JOINT_ORDER[self.joint_idx]

        step_effort = float(self.get_parameter("step_effort").value)
        if abs(step_effort) > SAFE_MAX_EFFORT:
            self.get_logger().warn(
                f"step_effort={step_effort} acotado a +/-{SAFE_MAX_EFFORT} por seguridad"
            )
            step_effort = SAFE_MAX_EFFORT if step_effort > 0 else -SAFE_MAX_EFFORT
        self.step_effort = step_effort

        self.pre_step_s = float(self.get_parameter("pre_step_s").value)
        self.duration_s = float(self.get_parameter("duration_s").value)
        self.rate_hz = float(self.get_parameter("rate_hz").value)
        self.csv_path = str(self.get_parameter("csv_path").value)

        self.total_s = self.pre_step_s + self.duration_s

        self.cmd_pub = self.create_publisher(Float64MultiArray, "/arm_effort_controller/commands", 10)
        self.create_subscription(JointState, "/joint_states", self._joint_states_cb, 50)

        self.rows = []
        self.have_state = False
        self.start_time = None
        self.finished = False

        self.get_logger().warn(
            f"Solo se energiza {self.joint_name}. Los otros 3 quedan en 0.0. "
            f"step_effort={self.step_effort:+.3f} Nm, pre_step={self.pre_step_s}s, "
            f"duration={self.duration_s}s -> total {self.total_s}s"
        )

        self.create_timer(1.0 / self.rate_hz, self._tick)

    # ------------------------------------------------------------------
    def _joint_states_cb(self, msg: JointState):
        self.last_msg = msg
        self.have_state = True

    def _current_effort_cmd(self, t):
        step_active = t >= self.pre_step_s
        cmd = [0.0, 0.0, 0.0, 0.0]
        if step_active:
            cmd[self.joint_idx] = self.step_effort
        return cmd, step_active

    def _tick(self):
        if not self.have_state or self.finished:
            return

        if self.start_time is None:
            self.start_time = time.monotonic()

        t = time.monotonic() - self.start_time
        cmd, step_active = self._current_effort_cmd(t)

        msg = Float64MultiArray()
        msg.data = cmd
        self.cmd_pub.publish(msg)

        row = {"t": t, "step_active": int(step_active), "cmd_effort": cmd[self.joint_idx]}
        for i, jname in enumerate(JOINT_ORDER):
            if i < len(self.last_msg.position):
                row[f"pos_{jname}"] = self.last_msg.position[i]
            if i < len(self.last_msg.velocity):
                row[f"vel_{jname}"] = self.last_msg.velocity[i]
            if i < len(self.last_msg.effort):
                row[f"eff_{jname}"] = self.last_msg.effort[i]
        self.rows.append(row)

        if t >= self.total_s:
            self._finish()

    def _finish(self):
        if self.finished:
            return
        self.finished = True
        # Corriente/esfuerzo a 0 en los 4 canales antes de salir
        zero = Float64MultiArray()
        zero.data = [0.0, 0.0, 0.0, 0.0]
        for _ in range(5):
            self.cmd_pub.publish(zero)

        self._write_csv()
        self.get_logger().info(f"Listo. {len(self.rows)} filas guardadas en {self.csv_path}")
        self.get_logger().info("Comando puesto en 0.0 en los 4 joints.")
        if rclpy.ok():
            rclpy.shutdown()

    def _write_csv(self):
        if not self.rows:
            return
        fieldnames = list(self.rows[0].keys())
        with open(self.csv_path, "w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=fieldnames)
            writer.writeheader()
            writer.writerows(self.rows)


def main(args=None):
    rclpy.init(args=args)
    node = StepResponseTest()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node._finish()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
