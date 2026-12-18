/*
 * hw_angle_monitor_node.cpp
 * Monitor de angulos EN TIEMPO REAL, SOLO LECTURA — OpenMANIPULATOR-X hardware real.
 *
 * OBJETIVO: imprimir en consola la posicion actual (grados) de los 4 joints,
 * sin escribir NUNCA en Torque_Enable, Goal_Current ni Goal_Position. No
 * energiza nada -- sirve para chequear donde esta el brazo (ej. antes de
 * elegir un setpoint_abs_deg para hw_pid_probe_node.cpp, o para confirmar
 * que joint2/joint3 estan en una posicion segura) sin ningun riesgo de que
 * el brazo se mueva por causa de este nodo.
 *
 * Parametros ROS 2:
 *   port_name  [string]  "/dev/ttyUSB0"
 *   rate_hz    [double]  5.0   (frecuencia de impresion en consola)
 *
 * USO:
 *   ros2 run open_manipulator_x_torque_control hw_angle_monitor_node \
 *        --ros-args -p rate_hz:=5.0
 *
 * SEGURIDAD:
 *   - Nunca escribe Torque_Enable/Goal_Current/Goal_Position: solo hace
 *     lecturas (read4ByteTxRx sobre Present_Position). No puede mover el brazo.
 *   - No puede correr junto a otro proceso que ya tenga /dev/ttyUSB0 abierto
 *     (acceso exclusivo al puerto serial, igual que los demas nodos hw_*).
 */

#include <array>
#include <chrono>
#include <string>

#include "rclcpp/rclcpp.hpp"

#include "dynamixel_sdk/dynamixel_sdk.h"

using namespace std::chrono_literals;

static constexpr double PI = 3.14159265358979323846;
static constexpr int    NUM_JOINTS = 4;

static const std::array<uint8_t, NUM_JOINTS> DXL_ID = {11, 12, 13, 14};
static constexpr int    BAUDRATE         = 1000000;
static constexpr double PROTOCOL_VERSION = 2.0;

static constexpr uint16_t ADDR_PRESENT_POSITION = 132;
static constexpr double   POS_UNIT_RAD          = 2.0 * PI / 4096.0;

static int32_t toSigned32(uint32_t v)
{
  if (v > 0x7FFFFFFFu) return -static_cast<int32_t>(0xFFFFFFFFu - v + 1u);
  return static_cast<int32_t>(v);
}

class HWAngleMonitorNode : public rclcpp::Node
{
public:
  HWAngleMonitorNode()
  : Node("hw_angle_monitor_node")
  {
    this->declare_parameter<std::string>("port_name", "/dev/ttyUSB0");
    this->declare_parameter<double>     ("rate_hz",   5.0);

    port_name_ = this->get_parameter("port_name").as_string();
    const double rate_hz = this->get_parameter("rate_hz").as_double();

    port_handler_   = dynamixel::PortHandler::getPortHandler(port_name_.c_str());
    packet_handler_ = dynamixel::PacketHandler::getPacketHandler(PROTOCOL_VERSION);

    if (!port_handler_->openPort()) {
      throw std::runtime_error("No se pudo abrir " + port_name_);
    }
    if (!port_handler_->setBaudRate(BAUDRATE)) {
      port_handler_->closePort();
      throw std::runtime_error("No se pudo configurar baudrate");
    }

    RCLCPP_INFO(get_logger(),
      "Monitor de angulos SOLO LECTURA en %s. No escribe torque ni corriente. "
      "Ctrl+C para salir.", port_name_.c_str());

    const auto period = std::chrono::duration<double>(1.0 / rate_hz);
    timer_ = this->create_wall_timer(
      std::chrono::duration_cast<std::chrono::milliseconds>(period),
      [this]() { tick(); });
  }

  ~HWAngleMonitorNode()
  {
    if (timer_) timer_->cancel();
    if (port_handler_) port_handler_->closePort();
  }

private:
  int32_t read_raw_position(uint8_t id)
  {
    uint32_t data = 0; uint8_t err = 0;
    packet_handler_->read4ByteTxRx(port_handler_, id, ADDR_PRESENT_POSITION, &data, &err);
    return toSigned32(data);
  }

  void tick()
  {
    char line[256];
    int off = 0;
    for (int i = 0; i < NUM_JOINTS; ++i) {
      const int32_t raw = read_raw_position(DXL_ID[i]);
      const double deg = raw * POS_UNIT_RAD * 180.0 / PI;
      off += std::snprintf(line + off, sizeof(line) - off,
        "joint%d=%+7.2f°  ", i + 1, deg);
    }
    RCLCPP_INFO(get_logger(), "%s", line);
  }

  std::string port_name_;
  dynamixel::PortHandler  * port_handler_{nullptr};
  dynamixel::PacketHandler * packet_handler_{nullptr};
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<HWAngleMonitorNode>());
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("hw_angle_monitor_node"), "Excepcion: %s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
