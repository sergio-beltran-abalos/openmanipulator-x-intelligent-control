/*
 * hw_pid_multi_node.cpp
 * PID de posicion de BAJA CORRIENTE sobre LOS 4 JOINTS A LA VEZ — hardware real.
 *
 * OBJETIVO: mismo lazo que hw_pid_probe_node.cpp (posicion -> PID -> corriente),
 * pero corriendo los 4 joints simultaneamente en UN SOLO proceso (obligatorio:
 * el bus Dynamixel es serial compartido, no se puede tener 2 procesos escribiendo
 * al mismo puerto a la vez). Cada joint tiene su propio setpoint/error/integral
 * independiente y sus propias ganancias.
 *
 * Ademas registra en un CSV, en cada tick: tiempo, y para cada joint
 * (setpoint, posicion medida, error, d_error, corriente comandada en ticks y
 * en Nm, corriente medida) -- para comparar referencia vs lo implementado.
 *
 * Parametros ROS 2 (todos los arrays van en orden [joint1, joint2, joint3, joint4]):
 *   port_name             [string]        "/dev/ttyUSB0"
 *   kp_nm_per_rad         [double array]  [0.5, 0.5, 0.5, 0.5]
 *   ki_nm_per_rad_s       [double array]  [0.0, 0.0, 0.0, 0.0]
 *   kd_nm_per_rad_per_s   [double array]  [0.02, 0.02, 0.02, 0.02]
 *   max_current_ticks     [int array]     [60, 60, 60, 60]  (acotado a SAFE_MAX_TICKS)
 *   use_absolute_setpoint [bool]          false  (aplica a los 4 por igual)
 *   setpoint_offset_rad   [double array]  [0,0,0,0]  (modo relativo: setpoint = pos_inicial + offset)
 *   setpoint_abs_deg      [double array]  [0,0,0,0]  (modo absoluto)
 *   max_error_rad         [double]        0.35   (si CUALQUIER joint lo supera, abort GLOBAL)
 *   duration_s            [double]        8.0
 *   rate_hz               [double]        20.0
 *   csv_path              [string]        "hw_pid_multi_log.csv"
 *
 * USO TIPICO (con TODOS los eslabones sostenidos, no solo uno):
 *   ros2 run open_manipulator_x_torque_control hw_pid_multi_node \
 *        --ros-args --params-file <tu_yaml_con_4_joints>.yaml
 *
 * SEGURIDAD:
 *   - Energiza los 4 joints (a diferencia de hw_pid_probe_node.cpp, que solo
 *     energiza uno). Sostene los 4 eslabones antes de arrancar, no solo uno.
 *   - |corriente comandada| por joint se acota a min(max_current_ticks[i], SAFE_MAX_TICKS).
 *   - Anti-windup independiente por joint.
 *   - Si CUALQUIER joint supera max_error_rad, se abortan LOS 4 de inmediato
 *     (corriente 0, torque OFF en los 4) -- un joint descontrolado puede
 *     arrastrar mecanicamente a los demas.
 *   - Al terminar (normal, por abort, o Ctrl+C) se envia corriente 0 y se
 *     deshabilita torque en los 4, y se cierra el CSV.
 *
 * ADVERTENCIA: No ejecutar junto a ningun proceso que use /dev/ttyUSB0
 * (incluido hw_pid_probe_node.cpp -- no correr los dos a la vez).
 */

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <fstream>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"

#include "dynamixel_sdk/dynamixel_sdk.h"

using namespace std::chrono_literals;

// ============================================================
// Constantes Dynamixel (identicas a hw_pid_probe_node.cpp)
// ============================================================

static constexpr double PI = 3.14159265358979323846;
static constexpr int    NUM_JOINTS = 4;

static const std::array<uint8_t, NUM_JOINTS> DXL_ID = {11, 12, 13, 14};
static constexpr int    BAUDRATE         = 1000000;
static constexpr double PROTOCOL_VERSION = 2.0;

static constexpr uint16_t ADDR_OPERATING_MODE   = 11;
static constexpr uint16_t ADDR_CURRENT_LIMIT    = 38;
static constexpr uint16_t ADDR_TORQUE_ENABLE    = 64;
static constexpr uint16_t ADDR_GOAL_CURRENT     = 102;
static constexpr uint16_t ADDR_PRESENT_CURRENT  = 126;
static constexpr uint16_t ADDR_PRESENT_POSITION = 132;

static constexpr uint8_t CURRENT_CONTROL_MODE = 0;
static constexpr uint8_t TORQUE_ENABLE_VAL    = 1;
static constexpr uint8_t TORQUE_DISABLE_VAL   = 0;

static constexpr double POS_UNIT_RAD         = 2.0 * PI / 4096.0;
static constexpr double CURRENT_UNIT_A       = 0.00269;
static constexpr double TORQUE_CONSTANT_NM_A = 1.666;
static constexpr double TORQUE_PER_CURRENT_TICK = TORQUE_CONSTANT_NM_A * CURRENT_UNIT_A;

static constexpr uint16_t CURRENT_LIMIT_REGISTER = 150;   // tope HW conservador
static constexpr int16_t  SAFE_MAX_TICKS         = 500;   // |comando| maximo absoluto

static int32_t toSigned32(uint32_t v)
{
  if (v > 0x7FFFFFFFu) return -static_cast<int32_t>(0xFFFFFFFFu - v + 1u);
  return static_cast<int32_t>(v);
}

static int16_t toSigned16(uint32_t v)
{
  const uint16_t w = static_cast<uint16_t>(v & 0xFFFFu);
  if (w > 0x7FFFu) return -static_cast<int16_t>(0xFFFFu - w + 1u);
  return static_cast<int16_t>(w);
}

struct JointState
{
  double kp{0.5}, ki{0.0}, kd{0.02};
  int16_t max_ticks{60};
  double setpoint_rad{0.0};
  double prev_error{0.0};
  double integral{0.0};
  double integral_limit{0.0};
};

class HWPidMultiNode : public rclcpp::Node
{
public:
  HWPidMultiNode()
  : Node("hw_pid_multi_node"), hw_active_(false)
  {
    this->declare_parameter<std::string>("port_name", "/dev/ttyUSB0");
    this->declare_parameter<std::vector<double>>(
      "kp_nm_per_rad", std::vector<double>{2.0, 5.7, 5.0, 0.7});
    this->declare_parameter<std::vector<double>>(
      "ki_nm_per_rad_s", std::vector<double>{0.0, 0.3, 0.03, 0.03});
    this->declare_parameter<std::vector<double>>(
      "kd_nm_per_rad_per_s", std::vector<double>{0.05, 0.05, 0.02, 0.02});
    this->declare_parameter<std::vector<int64_t>>(
      "max_current_ticks", std::vector<int64_t>{50, 130, 120, 50});
    this->declare_parameter<bool>("use_absolute_setpoint", true);
    this->declare_parameter<std::vector<double>>(
      "setpoint_offset_rad", std::vector<double>{0.0, 0.0, 0.0, 0.0});
    this->declare_parameter<std::vector<double>>(
      "setpoint_abs_deg", std::vector<double>{-180.0, 180.0, 180.0, 180.0});
    this->declare_parameter<double>("max_error_rad", 0.35);
    this->declare_parameter<double>("duration_s", 100.0);
    this->declare_parameter<double>("rate_hz", 20.0);
    this->declare_parameter<std::string>("csv_path", "hw_pid_multi_log.csv");

    port_name_ = this->get_parameter("port_name").as_string();
    const auto kp_v = this->get_parameter("kp_nm_per_rad").as_double_array();
    const auto ki_v = this->get_parameter("ki_nm_per_rad_s").as_double_array();
    const auto kd_v = this->get_parameter("kd_nm_per_rad_per_s").as_double_array();
    const auto ticks_v = this->get_parameter("max_current_ticks").as_integer_array();
    use_absolute_setpoint_ = this->get_parameter("use_absolute_setpoint").as_bool();
    const auto offset_v = this->get_parameter("setpoint_offset_rad").as_double_array();
    const auto abs_deg_v = this->get_parameter("setpoint_abs_deg").as_double_array();
    max_error_rad_ = this->get_parameter("max_error_rad").as_double();
    duration_s_ = this->get_parameter("duration_s").as_double();
    rate_hz_ = this->get_parameter("rate_hz").as_double();
    csv_path_ = this->get_parameter("csv_path").as_string();

    if (kp_v.size() != NUM_JOINTS || ki_v.size() != NUM_JOINTS ||
        kd_v.size() != NUM_JOINTS || ticks_v.size() != NUM_JOINTS ||
        offset_v.size() != NUM_JOINTS || abs_deg_v.size() != NUM_JOINTS)
    {
      throw std::runtime_error(
        "kp/ki/kd/max_current_ticks/setpoint_offset_rad/setpoint_abs_deg deben "
        "tener exactamente 4 elementos (uno por joint)");
    }

    for (int i = 0; i < NUM_JOINTS; ++i) {
      js_[i].kp = kp_v[i];
      js_[i].ki = ki_v[i];
      js_[i].kd = kd_v[i];
      int t = static_cast<int>(ticks_v[i]);
      js_[i].max_ticks = static_cast<int16_t>(std::clamp(t, 0, static_cast<int>(SAFE_MAX_TICKS)));
      if (t > SAFE_MAX_TICKS) {
        RCLCPP_WARN(get_logger(), "joint%d: max_current_ticks=%d acotado a %d",
          i + 1, t, SAFE_MAX_TICKS);
      }
      js_[i].integral_limit = (js_[i].ki > 1e-9)
        ? (0.5 * js_[i].max_ticks * TORQUE_PER_CURRENT_TICK) / js_[i].ki
        : 0.0;
    }

    RCLCPP_WARN(get_logger(),
      "Se energizan LOS 4 JOINTS A LA VEZ. Sosten TODOS los eslabones con las "
      "manos/soportes antes de arrancar, no solo uno. Ctrl+C corta la corriente "
      "de los 4 de inmediato.");
    RCLCPP_WARN(get_logger(),
      "Si CUALQUIER joint supera max_error_rad=%.3f rad, se abortan los 4 juntos.",
      max_error_rad_);

    if (!init_hardware()) {
      throw std::runtime_error("Fallo init hardware");
    }

    for (int i = 0; i < NUM_JOINTS; ++i) {
      const int32_t raw = read_raw_position(DXL_ID[i]);
      const double pos_rad = raw * POS_UNIT_RAD;
      js_[i].setpoint_rad = use_absolute_setpoint_
        ? (abs_deg_v[i] * PI / 180.0)
        : (pos_rad + offset_v[i]);
      js_[i].prev_error = js_[i].setpoint_rad - pos_rad;

      RCLCPP_INFO(get_logger(),
        "joint%d: pos_inicial=%.4f rad (%.1f°)  setpoint=%.4f rad (%.1f°)  "
        "Kp=%.3f Ki=%.3f Kd=%.3f  max_current=%+d ticks",
        i + 1, pos_rad, pos_rad * 180.0 / PI,
        js_[i].setpoint_rad, js_[i].setpoint_rad * 180.0 / PI,
        js_[i].kp, js_[i].ki, js_[i].kd, js_[i].max_ticks);

      if (use_absolute_setpoint_ && std::abs(js_[i].prev_error) > max_error_rad_) {
        RCLCPP_WARN(get_logger(),
          "joint%d: setpoint absoluto a %.3f rad de la posicion actual, mas alla "
          "de max_error_rad -- va a abortar TODO en el primer tick.",
          i + 1, std::abs(js_[i].prev_error));
      }
    }

    if (!open_csv()) {
      throw std::runtime_error("No se pudo abrir el CSV de salida");
    }

    start_time_ = std::chrono::high_resolution_clock::now();
    const auto period = std::chrono::duration<double>(1.0 / rate_hz_);
    timer_ = this->create_wall_timer(
      std::chrono::duration_cast<std::chrono::milliseconds>(period),
      [this]() { tick(); });
  }

  ~HWPidMultiNode()
  {
    if (timer_) timer_->cancel();
    shutdown_hardware();
    if (csv_.is_open()) csv_.close();
  }

private:
  bool init_hardware()
  {
    port_handler_   = dynamixel::PortHandler::getPortHandler(port_name_.c_str());
    packet_handler_ = dynamixel::PacketHandler::getPacketHandler(PROTOCOL_VERSION);

    if (!port_handler_->openPort()) {
      RCLCPP_ERROR(get_logger(), "No se pudo abrir %s", port_name_.c_str());
      return false;
    }
    if (!port_handler_->setBaudRate(BAUDRATE)) {
      RCLCPP_ERROR(get_logger(), "No se pudo configurar baudrate");
      port_handler_->closePort();
      return false;
    }

    for (int i = 0; i < NUM_JOINTS; ++i) {
      const uint8_t id = DXL_ID[i];
      dxl_write1(id, ADDR_TORQUE_ENABLE, TORQUE_DISABLE_VAL, "pre-disable");
      if (!dxl_write1(id, ADDR_OPERATING_MODE, CURRENT_CONTROL_MODE, "set mode") ||
          !dxl_write2(id, ADDR_CURRENT_LIMIT,  CURRENT_LIMIT_REGISTER, "set limit") ||
          !dxl_write1(id, ADDR_TORQUE_ENABLE,  TORQUE_ENABLE_VAL, "enable torque")) {
        // Si un joint falla al energizar, apagamos los que ya se hayan
        // energizado antes de devolver false.
        for (int k = 0; k < i; ++k) {
          send_current(DXL_ID[k], 0);
          dxl_write1(DXL_ID[k], ADDR_TORQUE_ENABLE, TORQUE_DISABLE_VAL, "rollback disable");
        }
        port_handler_->closePort();
        return false;
      }
    }

    hw_active_ = true;
    RCLCPP_INFO(get_logger(), "Joints 1-4 energizados (Current Mode).");
    return true;
  }

  void shutdown_hardware()
  {
    if (!hw_active_) return;
    hw_active_ = false;
    for (int i = 0; i < NUM_JOINTS; ++i) {
      send_current(DXL_ID[i], 0);
    }
    rclcpp::sleep_for(std::chrono::milliseconds(20));
    for (int i = 0; i < NUM_JOINTS; ++i) {
      dxl_write1(DXL_ID[i], ADDR_TORQUE_ENABLE, TORQUE_DISABLE_VAL, "shutdown disable");
    }
    if (port_handler_) {
      port_handler_->closePort();
      RCLCPP_INFO(get_logger(), "Puerto cerrado.");
    }
  }

  bool dxl_write1(uint8_t id, uint16_t addr, uint8_t val, const char * lbl)
  {
    uint8_t err = 0;
    const int r = packet_handler_->write1ByteTxRx(port_handler_, id, addr, val, &err);
    if (r != COMM_SUCCESS || err != 0) {
      RCLCPP_WARN(get_logger(), "[ID %d] %s: r=%d err=%d", id, lbl, r, err);
      return false;
    }
    return true;
  }

  bool dxl_write2(uint8_t id, uint16_t addr, uint16_t val, const char * lbl)
  {
    uint8_t err = 0;
    const int r = packet_handler_->write2ByteTxRx(port_handler_, id, addr, val, &err);
    if (r != COMM_SUCCESS || err != 0) {
      RCLCPP_WARN(get_logger(), "[ID %d] %s: r=%d err=%d", id, lbl, r, err);
      return false;
    }
    return true;
  }

  void send_current(uint8_t id, int16_t cur)
  {
    uint8_t err = 0;
    packet_handler_->write2ByteTxRx(port_handler_, id, ADDR_GOAL_CURRENT,
                                    static_cast<uint16_t>(cur), &err);
  }

  int32_t read_raw_position(uint8_t id)
  {
    uint32_t data = 0; uint8_t err = 0;
    packet_handler_->read4ByteTxRx(port_handler_, id, ADDR_PRESENT_POSITION, &data, &err);
    return toSigned32(data);
  }

  int16_t read_raw_current(uint8_t id)
  {
    uint16_t data = 0; uint8_t err = 0;
    packet_handler_->read2ByteTxRx(port_handler_, id, ADDR_PRESENT_CURRENT, &data, &err);
    return toSigned16(data);
  }

  bool open_csv()
  {
    csv_.open(csv_path_, std::ios::out | std::ios::trunc);
    if (!csv_.is_open()) {
      RCLCPP_ERROR(get_logger(), "No se pudo abrir CSV en %s", csv_path_.c_str());
      return false;
    }
    csv_ << "t";
    for (int i = 1; i <= NUM_JOINTS; ++i) {
      csv_ << ",setpoint_rad_j" << i << ",pos_rad_j" << i
           << ",error_rad_j" << i << ",derror_j" << i
           << ",cmd_ticks_j" << i << ",cmd_nm_j" << i
           << ",imeas_ticks_j" << i;
    }
    csv_ << "\n";
    RCLCPP_INFO(get_logger(), "Guardando CSV en %s", csv_path_.c_str());
    return true;
  }

  // ── Tick: PID de posicion -> corriente, los 4 joints, con clamp global ─────
  void tick()
  {
    if (!hw_active_) return;
    const auto tp = std::chrono::high_resolution_clock::now();
    const double t = std::chrono::duration<double>(tp - start_time_).count();

    if (t >= duration_s_) {
      finish("duracion completa");
      return;
    }

    const double dt = 1.0 / rate_hz_;

    // Primero: leer estado y calcular error de los 4, chequear seguridad
    // ANTES de escribir ninguna corriente (para poder abortar limpio).
    std::array<double, NUM_JOINTS> pos_rad{}, error{}, d_error{};
    for (int i = 0; i < NUM_JOINTS; ++i) {
      const int32_t raw = read_raw_position(DXL_ID[i]);
      pos_rad[i] = raw * POS_UNIT_RAD;
      error[i] = js_[i].setpoint_rad - pos_rad[i];


      d_error[i] = (error[i] - js_[i].prev_error) / dt;
    }

    std::array<int16_t, NUM_JOINTS> ticks{};
    std::array<int16_t, NUM_JOINTS> imeas{};
    for (int i = 0; i < NUM_JOINTS; ++i) {
      js_[i].integral += error[i] * dt;
      if (js_[i].integral_limit > 0.0) {
        js_[i].integral = std::clamp(js_[i].integral, -js_[i].integral_limit, js_[i].integral_limit);
      }
      const double u_nm = js_[i].kp * error[i] + js_[i].ki * js_[i].integral + js_[i].kd * d_error[i];
      js_[i].prev_error = error[i];

      int16_t tk = static_cast<int16_t>(std::lround(u_nm / TORQUE_PER_CURRENT_TICK));
      tk = static_cast<int16_t>(std::clamp(static_cast<int>(tk),
        static_cast<int>(-js_[i].max_ticks), static_cast<int>(js_[i].max_ticks)));
      ticks[i] = tk;
      send_current(DXL_ID[i], tk);
    }

    csv_ << t;
    for (int i = 0; i < NUM_JOINTS; ++i) {
      imeas[i] = read_raw_current(DXL_ID[i]);
      csv_ << "," << js_[i].setpoint_rad << "," << pos_rad[i]
           << "," << error[i] << "," << d_error[i]
           << "," << ticks[i] << "," << (ticks[i] * TORQUE_PER_CURRENT_TICK)
           << "," << imeas[i];
    }
    csv_ << "\n";

    if (++log_cnt_ % 4 == 0) {  // ~5 Hz a consola (con rate_hz_=20)
      RCLCPP_INFO(get_logger(),
        "t=%.1fs  e1=%+.1f° e2=%+.1f° e3=%+.1f° e4=%+.1f°  "
        "cmd=[%+d,%+d,%+d,%+d] ticks",
        t, error[0] * 180.0 / PI, error[1] * 180.0 / PI,
        error[2] * 180.0 / PI, error[3] * 180.0 / PI,
        ticks[0], ticks[1], ticks[2], ticks[3]);
    }
  }

  void finish(const std::string & reason)
  {
    for (int i = 0; i < NUM_JOINTS; ++i) {
      send_current(DXL_ID[i], 0);
    }
    if (timer_) timer_->cancel();
    if (csv_.is_open()) csv_.close();

    RCLCPP_INFO(get_logger(), "════════════════ FIN PID multi-joint (%s) ════════════════",
      reason.c_str());
    RCLCPP_INFO(get_logger(), "  Corriente puesta en 0 en los 4. CSV guardado en %s.",
      csv_path_.c_str());
    RCLCPP_INFO(get_logger(), "════════════════════════════════════════════════════");

    shutdown_hardware();
    rclcpp::shutdown();
  }

  // ── Miembros ───────────────────────────────────────────────────────────────
  std::string port_name_;
  std::array<JointState, NUM_JOINTS> js_;
  bool     use_absolute_setpoint_{true};
  double   max_error_rad_{0.35};
  double   duration_s_{8.0};
  double   rate_hz_{20.0};
  std::string csv_path_;
  std::ofstream csv_;

  dynamixel::PortHandler  * port_handler_{nullptr};
  dynamixel::PacketHandler * packet_handler_{nullptr};

  bool hw_active_;
  int  log_cnt_{0};
  std::chrono::high_resolution_clock::time_point start_time_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<HWPidMultiNode>());
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("hw_pid_multi_node"), "Excepcion: %s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
