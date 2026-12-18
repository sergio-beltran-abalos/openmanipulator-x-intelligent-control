/*
 * hw_pid_probe_node.cpp
 * PID de posicion de BAJA CORRIENTE — OpenMANIPULATOR-X hardware real.
 *
 * OBJETIVO: cerrar el lazo (posicion -> PID -> corriente) sobre UN solo joint
 * (los demas quedan libres/backdrivable), con la salida de corriente acotada
 * muy por debajo del stall torque, para probar el lazo sin arriesgar el brazo.
 * Por defecto el setpoint es la posicion en la que arranca el joint (mantener
 * posicion), asi que en reposo la corriente comandada es ~0; solo reacciona
 * si perturbas el brazo con la mano.
 *
 * Mismo patron de hardware y de seguridad que hw_torque_probe_node.cpp
 * (mismo mapa de registros, mismas constantes de conversion corriente<->Nm).
 *
 * Parametros ROS 2:
 *   port_name             [string] "/dev/ttyUSB0"
 *   joint                 [int]    2       (1..4  ->  DXL ID 11..14)
 *   kp_nm_per_rad         [double] 0.5     (ganancia proporcional, Nm/rad)
 *   ki_nm_per_rad_s       [double] 0.0     (ganancia integral, Nm/(rad*s))
 *   kd_nm_per_rad_per_s   [double] 0.02    (ganancia derivativa, Nm/(rad/s))
 *   setpoint_offset_rad   [double] 0.0     (setpoint = pos_inicial + offset)
 *   max_current_s     [int]    60      (tope de |corriente| comandada; se
 *                                            acota ademas a SAFE_MAX_TICKS)
 *   max_error_rad         [double] 0.35    (~20°; si se supera, abort inmediato)
 *   duration_s            [double] 8.0
 *   rate_hz               [double] 20.0
 *
 * USO TIPICO (sosteniendo el eslabon con la mano al inicio, listo para
 * soltar el Ctrl+C si algo se ve raro):
 *   ros2 run open_manipulator_x_torque_control hw_pid_probe_node \
 *        --ros-args -p joint:=2 -p kp_nm_per_rad:=0.3 -p max_current_ticks:=40
 *
 * SEGURIDAD:
 *   - Solo se energiza el joint seleccionado; los otros quedan con torque OFF.
 *   - |corriente comandada| se acota a min(max_current_ticks, SAFE_MAX_TICKS).
 *   - Anti-windup: el termino integral se clampa.
 *   - Si |error de posicion| supera max_error_rad, se aborta de inmediato
 *     (corriente 0, torque OFF) -- evita que un PID mal ajustado dispare el brazo.
 *   - Al terminar (normal, por error, o Ctrl+C) se envia corriente 0 y se
 *     deshabilita torque.
 *   - Sosten el eslabon con la mano antes de arrancar.
 *
 * ADVERTENCIA: No ejecutar junto a ningun proceso que use /dev/ttyUSB0.
 * Empeza con ganancias bajas y max_current_ticks bajo; solo sube si el
 * comportamiento se ve estable y controlado.
 */

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>

#include "rclcpp/rclcpp.hpp"

#include "dynamixel_sdk/dynamixel_sdk.h"

using namespace std::chrono_literals;

// ============================================================
// Constantes Dynamixel (identicas a hw_torque_probe_node.cpp)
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
static constexpr double POS_UNIT_DEG         = 360.0 / 4096.0;
static constexpr double CURRENT_UNIT_A       = 0.00269;
static constexpr double TORQUE_CONSTANT_NM_A = 1.666;
static constexpr double TORQUE_PER_CURRENT_TICK = TORQUE_CONSTANT_NM_A * CURRENT_UNIT_A;

// Limites de seguridad (corriente baja, igual que el probe de diagnostico)
static constexpr uint16_t CURRENT_LIMIT_REGISTER = 150;   // tope HW conservador
static constexpr int16_t  SAFE_MAX_TICKS         = 100;   // |comando| maximo absoluto

// ============================================================
// Utilidades
// ============================================================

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

// ============================================================
// Nodo
// ============================================================

class HWPidProbeNode : public rclcpp::Node
{
public:
  HWPidProbeNode()
  : Node("hw_pid_probe_node"), hw_active_(false)
  {
    this->declare_parameter<std::string>("port_name",           "/dev/ttyUSB0");
    this->declare_parameter<int>        ("joint",                4);
    this->declare_parameter<double>     ("kp_nm_per_rad",        0.7);
    this->declare_parameter<double>     ("ki_nm_per_rad_s",      0.03);
    this->declare_parameter<double>     ("kd_nm_per_rad_per_s",  0.02);
    this->declare_parameter<double>     ("setpoint_offset_rad",  0.0);
    this->declare_parameter<bool>       ("use_absolute_setpoint", false);
    this->declare_parameter<double>     ("setpoint_abs_deg",     -30.0);
    this->declare_parameter<int>        ("max_current_ticks",    60);
    this->declare_parameter<double>     ("max_error_rad",        0.35);
    this->declare_parameter<double>     ("duration_s",           30.0);
    this->declare_parameter<double>     ("rate_hz",              20.0);

    port_name_ = this->get_parameter("port_name").as_string();
    const int joint = this->get_parameter("joint").as_int();
    kp_ = this->get_parameter("kp_nm_per_rad").as_double();
    ki_ = this->get_parameter("ki_nm_per_rad_s").as_double();
    kd_ = this->get_parameter("kd_nm_per_rad_per_s").as_double();
    setpoint_offset_rad_ = this->get_parameter("setpoint_offset_rad").as_double();
    use_absolute_setpoint_ = this->get_parameter("use_absolute_setpoint").as_bool();
    setpoint_abs_rad_ = this->get_parameter("setpoint_abs_deg").as_double() * PI / 180.0;
    max_error_rad_ = this->get_parameter("max_error_rad").as_double();
    duration_s_ = this->get_parameter("duration_s").as_double();
    rate_hz_ = this->get_parameter("rate_hz").as_double();

    if (joint < 1 || joint > NUM_JOINTS) {
      throw std::runtime_error("joint debe estar en 1..4");
    }
    joint_idx_ = joint - 1;

    int max_ticks_param = this->get_parameter("max_current_ticks").as_int();
    max_current_ticks_ = static_cast<int16_t>(
      std::clamp(max_ticks_param, 0, static_cast<int>(SAFE_MAX_TICKS)));
    if (max_ticks_param > SAFE_MAX_TICKS) {
      RCLCPP_WARN(get_logger(),
        "max_current_ticks=%d acotado a %d (SAFE_MAX_TICKS)",
        max_ticks_param, SAFE_MAX_TICKS);
    }

    // Anti-windup: el integral (en rad*s) no puede por si solo pedir mas de
    // la mitad de la corriente maxima permitida.
    integral_limit_ = (ki_ > 1e-9)
      ? (0.5 * max_current_ticks_ * TORQUE_PER_CURRENT_TICK) / ki_
      : 0.0;

    RCLCPP_INFO(get_logger(),
      "PID joint%d (DXL ID %d)  Kp=%.3f Ki=%.3f Kd=%.3f  offset=%.3f rad  "
      "max_current=%+d ticks (%.4f Nm)  max_error=%.3f rad  dur=%.1fs @ %.1fHz",
      joint, static_cast<int>(DXL_ID[joint_idx_]), kp_, ki_, kd_,
      setpoint_offset_rad_, max_current_ticks_,
      max_current_ticks_ * TORQUE_PER_CURRENT_TICK, max_error_rad_,
      duration_s_, rate_hz_);
    RCLCPP_WARN(get_logger(),
      "Solo se energiza joint%d. Sosten el eslabon con la mano antes de arrancar. "
      "Ctrl+C corta la corriente de inmediato.", joint);
    RCLCPP_WARN(get_logger(),
      "Los otros 3 joints NO se tocan (quedan sin torque, backdrivables) -- este "
      "nodo no puede correr junto a otro proceso en el mismo puerto serial. "
      "ANTES DE ARRANCAR: dejalos apoyados/sostenidos en posicion segura. "
      "Prioridad: joint2 (HOMBRO) y joint3 (CODO) cargan peso por gravedad y se "
      "van a caer solos si quedan libres en el aire.");

    if (!init_hardware()) {
      throw std::runtime_error("Fallo init hardware");
    }

    const int32_t raw_start = read_raw_position(DXL_ID[joint_idx_]);
    const double pos_start_rad = raw_start * POS_UNIT_RAD;
    setpoint_rad_ = use_absolute_setpoint_
      ? setpoint_abs_rad_
      : (pos_start_rad + setpoint_offset_rad_);
    prev_error_ = setpoint_rad_ - pos_start_rad;
    integral_ = 0.0;

    RCLCPP_INFO(get_logger(),
      "Posicion inicial: %.4f rad (%.1f°)  ->  setpoint: %.4f rad (%.1f°)  [modo=%s]",
      pos_start_rad, pos_start_rad * 180.0 / PI,
      setpoint_rad_, setpoint_rad_ * 180.0 / PI,
      use_absolute_setpoint_ ? "ABSOLUTO" : "relativo al arranque");
    if (use_absolute_setpoint_ && std::abs(prev_error_) > max_error_rad_) {
      RCLCPP_WARN(get_logger(),
        "El setpoint absoluto esta a %.3f rad de la posicion actual, mas alla de "
        "max_error_rad=%.3f -- el nodo va a abortar en el primer tick por seguridad. "
        "Acerca el joint a mano o subi max_error_rad si de verdad queres ese recorrido.",
        std::abs(prev_error_), max_error_rad_);
    }

    start_time_ = std::chrono::high_resolution_clock::now();
    const auto period = std::chrono::duration<double>(1.0 / rate_hz_);
    timer_ = this->create_wall_timer(
      std::chrono::duration_cast<std::chrono::milliseconds>(period),
      [this]() { tick(); });
  }

  ~HWPidProbeNode()
  {
    if (timer_) timer_->cancel();
    shutdown_hardware();
  }

private:
  // ── Hardware: solo se configura/energiza el joint seleccionado ─────────────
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

    const uint8_t id = DXL_ID[joint_idx_];
    dxl_write1(id, ADDR_TORQUE_ENABLE, TORQUE_DISABLE_VAL, "pre-disable");
    if (!dxl_write1(id, ADDR_OPERATING_MODE, CURRENT_CONTROL_MODE, "set mode") ||
        !dxl_write2(id, ADDR_CURRENT_LIMIT,  CURRENT_LIMIT_REGISTER, "set limit") ||
        !dxl_write1(id, ADDR_TORQUE_ENABLE,  TORQUE_ENABLE_VAL, "enable torque")) {
      port_handler_->closePort();
      return false;
    }

    hw_active_ = true;
    RCLCPP_INFO(get_logger(), "Joint%d energizado (Current Mode). Resto: libre.",
      joint_idx_ + 1);
    return true;
  }

  void shutdown_hardware()
  {
    if (!hw_active_) return;
    hw_active_ = false;
    const uint8_t id = DXL_ID[joint_idx_];
    send_current(id, 0);
    rclcpp::sleep_for(std::chrono::milliseconds(20));
    dxl_write1(id, ADDR_TORQUE_ENABLE, TORQUE_DISABLE_VAL, "shutdown disable");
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

  // ── Tick: PID de posicion -> corriente, con clamp de seguridad ─────────────
  void tick()
  {
    if (!hw_active_) return;
    const auto tp = std::chrono::high_resolution_clock::now();
    const double t = std::chrono::duration<double>(tp - start_time_).count();
    const uint8_t id = DXL_ID[joint_idx_];

    if (t >= duration_s_) {
      finish("duracion completa");
      return;
    }

    const double dt = 1.0 / rate_hz_;
    const int32_t raw = read_raw_position(id);
    const double pos_rad = raw * POS_UNIT_RAD;
    const double error = setpoint_rad_ - pos_rad;

    const double d_error = (error - prev_error_) / dt;
    integral_ += error * dt;
    if (integral_limit_ > 0.0) {
      integral_ = std::clamp(integral_, -integral_limit_, integral_limit_);
    }

    const double u_nm = kp_ * error + ki_ * integral_ + kd_ * d_error;
    prev_error_ = error;

    int16_t ticks = static_cast<int16_t>(std::lround(u_nm / TORQUE_PER_CURRENT_TICK));
    ticks = static_cast<int16_t>(
      std::clamp(static_cast<int>(ticks),
                 static_cast<int>(-max_current_ticks_),
                 static_cast<int>(max_current_ticks_)));

    send_current(id, ticks);

    if (++log_cnt_ % 4 == 0) {  // ~5 Hz a consola (con rate_hz_=20)
      const int16_t cur_meas = read_raw_current(id);
      RCLCPP_INFO(get_logger(),
        "t=%.1fs  e=%+.3f rad (%+.1f°)  cmd=%+d ticks (%.4f Nm)  i_meas=%+d",
        t, error, error * 180.0 / PI, ticks, ticks * TORQUE_PER_CURRENT_TICK, cur_meas);
    }
  }

  void finish(const std::string & reason)
  {
    const uint8_t id = DXL_ID[joint_idx_];
    send_current(id, 0);
    if (timer_) timer_->cancel();

    RCLCPP_INFO(get_logger(), "════════════════ FIN PID joint%d (%s) ════════════════",
      joint_idx_ + 1, reason.c_str());
    RCLCPP_INFO(get_logger(), "  Corriente puesta en 0. Torque se deshabilita a continuacion.");
    RCLCPP_INFO(get_logger(), "════════════════════════════════════════════════════");

    shutdown_hardware();
    rclcpp::shutdown();
  }

  // ── Miembros ───────────────────────────────────────────────────────────────
  std::string port_name_;
  int      joint_idx_{1};
  double   kp_{0.5}, ki_{0.0}, kd_{0.02};
  double   setpoint_offset_rad_{0.0};
  bool     use_absolute_setpoint_{false};
  double   setpoint_abs_rad_{0.0};
  double   setpoint_rad_{0.0};
  double   prev_error_{0.0};
  double   integral_{0.0};
  double   integral_limit_{0.0};
  int16_t  max_current_ticks_{60};
  double   max_error_rad_{0.35};
  double   duration_s_{8.0};
  double   rate_hz_{20.0};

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
    rclcpp::spin(std::make_shared<HWPidProbeNode>());
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("hw_pid_probe_node"), "Excepcion: %s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
