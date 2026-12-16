#ifndef PROXIMA_SWERVE_HARDWARE__MAB_SYSTEM_HPP_
#define PROXIMA_SWERVE_HARDWARE__MAB_SYSTEM_HPP_

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp_lifecycle/state.hpp"

// Typy z candlelib są tylko deklarowane, żeby nagłówki MAB nie wyciekały poza ten pakiet.
// Pełne definicje są dołączane w mab_system.cpp.
namespace mab
{
class Candle;
class MD;
}  // namespace mab

namespace proxima_swerve_hardware
{

/// Który interfejs komend ma joint, a więc w jakim trybie pracuje napęd MD.
enum class CommandMode : std::uint8_t {
  kPosition,  // command_interface "position" -> MdMode_E::POSITION_PID (np. MD20, skręt)
  kVelocity,  // command_interface "velocity" -> MdMode_E::VELOCITY_PID (np. MD80, koło)
};

/// Jeden joint z <ros2_control> = jeden napęd MD na magistrali CAN.
struct MabJoint
{
  std::string name;
  std::uint16_t can_id = 0;
  double direction = 1.0;  // +1 lub -1: odwrócenie kierunku napęd <-> joint
  CommandMode mode = CommandMode::kPosition;

  std::unique_ptr<mab::MD> md;

  // Handle tworzone przez framework (z URDF), pobierane raz w on_configure().
  hardware_interface::StateInterface::SharedPtr position_state;
  hardware_interface::StateInterface::SharedPtr velocity_state;
  hardware_interface::CommandInterface::SharedPtr command;

  double last_position = 0.0;  // ostatni poprawny odczyt [rad], układ jointa
  double last_velocity = 0.0;  // ostatni poprawny odczyt [rad/s], układ jointa

  int failed_reads = 0;   // kolejne cykle bez odpowiedzi na odczyt
  int failed_writes = 0;  // kolejne cykle bez potwierdzenia zapisu
};

/// ros2_control SystemInterface dla napędów MAB (MD20/MD80/...) podłączonych przez jeden
/// CANdle (USB, jedna magistrala CAN FD). Liczba napędów = liczba jointów w <ros2_control>.
class MabSystem : public hardware_interface::SystemInterface
{
public:
  MabSystem();
  ~MabSystem() override;

  MabSystem(const MabSystem &) = delete;
  MabSystem & operator=(const MabSystem &) = delete;
  MabSystem(MabSystem &&) = delete;
  MabSystem & operator=(MabSystem &&) = delete;

  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareComponentInterfaceParams & params) override;

  hardware_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn on_cleanup(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn on_shutdown(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn on_error(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::return_type read(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

  hardware_interface::return_type write(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  /// Jedna ramka CAN: odczyt pozycji i prędkości napędu, zapis do state interfaces.
  bool read_joint(MabJoint & joint);

  /// Jedna ramka CAN: zapis celu (pozycja lub prędkość) do napędu. `value` w układzie jointa.
  bool send_command(MabJoint & joint, double value);

  /// Liczy kolejne nieudane transfery. Zwraca false, gdy trzeba zgłosić błąd do ros2_control.
  bool track_transfer(MabJoint & joint, bool ok, int & failed_counter, const char * what);

  /// Zatrzymuje koła (cel 0 rad/s) i wyłącza wszystkie napędy. Bezpieczne przy braku połączenia.
  void stop_and_disable_all();

  /// Zwalnia obiekty MD i CANdle (zamyka USB).
  void release_hardware();

  std::vector<MabJoint> joints_;
  std::unique_ptr<mab::Candle> candle_;

  std::string candle_serial_;       // numer seryjny CANdle; pusty = pierwszy znaleziony
  std::uint8_t datarate_mbps_ = 2;  // 1, 2, 5 lub 8 [Mbps]
};

}  // namespace proxima_swerve_hardware

#endif  // PROXIMA_SWERVE_HARDWARE__MAB_SYSTEM_HPP_
