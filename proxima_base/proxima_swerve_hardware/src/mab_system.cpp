#include "proxima_swerve_hardware/mab_system.hpp"

#include <cmath>
#include <exception>
#include <optional>
#include <set>
#include <string>
#include <tuple>
#include <utility>

#include "MD.hpp"
#include "USB.hpp"
#include "candle.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "mab_types.hpp"

namespace proxima_swerve_hardware
{

namespace
{

/// Po tylu kolejnych cyklach bez odpowiedzi napędu read()/write() zwraca ERROR.
constexpr int kMaxFailedCycles = 10;

/// Najwyższy 11-bitowy identyfikator CAN.
constexpr long kMaxCanId = 0x7FF;

std::optional<std::uint8_t> parse_datarate(const std::string & text)
{
  if (text == "1M") {
    return 1;
  }
  if (text == "2M") {
    return 2;
  }
  if (text == "5M") {
    return 5;
  }
  if (text == "8M") {
    return 8;
  }
  return std::nullopt;
}

/// Całe `text` musi być liczbą całkowitą (dziesiętnie), inaczej std::nullopt.
std::optional<long> parse_integer(const std::string & text)
{
  try {
    std::size_t consumed = 0;
    const long value = std::stol(text, &consumed, 10);
    if (consumed != text.size()) {
      return std::nullopt;
    }
    return value;
  } catch (const std::exception &) {
    return std::nullopt;
  }
}

const char * mode_name(CommandMode mode)
{
  return mode == CommandMode::kPosition ? hardware_interface::HW_IF_POSITION
                                        : hardware_interface::HW_IF_VELOCITY;
}

}  // namespace

MabSystem::MabSystem() = default;

MabSystem::~MabSystem()
{
  // Ostatnia linia obrony: gdyby proces kończył się bez przejścia przez lifecycle.
  stop_and_disable_all();
  release_hardware();
}

// ---------------------------------------------------------------------------------------------
// on_init: tylko walidacja opisu z URDF. Bez dotykania sprzętu.
// ---------------------------------------------------------------------------------------------
hardware_interface::CallbackReturn MabSystem::on_init(
  const hardware_interface::HardwareComponentInterfaceParams & params)
{
  if (
    hardware_interface::SystemInterface::on_init(params) !=
    hardware_interface::CallbackReturn::SUCCESS) {
    return hardware_interface::CallbackReturn::ERROR;
  }

  const auto & hw_params = info_.hardware_parameters;

  const auto datarate_it = hw_params.find("can_datarate");
  const std::string datarate_text = datarate_it != hw_params.end() ? datarate_it->second : "2M";
  const auto datarate = parse_datarate(datarate_text);
  if (!datarate) {
    RCLCPP_FATAL(
      get_logger(), "Invalid can_datarate '%s'. Allowed values: 1M, 2M, 5M, 8M.",
      datarate_text.c_str());
    return hardware_interface::CallbackReturn::ERROR;
  }
  datarate_mbps_ = *datarate;

  const auto serial_it = hw_params.find("candle_serial");
  candle_serial_ = serial_it != hw_params.end() ? serial_it->second : "";

  if (info_.joints.empty()) {
    RCLCPP_FATAL(get_logger(), "No joints in <ros2_control>. Nothing to drive.");
    return hardware_interface::CallbackReturn::ERROR;
  }

  const std::set<std::string> expected_states = {
    hardware_interface::HW_IF_POSITION, hardware_interface::HW_IF_VELOCITY};
  std::set<std::uint16_t> used_can_ids;

  joints_.clear();
  joints_.reserve(info_.joints.size());

  for (const auto & joint_info : info_.joints) {
    MabJoint joint;
    joint.name = joint_info.name;

    // Dokładnie jeden command interface: position albo velocity.
    if (joint_info.command_interfaces.size() != 1) {
      RCLCPP_FATAL(
        get_logger(), "Joint '%s' has %zu command interfaces, exactly 1 expected.",
        joint.name.c_str(), joint_info.command_interfaces.size());
      return hardware_interface::CallbackReturn::ERROR;
    }
    const std::string & command_name = joint_info.command_interfaces[0].name;
    if (command_name == hardware_interface::HW_IF_POSITION) {
      joint.mode = CommandMode::kPosition;
    } else if (command_name == hardware_interface::HW_IF_VELOCITY) {
      joint.mode = CommandMode::kVelocity;
    } else {
      RCLCPP_FATAL(
        get_logger(), "Joint '%s' has command interface '%s'. Expected 'position' or 'velocity'.",
        joint.name.c_str(), command_name.c_str());
      return hardware_interface::CallbackReturn::ERROR;
    }

    // State interfaces: dokładnie position + velocity (kolejność dowolna).
    std::set<std::string> states;
    for (const auto & state : joint_info.state_interfaces) {
      states.insert(state.name);
    }
    if (joint_info.state_interfaces.size() != expected_states.size() || states != expected_states) {
      RCLCPP_FATAL(
        get_logger(),
        "Joint '%s' must have exactly the state interfaces 'position' and 'velocity'.",
        joint.name.c_str());
      return hardware_interface::CallbackReturn::ERROR;
    }

    // can_id: wymagany, liczba dziesiętna, unikalny.
    const auto can_id_it = joint_info.parameters.find("can_id");
    if (can_id_it == joint_info.parameters.end()) {
      RCLCPP_FATAL(get_logger(), "Joint '%s' has no 'can_id' parameter.", joint.name.c_str());
      return hardware_interface::CallbackReturn::ERROR;
    }
    const auto can_id = parse_integer(can_id_it->second);
    if (!can_id || *can_id < 1 || *can_id > kMaxCanId) {
      RCLCPP_FATAL(
        get_logger(), "Joint '%s': invalid can_id '%s' (decimal 1-%ld expected).",
        joint.name.c_str(), can_id_it->second.c_str(), kMaxCanId);
      return hardware_interface::CallbackReturn::ERROR;
    }
    joint.can_id = static_cast<std::uint16_t>(*can_id);
    if (!used_can_ids.insert(joint.can_id).second) {
      RCLCPP_FATAL(
        get_logger(), "Joint '%s': can_id %u is already used by another joint.", joint.name.c_str(),
        joint.can_id);
      return hardware_interface::CallbackReturn::ERROR;
    }

    // direction: opcjonalny, +1 albo -1.
    const auto direction_it = joint_info.parameters.find("direction");
    if (direction_it != joint_info.parameters.end()) {
      const auto direction = parse_integer(direction_it->second);
      if (!direction || (*direction != 1 && *direction != -1)) {
        RCLCPP_FATAL(
          get_logger(), "Joint '%s': invalid direction '%s' (1 or -1 expected).",
          joint.name.c_str(), direction_it->second.c_str());
        return hardware_interface::CallbackReturn::ERROR;
      }
      joint.direction = static_cast<double>(*direction);
    }

    RCLCPP_INFO(
      get_logger(), "Joint '%s': MD can_id=%u, command=%s, direction=%+.0f", joint.name.c_str(),
      joint.can_id, mode_name(joint.mode), joint.direction);
    joints_.push_back(std::move(joint));
  }

  RCLCPP_INFO(
    get_logger(), "%zu MD drives, CAN datarate %uM, CANdle serial '%s' (empty = first found).",
    joints_.size(), datarate_mbps_, candle_serial_.c_str());
  return hardware_interface::CallbackReturn::SUCCESS;
}

// ---------------------------------------------------------------------------------------------
// on_configure: handle interfejsów + połączenie z CANdle i każdym MD. Napędy pozostają wyłączone.
// ---------------------------------------------------------------------------------------------
hardware_interface::CallbackReturn MabSystem::on_configure(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  // Handle istnieją dopiero po eksporcie interfejsów, który framework robi po on_init().
  for (auto & joint : joints_) {
    joint.position_state =
      get_state_interface_handle(joint.name + "/" + hardware_interface::HW_IF_POSITION);
    joint.velocity_state =
      get_state_interface_handle(joint.name + "/" + hardware_interface::HW_IF_VELOCITY);
    joint.command = get_command_interface_handle(joint.name + "/" + mode_name(joint.mode));
  }

  try {
    auto bus =
      std::make_unique<mab::USB>(mab::Candle::CANDLE_VID, mab::Candle::CANDLE_PID, candle_serial_);
    if (bus->connect() != mab::I_CommunicationInterface::Error_t::OK) {
      RCLCPP_ERROR(
        get_logger(),
        "CANdle not found on USB (candle_serial='%s'). Check the cable and "
        "`candletool candle discover`.",
        candle_serial_.c_str());
      return hardware_interface::CallbackReturn::ERROR;
    }
    candle_ = std::make_unique<mab::Candle>(
      static_cast<mab::CANdleDatarate_E>(datarate_mbps_), std::move(bus));
    if (candle_->init() != mab::candleTypes::Error_t::OK) {
      RCLCPP_ERROR(get_logger(), "CANdle initialization failed (datarate %uM).", datarate_mbps_);
      release_hardware();
      return hardware_interface::CallbackReturn::ERROR;
    }
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_logger(), "CANdle error: %s", e.what());
    release_hardware();
    return hardware_interface::CallbackReturn::ERROR;
  }

  for (auto & joint : joints_) {
    joint.md = std::make_unique<mab::MD>(joint.can_id, candle_.get());
    if (joint.md->init() != mab::MD::Error_t::OK) {
      RCLCPP_ERROR(
        get_logger(),
        "MD id %u (%s) does not respond. Check the CAN ID in "
        "proxima_description/config/swerve_modules.yaml, `candletool md discover` and the drive "
        "datarate (%uM).",
        joint.can_id, joint.name.c_str(), datarate_mbps_);
      release_hardware();
      return hardware_interface::CallbackReturn::ERROR;
    }
    if (!read_joint(joint)) {
      RCLCPP_ERROR(
        get_logger(), "MD id %u (%s): reading position/velocity failed.", joint.can_id,
        joint.name.c_str());
      release_hardware();
      return hardware_interface::CallbackReturn::ERROR;
    }
    joint.failed_reads = 0;
    joint.failed_writes = 0;
    RCLCPP_INFO(
      get_logger(), "MD id %u (%s) OK: position=%.3f rad, velocity=%.3f rad/s", joint.can_id,
      joint.name.c_str(), joint.last_position, joint.last_velocity);
  }

  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn MabSystem::on_cleanup(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  release_hardware();
  return hardware_interface::CallbackReturn::SUCCESS;
}

// ---------------------------------------------------------------------------------------------
// on_activate: komenda startowa = stan bieżący, tryb ruchu, cel, enable.
// ---------------------------------------------------------------------------------------------
hardware_interface::CallbackReturn MabSystem::on_activate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  for (auto & joint : joints_) {
    if (!read_joint(joint)) {
      RCLCPP_ERROR(
        get_logger(), "MD id %u (%s): reading state before enable failed.", joint.can_id,
        joint.name.c_str());
      stop_and_disable_all();
      return hardware_interface::CallbackReturn::ERROR;
    }

    // Skręt trzyma aktualną pozycję, koło stoi. Dzięki temu po enable nic nie skacze,
    // a kontroler, który jeszcze nic nie wysłał, zostawia tę bezpieczną komendę.
    const double start_command = joint.mode == CommandMode::kPosition ? joint.last_position : 0.0;
    std::ignore = set_command(joint.command, start_command, true);

    // Tryb ruchu resetuje się przy każdym disable / timeoucie watchdoga, więc ustawiamy go tu.
    const auto md_mode = joint.mode == CommandMode::kPosition ? mab::MdMode_E::POSITION_PID
                                                              : mab::MdMode_E::VELOCITY_PID;
    if (
      joint.md->setMotionMode(md_mode) != mab::MD::Error_t::OK ||
      !send_command(joint, start_command) || joint.md->enable() != mab::MD::Error_t::OK) {
      RCLCPP_ERROR(
        get_logger(), "MD id %u (%s): enabling failed.", joint.can_id, joint.name.c_str());
      stop_and_disable_all();
      return hardware_interface::CallbackReturn::ERROR;
    }
    joint.failed_reads = 0;
    joint.failed_writes = 0;
    RCLCPP_INFO(
      get_logger(), "MD id %u (%s) enabled, %s mode, start command %.3f", joint.can_id,
      joint.name.c_str(), mode_name(joint.mode), start_command);
  }
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn MabSystem::on_deactivate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  stop_and_disable_all();
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn MabSystem::on_shutdown(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  stop_and_disable_all();
  release_hardware();
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn MabSystem::on_error(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  RCLCPP_ERROR(get_logger(), "Error state: disabling all drives and closing CANdle.");
  stop_and_disable_all();
  release_hardware();
  // SUCCESS = przejście do 'unconfigured', komponent można skonfigurować ponownie.
  return hardware_interface::CallbackReturn::SUCCESS;
}

// ---------------------------------------------------------------------------------------------
// read / write: wywoływane przez controller_manager co cykl (update_rate).
// ---------------------------------------------------------------------------------------------
hardware_interface::return_type MabSystem::read(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  for (auto & joint : joints_) {
    if (!track_transfer(joint, read_joint(joint), joint.failed_reads, "read")) {
      return hardware_interface::return_type::ERROR;
    }
  }
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type MabSystem::write(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  for (auto & joint : joints_) {
    double command = 0.0;
    // false = nie czekaj na blokadę handle'a (czas rzeczywisty). NaN = brak komendy.
    if (!get_command(joint.command, command, false) || !std::isfinite(command)) {
      continue;
    }
    if (!track_transfer(joint, send_command(joint, command), joint.failed_writes, "write")) {
      return hardware_interface::return_type::ERROR;
    }
  }
  return hardware_interface::return_type::OK;
}

// ---------------------------------------------------------------------------------------------
// Pomocnicze
// ---------------------------------------------------------------------------------------------
bool MabSystem::read_joint(MabJoint & joint)
{
  auto & regs = joint.md->m_mdRegisters;
  // Oba rejestry w jednej ramce CAN.
  if (
    joint.md->readRegisters(regs.mainEncoderPosition, regs.mainEncoderVelocity) !=
    mab::MD::Error_t::OK) {
    return false;
  }
  joint.last_position = joint.direction * static_cast<double>(regs.mainEncoderPosition.value);
  joint.last_velocity = joint.direction * static_cast<double>(regs.mainEncoderVelocity.value);
  std::ignore = set_state(joint.position_state, joint.last_position, false);
  std::ignore = set_state(joint.velocity_state, joint.last_velocity, false);
  return true;
}

bool MabSystem::send_command(MabJoint & joint, double value)
{
  auto & regs = joint.md->m_mdRegisters;
  const auto drive_value = static_cast<float>(joint.direction * value);
  if (joint.mode == CommandMode::kPosition) {
    regs.targetPosition = drive_value;
    return joint.md->writeRegisters(regs.targetPosition) == mab::MD::Error_t::OK;
  }
  regs.targetVelocity = drive_value;
  return joint.md->writeRegisters(regs.targetVelocity) == mab::MD::Error_t::OK;
}

bool MabSystem::track_transfer(MabJoint & joint, bool ok, int & failed_counter, const char * what)
{
  if (ok) {
    if (failed_counter > 0) {
      RCLCPP_INFO(
        get_logger(), "MD id %u (%s): %s works again after %d failed cycles.", joint.can_id,
        joint.name.c_str(), what, failed_counter);
    }
    failed_counter = 0;
    return true;
  }
  ++failed_counter;
  if (failed_counter == 1) {
    RCLCPP_WARN(
      get_logger(), "MD id %u (%s): %s failed (no answer).", joint.can_id, joint.name.c_str(),
      what);
  }
  if (failed_counter >= kMaxFailedCycles) {
    RCLCPP_ERROR(
      get_logger(), "MD id %u (%s): %s failed %d cycles in a row, reporting error.", joint.can_id,
      joint.name.c_str(), what, failed_counter);
    return false;
  }
  return true;
}

void MabSystem::stop_and_disable_all()
{
  for (auto & joint : joints_) {
    if (!joint.md) {
      continue;
    }
    if (joint.mode == CommandMode::kVelocity) {
      std::ignore = send_command(joint, 0.0);
    }
    if (joint.md->disable() != mab::MD::Error_t::OK) {
      RCLCPP_WARN(
        get_logger(), "MD id %u (%s): disable failed. The drive watchdog will stop it.",
        joint.can_id, joint.name.c_str());
    }
  }
}

void MabSystem::release_hardware()
{
  // Najpierw MD (trzymają wskaźnik na CANdle), potem CANdle (zamyka USB).
  for (auto & joint : joints_) {
    joint.md.reset();
  }
  candle_.reset();
}

}  // namespace proxima_swerve_hardware

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(proxima_swerve_hardware::MabSystem, hardware_interface::SystemInterface)
