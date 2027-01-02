#include "openarm_srf/hardware/openarm_hardware.hpp"

#include <linux/can.h>
#include <linux/can/error.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstring>
#include <openarm/damiao_motor/dm_motor_control.hpp>
#include <optional>
#include <stdexcept>
#include <utility>

namespace openarm_srf {

namespace dm = openarm::damiao_motor;
using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;

namespace {
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
constexpr auto kSilent = 50ms;
constexpr auto kAsk = 5ms;             // a motor speaks only when it is spoken to
constexpr auto kAskSilent = 100ms;     // so that nothing piles up in front of an order to let go
constexpr auto kRetry = 1s;
constexpr auto kForeign = 1s;
constexpr double kFingerRatio = -1.0472 / 0.044;  // rad of the motor for each m of a finger that slides
constexpr auto kEnabled = static_cast<std::uint8_t>(dm::MotorError::ENABLED);
constexpr std::array<dm::MotorType, 8> kTypes{dm::MotorType::DM8009, dm::MotorType::DM8009, dm::MotorType::DM4340, dm::MotorType::DM4340,
                                              dm::MotorType::DM4310, dm::MotorType::DM4310, dm::MotorType::DM4310, dm::MotorType::DM4310};
}  // namespace

struct OpenArmHardware::Axis {
  std::size_t joint;
  dm::Motor motor;
  double kp, kd, ratio;       // ratio: rad of the motor for each rad (m) of the joint
  double at = 0.0;            // rad of the motor
  JointState now{};
  std::uint8_t code = 0;      // what the motor says of itself: off, on, or a fault
  Clock::time_point heard{};  // the last answer. 0: none since the interface was opened
  Clock::time_point asked{}, blank_until{};
  bool limp = false;          // send_joint_torque() took its torque
  std::optional<double> start{};  // rad of the motor: it was switched on, but the queue had no room for the target behind it

  [[nodiscard]] bool answers(Clock::time_point now) const { return heard != Clock::time_point{} && now - heard < kSilent; }
  [[nodiscard]] std::string trouble(Clock::time_point now) const { return !answers(now) ? "no answer" : code >= dm::MOTOR_ERROR_THRESHOLD ? dm::motor_error_to_string(code) : ""; }
};

struct OpenArmHardware::Bus {
  std::string name;
  int socket = -1;
  std::vector<Axis> axes{};
  std::string trouble = "not opened";
  Clock::time_point tried{}, foreign{};
  bool off = false;  // the adapter left the bus after too many errors

  [[nodiscard]] bool foreign_now(Clock::time_point now) const { return foreign != Clock::time_point{} && now - foreign < kForeign; }
  [[nodiscard]] bool usable(const Axis& axis, Clock::time_point now) const { return axis.answers(now) && axis.code < dm::MOTOR_ERROR_THRESHOLD && now >= axis.blank_until && !foreign_now(now); }

  enum class Said { Yes, Full, Gone };  // Full: the queue had no room, nothing was sent. Gone: the interface (errno)
  Said write(Axis& axis, const dm::CANPacket& packet, bool fd) {
    axis.asked = Clock::now();
    canfd_frame frame{};  // can_frame has its fields at the same places
    frame.can_id = packet.send_can_id, frame.len = static_cast<std::uint8_t>(packet.data.size()), frame.flags = fd ? CANFD_BRS : 0;
    std::copy(packet.data.begin(), packet.data.end(), frame.data);
    if (::write(socket, &frame, fd ? CANFD_MTU : CAN_MTU) >= 0) return Said::Yes;
    return errno == EAGAIN || errno == ENOBUFS ? Said::Full : Said::Gone;
  }
};

int open_can(const std::string& interface, bool fd) {
  const auto fail = [&interface](const std::string& why) { throw std::runtime_error(interface + ": " + why); };
  const int socket = ::socket(PF_CAN, SOCK_RAW | SOCK_NONBLOCK | SOCK_CLOEXEC, CAN_RAW);
  if (socket < 0) fail(std::strerror(errno));
  struct Closer {
    int socket;
    bool keep = false;
    ~Closer() { if (!keep) ::close(socket); }
  } closer{socket};
  ifreq request{};
  interface.copy(request.ifr_name, IFNAMSIZ - 1);
  if (interface.size() >= IFNAMSIZ || ::ioctl(socket, SIOCGIFINDEX, &request) < 0) fail("there is no such interface. Is the CAN adapter plugged in?");
  sockaddr_can address{};
  address.can_family = AF_CAN, address.can_ifindex = request.ifr_ifindex;
  if (::ioctl(socket, SIOCGIFFLAGS, &request) < 0 || (request.ifr_flags & IFF_UP) == 0) fail("is down. sudo ip link set " + interface + " txqueuelen 1000 up type can bitrate 1000000" + (fd ? " dbitrate 5000000 fd on" : "") + " restart-ms 100");
  if (::ioctl(socket, SIOCGIFMTU, &request) < 0 || (fd && request.ifr_mtu != static_cast<int>(CANFD_MTU))) fail("is up without CAN FD (fd on)");
  const int on = 1;
  if (fd && ::setsockopt(socket, SOL_CAN_RAW, CAN_RAW_FD_FRAMES, &on, sizeof on) < 0) fail(std::strerror(errno));
  const can_err_mask_t errors = CAN_ERR_BUSOFF | CAN_ERR_RESTARTED;
  if (::setsockopt(socket, SOL_CAN_RAW, CAN_RAW_ERR_FILTER, &errors, sizeof errors) < 0) fail(std::strerror(errno));
  if (::bind(socket, reinterpret_cast<const sockaddr*>(&address), sizeof address) < 0) fail(std::strerror(errno));
  closer.keep = true;
  return socket;
}

OpenArmHardware::OpenArmHardware(std::vector<Joint> joints, CanOptions options, std::function<int(const std::string&, bool)> open)
    : OpenArmBaseHardware(std::move(joints)), options_(std::move(options)), open_(std::move(open)) {
  for (std::size_t i = 0; i < this->joints().size(); ++i) {
    const auto& joint = this->joints()[i];
    const auto& interface = joint.name.starts_with("openarm_left_") ? options_.left : options_.right;
    const int id = joint.gripper ? 8 : joint.name.back() - '0';  // joint1 … joint7
    if (id < 1 || id > 8) throw std::invalid_argument("openarm: no motor for " + joint.name);
    auto bus = std::find_if(buses_.begin(), buses_.end(), [&](const auto& one) { return one->name == interface; });
    if (bus == buses_.end()) bus = buses_.insert(buses_.end(), std::make_unique<Bus>(Bus{.name = interface}));
    const auto place = static_cast<std::size_t>(id - 1);
    if (std::any_of((*bus)->axes.begin(), (*bus)->axes.end(), [&](const Axis& axis) { return axis.motor.get_send_can_id() == static_cast<std::uint32_t>(id); })) throw std::invalid_argument("openarm: both arms are on " + interface);
    (*bus)->axes.push_back({i, dm::Motor(kTypes[place], static_cast<std::uint32_t>(id), static_cast<std::uint32_t>(0x10 + id)), joint.gripper ? options_.gripper_kp : options_.kp[place],
                            joint.gripper ? options_.gripper_kd : options_.kd[place], joint.slides ? kFingerRatio : 1.0});
  }
}

OpenArmHardware::~OpenArmHardware() { stop(); }

std::string OpenArmHardware::activate() { return options_.torque ? OpenArmBaseHardware::activate() : "read only (CanOptions::torque is off)"; }

void OpenArmHardware::start() {
  connect();
  if (!thread_.joinable()) thread_ = std::jthread([this](const std::stop_token& stop) { run(stop); });
}

void OpenArmHardware::stop() {
  disconnect();
  thread_ = {};  // stops and joins
  close_sockets();
}

void OpenArmHardware::connect() {
  std::lock_guard<std::mutex> lock(bus_mutex_);
  wanted_ = true, leaving_ = false;
  for (auto& bus : buses_) bus->tried = {};
}

void OpenArmHardware::disconnect() {
  const auto on = [this] {  // is a motor still on?
    const auto now = Clock::now();
    return std::any_of(buses_.begin(), buses_.end(), [&](const auto& bus) { return std::any_of(bus->axes.begin(), bus->axes.end(), [&](const Axis& axis) { return axis.answers(now) && axis.code == kEnabled; }); });
  };
  std::unique_lock<std::mutex> lock(bus_mutex_);
  if (!wanted_) return;
  wanted_ = false, leaving_ = gave_torque_;
  if (leaving_) {
    for (auto& bus : buses_)
      for (auto& axis : bus->axes)
        if (bus->socket >= 0) bus->write(axis, dm::CanPacketEncoder::create_disable_command(axis.motor), options_.fd);
    for (int i = 0; i < 60 && thread_.joinable() && (i < 4 || on()); ++i) {  // run() says it again to a motor that did not take it
      lock.unlock();
      std::this_thread::sleep_for(kAsk);
      lock.lock();
    }
  }
  const auto now = Clock::now();
  for (auto& bus : buses_) {
    std::string unknown;
    for (const auto& axis : bus->axes)
      if (axis.code == kEnabled || (gave_torque_ && !axis.answers(now))) unknown += (unknown.empty() ? "" : ", ") + joints()[axis.joint].name;
    close(*bus, bus->name + ": disconnected" + (unknown.empty() ? "" : ". These did not say that they let go, and may still hold: " + unknown));
  }
  lock.unlock();
  close_sockets();
}

// Not under the lock: the kernel may take its time for this while an adapter is plugged in or out, and an E-STOP would wait for it
void OpenArmHardware::close_sockets() {
  std::vector<int> sockets;
  {
    std::lock_guard<std::mutex> lock(bus_mutex_);
    sockets.swap(closing_);
  }
  for (const int socket : sockets) ::close(socket);
}

void OpenArmHardware::close(Bus& bus, std::string why) {
  if (bus.socket >= 0) closing_.push_back(bus.socket);
  bus.socket = -1, bus.trouble = std::move(why), bus.off = false;
  for (auto& axis : bus.axes) axis.heard = {}, axis.code = 0, axis.start.reset();
}

void OpenArmHardware::receive(Bus& bus) {
  for (int i = 0; i < 64; ++i) {
    canfd_frame frame{};
    const auto size = ::read(bus.socket, &frame, sizeof frame);
    if (size < 0 && (errno == EAGAIN || errno == EINTR)) return;
    if (size <= 0) return close(bus, bus.name + ": " + (size == 0 ? "closed" : std::strerror(errno)));
    const auto now = Clock::now();
    if ((frame.can_id & CAN_ERR_FLAG) != 0) {
      if ((frame.can_id & CAN_ERR_BUSOFF) != 0) bus.off = true;
      if ((frame.can_id & CAN_ERR_RESTARTED) != 0) bus.off = false;
      continue;
    }
    if (frame.can_id < 0x400 && (frame.can_id & 0xFF) >= 1 && (frame.can_id & 0xFF) <= 8) bus.foreign = now;  // an order to a motor, in any of its modes, that is not ours (the kernel does not give us our own)
    const auto axis = std::find_if(bus.axes.begin(), bus.axes.end(), [&](const Axis& one) { return one.motor.get_recv_can_id() == frame.can_id; });
    if (axis == bus.axes.end() || frame.len < 8) continue;
    if ((frame.data[0] & 0x0F) != (axis->motor.get_send_can_id() & 0x0F)) continue;  // not of this motor
    if (frame.data[1] == 0) continue;  // an answer about a register (0x33, 0x55, 0xAA). A pose within 0.1 rad of -12.5 rad looks the same; no joint goes there
    bus.off = false;
    const auto told = dm::CanPacketDecoder::parse_motor_state_data(axis->motor, {frame.data, frame.data + 8});
    if ((axis->code == kEnabled) != (told.error_code == kEnabled)) axis->blank_until = now + kSilent;  // it went off, or on: its target walked on meanwhile. As if silent, so that it starts again at the place the motor has
    axis->heard = now, axis->code = told.error_code, axis->at = told.position;
    axis->now = {told.position / axis->ratio, told.velocity / axis->ratio, told.torque * axis->ratio};
  }
}

void OpenArmHardware::run(const std::stop_token& stop) {
  while (!stop.stop_requested()) {
    std::vector<pollfd> sockets;
    {
      std::lock_guard<std::mutex> lock(bus_mutex_);
      for (const auto& bus : buses_) sockets.push_back({bus->socket, POLLIN, 0});
    }
    ::poll(sockets.data(), sockets.size(), 2);
    close_sockets();
    for (auto& bus : buses_) {  // only this thread opens
      {
        std::lock_guard<std::mutex> lock(bus_mutex_);
        const auto now = Clock::now();
        if (bus->socket >= 0 || !wanted_ || (bus->tried != Clock::time_point{} && now - bus->tried < kRetry)) continue;
        bus->tried = now;
      }
      int socket = -1;
      std::string why;
      try {
        socket = open_(bus->name, options_.fd);  // not under the lock, as close_sockets()
      } catch (const std::exception& error) {
        why = error.what();
      }
      std::lock_guard<std::mutex> lock(bus_mutex_);
      if (!wanted_ && socket >= 0) closing_.push_back(socket);
      else if (wanted_) bus->socket = socket, bus->trouble = why;
    }
    std::lock_guard<std::mutex> lock(bus_mutex_);
    const auto now = Clock::now();
    for (auto& bus : buses_) {
      if (bus->socket >= 0) receive(*bus);
      for (auto& axis : bus->axes) {
        if (bus->socket < 0) break;
        const bool off = let_go_ || leaving_ || axis.limp;
        if (axis.start && !off) {
          const auto said = bus->write(axis, dm::CanPacketEncoder::create_mit_control_command(axis.motor, {axis.kp, axis.kd, *axis.start, 0.0, 0.0}), options_.fd);
          if (said == Bus::Said::Yes) axis.start.reset();
          else if (said == Bus::Said::Gone) close(*bus, bus->name + ": " + std::strerror(errno));
          continue;
        }
        if (now - axis.asked < (axis.answers(now) ? kAsk : kAskSilent)) continue;
        if (bus->write(axis, off && axis.code == kEnabled ? dm::CanPacketEncoder::create_disable_command(axis.motor) : dm::CanPacketEncoder::create_refresh_command(axis.motor), options_.fd) == Bus::Said::Gone) close(*bus, bus->name + ": " + std::strerror(errno));
      }
    }
  }
}

bool OpenArmHardware::is_connected() const {
  std::lock_guard<std::mutex> lock(bus_mutex_);
  const auto now = Clock::now();
  return std::any_of(buses_.begin(), buses_.end(), [&](const auto& bus) { return std::any_of(bus->axes.begin(), bus->axes.end(), [&](const Axis& axis) { return axis.answers(now); }); });
}

std::vector<JointState> OpenArmHardware::state() const {
  std::vector<JointState> out(joints().size());
  std::lock_guard<std::mutex> lock(bus_mutex_);
  const auto now = Clock::now();
  for (const auto& bus : buses_)
    for (const auto& axis : bus->axes)
      if (bus->usable(axis, now)) out[axis.joint] = axis.now;
  return out;
}

std::string OpenArmHardware::trouble() const {
  std::string out = OpenArmBaseHardware::trouble();
  const bool active = is_active();  // not under bus_mutex_: write() takes the two the other way round
  const auto add = [&out](const std::string& text) { out += (out.empty() ? "" : "; ") + text; };
  std::lock_guard<std::mutex> lock(bus_mutex_);
  const auto now = Clock::now();
  for (const auto& bus : buses_) {
    if (bus->socket < 0) {
      add(bus->trouble);
      continue;
    }
    if (bus->off) add(bus->name + ": the adapter left the bus after errors (bus-off), an order to let go does not reach the arm. Without restart-ms it stays so until the interface is set down and up");
    if (bus->foreign_now(now)) add(bus->name + ": another program commands the motors");
    if (std::none_of(bus->axes.begin(), bus->axes.end(), [&](const Axis& axis) { return axis.answers(now); })) {
      add(bus->name + ": no motor answers. Is the arm switched on?");
      continue;
    }
    for (const auto& axis : bus->axes) {
      if (const auto why = axis.trouble(now); !why.empty()) add(joints()[axis.joint].name + ": " + why);
      else if (axis.code == kEnabled && !active) add(joints()[axis.joint].name + ": its motor is on, though the arms are not active. An E-STOP with level 0 lets it go (the arm falls)");
    }
  }
  return out;
}

std::string OpenArmHardware::trouble(std::size_t joint) const {
  {
    std::lock_guard<std::mutex> lock(bus_mutex_);
    const auto now = Clock::now();
    for (const auto& bus : buses_)
      for (const auto& axis : bus->axes)
        if (axis.joint == joint)
          if (const auto why = axis.trouble(now); !why.empty()) return why;
  }
  return OpenArmBaseHardware::trouble(joint);
}

void OpenArmHardware::send(const std::vector<double>& target) {
  std::lock_guard<std::mutex> lock(bus_mutex_);
  if (!options_.torque || let_go_ || leaving_) return;
  const auto now = Clock::now();
  for (auto& bus : buses_) {
    for (auto& axis : bus->axes) {
      if (bus->socket < 0) break;
      if (axis.limp || axis.joint >= target.size() || !std::isfinite(target[axis.joint]) || !bus->usable(axis, now)) continue;  // a NaN would be packed as -12.5 rad
      using Said = Bus::Said;
      const auto tell = [&](double at) { return bus->write(axis, dm::CanPacketEncoder::create_mit_control_command(axis.motor, {axis.kp, axis.kd, at, 0.0, 0.0}), options_.fd); };
      auto said = Said::Yes;
      gave_torque_ = true;
      if (axis.code == kEnabled) said = tell(target[axis.joint] * axis.ratio);
      else {  // The mode in which it listens to these targets, and the target before and after it goes on, so that it can never start with one from earlier. No room in the queue: not on yet, the next cycle tries again
        const double at = axis.at;
        said = bus->write(axis, dm::CanPacketEncoder::create_set_control_mode_command(axis.motor, dm::ControlMode::MIT), options_.fd);
        if (said == Said::Yes) said = tell(at);
        if (said == Said::Yes) said = bus->write(axis, dm::CanPacketEncoder::create_enable_command(axis.motor), options_.fd);
        if (said == Said::Yes && (said = tell(at)) == Said::Full) axis.start = at;  // run() says it as soon as there is room
      }
      if (said == Said::Gone) close(*bus, bus->name + ": " + std::strerror(errno));
    }
  }
}

void OpenArmHardware::send_torque(bool enabled) {
  std::lock_guard<std::mutex> lock(bus_mutex_);
  let_go_ = !enabled;  // on: with the next target, which is the place where each is
  if (enabled) {
    for (auto& bus : buses_)
      for (auto& axis : bus->axes) axis.limp = false;
    return;
  }
  for (auto& bus : buses_)
    for (auto& axis : bus->axes) let_go(*bus, axis);
}

void OpenArmHardware::send_joint_torque(std::size_t joint, bool enabled) {
  std::lock_guard<std::mutex> lock(bus_mutex_);
  for (auto& bus : buses_) {
    for (auto& axis : bus->axes) {
      if (axis.joint != joint) continue;
      axis.limp = !enabled;
      if (!enabled) let_go(*bus, axis);
    }
  }
}

void OpenArmHardware::let_go(Bus& bus, Axis& axis) {
  axis.start.reset();
  if (bus.socket >= 0) bus.write(axis, dm::CanPacketEncoder::create_disable_command(axis.motor), options_.fd);
}

}  // namespace openarm_srf
