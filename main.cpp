#include "stark-sdk.h"
#include "param.h"
#include "drive.h"
#include "grip_guard.h"

#include "dds/Publisher.h"
#include "dds/Subscription.h"
#include <unitree/idl/go2/MotorCmds_.hpp>
#include <unitree/idl/go2/MotorStates_.hpp>
#include <unitree/common/thread/recurrent_thread.hpp>

#include <iostream>
#include <csignal>
#include <chrono>
#include <thread>
#include <algorithm>
#include <cstdlib>
#include <array>
#include <cmath>
#include <atomic>
#include <filesystem>

std::atomic<bool> running(true);
void signal_handler(int) { running = false; }

// Brainco Hand ID
constexpr uint8_t L_id = 0x7e;
constexpr uint8_t R_id = 0x7f;
constexpr uint32_t baudrate = 460800;
// MotorCmd_.mode on a hand's commands asking it to close to rest with its drive off.
constexpr uint8_t kRestMode = 1;
// How long a rest may hold a finger before releasing it wherever it is. Above the time the
// close takes at kRestSpeed, so it releases only a finger that is blocked.
constexpr auto kRestReleaseAfter = std::chrono::seconds(5);

// DDS array order: [thumb, thumb_aux, index, middle, ring, pinky]
const StarkFingerId kFingerIds[6] = {
    STARK_FINGER_ID_THUMB, STARK_FINGER_ID_THUMB_AUX, STARK_FINGER_ID_INDEX,
    STARK_FINGER_ID_MIDDLE, STARK_FINGER_ID_RING, STARK_FINGER_ID_PINKY,
};
const char* const kFingerNames[6] = {"thumb", "thumb_aux", "index", "middle", "ring", "pinky"};

// Fingertip sensors are read every this many loops: each read is one more Modbus transaction on
// the serial line the motor writes and reads share, so it slows the motor loop.
constexpr int kTouchEvery = 2;
constexpr uint8_t kAllFingertips = 0x1F;  // thumb, index, middle, ring, pinky
// The hand's touch protocol says a calibrated fingertip's readings are invalid for this long.
constexpr auto kTouchSettle = std::chrono::seconds(2);
// A requested grip current is re-written only when it moved this much: each write dips the
// finger's current for a few milliseconds.
constexpr int16_t kCurrentStep = 10;

// ------------------ Utility ------------------
std::vector<std::string> getAvailableSerialPorts() {
    std::vector<std::string> ports;
    for (const auto& entry : std::filesystem::directory_iterator("/dev")) {
        std::string path = entry.path().string();

        if (path.rfind("/dev/ttyUSB", 0) == 0) ports.push_back(path);
        if (path.rfind("/dev/ttyHAND", 0) == 0) ports.push_back(path);
        if (path.rfind("/dev/ttyUN", 0) == 0) ports.push_back(path);
    }
    spdlog::info("Available Serial Ports: {}", fmt::join(ports, ", "));
    return ports;
}


// Hand connection struct
struct HandConnection {
    DeviceHandler* handle{nullptr};
    CDeviceInfo* info{nullptr};
    std::string port;
};

// Try connecting a hand on a given port
HandConnection try_connect_hand(const std::string& port, uint8_t slave_id) {
    HandConnection ret;
    ret.port = port;

    DeviceHandler* handle = modbus_open(port.c_str(), baudrate);
    if (!handle) {
        spdlog::warn("Failed to open {} at {} baud", port, baudrate);
        return ret;
    }

    CDeviceInfo* info = stark_get_device_info(handle, slave_id);
    if (!info) {
        spdlog::warn("Failed to get device info from {} port", port);
        modbus_close(handle);
        return ret;
    }

    spdlog::info("Hand hardware_type: {}", info->hardware_type);
    spdlog::info("Hand sku_type: {}", info->sku_type);
    spdlog::info("Hand firmware_version: {}", info->firmware_version);
    spdlog::info("Hand serial_number: {}", info->serial_number);

    stark_set_finger_unit_mode(handle, slave_id, FINGER_UNIT_MODE_NORMALIZED);

    ret.handle = handle;
    ret.info = info;
    return ret;
}

// Find a hand from available ports given allowed SKUs
HandConnection find_hand(std::vector<std::string>& ports, uint8_t slave_id, const std::vector<SkuType>& allowed_skus, const std::string& hand_name) {
    for (const auto& port : ports) {
        spdlog::info("Trying port for {} hand from {} port", hand_name, port);
        auto conn = try_connect_hand(port, slave_id);
        if (!conn.handle) continue;

        if (std::find(allowed_skus.begin(), allowed_skus.end(), conn.info->sku_type) != allowed_skus.end()) {
            spdlog::info("{} hand bound to {} port", hand_name, port);
            ports.erase(std::remove(ports.begin(), ports.end(), port), ports.end());
            return conn;
        } else {
            modbus_close(conn.handle);
            free_device_info(conn.info);
            spdlog::warn("Port {} is not {} hand (sku {}). Closed.", port, hand_name, (int)conn.info->sku_type);
        }
    }
    return {};
}

// ------------------ Hand Update Loop ------------------
// One hand's worker state, owned by its worker thread alone.
struct HandState {
    std::array<drive::Finger, 6> drives{};  // what each finger was last written
    std::array<grip::Finger, 6> grips{};    // whether each gripping finger's current is in force
    int failed_reads = 0;                   // status reads failed in a row
    uint64_t rejected_logged = 0;           // malformed commands already reported
    double rejected_logged_s = -1e9;
};

double seconds(std::chrono::steady_clock::time_point t) {
    return std::chrono::duration<double>(t.time_since_epoch()).count();
}

// Indexing a command with fewer than six motors reads out of bounds, and a NaN reaches the
// integer cast below. Any process can publish on the command topic, so the subscription stores
// only commands that pass this.
bool well_formed(const unitree_go::msg::dds_::MotorCmds_& cmd) {
    if (cmd.cmds().size() != 6) return false;
    for (const auto& m : cmd.cmds()) {
        if (!std::isfinite(m.q()) || !std::isfinite(m.dq())) return false;
    }
    return true;
}

// The same for rt/brainco/<side>/grip_current, which carries its request in tau.
bool well_formed_grip(const unitree_go::msg::dds_::MotorCmds_& cmd) {
    if (cmd.cmds().size() != 6) return false;
    for (const auto& m : cmd.cmds()) {
        if (!std::isfinite(m.tau())) return false;
    }
    return true;
}

// The publisher thread owns msg_ until trylock() hands it back; skipping one publish beats
// writing a message it may be copying out. A finger held off reports drive::kParkedState, any
// other its grip::State.
void publish_status(const CMotorStatusData* status, const HandState& hand,
                    unitree::robot::RealTimePublisher<unitree_go::msg::dds_::MotorStates_>* lowstate) {
    if (!lowstate->trylock()) return;
    for (int i = 0; i < 6; ++i) {
        auto& state = lowstate->msg_.states()[i];
        state.q()          = status->positions[i] / 1000.f;
        state.dq()         = status->speeds[i] / 1000.f;
        state.tau_est()    = status->currents[i] / 1000.f;
        state.mode()       = hand.drives[i].off ? drive::kParkedState : static_cast<uint8_t>(hand.grips[i].state);
        state.lost()       = hand.grips[i].resends_total;
        state.reserve()[0] = status->states[i] + 1u;  // the firmware's MotorState, plus one so that 0 stays "not reported"
    }
    lowstate->unlockAndPublish();
}

constexpr bool default_grips_confirm() {
    for (int16_t c : drive::kGripCurrent)
        if (c <= grip::kForce) return false;
    return true;
}
static_assert(default_grips_confirm(), "grip_guard.h confirms a grip by a current above kForce");

// `steer` is the newest rt/brainco/<side>/grip_current request, or null when none came within
// the last second.
void update_finger(DeviceHandler* handle, uint8_t slave_id, const unitree_go::msg::dds_::MotorCmds_& cmd, bool fresh,
                   const unitree_go::msg::dds_::MotorCmds_* steer,
                   unitree::robot::RealTimePublisher<unitree_go::msg::dds_::MotorStates_>* lowstate,
                   const std::string& ns, HandState& hand) {
    // Per finger, one of three drives, chosen in drive.h. Position+speed alone can't tell
    // "stalled against an object" from "stalled against its own end-stop" -- both max out
    // current identically. Below the grip threshold a finger tracks position+speed: smooth,
    // safe open/approach *and* positioning motion. At/above it (a firm close/grip command)
    // it switches to direct current control instead: current mode is inherently compliant,
    // so the finger closes until it meets real resistance (object or hard-stop) and holds
    // there at exactly the commanded current, rather than slamming a position target and
    // letting the servo's stall behavior decide the force. Per-finger, not a whole-hand mode
    // switch, so a partial grip (e.g. index held open while the rest close) still works in
    // one tick. A finger whose command says it has arrived (mode kOffMode) has its drive
    // switched off: PWM 0 draws nothing and the gear train holds it. thumb_aux never takes
    // current mode and is never switched off, whatever its command: it swings the thumb
    // sideways with nothing to press against, so current mode drives it into its end stop,
    // where the firmware cuts its current and leaves it limp, and without power it has no
    // hold at all.
    std::array<drive::Finger, 6>& drives = hand.drives;
    std::array<grip::Finger, 6>& grips = hand.grips;
    uint16_t positions[6], speeds[6];
    uint8_t modes[6];
    for (int i = 0; i < 6; ++i) {
        positions[i] = static_cast<uint16_t>(std::clamp(cmd.cmds()[i].q(), 0.f, 1.f) * 1000.f);
        speeds[i]    = static_cast<uint16_t>(std::clamp(cmd.cmds()[i].dq(), 0.f, 1.f) * 1000.f);
        modes[i]     = cmd.cmds()[i].mode();
    }

    for (int i = 0; i < 6; ++i) speeds[i] = std::max<uint16_t>(speeds[i], 1);  // API requires speed >= 1

    // Per finger, the current a grip is held at: the default, unless rt/brainco/<side>/grip_current
    // (its tau, 1.0 = 1000) has spoken within the last second. Never above the default, so that
    // topic can only weaken a grip; it bypasses the FSM, which relays q, dq and mode only.
    int16_t currents[6];
    for (int i = 0; i < 6; ++i) {
        const float ceiling = drive::kGripCurrent[i] / 1000.f;
        const float asked = steer ? steer->cmds()[i].tau() : ceiling;
        currents[i] = static_cast<int16_t>(std::clamp(asked, 0.f, ceiling) * 1000.f);
    }

    std::array<drive::Write, 6> writes;
    bool all_positioned = true;
    for (int i = 0; i < 6; ++i) {
        const bool was_off = drives[i].off;
        writes[i] = drive::choose(drives[i], positions[i], modes[i], kFingerIds[i] == STARK_FINGER_ID_THUMB_AUX);
        // drive.h decides the entry write; grip_guard.h follows it, so a finger held off or
        // positioned is never re-armed.
        grip::on_command(grips[i], drives[i].in_current);
        if (writes[i] == drive::Write::kNone && drives[i].in_current &&
            std::abs(currents[i] - drives[i].current) >= kCurrentStep)
            writes[i] = drive::Write::kCurrent;
        if (drives[i].in_current || drives[i].off) all_positioned = false;
        if (drives[i].off != was_off) spdlog::info("{} {}: drive {}", ns, kFingerNames[i], drives[i].off ? "off" : "on");
    }

    if (all_positioned) {
        // Every Modbus write is its own serial transaction, and six per-finger writes
        // stretch the loop well past its 10 ms period. The batched write sets all six
        // fingers, so it would knock a gripping finger out of current mode and re-energise
        // a finger that is off: only when every finger is positioned.
        stark_set_finger_positions_and_speeds(handle, slave_id, positions, speeds, 6);
    } else {
        for (int i = 0; i < 6; ++i) {
            switch (writes[i]) {
                case drive::Write::kPosition:
                    stark_set_finger_position_with_speed(handle, slave_id, kFingerIds[i], positions[i], speeds[i]);
                    break;
                case drive::Write::kCurrent:
                    stark_set_finger_current(handle, slave_id, kFingerIds[i], currents[i]);
                    drives[i].current = currents[i];
                    break;
                case drive::Write::kPwmOff:
                    stark_set_finger_pwm(handle, slave_id, kFingerIds[i], 0);
                    break;
                case drive::Write::kNone:
                    break;
            }
        }
    }

    // Read status. A failed read publishes nothing, so it shows as a gap in the state topic
    // (as does a publish that publish_status skips).
    auto status = stark_get_motor_status(handle, slave_id);
    if (!status) {
        if (hand.failed_reads++ == 0) spdlog::warn("{} hand: status reads failing", ns);
        return;
    }
    const int failed = hand.failed_reads;
    hand.failed_reads = 0;
    if (failed) spdlog::warn("{} hand: status read back after {} failed", ns, failed);

    const double read_at = seconds(std::chrono::steady_clock::now());  // the reading's own time, after the writes
    for (int i = 0; i < 6; ++i) {
        const bool gave_up_before = grips[i].gave_up;
        const grip::Resend why = grip::on_reading(grips[i], status->positions[i], status->currents[i], read_at, failed > 0, fresh);
        if (why != grip::Resend::kNone) {
            stark_set_finger_current(handle, slave_id, kFingerIds[i], drives[i].current);
            spdlog::warn("{} {}: grip current re-sent, no force{} ({} this grip)", ns, kFingerNames[i],
                         why == grip::Resend::kAfterFailedReads ? " after failed status reads" : "", grips[i].resends_this_grip);
        } else if (grips[i].gave_up && !gave_up_before) {
            spdlog::error("{} {}: still no force after {} re-sends, leaving it until release", ns, kFingerNames[i], grip::kMaxResends);
        }
    }
    publish_status(status, hand, lowstate);
    free_motor_status_data(status);
}

// The pose a hand rests in until its first command, and whenever the FSM sends a rest
// request (an operator ending a teleop session). Position control takes each finger there
// and PWM 0 then lets it go: a closed hand presses its fingers into each other and into their
// end stops, so holding the target would draw stall current for as long as the robot sits
// uncommanded. A stalled finger is released where it stopped, since it can get no closer.
// `timed_out` releases every finger still held: a finger blocked short of its pose can hold
// it at its lock current without the firmware ever reporting a stall.
// A rest on a finger gripping in current mode moves it to a position target, so a finger
// blocked by the object pushes past its grip current, up to the firmware's limit, until it
// stalls, and then lets the object go. hive_fsm_ctrl never sends a rest to a hand whose command
// grips; anyone driving this service or the hand directly has to keep to that too.
void hold_rest_pose(DeviceHandler* handle, uint8_t slave_id, const HandState& hand,
                     unitree::robot::RealTimePublisher<unitree_go::msg::dds_::MotorStates_>* lowstate,
                     std::array<bool, 6>& released, bool timed_out) {
    // Closed, at the full-grasp caps the teleop controller commands, except thumb_aux: the
    // closing thumb and index stop it short of that cap and it is not released there, so its
    // rest sits below where they block it.
    constexpr uint16_t kRestPose[6] = {980, 300, 980, 980, 980, 980};
    // A third of full speed: the hand closes at every start, before any command, and may be
    // closing on the hand of someone mounting or holding it.
    constexpr uint16_t kRestSpeed = 300;
    constexpr int kReachedTol = 20;  // normalized position (0-1000)

    for (int i = 0; i < 6; ++i) {
        if (!released[i]) stark_set_finger_position_with_speed(handle, slave_id, kFingerIds[i], kRestPose[i], kRestSpeed);
    }

    auto status = stark_get_motor_status(handle, slave_id);
    if (!status) return;
    for (int i = 0; i < 6; ++i) {
        bool reached = std::abs(status->positions[i] - kRestPose[i]) <= kReachedTol;
        if (!released[i] && (reached || timed_out || status->states[i] == MOTOR_STATE_STALL)) {
            stark_set_finger_pwm(handle, slave_id, kFingerIds[i], 0);
            released[i] = true;
        }
    }
    publish_status(status, hand, lowstate);
    free_motor_status_data(status);
}

// Revo2 Touch: one capacitive sensor per fingertip, thumb to pinky, published as five MotorState_
// entries so every reader that decodes the hand's state decodes these too: q the normal force (N),
// dq the tangential force (N), ddq its direction (degrees, 0 toward the tip, -1 with none),
// tau_est the proximity (raw counts), lost the whole sensor status word, packet counter included
// (uint32, where mode's byte would cut it). Revo2 fills only the first of the SDK's three
// channels per field.
void publish_touch(DeviceHandler* handle, uint8_t slave_id,
                   unitree::robot::RealTimePublisher<unitree_go::msg::dds_::MotorStates_>* touch,
                   const std::string& ns, int& failures) {
    CTouchFingerData* data = stark_get_touch_status(handle, slave_id);
    if (!data) {
        if (failures++ % 100 == 0) spdlog::warn("{} fingertip read failed ({} so far)", ns, failures);
        return;
    }
    if (touch->trylock()) {
        for (int i = 0; i < 5; ++i) {
            const CTouchFingerItem& f = data->items[i];
            auto& s = touch->msg_.states()[i];
            s.q()       = f.normal_force1 / 100.f;
            s.dq()      = f.tangential_force1 / 100.f;
            s.ddq()     = f.tangential_direction1 == 0xFFFF ? -1.f : static_cast<float>(f.tangential_direction1);
            s.tau_est() = static_cast<float>(f.self_proximity1);
            s.lost()    = f.status;
        }
        touch->unlockAndPublish();
    }
    free_touch_finger_data(data);
}

// Each fingertip's status, low byte per tip thumb to pinky: 0 healthy, bit 1 a stuck raw value
// (cleared by the reset), bit 2 its force frozen at zero until calibrated. -1 for a failed read.
std::array<int, 5> fingertip_status(DeviceHandler* handle, uint8_t slave_id) {
    std::array<int, 5> out;
    out.fill(-1);
    if (CTouchFingerData* data = stark_get_touch_status(handle, slave_id)) {
        for (int i = 0; i < 5; ++i) out[i] = data->items[i].status & 0xFF;
        free_touch_finger_data(data);
    }
    return out;
}

// Zeroing the fingertips: the hand opens, the sensors are reset, then calibrated, and the hand
// stays open until their readings are valid again. The rest pose is a closed fist, so a hand
// that rested before the server started, or rests when asked, presses its fingertips into the
// palm. A calibrate sent right after the reset left every fingertip frozen (bit 2) on the
// robot, so the reset gets kResetWait to finish first.
enum class Zeroing { kIdle, kOpening, kResetting, kSettling };
constexpr uint16_t kOpenPose[6] = {0, 0, 0, 0, 0, 0};
constexpr uint16_t kOpenSpeed = 300;  // the rest's speed: someone may be holding the hand
constexpr int kOpenTol = 20;          // normalized position (0-1000)
// Open on this many reads in a row: on the robot the first status read after the server started
// showed a resting fist as open.
constexpr int kOpenReads = 10;
constexpr auto kResetWait = std::chrono::seconds(1);
// At kOpenSpeed the hand opens well inside this; a finger still short of open is blocked by
// something that would then be zeroed as no touch, so the zeroing is abandoned instead.
constexpr auto kOpenTimeout = std::chrono::seconds(5);

// Opening a hand whose command grips would drop what it holds. A finger at its grip pose stays
// one when switched off (mode 2), so the commanded position decides, not the drive.
bool command_grips(const unitree_go::msg::dds_::MotorCmds_& cmd) {
    for (int i = 0; i < 6; ++i) {
        if (kFingerIds[i] == STARK_FINGER_ID_THUMB_AUX) continue;
        if (cmd.cmds()[i].q() * 1000.f >= drive::kGripThreshold) return true;
    }
    return false;
}

// A topic each message of which is one request, whatever it carries.
class Requests : public unitree::robot::SubscriptionBase<unitree_go::msg::dds_::MotorCmds_> {
public:
    using unitree::robot::SubscriptionBase<unitree_go::msg::dds_::MotorCmds_>::SubscriptionBase;
    // Whether one came since the last call.
    bool take() { return pending_.exchange(false); }

protected:
    void post_communication() override { pending_ = true; }

private:
    std::atomic<bool> pending_{false};
};

// Worker thread for each hand
void hand_worker(DeviceHandler* handle, uint8_t slave_id, const std::string& ns, bool has_touch) {
    spdlog::info("🚀 Starting worker for {} (slave {})", ns, (int)slave_id);

    // DDS setup
    unitree_go::msg::dds_::MotorCmds_ none;  // never followed, since the hand rests until a command arrives
    none.cmds().resize(6);
    auto lowcmd   = std::make_shared<unitree::robot::SubscriptionBase<unitree_go::msg::dds_::MotorCmds_>>("rt/brainco/" + ns + "/cmd", none, well_formed);

    auto lowstate = std::make_unique<unitree::robot::RealTimePublisher<unitree_go::msg::dds_::MotorStates_>>("rt/brainco/" + ns + "/state");
    lowstate->msg_.states().resize(6);

    auto grip_current = std::make_shared<unitree::robot::SubscriptionBase<unitree_go::msg::dds_::MotorCmds_>>("rt/brainco/" + ns + "/grip_current", none, well_formed_grip);

    // No raw channels: the SDK's raw read assumes Revo1's layout, and on a Revo2 its Rust code
    // panics, which aborts this whole process.
    std::unique_ptr<unitree::robot::RealTimePublisher<unitree_go::msg::dds_::MotorStates_>> touch;
    // rt/brainco/<side>/touch_calibrate: zero the fingertips again, as at start, whenever asked.
    // Refused while the command grips; otherwise the hand opens for it and then goes back to
    // following its command or resting.
    std::unique_ptr<Requests> calibrate;
    auto touch_from = std::chrono::steady_clock::now();
    auto zeroing = Zeroing::kIdle;
    auto zeroing_since = std::chrono::steady_clock::now();
    int open_reads = 0;
    if (has_touch) {
        stark_enable_touch_sensor(handle, slave_id, kAllFingertips);
        // Enabled alone, a fingertip can come up flagged and never move, so they are zeroed at
        // start too, before the first rest or command.
        zeroing = Zeroing::kOpening;
        touch_from = std::chrono::steady_clock::time_point::max();
        calibrate = std::make_unique<Requests>("rt/brainco/" + ns + "/touch_calibrate");
        touch = std::make_unique<unitree::robot::RealTimePublisher<unitree_go::msg::dds_::MotorStates_>>("rt/brainco/" + ns + "/touch");
        touch->msg_.states().resize(5);
        spdlog::info("{} fingertip sensors on, published every {} loops; opening to zero them", ns, kTouchEvery);
    }

    constexpr double kFreshS = 1.0;  // a lost grip is re-sent only while good commands keep coming
    constexpr double kSteerS = 1.0;  // a grip_current request older than this gives way to the default

    HandState hand;
    std::array<bool, 6> released{};
    int loops = 0, touch_failures = 0;
    bool resting = false;
    auto rest_since = std::chrono::steady_clock::now();
    while (running) {
        auto start_time = std::chrono::high_resolution_clock::now();
        // One read per loop, so the rest decision and the writes act on the same command.
        std::chrono::steady_clock::time_point arrived, steered;
        uint64_t rejected = 0;
        const auto cmd = lowcmd->latest(&arrived, &rejected);
        const auto steer = grip_current->latest(&steered);
        const double now = seconds(std::chrono::steady_clock::now());
        if (rejected != hand.rejected_logged && now - hand.rejected_logged_s >= 10.0) {
            spdlog::warn("{} hand: {} malformed commands ignored so far", ns, rejected);
            hand.rejected_logged = rejected;
            hand.rejected_logged_s = now;
        }
        // Latched: once commanded, a stream that goes quiet leaves the hand at its last command,
        // so a dead FSM or multiplexer never drops what a hand carries.
        const bool commanded = arrived != std::chrono::steady_clock::time_point::min();
        bool rest = !commanded || cmd.cmds()[0].mode() == kRestMode;
        if (rest != resting) {
            resting = rest;
            if (resting) rest_since = std::chrono::steady_clock::now();
            spdlog::info("{} hand {}", ns, resting ? "closing to rest" : "following commands");
        }
        if (calibrate && calibrate->take()) {
            if (zeroing != Zeroing::kIdle) {
                spdlog::info("{} fingertip zeroing already under way", ns);
            } else if (!rest && command_grips(cmd)) {
                spdlog::warn("{} fingertip zeroing refused: the command grips, and opening would drop what it holds", ns);
            } else {
                zeroing = Zeroing::kOpening;
                zeroing_since = std::chrono::steady_clock::now();
                open_reads = 0;
                touch_from = std::chrono::steady_clock::time_point::max();
                spdlog::info("{} hand opening to zero its fingertips", ns);
            }
        }
        if (zeroing != Zeroing::kIdle) {
            stark_set_finger_positions_and_speeds(handle, slave_id, kOpenPose, std::array<uint16_t, 6>{
                kOpenSpeed, kOpenSpeed, kOpenSpeed, kOpenSpeed, kOpenSpeed, kOpenSpeed}.data(), 6);
            std::array<int, 6> at{};
            if (auto status = stark_get_motor_status(handle, slave_id)) {
                bool open = true;
                for (int i = 0; i < 6; ++i) {
                    at[i] = status->positions[i];
                    open = open && std::abs(status->positions[i] - kOpenPose[i]) <= kOpenTol;
                }
                open_reads = open ? open_reads + 1 : 0;
                publish_status(status, hand, lowstate.get());
                free_motor_status_data(status);
            } else {
                open_reads = 0;
            }
            const auto t = std::chrono::steady_clock::now();
            bool done = false;
            if (zeroing == Zeroing::kOpening && open_reads >= kOpenReads) {
                stark_reset_touch_sensor(handle, slave_id, kAllFingertips);
                spdlog::info("{} hand open after {:.2f} s (positions {}); fingertips reset", ns,
                             std::chrono::duration<double>(t - zeroing_since).count(), fmt::join(at, " "));
                zeroing = Zeroing::kResetting;
                zeroing_since = t;
            } else if (zeroing == Zeroing::kResetting && t - zeroing_since >= kResetWait) {
                stark_calibrate_touch_sensor(handle, slave_id, kAllFingertips);
                zeroing = Zeroing::kSettling;
                touch_from = t + kTouchSettle;
                spdlog::info("{} fingertips calibrated", ns);
            } else if (zeroing == Zeroing::kOpening && t - zeroing_since >= kOpenTimeout) {
                touch_from = t;  // readings resume against the zero they had
                done = true;
                spdlog::error("{} hand did not open within {} s; fingertips not zeroed", ns,
                              std::chrono::duration_cast<std::chrono::seconds>(kOpenTimeout).count());
            } else if (zeroing == Zeroing::kSettling && t >= touch_from) {
                done = true;
                const auto tips = fingertip_status(handle, slave_id);
                const bool healthy = std::all_of(tips.begin(), tips.end(), [](int v) { return v == 0; });
                if (healthy) spdlog::info("{} fingertips zeroed, every status 0", ns);
                else spdlog::warn("{} fingertips zeroed, status thumb to pinky {} (2 stuck, 4 frozen, -1 unread)", ns, fmt::join(tips, " "));
            }
            if (done) {
                // Back to the state before: every finger is driven afresh, so a rest closes
                // the hand again and a command re-sends its grips and drive-offs.
                zeroing = Zeroing::kIdle;
                hand.drives.fill({});
                for (auto& f : hand.grips) grip::on_command(f, false);
                released.fill(false);
                rest_since = t;
                spdlog::info("{} hand back to {}", ns, rest ? "rest" : "following commands");
            }
        } else if (rest) {
            // A rest leaves every finger positioned or released, so the next command starts
            // from no grip and no drive-off: a grip re-sends its current, an off re-sends PWM 0.
            hand.drives.fill({});
            for (auto& f : hand.grips) grip::on_command(f, false);
            hand.failed_reads = 0;  // reads that failed before the rest must not skip the wait after it
            const bool timed_out = std::chrono::steady_clock::now() - rest_since >= kRestReleaseAfter;
            hold_rest_pose(handle, slave_id, hand, lowstate.get(), released, timed_out);
        } else {
            const bool steering = steered != std::chrono::steady_clock::time_point::min() && now - seconds(steered) <= kSteerS;
            update_finger(handle, slave_id, cmd, now - seconds(arrived) <= kFreshS, steering ? &steer : nullptr,
                          lowstate.get(), ns, hand);
            released.fill(false);
        }
        ++loops;
        if (touch && loops % kTouchEvery == 0 && std::chrono::steady_clock::now() >= touch_from)
            publish_touch(handle, slave_id, touch.get(), ns, touch_failures);
        auto elapsed_us = std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::high_resolution_clock::now() - start_time).count();
        int sleep_us = 10000 - static_cast<int>(elapsed_us); // 100Hz
        if (sleep_us > 0) std::this_thread::sleep_for(std::chrono::microseconds(sleep_us));
    }

    spdlog::info("Worker for {} exiting (closing handle)", ns);
    if (handle) modbus_close(handle);
}

int main(int argc, char** argv) {
    signal(SIGINT, signal_handler);

    auto vm = param::helper(argc, argv);
    unitree::robot::ChannelFactory::Instance()->Init(0, vm["network_interface"].as<std::string>());

    init_logging(LogLevel::LOG_LEVEL_ERROR);

    std::vector<std::string> available_ports = getAvailableSerialPorts();
    if (available_ports.empty()) {
        spdlog::warn("No ttyUSB serial ports found.");
        return 0;
    }

    HandConnection left_conn  = find_hand(available_ports, L_id, {SkuType::SKU_TYPE_SMALL_LEFT, SkuType::SKU_TYPE_MEDIUM_LEFT}, "left");
    HandConnection right_conn = find_hand(available_ports, R_id, {SkuType::SKU_TYPE_SMALL_RIGHT, SkuType::SKU_TYPE_MEDIUM_RIGHT}, "right");

    std::thread left_thread, right_thread;
    if (left_conn.handle)  left_thread  = std::thread(hand_worker, left_conn.handle, L_id, "left", stark_uses_revo2_touch_api(left_conn.info->hardware_type));
    if (right_conn.handle) right_thread = std::thread(hand_worker, right_conn.handle, R_id, "right", stark_uses_revo2_touch_api(right_conn.info->hardware_type));

    if (left_thread.joinable())  left_thread.join();
    if (right_thread.joinable()) right_thread.join();

    if (left_conn.info)  free_device_info(left_conn.info);
    if (right_conn.info) free_device_info(right_conn.info);

    spdlog::info("exit.");
    return 0;
}