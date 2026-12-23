<div align="center">
  <h1 align="center">
    <a href="https://www.unitree.com" target="_blank">Brainco Hand Service</a>
  </h1>
  <a href="https://www.unitree.com/" target="_blank">
    <img src="https://www.unitree.com/images/0079f8938336436e955ea3a98c4e1e59.svg" alt="Unitree LOGO" width="15%">
  </a>
  <p align="center">
    <a> English </a> | <a href="README_zh-CN.md">中文</a> </a>
  </p>
</div>

# 0. 📖 Introduction

The G1 can be equipped with [BrainCoTech](https://www.brainco.cn)'s [Revo2 Dexterous Hand](https://www.brainco.cn/#/product/revo2), which features 6 degrees of freedom.

<p align="center">
  <a href="https://brainco-common-public.oss-cn-hangzhou.aliyuncs.com/web-config/docs-sdk/WbXwhniecMNLxKDj.webp">
    <img src="https://brainco-common-public.oss-cn-hangzhou.aliyuncs.com/web-config/docs-sdk/WbXwhniecMNLxKDj.webp" alt="dex1-1 gripper" style="width: 25%;">
  </a>
</p>

The dexterous hand is controlled via serial communication, and the manufacturer provides C and Python [SDKs](https://www.brainco-hz.com/docs/revolimb-hand/revo2/parameters.html).

In this repository, we convert serial messages into DDS messages so they can be used with [unitree_sdk2](https://github.com/unitreerobotics/unitree_sdk2) or [unitree_sdk2_python](https://github.com/unitreerobotics/unitree_sdk2_python).

- Each hand (left or right) is controlled by a USB-to-serial device, and each generates a pair of topics: `rt/brainco/(left or right)/(cmd or state)`.
- Each finger's state carries its grip in `mode`: 0 positioned, 1 grip current written but no force shown yet, 2 gripping with force, 3 no force after 3 re-sends, left until release. `lost` counts its re-sends and `reserve[0]` is the firmware's motor state plus one (1 idle, 2 running, 3 stalled, 4 turbo).
- A finger whose command carries `mode = 2` is driven with PWM 0 once it is written, and its state reports `mode = 4` while it stays off: the gear train holds it and it draws nothing. `thumb_aux` is positioned whatever its mode says. A rest (`mode = 1`) overrides it, and the next command starts every finger driven again.
- A Revo2 Touch hand also publishes its five fingertip sensors (thumb to pinky) on `rt/brainco/(left or right)/touch`, as `MotorStates_` with five entries: `q` normal force (N), `dq` tangential force (N), `ddq` its direction (degrees, 0 toward the fingertip, -1 with none), `tau_est` proximity (raw), `lost` the whole sensor status word (packet counter included). Read every second loop, since each read shares the serial line with the motors. At start the server opens the hand, resets the sensors, calibrates them 1 s later, which zeroes them against whatever touches them, and holds the hand open until their readings are valid 2 s after that. It then logs each fingertip's status (0 healthy, 2 stuck raw value, 4 force frozen until calibrated), and then it rests or follows its command as usual. A hand that has not opened within 5 s is not zeroed, and an error is logged. Without that a fingertip can come up stuck (status low byte 2 or 4) and never respond. Raw capacitance channels are not read: the SDK's raw read assumes Revo1's layout and aborts the process on a Revo2.
- `rt/brainco/(left or right)/touch_calibrate` (`MotorCmds_`, content ignored): each message zeroes that hand's fingertip sensors again as at start: the hand opens, is zeroed, stays open for 2 s while touch readings pause, and then goes back to resting or following its command, every finger driven afresh. Commands that arrive meanwhile wait. It is refused, with a warning, while the command has a finger other than `thumb_aux` at `q >= 0.8`, since opening would drop what it holds; a lighter hold below that is the sender's to clear first.
- `rt/brainco/(left or right)/grip_current` (`MotorCmds_`, six entries, `tau` 1.0 = 1000) sets the current a gripping finger holds, at most its default (500 for every finger); silent for 1 s, the default applies again. It reaches the server directly, beside the commands, and a change re-writes the current of a finger already gripping.

- The position and speed of the fingers are normalized to the [0, 1] range.

- It is recommended to set the speed of all fingers to 1.0.

- The finger indices are mapped as follows: [Thumb, Thumb_aux, Index, Middle, Ring, Pinky].

> Here is a similar project [unitree-g1-brainco-hand](https://github.com/BrainCoTech/unitree-g1-brainco-hand) you can refer to, which is adapted by BrainCoTech.

# 1. 📦 Installation

```bash
# at user development computing unit PC2 (NVIDIA Jetson Orin NX board)
sudo apt install libspdlog-dev libfmt-dev
cd ~
git clone https://github.com/unitreerobotics/brainco_hand_service
cd brainco_hand_service
mkdir build && cd build
cmake ..
make -j6
```

# 2. 🚀 Launch

```bash
cd ~/brainco_hand_service/bin
# Run `sudo ././brainco_hand_server -h` for details. The output will be:
# Unitree Brainco Hand Service:
#  -h [ --help ]                  produce help message
#  -v [ --version ]               show version
#  -n [ --network_interface ] arg dds network interface

# start server
sudo ./brainco_hand_server --network eth0
# Simplified (defaults apply)
sudo ./brainco_hand_server

# at another terminal, run test examples
# Usage: ./test_brainco_hand_server [left|right]
# Default is 'left' if not specified.
# Normally, you should see the dexterous hand repeatedly perform the actions of making a fist and opening.

# test left side
cd ~/brainco_hand_service/bin
sudo ./test_brainco_hand_server
# or test right side
sudo ./test_brainco_hand_server right
```

# 3. 🧪 Unit tests

```bash
./test/run_tests.sh
```

Builds and runs every `test/test_*.cpp` but `test_brainco_hand_server`, which drives a real hand. Each covers a pure header in `include/` and needs no SDK, DDS or hand, only a C++17 compiler. CI runs it on every push to `hive` and every pull request into it (`.github/workflows/tests.yml`). A new test is a `test/test_<name>.cpp` that exits non-zero on failure: the script picks it up by its name.

# 4. 🚀🚀🚀 Automatic Startup Service

After completing the above setup and configuration, and successfully testing test_brainco_hand_server, you can configure the test_brainco_hand_server to start automatically on system boot by running the following script:

```bash
cd ~/brainco_hand_service
bash setup_autostart.sh
```

Follow the prompts in the script to complete your configuration.



# ❓ FAQ

1. Error when `make -j6`:

   ```bash
   unitree@ubuntu:~/brainco_hand_service/build$ make -j6
   Scanning dependencies of target brainco_hand_server
   Scanning dependencies of target test_brainco_hand_server
   [ 50%] Building CXX object CMakeFiles/test_brainco_hand_server.dir/test/test_brainco_hand_server.cpp.o
   [ 50%] Building CXX object CMakeFiles/brainco_hand_server.dir/main.cpp.o
   /home/unitree/brainco_hand_service/test/test_brainco_hand_server.cpp:1:10: fatal error: unitree/idl/go2/MotorCmds_.hpp: No such file or directory
       1 | #include <unitree/idl/go2/MotorCmds_.hpp>
         |          ^~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
   /home/unitree/brainco_hand_service/main.cpp:1:10: fatal error: unitree/idl/go2/MotorCmds_.hpp: No such file or directory
       1 | #include <unitree/idl/go2/MotorCmds_.hpp>
         |          ^~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
   compilation terminated.
   compilation terminated.
   ```

   This error mentions that the unitree_sdk2 headfile could not be found. First compile and install unitree_sdk2:

   ```bash
   cd ~
   git clone https://github.com/unitreerobotics/unitree_sdk2
   cd unitree_sdk2
   mkdir build & cd build
   cmake ..
   sudo make install
   ```

   

