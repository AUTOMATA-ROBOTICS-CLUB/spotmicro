// Linux client: reads a gamepad (DualSense, or any controller Linux sees as
// one) or the keyboard from /dev/input and sends it to the robot over UDP
// (see wifi.h on the ESP32 side for the packets, and onKey() / onStride() in
// robot.cpp and calibrate_keys.h for what they do):
//   - every key or button press, as its 4-byte big-endian evdev key code;
//   - the gamepad's d-pad, as the arrow keys;
//   - the gamepad's right stick, as a walking stride (text "stride <fwd>
//     <left> <turn>"), sent when it changes and repeated every 100 ms while
//     the stick is pushed, so the robot stops if it stops hearing from us.
//     The left stick is not used: ours drifts.
//
// Works on Ubuntu 24.04 and newer (needs g++ with C++17, and Linux 5.12 or
// newer for the DualSense driver). Build it on the computer that runs it: a
// binary built on a newer Ubuntu won't start on an older one.
//
// Build: g++ -std=c++17 -Wall -o pc_controller pc_controller.cpp
// Run:   join the robot's WiFi AP, then sudo ./pc_controller (or add
//        yourself to the input group to drop the sudo). It uses a gamepad if
//        one is connected, otherwise the keyboard; ./pc_controller keyboard
//        uses the keyboard anyway. Ctrl+C quits (Esc too, with the keyboard).

#include <arpa/inet.h>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <initializer_list>
#include <iostream>
#include <linux/input.h>
#include <map>
#include <netinet/in.h>
#include <poll.h>
#include <string>
#include <string_view>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>

// ESP32 UDP server port
#define PORT 4210
// ESP32 WiFi access point IP
#define IP "192.168.4.1"

// The largest stride, at full stick: the same as MAX_STRIDE_MM and
// MAX_TURN_DEG in robot.cpp.
constexpr float MAX_STRIDE_MM = 60.0f;
constexpr float MAX_TURN_DEG = 15.0f;
// Stick travel ignored around the centre, as a fraction of full travel, so a
// stick resting slightly off centre doesn't walk the robot.
constexpr float STICK_DEADZONE = 0.12f;
// How often the stride is sent at most, and repeated while a stick is pushed.
constexpr int STRIDE_SEND_MS = 100;

// Gamepad button names, printed when pressed.
std::map<int, std::string_view> btnMap = {
    {BTN_SOUTH, "Cross"},   {BTN_EAST, "Circle"}, {BTN_NORTH, "Triangle"},
    {BTN_WEST, "Square"},   {BTN_TL, "L1"},       {BTN_TR, "R1"},
    {BTN_TL2, "L2"},        {BTN_TR2, "R2"},      {BTN_SELECT, "Create"},
    {BTN_START, "Options"}, {BTN_MODE, "PS"},     {BTN_THUMBL, "L3"},
    {BTN_THUMBR, "R3"}};

void getEvent(int event) {
  if (auto it = btnMap.find(event); it != btnMap.end()) {
    std::cout << it->second << "\n";
  }
}

// True if the device has `code` among its events of `type` (EV_KEY, EV_ABS).
bool hasEvent(int fd, int type, int code) {
  // One bit per event code, set if the device has it.
  unsigned long bits[KEY_MAX / (8 * sizeof(long)) + 1] = {};
  if (ioctl(fd, EVIOCGBIT(type, sizeof(bits)), bits) < 0)
    return false;
  return (bits[code / (8 * sizeof(long))] >> (code % (8 * sizeof(long)))) & 1;
}

// True if the device is a real keyboard: it has the A, Z and Esc keys. (The
// power button, lid switch and hotkeys also show up as keyboards.)
bool isKeyboard(int fd) {
  return hasEvent(fd, EV_KEY, KEY_A) && hasEvent(fd, EV_KEY, KEY_Z) &&
         hasEvent(fd, EV_KEY, KEY_ESC);
}

// True if the device is a gamepad: it has the bottom face button (Cross) and a
// left stick. (A DualSense also shows up as a touchpad and a motion sensor;
// neither has the button.)
bool isGamepad(int fd) {
  return hasEvent(fd, EV_KEY, BTN_SOUTH) && hasEvent(fd, EV_ABS, ABS_X);
}

// Keys and buttons the robot knows (onKey() in calibrate_keys.h for
// calibrate, in robot.cpp for robot).
void printKeyboardHelp(void) {
  std::cout << "\nKeyboard controls, calibrate (same letters as its "
               "commands):\n"
               "  left / right     previous / next joint\n"
               "  + / -  up / down nudge centre +1 / -1 tick\n"
               "  pgup / pgdn      nudge centre +10 / -10 ticks\n"
               "  a                select all joints\n"
               "  h / z            stand / rest\n"
               "  d                flip direction\n"
               "  l                list the table\n"
               "  w / r            write to / reload from flash\n"
               "  x                reset to the defaults in robot_config.h\n"
               "  o                outputs off (servos limp)\n"
               "  ?                help (on the robot's serial monitor)\n"
               "g, k, t and m need a number: use the serial monitor.\n"
               "\nKeyboard controls, robot:\n"
               "  h / z / c / o    stand / rest / centre / off\n"
               "  arrows           shift the body 5 mm\n"
               "  pgup / pgdn      body 5 mm higher / lower\n"
               "  w / s            nose up / down 2 deg\n"
               "  a / d            left / right side down 2 deg\n"
               "  q / e            turn the nose left / right 2 deg\n"
               "  i / k            walk: stride 10 mm more forward / back\n"
               "  j / l            walk: stride 10 mm more left / right\n"
               "  n / m            walk: turn 5 deg more left / right\n"
               "  space            stop walking\n"
               "  v                levelling (GY-87) on / off\n"
               "  p                print the pose\n"
               "\n  esc / ctrl+c     quit\n\n";
}

void printGamepadHelp(void) {
  std::cout << "\nGamepad controls, robot:\n"
               "  Cross / Circle    stand / rest\n"
               "  Triangle / Square centre / off\n"
               "  right stick       up / down: walk forward / back,\n"
               "                    left / right: turn\n"
               "  PS                stop walking\n"
               "  Options           levelling (GY-87) on / off\n"
               "  d-pad             shift the body 5 mm\n"
               "  R1 / L1           body 5 mm higher / lower\n"
               "  R2 / L2           nose up / down 2 deg\n"
               "\nGamepad controls, calibrate:\n"
               "  L1 / R1, d-pad left / right  previous / next joint\n"
               "  R2 / L2, d-pad up / down     nudge centre +1 / -1 tick\n"
               "  Create / Options             flip direction / write to "
               "flash\n"
               "\n  ctrl+c            quit\n\n";
}

// Returns the N of the first /dev/input/eventN that is a gamepad (or a
// keyboard), or -1.
int FindDevice(bool gamepad) {
  for (int i = 0; i < 64; i++) {
    char path[64];
    snprintf(path, sizeof(path), "/dev/input/event%d", i);
    int fd = open(path, O_RDONLY);
    if (fd < 0)
      continue;

    char name[256] = {};
    ioctl(fd, EVIOCGNAME(sizeof(name) - 1), name);
    bool found = gamepad ? isGamepad(fd) : isKeyboard(fd);
    close(fd);

    if (found) {
      std::cout << "Found " << path << " (" << name << ")\n";
      return i;
    }
  }
  return -1;
}

// Opens a gamepad, or the keyboard if there is no gamepad or `keyboardOnly`.
// Sets `gamepad` to which one it is. Returns the file descriptor, or -1.
int openController(bool keyboardOnly, bool &gamepad) {
  std::cout << "looking for " << (keyboardOnly ? "a keyboard" : "a gamepad")
            << "\n";
  int i = -1;
  gamepad = false;
  if (!keyboardOnly) {
    i = FindDevice(true);
    gamepad = i >= 0;
    if (!gamepad)
      std::cout << "no gamepad, looking for a keyboard\n";
  }
  if (i < 0)
    i = FindDevice(false);
  if (i < 0) {
    std::cout << "Device was not found (is it connected, and can you read "
                 "/dev/input? try sudo)"
              << "\n";
    return -1;
  }

  char path[64];
  snprintf(path, sizeof(path), "/dev/input/event%d", i);
  int fd = open(path, O_RDONLY);
  if (fd < 0)
    std::cout << "Error opening " << path << ": " << strerror(errno) << "\n";
  return fd;
}

// ---- Gamepad sticks ---------------------------------------------------------

// One stick axis, read as -1..1 with the dead zone taken out.
struct StickAxis {
  int code;            // ABS_RX or ABS_RY
  float centre = 0;    // raw value at rest
  float halfRange = 1; // raw distance from the centre to full travel
  float position = 0;  // -1..1, 0 inside the dead zone

  // Reads the axis's range from the device (a DualSense gives 0..255, an
  // Xbox pad -32768..32767).
  void init(int fd) {
    struct input_absinfo info = {};
    if (ioctl(fd, EVIOCGABS(code), &info) < 0 || info.maximum <= info.minimum)
      return;
    centre = (info.minimum + info.maximum) / 2.0f;
    halfRange = (info.maximum - info.minimum) / 2.0f;
    update(info.value);
  }

  // A new raw value: its distance from the centre as a fraction of full
  // travel, with the dead zone cut out and the rest stretched back to 0..1, so
  // the stride starts from zero at the dead zone's edge.
  void update(int raw) {
    float fraction = fmaxf(-1.0f, fminf(1.0f, (raw - centre) / halfRange));
    float beyond = fabsf(fraction) - STICK_DEADZONE;
    position =
        beyond <= 0 ? 0 : copysignf(beyond / (1 - STICK_DEADZONE), fraction);
  }
};

struct Stride {
  float forward, left, turn;
  bool operator!=(const Stride &other) const {
    return forward != other.forward || left != other.left || turn != other.turn;
  }
  bool still() const { return forward == 0 && left == 0 && turn == 0; }
};

// The stride for the right stick: up / down walks forward / back, left /
// right turns. No sideways walking: that would need the left stick. Stick up
// and left read negative, and forward and a left turn are positive on the
// robot, so both are flipped. Rounded to whole mm and half degrees so a
// trembling thumb doesn't send a new stride every time.
Stride stickStride(const StickAxis &rightX, const StickAxis &rightY) {
  return {roundf(-rightY.position * MAX_STRIDE_MM), 0,
          roundf(-rightX.position * MAX_TURN_DEG * 2) / 2};
}

long long nowMs() {
  using namespace std::chrono;
  return duration_cast<milliseconds>(steady_clock::now().time_since_epoch())
      .count();
}

// ---- UDP client -------------------------------------------------------------

int s = -1;
struct sockaddr_in server_addr = {};

void sendPacket(const void *data, size_t size) {
  if (sendto(s, data, size, 0, (struct sockaddr *)&server_addr,
             sizeof(server_addr)) < 0)
    std::cout << "Send failed (joined the robot's WiFi?): " << strerror(errno)
              << "\n";
}

void sendKey(int code) {
  uint32_t packet = htonl(code);
  sendPacket(&packet, sizeof(packet));
}

void sendStride(const Stride &stride) {
  char text[64];
  int size = snprintf(text, sizeof(text), "stride %.0f %.0f %.1f",
                      stride.forward, stride.left, stride.turn);
  sendPacket(text, size);
}

// Create UDP Client for esp32 wifi connection
int createClient(bool keyboardOnly) {
  bool gamepad;
  int fd = openController(keyboardOnly, gamepad);
  if (fd < 0)
    return 1;

  s = socket(AF_INET, SOCK_DGRAM, 0);
  if (s < 0) {
    std::cout << "Could not create socket: " << strerror(errno) << "\n";
    close(fd);
    return 1;
  }

  server_addr.sin_family = AF_INET;
  server_addr.sin_port = htons(PORT);
  if (inet_pton(AF_INET, IP, &server_addr.sin_addr) <= 0) {
    std::cout << "Wrong address"
              << "\n";
    close(s);
    close(fd);
    return 1;
  }

  bool ctrlDown = false;
  if (gamepad) {
    printGamepadHelp();
  } else {
    // Wait for the Enter that started the program to be released, then take
    // the keyboard for this program only, so the keys don't also type into
    // the terminal. It is given back when the program exits.
    usleep(500000);
    if (ioctl(fd, EVIOCGRAB, 1) < 0)
      std::cout << "Could not grab the keyboard: " << strerror(errno) << "\n";
    printKeyboardHelp();
  }

  StickAxis rightX{ABS_RX}, rightY{ABS_RY};
  for (StickAxis *axis : {&rightX, &rightY})
    axis->init(fd);
  Stride sentStride = {0, 0, 0};
  long long lastStrideMs = 0;

  int rc = 0;
  struct pollfd waitFor = {fd, POLLIN, 0};
  while (true) {
    // Wait for an event, but no longer than the stride's send interval.
    if (poll(&waitFor, 1, STRIDE_SEND_MS / 2) > 0) {
      struct input_event event;
      ssize_t n = read(fd, &event, sizeof(event));
      // The controller was unplugged or turned off.
      if (n < 0 && errno != EINTR) {
        std::cout << "Controller disconnected: " << strerror(errno) << "\n";
        rc = 1;
        break;
      }
      if (n != sizeof(event))
        continue;

      // Remember whether Ctrl is held (value 0 = released), for Ctrl+C.
      if (event.type == EV_KEY &&
          (event.code == KEY_LEFTCTRL || event.code == KEY_RIGHTCTRL))
        ctrlDown = event.value != 0;

      if (event.type == EV_KEY && event.value == 1) {
        // Esc or Ctrl+C quits (the terminal can't see Ctrl+C while the
        // keyboard is grabbed).
        if (!gamepad &&
            (event.code == KEY_ESC || (event.code == KEY_C && ctrlDown)))
          break;
        getEvent(event.code);
        std::cout << "Event Code: " << event.code << "\n";
        sendKey(event.code);
      } else if (event.type == EV_ABS) {
        // The d-pad: -1 / 1 when pressed (up / down, left / right), 0 when
        // released. Sent as the arrow keys.
        if (event.code == ABS_HAT0X && event.value != 0) {
          std::cout << (event.value < 0 ? "Left" : "Right") << "\n";
          sendKey(event.value < 0 ? KEY_LEFT : KEY_RIGHT);
        } else if (event.code == ABS_HAT0Y && event.value != 0) {
          std::cout << (event.value < 0 ? "Up" : "Down") << "\n";
          sendKey(event.value < 0 ? KEY_UP : KEY_DOWN);
        } else {
          for (StickAxis *axis : {&rightX, &rightY})
            if (event.code == axis->code)
              axis->update(event.value);
        }
      }
    }

    // The right stick's stride: sent when it changes, at most every
    // STRIDE_SEND_MS, and repeated that often while the stick is pushed.
    if (gamepad && nowMs() - lastStrideMs >= STRIDE_SEND_MS) {
      Stride stride = stickStride(rightX, rightY);
      if (stride != sentStride || !stride.still()) {
        if (stride != sentStride)
          std::cout << "stride " << stride.forward << " mm forward, "
                    << stride.left << " mm left, turn " << stride.turn
                    << " deg\n";
        sendStride(stride);
        sentStride = stride;
        lastStrideMs = nowMs();
      }
    }
  }

  close(fd);
  close(s);
  return rc;
}

int main(int argc, char **argv) {
  bool keyboardOnly = argc > 1 && std::string(argv[1]) == "keyboard";
  return createClient(keyboardOnly);
}
