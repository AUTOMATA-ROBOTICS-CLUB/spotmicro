#* intro | Introduction

## how | How to read this

In 1976 and 1977 John Lions, at the University of New South Wales, wrote a commentary on the Sixth Edition of Unix for his operating systems students. It came in two parts: the complete kernel source, every line numbered, and a book of explanation that referred to those numbers. The reader kept both open, one beside the other. This is the same kind of document for Ophelia's firmware, at a much smaller scale: about 3,500 lines instead of 9,000.

The source is on the right. Every number in the text, like [[robot.cpp 925-953]], is a range of lines; clicking it turns the listing to those lines and marks them. Lines that the commentary talks about have a blue edge in the listing; clicking one of their line numbers lists the sections that explain it. Line numbers restart in each file, so they are the same as in your editor.

The chapters follow the robot as it runs: the build, the constants, power-up, the 20 ms loop, then the pieces the loop calls, from a typed command down to the pulse on a servo wire. The programs used while building the robot (scanning the bus, calibrating the servos, moving one leg) come last, because by then everything they use has been explained. The index at the end lists every function and constant with every line that uses it.

## shape | The shape of the firmware

There are five programs in one PlatformIO project, one for each step of bringing the robot up, and they share a handful of headers. Each program is a single `.cpp` file; the headers are written to be included by exactly one of them, which is why some define `static` functions and global objects outright. The table shows which program uses which header.

{{INCLUDES}}

Three headers, `leg_kinematics.h`, `body_kinematics.h` and `gait.h`, are plain C++ with no Arduino code in them [[leg_kinematics.h 5-6]] [[body_kinematics.h 6-7]] [[gait.h 6-7]]. They hold all the walking maths. Because they compile on a PC, the tests in `firmware/pc_test/` check exactly the code the robot runs, and the simulator runs a function-by-function Python port of it. Everything that touches hardware lives elsewhere: `imu.h`, `servo_cal.h`, `wifi.h` and the programs themselves.

## units | Units and names

Lengths are in millimetres everywhere except `robot_config.h`, which keeps the measured geometry in metres as it was taken from the CAD model [[robot_config.h 108-117]]; the kinematics converts once [[leg_kinematics.h 60-64]]. Angles are in degrees at every interface and in radians only inside a calculation. Servo pulses are in PCA9685 *ticks*, 4096 to a 20 ms frame.

The legs are always in the order front-left, front-right, rear-left, rear-right, and each has three joints in the order hip, femur (upper leg), knee. Joint *j* therefore belongs to leg *j* / 3 and is joint *j* mod 3 within it [[robot_config.h 58-67]]. That arithmetic appears wherever joints and legs meet: [[servo_cal.h 63]] [[robot.cpp 216, 301]].

The signs are fixed once and used everywhere: pitch positive is nose up, roll positive is right side down, yaw and turn positive is nose to the left [[body_kinematics.h 22-26]]. These are the readings a person standing behind the robot would expect, not the right-hand-rule signs a textbook would use, and the code converts between the two in the few places where it has to ({{rotate}}, {{filter}}).

# build | The build

## envs | One project, five programs

`platformio.ini` lists one environment per step [[platformio.ini 26-53]]. All of them compile the whole `src/` folder by default, so each says which single file it wants with `build_src_filter`; the headers come along through `#include`. The order of the environments is the order in which the robot was brought up, and the comment at the top gives the command for each [[1-7]].

The default environment is `calibrate` [[9-10]]. A plain `pio run -t upload` therefore flashes the calibration program, not the robot; to walk, name the environment: `pio run -e robot -t upload`.

## flags | Settings shared by every step

The common section picks the board and sets three build flags [[platformio.ini 12-24]]. The servo bus pins are passed as `-D SDA_PIN=21 -D SCL_PIN=47`, and `robot_config.h` has the same values as defaults inside `#ifndef` [[robot_config.h 6-11]]. The flag wins when there is one; the defaults are what a PC build of the kinematics sees.

`ARDUINO_USB_CDC_ON_BOOT=1` [[platformio.ini 22-24]] sends `Serial` over the ESP32-S3's own USB port rather than through a USB-to-serial chip. That port disappears and comes back when the board resets, so every program waits a moment before printing anything [[robot.cpp 886-887]], or its first lines would be lost while the computer reconnects.

The only outside library is Adafruit's PCA9685 driver. Everything else (`Wire`, `Preferences`, `WiFi`, `WebServer`) is part of the ESP32 Arduino core. The bus scanner needs nothing at all [[platformio.ini 26-28]].

# config | The constants of the machine

`robot_config.h` describes the robot as built: wiring, the servo driver, the IMU's mounting, the poses, the calibration defaults and the leg dimensions. It has no code beyond one conversion, and every program includes it.

## pins | Pins and the PCA9685

The servo driver is on the first I2C bus and the GY-87 on a second, on pins 41 and 42 [[robot_config.h 12-20]]. The comment explains why those two: the board is a camera board, and the camera holds most of the low-numbered pins.

The PCA9685 sits at its default address [[24]]. Its PWM frequency is set from an oscillator frequency the library cannot measure, so the code tells it: 27 MHz, which is what cheap boards tend to run at, rather than the nominal 25 MHz [[26]]. The library divides that down to 50 Hz with an integer prescaler, so the frame is not exactly 20 ms:

    prescale = round(27 000 000 / (4096 × 50)) − 1 = 131
    frame rate = 27 000 000 / (4096 × 132) = 49.94 Hz
    one tick   = 20 ms / 4096 ≈ 4.88 µs

`ticksToMicros` uses the nominal 50 Hz [[robot_config.h 42-44]]; the difference is about 0.1%, far below what an MG996R can feel.

## pulses | Pulse limits

Every pulse the robot sends is held between `PWM_MIN` and `PWM_MAX`, 70 and 600 ticks, about 0.34 to 2.93 ms [[robot_config.h 34-40]]. That is wider than the 0.5 to 2.5 ms usually quoted for an MG996R. The comment records why the lower limit came down from 100: the rear-right femur's centre is low, and walking with a full stride or tilting the body 20° takes it below 100. The limits are not a calibration; they are a fence, and a command that would cross it is refused rather than clipped (see {{feet-to-pulses}}).

## imu-mount | How the IMU is mounted

The GY-87 is screwed in upside down with its X arrow pointing to the robot's left. Rather than rotating readings by hand in several places, the mounting is described once by two constants [[robot_config.h 46-56]] and `chipToRobot` turns every reading into the robot's directions ({{chip}}). The dated note says how the mounting was found: with the wrong values, tipping the robot left read as the front going down.

## poses | Three poses

Three joint-space poses are defined, each as hip, femur and knee angles for one leg [[robot_config.h 69-84]].

- The **reference pose** (0, 0, 90): hip straight down, femur vertical, knee square. Each of these can be checked with a set square, which is the point: a servo's calibrated centre is the pulse that puts its joint here ({{calib-line}}).
- The **standing pose** (0, −58, 107).
- The **rest pose** (0, −76, 136): the body lowered as far as it goes.

The later programs do not use these angles directly; they turn them into foot positions with the forward kinematics at power-up ({{boot}}). The comments give the resulting heights as about 148 mm and 99 mm. The code works them out as 146.2 mm and 95.9 mm, so the comments are a little out of date; nothing depends on them.

`MOVE_DEG_PER_S` [[robot_config.h 83-84]] is only used by the calibration program, which moves joints one at a time.

## defaults | The calibration defaults

Each joint has a PCA9685 channel, a centre pulse, a direction and a scale [[robot_config.h 86-91]]. The defaults [[101-106]] are what the robot uses until a table is saved to flash, and the comment above them [[93-100]] is a log of how they were measured and changed, with dates.

The scale, 2.2 ticks per degree for every joint, is what an MG996R's nominal range gives:

    2000 µs over 180°  =  11.1 µs per degree
    11.1 µs / 4.88 µs per tick  ≈  2.28 ticks per degree

The direction is −1 where the servo is mounted so that a bigger joint angle needs a smaller pulse. Mirror-image legs mostly have opposite directions, but not always: the horns were fitted by hand.

## geometry | Leg geometry

The seven lengths at the end [[robot_config.h 108-117]] are the whole of the robot's shape as far as the code is concerned. They were measured in the assembled CAD model, not on the printed parts. `FOOT_RADIUS` is there because the "foot" in all the maths is the centre of the rounded tip, not the point that touches the ground.

# calibration | The calibration table

`servo_cal.h` turns a joint angle into a pulse and keeps the table that does it in flash. It is short, and every program after the second uses it.

## calib-line | One straight line per joint

The whole of the calibration is a straight line for each joint [[servo_cal.h 65-73]]:

    pulse = centre + dir × ticksPerDeg × (angle − reference angle)

At the reference pose the bracket is zero and the pulse is the centre, which is why the centres can be found by eye. For the front-right femur at the standing pose, with the defaults:

    300 + 1 × 2.2 × (−58 − 0) = 172.4  →  172 ticks

`ticksToAngle` is the same line solved the other way, used by the calibration program to say which angles a joint can reach within the pulse limits. The reference angle comes from `refAngle`, which uses the joint-number arithmetic of {{units}} [[servo_cal.h 63]].

## flash | Keeping the table in flash

The table is stored with the ESP32's `Preferences` library under the name `servocal`, as one block of bytes [[servo_cal.h 49-61]]. `saveCal` writes it, then reads it back through `loadCal` and compares it byte for byte [[59-60]], so a write that didn't take is reported rather than discovered at the next power-up.

`loadCal` accepts what it finds only if three things match: the table format's version number, a fingerprint of the defaults, and the size [[33-47]]. If any of them doesn't, it falls back to `DEFAULT_CAL` and returns false, and the program says at startup which one it is using [[robot.cpp 915-918]].

## fingerprint | The fingerprint

The fingerprint deserves a closer look [[servo_cal.h 14-31]]. When someone edits `DEFAULT_CAL` in the code, they mean the new values to be used. But a table saved earlier would still be in flash, and would quietly win. So the code hashes the defaults (FNV-1a, a simple 32-bit hash) and saves the hash next to the table; when the defaults change, the hash no longer matches and the saved table is ignored.

The hash is taken field by field [[25-28]] rather than over the struct's bytes. A `ServoCal` is 12 bytes, of which four are padding the compiler inserts to align `center` and `ticksPerDeg`, and hashing those would hash whatever they happen to contain. The table itself is saved as raw bytes, padding included [[55]], which is harmless: the same bytes come back.

# boot | Power-up

From here on the commentary follows `robot.cpp`, the program the robot runs. Its first 60 lines are a manual: what each part does and every command [[robot.cpp 1-60]].

## setup | setup()

`setup` [[robot.cpp 885-923]] brings the hardware up in a careful order.

The servo bus comes first [[888-892]]. If the PCA9685 doesn't answer, the program says so and carries on: the WiFi and the commands still work, which helps when finding out what is wrong. The oscillator frequency must be set before the PWM frequency, since the second is computed from the first.

Then, before anything else, every output is switched off [[893]]. The PCA9685 keeps its registers for as long as it has power, and the ESP32 can restart without the driver losing power (after an upload, for instance). Without this line, servos could keep holding whatever they were last told.

The IMU is started and its saved zero loaded [[894-902]]. At power-up the robot is lying still, so this is the moment to measure the gyro's bias: what it reads when nothing turns ({{gyro-bias}}).

The calibration table is loaded [[904]], and then the poses of {{poses}} are turned into numbers the body code can use [[905-913]]. The forward kinematics gives the standing foot position in its leg frame, about (−5.1, 0, −146.2) mm. Its height is the body's standing height, and its forward offset becomes `footForward`: where every foot stands relative to its femur axis, for as long as the program runs.

Last come the network: the WiFi access point with its UDP port, and the web server [[921-922]].

# mainloop | The main loop

## loop | loop()

`loop` [[robot.cpp 925-953]] has no scheduler and no tasks. It does five things in turn as fast as it can, and only the fourth is tied to the clock:

- gather characters from the serial port into a line, and run it when the line ends [[926-935]];
- read any UDP packets from the Linux client [[936]];
- stop walking if the gamepad has gone quiet [[937]];
- every 20 ms, update the tilt filter and move the robot one step [[939-948]];
- twice a second, print the tilt if asked [[949-952]].

None of these normally waits, so a pass takes well under a millisecond. A few things do block: switching the servos on, one every 40 ms ({{switch-on}}), zeroing the IMU, which averages readings for a second or so ({{zero}}), and sending the 8 KB web page.

## tick | The 20 ms tick

The robot is updated every `UPDATE_MS` [[robot.cpp 114-116]], 20 ms, because that is one servo frame. The PCA9685 sends each servo one pulse per frame, so a new value written more often than that would only replace one the servo never saw.

The tick is taken when at least 20 ms have passed, and the next one is timed from *now*, not from when this one was due [[939-941]]. A late tick is therefore not made up for. The gait advances by a fixed amount each tick, not by the real time that passed [[391]], so when the loop runs late the walk slows slightly instead of jumping. The tilt filter does the opposite: it integrates the gyro, and an integral needs the real time, so it is given the measured interval, capped at 0.1 s for the first call when the interval is meaningless [[942-946]].

# commands | Commands

## interpreter | One interpreter, three ways in

Every command, whether typed in the serial monitor, sent by the web page or produced by a key on the Linux client, goes through `runCommand` [[robot.cpp 559-657]]. It takes a `Print &` to write its replies to. For the serial monitor that is `Serial`; for the web page it is a `StringPrint` [[815-823]], a `Print` that collects what is written into a string so the reply can carry it back to the browser ({{web}}).

A command is a letter and its arguments [[562-567]]. Numbers are read with `sscanf`, and the count it returns is checked, so a command with too few numbers prints its usage instead of acting on garbage [[587-590]].

## relative | Commands are relative to where the body is going

Before a command changes anything it copies `moveTarget`, the pose the body is heading for [[robot.cpp 569]]. So `b 150` changes only the height and keeps the shift and tilt that the last command asked for, even if the body hasn't got there yet. Taking the current pose instead would quietly drop the rest of a move that is still in progress.

The commands that move the body need the servos to be on [[570-575]]; `h` and `z` switch them on themselves.

## h-z | Stand and rest

`h` and `z` set the stride target to zero before moving [[robot.cpp 580-585]]. Walking does not stop at once: the stride eases out and the feet finish their step ({{ease}}) while the body moves.

## g | Changing the gait while walking

`g` changes the step height and step rate on the spot [[robot.cpp 616-631]]. The rate is safe to change mid-step: the phase carries on from where it was, only faster or slower. The height is not eased. A foot in the middle of its swing is at nearly the full step height, so changing `g 20 1` to `g 40 1` lifts it by almost 20 mm in a single tick. It is a small jolt rather than a fault, but it is the one place where a command makes a foot jump.

## print | Reports

`printBody` reports the pose the body is heading for, the gait and the levelling [[robot.cpp 470-491]]; `printPose` adds each leg's foot position and joint angles, computed for planted feet [[493-509]]. The serial handler prints the pose after every command that ran [[659-663]], which is why `p` does nothing itself [[648-649]].

# moving | Moving the body

## move-body | moveBody

A pose change is not applied at once; it becomes a move from where the body is to where it should be, spread over several ticks [[robot.cpp 340-362]]. Before anything moves, three checks are made, in this order:

- the target is within the limits [[324-338]]: height between rest and 190 mm, shift within 50 mm, every angle within 20°. The legs can reach further than this, but past these the robot tips over or the servos can't hold it [[79-84]];
- if the servos are off, the rest pose they will be switched on in can be reached [[345-351]];
- every pose on the way can be reached ({{path}}).

Only then are the start, target and duration stored [[358-361]]. The move starts from `pose`, where the body is now, so a new command in the middle of a move turns smoothly towards the new target instead of jumping back to the old start.

## along | Straight lines through pose space

A move is a straight line in the six numbers of the pose: `along` mixes each one linearly [[robot.cpp 172-178]]. `moveTime` gives one duration for the whole move, from whichever part is slowest: the shift and height together at 40 mm/s, or the largest angle change at 20°/s [[180-190]] [[75-78]]. Every part then arrives together. From rest to standing, the height changes by about 50 mm, so the body takes 1.25 s to rise.

Mixing angles linearly is not how rotations really compose, but for turns of 20° or less the difference is far too small to see.

## path | Checking the whole path

`pathIsReachable` checks every pose the move will pass through, one per tick, not just the end [[robot.cpp 260-275]]. A leg could reach the start and the end of a move and still pass through a pose it can't reach on the way, for example when the body lowers and shifts at the same time. Checking the actual poses the servos will be sent means a move either runs from start to finish or does not start.

## switch-on | Switching on

When the servos are off nobody knows where the legs are, so the first move starts from the rest pose, which is close to how the robot lies when limp [[robot.cpp 345]]. `driveServos` sends all twelve pulses, but while the legs are off it waits 40 ms after each one [[295-306]]. Twelve servos jumping to a position at the same moment draw a burst of current that can pull the supply down; one at a time, the whole switch-on takes about half a second.

Switching off sets the full-off bit, 4096, on every channel [[313-320]], which stops the pulse altogether rather than sending a zero-length one. The servos go limp. Switching off also forgets the move, the walk and the levelling correction, since none of them means anything once the legs are loose.

# body | Body kinematics

`body_kinematics.h` answers one question: if the body is in a given pose and a foot is at a given place on the ground, where is that foot relative to its own leg? Its answer goes straight into the leg's inverse kinematics.

## frames | Two frames

The *ground frame* is fixed to the floor under the robot; the *body frame* moves with the body. They share axes (forward, left, up), and with the body at its neutral pose the body frame sits straight above the ground frame's origin at the standing height [[body_kinematics.h 9-16]]. The ground frame's "up" is measured from the foot centres, not the floor, so a planted foot is at up = 0.

The essential point is in the comment at [[18-20]]: the feet stay put and the body moves, so moving the body forward 20 mm moves every foot 20 mm *back* relative to its leg. All of body control is this one idea applied to six numbers.

## legs | Where the legs are

`legOrigin` places each leg frame's origin in the body frame [[body_kinematics.h 58-64]]: half the body length forward or back, half the body width plus `COXA` to the side. The tables `LEG_FRONT` and `LEG_SIDE` [[45-49]] supply the signs, so one line of code serves all four legs.

`groundFoot` says where a foot stands: straight under its leg origin, `footForward` in front of the femur axis [[66-72]]. Since the hip is at 0 in the standing pose, the leg hangs straight down from its shoulder and the feet stand exactly as wide apart as the shoulders.

## rotate | Undoing the body's rotation

To find a foot relative to the tilted body, the vector from the body centre to the foot must be turned *back* by the body's rotation [[body_kinematics.h 74-99]]. The body is taken to have turned roll first, then pitch, then yaw; undoing that goes in the opposite order: yaw, then pitch, then roll [[86-97]]. Each step is a plane rotation by the negative angle about one axis.

The signs are the subtle part. By the right-hand rule, a positive turn about the left axis takes the nose *down*, so the nose-up pitch the rest of the code uses is a negative turn [[79-81]]. A positive turn about the forward axis lifts the left side, which is right side down, the same sign as `roll`, so roll needs no change [[82-84]]. Yaw about the up axis is positive to the left, as it already is.

## in-leg | Into the leg frame

`footInLegFrame` puts it together [[body_kinematics.h 101-113]]: subtract the body's position from the foot's, turn the result into the body frame, subtract the leg's origin. The last step multiplies the sideways part by `LEG_SIDE` [[112]], so that "outward" means left for a left leg and right for a right leg. The leg kinematics never needs to know which side it is on.

# ik | Leg kinematics

`leg_kinematics.h` converts between a foot position in a leg's frame and that leg's three joint angles. Its two diagrams [[leg_kinematics.h 24-42]] are worth looking at before the code.

## leg-frame | The leg frame

Each leg's frame has its origin on the hip axis, moved `COXA` (61 mm) outward [[leg_kinematics.h 8-16]]. That offset is chosen so that a leg hanging straight down, hip at 0, has its foot at outward = 0. The upper and lower leg swing in a plane that sits `COXA` out from the hip axis; the hip joint tilts that whole plane in and out.

The angle conventions are the calibration's [[18-22]]: hip 0 is straight down, femur 0 is vertical, knee 0 is straight. So the knee angle is how far the leg is *bent*, not the angle between femur and tibia.

## hip | The hip, from the front

Looking along the robot from the front, the hip axis is a point, and the foot is `side` across and `up` above it [[leg_kinematics.h 72-74]]. The leg plane passes `COXA` away from the hip axis, so the foot's distance from the axis, the leg's length in its plane, and `COXA` form a right triangle:

    hipToFoot² = side² + up²
    legLength  = √(hipToFoot² − COXA²)

The hip angle is the direction to the foot, measured from straight down, less the direction the foot would be in with the hip at 0 [[83-85]]. If the foot is closer to the axis than `COXA`, there is no such triangle and the leg can't reach it [[78-79]].

With the foot at standing height and 20 mm further out, for example, `legLength` is 155.6 mm and the hip comes out at 7.6°.

## knee | The knee and femur, from the side

In the leg plane, the femur axis is `COXA_OFFSET` below the hip axis [[leg_kinematics.h 88-89]]. From there, the foot is `forward` ahead and `down` below, at a straight-line distance `reach` [[91]]. If that is longer than the femur and tibia together, or shorter than their difference, the leg can't reach it [[92-93]].

The femur, the tibia and the reach make a triangle, and the law of cosines gives the knee bend [[95-99]]:

    reach² = FEMUR² + TIBIA² + 2 · FEMUR · TIBIA · cos(knee)

The plus sign is because the knee angle is the bend from straight: at 0 the reach is the full FEMUR + TIBIA. The cosine is clamped to −1..1 before `acosf`, since rounding can push it just outside when the leg is nearly straight. `acosf` only returns 0 to 180°, so the knee always bends the same way.

The femur is then pointed at the foot and turned back by the angle the bent knee puts between the femur and the line to the foot [[101-106]]. For the standing foot, `reach` is 136.3 mm, which gives knee 107.0° and femur −58.0°, the standing pose again.

## forward | Forward kinematics

`legForward` goes the other way [[leg_kinematics.h 112-130]]: in the leg plane the femur and tibia add up to a point `down` and `forward` of the hip axis (the tibia's direction is the femur's plus the knee bend), and the hip turns that plane about its axis. The robot uses it once, at power-up, to turn the standing and rest poses into foot positions ({{setup}}). The PC test runs both functions back to back over a grid of foot positions and checks that they give the same foot back, and checks the angles against the simulator's own IK.

# gait | The gait

`gait.h` says where each foot is, relative to where it stands, at any moment of the step cycle. `robot.cpp` decides when to step and how big the step is.

## cycle | The step cycle

A cycle runs from phase 0 to 1 [[gait.h 9-20]]. Each foot spends three quarters of it on the ground (stance) and a quarter in the air (swing) [[45-46]]. The legs are offset in pairs [[47-48]]: front-left with rear-right, front-right with rear-left, half a cycle apart. That is a trot, the diagonal pairs taking turns.

`allFeetDown` is true when no foot is in its swing [[87-92]]. With these numbers that happens for phase 0 to 0.25 and 0.5 to 0.75: twice a cycle all four feet are down, and in between one diagonal pair is in the air.

## stance | Stance: the foot slides under the body

During stance a planted foot stays put on the ground while the body moves over it, so relative to the body it travels backwards in a straight line, from half a stride ahead to half a stride behind [[gait.h 115-118]]. It also presses down by `stepDepth`, 2 mm at the middle of the stance, along a half sine [[119-120]]. That small push loads the planted foot just as the other pair lifts. It is only applied while there is a stride, so a robot standing on the spot doesn't bob.

## swing | Swing: the Bézier curve

The swing lifts the foot and carries it forward to where the next stance starts. Its path is a Bézier curve with 12 control points, a polynomial of degree 11 [[gait.h 50-61]]. The points along the stride (in half strides) and up (in step heights) are listed in two tables, and `swingCurve` sums the 12 Bernstein terms [[63-74]]:

    B(t) = Σ  C(11, i) · tⁱ · (1 − t)¹¹⁻ⁱ · Pᵢ      for i = 0 … 11

The binomial coefficient is built term by term instead of from factorials [[71]].

A Bézier curve starts at its first point and ends at its last, so the swing begins exactly where the stance ended (−½ stride, on the ground) and ends exactly where the next stance begins (+½ stride, on the ground). The direction at each end is set by the first two and last two points. Up, both pairs are zero, so the foot leaves and meets the ground with no vertical speed. Along, the second point is behind the first (−1.4 after −1.0), so the foot first moves further back before it swings forward; the curve reaches 0.18 of a stride behind the lift-off point, and overshoots 0.15 of a stride past the landing point before settling back. The highest point is 0.97 of the step height, a little after mid-swing. These are Leika's curves; the simulator uses the same ones [[32-33]].

## turning | Turning

For a turn, each foot gets its own stride [[gait.h 94-104]]. Turning the body by an angle about its centre moves a planted foot, relative to the body, along an arc around the centre. Over one stance the foot goes from half the turn on one side to half on the other; the straight chord between those two points is

    chord = 2 · sin(turn / 2) · (distance from the centre)

at right angles to the line from the centre. A foot at (forward, left) gets the stride (−left, forward) multiplied by 2 sin(turn / 2), added to the body's own stride. The foot moves in a straight line along that chord rather than the arc; at 15° they are never more than about a millimetre apart. For the front-left foot, about 98 mm ahead of the centre and 100 mm to the left, a 15° turn gives a 36 mm stride.

## distance | How far a stride goes

The stride is how far a planted foot slides during its stance, which is three quarters of a cycle. Some foot is always planted, and the body moves at the planted foot's speed, so in a whole cycle the body moves the stride divided by three quarters [[gait.h 28-30]]:

    distance per cycle = stride / STANCE_FRACTION = 4/3 × stride

A 60 mm stride carries the body 80 mm per cycle if nothing slips. In the simulator it covers about 66 mm, a little over 80% of that.

## ease | Easing the stride

`walk` only sets `strideTarget` [[robot.cpp 364-376]], after checking that the stride is within the limits and that a whole cycle of it can be reached ({{reach}}). `updateGait` moves the stride in use towards the target by at most 0.8 mm (and 0.2°) a tick [[380-386]] [[91-93]]. A full 60 mm stride takes 1.5 s to build up. This matters most for a foot in stance: its position depends on the stride, and a sudden change would make a planted foot jump on the ground.

## stop | Starting and stopping

The phase moves on only while the feet are stepping [[robot.cpp 387-391]]. Asking for a stride starts them stepping straight away; the stride grows from zero, so the first steps are small. When the target goes back to zero, the stride eases down, and the feet keep stepping until both the stride and the target are zero *and* all four feet are down [[392-394]]. The robot always stops standing on four feet, never with a leg in the air.

# to-pulses | From feet to pulses

## feet-to-pulses | The chain

`feetPulses` is where everything meets [[robot.cpp 225-252]]. For each leg:

- the foot's place on the ground, plus the gait's offset if walking [[232-238]];
- that position in the leg's frame, for the body's pose ({{in-leg}}), and the joint angles for it ({{knee}}) [[241]];
- the pulse for each joint from the calibration line ({{calib-line}}), rounded to a whole tick [[211-223]].

Any step can fail: the leg can't reach the foot, or a joint would need a pulse outside 70..600. Either way `feetPulses` returns the first leg that fails and why, and nothing is sent. A refused pose leaves the servos where they were, which is safer than a pose with one leg clipped to its limit.

## update | One tick

`updateRobot` [[robot.cpp 432-464]] is the 20 ms step. The body takes its step along the move [[437-441]], the feet their step along the gait [[442]], the levelling correction its step [[443-444]]. If none of them moved, nothing is sent [[445-446]]. Otherwise all twelve pulses are worked out for the new state and sent.

The early return also keeps the servo bus quiet. Each pulse is a separate I2C write of about six bytes, so twelve of them take something like 7 ms at the bus's default 100 kHz, a third of the tick, by an estimate from the bytes sent.

## fail | When a pose can't be reached

The pose and stride were checked when they were asked for, but the levelling correction was not, and the body can still move while walking. So `updateRobot` deals with failure itself [[robot.cpp 450-462]]. If the new levelling correction is the problem, it is taken back and the pose tried again. If the pose still can't be reached, this tick is skipped and the stride target set to zero; the stride eases down and the feet come back within reach. The robot slows to a stop rather than freezing mid-step.

## reach | Checking a stride

`strideIsReachable` [[robot.cpp 277-291]] runs `feetPulses` at 100 phases through one cycle at the requested stride, for the pose the body is heading to. The limits on the stride itself [[86-90]] are well inside the legs' reach; the check catches the combinations, such as a long stride with the body shifted forward and lowered.

# imu | The IMU and levelling

## mpu | Talking to the MPU6050

`imu.h` drives the GY-87's MPU6050 on the second I2C bus directly, without a library. `imuBegin` checks that the chip answers and writes four registers [[imu.h 40-53]]: wake up with the X gyro as the clock (steadier than the internal oscillator), the most sensitive ranges for both sensors, and the chip's own low-pass filter at 5 Hz, which removes the servos' buzz before it reaches the code [[47-50]].

`readMotion` reads all 14 bytes of measurements in one transfer starting at register 0x3B [[85-100]]: accelerometer X, Y, Z, temperature, gyro X, Y, Z, each a 16-bit big-endian number. The counts are scaled by the ranges' sensitivities [[29-31]] to g and degrees per second. There is no check that all 14 bytes arrived. If the IMU's wires come loose while running, the reads return garbage rather than an error, and the tilt with it.

## chip | Into the robot's directions

`chipToRobot` [[imu.h 66-78]] turns a reading in the chip's axes into the robot's. Upside down, the board is turned over about its X axis, so Y and Z change sign [[68-73]]. Then X and Y are rotated back by the mounting angle [[74-77]]. With the X arrow pointing left (90°), the chip's X reading becomes the robot's left and its Y becomes the robot's backward.

## tilt | Tilt from gravity

Standing still, the accelerometer feels only gravity, so the direction of its reading is the direction of down [[imu.h 104-113]]. Lying level, it reads (0, 0, 1 g). Pitching the nose up moves some of gravity onto the forward axis, and rolling right side down moves some onto the left axis:

    pitch = atan2(forward, √(left² + up²))
    roll  = atan2(left, up)

Pitch is measured against the whole of the rest of the vector rather than just `up`, so it stays right when the body is rolled as well. `readRawTilt` averages by adding readings without dividing [[115-128]]; the angles depend only on the ratios, so the sum gives the same answer as the mean.

## gyro-bias | The gyro's bias

A gyro reads a little off zero even when nothing moves, and adding that error up over time makes the angle drift. `measureGyroBias` averages 200 readings, 2 ms apart, [[imu.h 130-143]], and the filter takes the result off every reading. It is measured at power-up, when the robot lies still [[robot.cpp 896-898]], and again whenever the IMU is zeroed.

## filter | The tilt filter

While walking, the body's own accelerations, rocking with every step, swamp gravity, and the accelerometer's tilt jumps about. The gyro is not thrown off by acceleration, but its angle drifts. `TiltFilter` [[imu.h 150-184]] combines the two, an arrangement called a complementary filter.

Each update, the estimate first turns by what the gyro measured over the interval [[177-178]]. The gyro measures by the right-hand rule, so nose-up pitch is the negative of the turn about the left axis [[172-176]], the same sign question as in {{rotate}}. Then the estimate moves a small fraction of the way towards the accelerometer's tilt [[179-182]]:

    pull = dt / (T + dt)          T = TILT_FILTER_SECONDS = 2 s

Every 20 ms that fraction is about 1%. Over a few seconds the accelerometer pulls out any drift, while each jolt of a step moves the estimate by only 1% of itself. `T` is the time constant: a longer one averages the rocking better and corrects drift more slowly [[145-148]].

The differences are wrapped with `remainderf` to −180..180° before use, so an estimate near ±180° doesn't run the long way round.

## zero | The zero

The tilt is measured against the IMU's own idea of level, which differs from the body's by however crooked the board is mounted. The zero, saved in flash [[imu.h 186-200]], is taken off every reading [[202-208]].

The two programs take the zero differently. The calibration program assumes the body is level when you send `i0`, because it is sitting on a flat box [[calibrate.cpp 309-316]]. The robot program allows for the pose it is holding: if it is standing pitched 5° nose up on a flat floor, the IMU should read 5° up, so the zero is the reading less the pose [[robot.cpp 529-541]]. It also measures the gyro bias again, since the robot is still. Zeroing takes a second or so and is refused while walking.

## level | Levelling

With levelling on, `updateLevel` adjusts a correction to the body's roll and pitch [[robot.cpp 402-430]]. The comment states the relationship it relies on [[407-410]]: the tilt measured against gravity is the tilt asked for, plus the correction, plus the slope of the ground. Each tick the correction moves by a fraction of the difference between asked and measured [[427-428]]:

    correction += gain × dt × (asked − measured)
               =  gain × dt × (−correction − slope)

The correction stops changing when it equals minus the slope: the body is then level, or at the tilt asked for, and the legs take up the slope. Written this way it is an integral controller, and it settles with a time constant of 1 / gain: 0.67 s standing, 3.3 s walking [[103-108]]. The correction is limited to 15° each way [[109-110]], and when levelling is switched off it eases back to zero at 10°/s instead of snapping back [[412-417]].

The dated note at [[418-420]] records why the walking gain is low. Levelling once ran with the accelerometer alone: it took the rocking of the steps for tilt, corrected for it, which rocked the body more, and the correction ran to its limit within 1.5 seconds. The filter and the slower gain together cured it.

# network | WiFi and the web page

## ap | The access point and the UDP port

The robot runs its own WiFi network rather than joining one [[wifi.h 25-34]], so it works anywhere, with no router. Its address on that network is always 192.168.4.1. A UDP port takes packets from the Linux client, and `udpLoop` reads all that have arrived each pass of the loop [[36-56]]. Two kinds of packet are understood: exactly four bytes is a key code, sent big-endian [[48-51]]; text beginning `stride` is a walking stride from the gamepad [[52-54]]. Anything 64 bytes or longer is thrown away unread [[39-43]].

The access point's password is in the source [[16-18]]. It is masked in this listing, but in the repository it is plain text, and the repository is public, so anyone who reads it can join the robot's network and drive it.

`wifi.h` is shared by two programs that do different things with the same keys, so it only declares `onKey` and `onStride` [[22-23]] and each program defines them: `robot.cpp` and, for the calibration program, `calibrate_keys.h`. Line [[9]] is the same declaration again, sitting in the middle of the comment that describes it; it looks like a comment line that lost its `//`. It does no harm, since a function may be declared twice.

## web | The web server

`webBegin` sets up two addresses [[robot.cpp 868-881]]: `/` returns the page, and `/cmd?c=` runs one command through `runCommand`, collecting what it prints, and replies with the robot's state as JSON. `sendState` builds that reply with `snprintf` into a 600-byte buffer [[840-866]]; the longest it can be is about 400 bytes. The message is appended through `jsonString`, which escapes quotes, backslashes and line breaks [[825-838]].

The reply includes the robot's limits [[850-854]], and the page sets its sliders' ranges from them, so the page can't offer a value the firmware would refuse.

## page | The page

The page is one HTML file held in a C++ raw string [[robot_page.h 8]], so it is compiled into the program and needs no file system. Each button sends a command, and each slider sends its group's command as it moves [[116-124]] [[177-184]].

A slider moved quickly produces many commands. `send` keeps at most one request in flight; while it is out, only the newest command waits, and older ones are dropped [[126-140]]. The robot never falls behind a finger on a slider.

The reply decides what the sliders show [[144-175]]. After a button, or when a command was refused, they are set from the robot's state, so they always show what the robot is really doing [[156-158]]; while a slider is being dragged, they are left alone.

# client | The Linux client

## evdev | Reading the controller

`pc_controller.cpp` runs on a Linux PC, not on the robot. It reads a gamepad or keyboard directly from `/dev/input`, which is why it needs `sudo` or membership of the `input` group [[pc_controller.cpp 16-20]]. To find the right device it asks each one which keys and axes it has [[71-92]]: a keyboard has A, Z and Escape; a gamepad has the bottom face button and a stick. This skips the power button, the lid switch and the DualSense's touchpad, which also appear as input devices.

When it uses the keyboard, it takes it for itself (`EVIOCGRAB`), so the keys don't also type into the terminal [[302-313]]. The terminal then never sees Ctrl+C, so the program watches for it itself [[337-347]].

## keys | Keys

Every key press is sent as its Linux key code, four bytes, and the robot decides what it means [[pc_controller.cpp 342-350]] [[robot.cpp 695-777]]. The client knows nothing about commands; the meaning of each key lives on the robot, next to the commands it runs. The d-pad arrives as an axis, not as buttons, and is sent as the arrow keys [[pc_controller.cpp 351-359]].

## stick | The stick and the watchdog

The right stick walks the robot [[pc_controller.cpp 238-246]]. Each axis is read as −1..1, with a dead zone of 12% around the centre; the rest of the travel is stretched back to 0..1, so the stride starts from zero at the dead zone's edge instead of jumping to 12% [[219-227]]. Values are rounded to whole millimetres and half degrees so that a trembling thumb doesn't send a new stride every few milliseconds.

The client sends the stride when it changes and repeats it every 100 ms while the stick is pushed [[368-381]]. On the robot, `onStride` acts only on a change [[robot.cpp 781-793]], and `checkStick` stops walking if a pushed stick has not been heard from for 500 ms [[795-805]] [[123-126]]. The repeats exist for that check. If the WiFi drops or the client crashes with the stick pushed, the robot stops by itself within half a second. If the single packet that says the stick was released is lost, the same check stops the robot.

One consequence of acting only on changes: if a stride is refused (the legs off, or out of reach), holding the stick still won't try it again; it has to move.

# steps | The bring-up programs

The four programs before `robot` were written and used in order, each testing one more layer of the robot. They are still useful when something goes wrong.

## scan | Step 1: i2c_scan

The scanner tries every address on both buses and lists what answers, naming the parts it knows [[i2c_scan.cpp 11-35]] [[37-53]]. If the IMU bus is completely silent, it swaps the two pins and tries again [[71-85]]; if something answers that way round, SDA and SCL are crossed and it says which constants to swap. Then it puts the pins back.

## servo-tool | Step 2: servo_tool

`servo_tool` sends raw pulses to any channel [[servo_tool.cpp 1-15]], with no calibration at all, and still keeps every pulse within the pulse limits [[73-78]]. It names each channel from `DEFAULT_CAL` [[48-57]], so the joint on a channel is clear while hunting for a centre. The sweep moves one tick per 20 ms, so it crosses the whole 70..600 range in about ten seconds [[135-144]].

## calibrate | Step 3: calibrate

`calibrate` builds the table of {{calib-line}} and saves it. It drives joints by angle, slowly, at 40°/s each [[calibrate.cpp 377-388]], and like the robot switches servos on one at a time, in the rest pose where the rest pose is within reach [[85-106]].

The `k` command fits the line from two measurements [[calibrate.cpp 167-202]]. Move a joint to an angle you can check, such as straight or square, adjust until it is exact, and mark it; then do the same at a second angle at least 30° away. Two points fix a line:

    slope  = (pulse₂ − pulse₁) / (angle₂ − angle₁)      ticks per degree, signed
    centre = pulse₂ + slope × (reference angle − angle₂)

The sign of the slope is the direction, its size the scale [[185-189]]. A slope outside 1 to 5 ticks per degree is not believable for an MG996R and is refused [[178-184]]. The new line passes through the current pulse, so the joint does not move when the table changes [[190-191]].

`calibrate_keys.h` maps the Linux client's keys onto the same commands [[calibrate_keys.h 18-122]]; the gamepad's sticks do nothing here [[124-125]].

The level readout [[calibrate.cpp 140-151]] turns the tilt into millimetres: how much lower the front hips are than the rear, and the right than the left. That is the number to fix by nudging a centre.

## leg-ik | Step 4: leg_ik

`leg_ik` moves one foot, or all four, to a position in millimetres [[leg_ik.cpp 1-29]], using the same `legInverse` the robot does. Feet move in straight lines at 50 mm/s [[41-46]], and the whole line is checked every 2 mm before the move starts [[123-133]], the one-leg version of {{path}}. A leg that is off is switched on at the rest pose or, if a joint can't quite reach rest, at the first point on the way to the target that it can reach [[161-172]].

#* notes | Notes and loose ends

## loose | Things noticed while reading

Reading code line by line turns up things that running it doesn't. None of these stops the robot working.

- The WiFi password is in the public repository [[wifi.h 17]] ({{ap}}). Moving it to a file listed in `.gitignore`, and changing it, would keep it private.
- A declaration has slipped out of its comment [[wifi.h 9]].
- Changing the step height while walking makes a swinging foot jump [[robot.cpp 630]] ({{g}}).
- `readMotion` doesn't check that all 14 bytes arrived [[imu.h 90-96]] ({{mpu}}).
- The comments give the standing and rest heights as about 148 and 99 mm; the code computes 146.2 and 95.9 [[robot_config.h 77-82]] ({{poses}}).
- `pc_controller.cpp` keeps its own copies of the largest stride and turn [[pc_controller.cpp 47-50]]. They match `robot.cpp` [[robot.cpp 88-90]] today, and nothing makes them stay matched; the robot checks every stride anyway, so a mismatch would mean refused strides rather than a fault.
