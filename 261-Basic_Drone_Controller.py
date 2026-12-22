from controller import Robot
from enum import Enum, auto
import math
import os
import sys

NAME = ""

def get_waypoints():
    waypoints = [
    [12.94, 3.66, 2.38],
    [21.15, 3.32, 4.57],
    [26.80, 0.53, 6.90],
    [36.23, 2.74, 3.12],
    [41.48, 0.01, 6.14],
    [49.00, 1.78, 2.84]
    ]
    return waypoints                     

WAYPOINTS = get_waypoints()

LANDING_PAD = [60.0, 0.0]        # x, y of the finish landing pad (m)
PAD_HEIGHT = -0.03               # height of the landing pad surface (m)

# =====================================================================
# Flight settings
# =====================================================================

TAKEOFF_ALTITUDE = 0.0           # height to climb to before the first gate (m)
POSITION_GAIN = 0.40             # how hard to lean toward the target
POSITION_DAMPING = 0.27          # how hard to push back against speed
LEAD = 1.60                      # how far ahead of the drone to aim (m): bigger = faster
TRANSIT_LEAD = 3.0               # LEAD used on the way to the landing pad (m)
MAX_TILT = 0.1144                # the most the drone may lean (radians)
CLIMB_RATE = 1.7                 # fastest the target altitude changes (m/s)

APPROACH_DISTANCE = 3.0          # line up this far in front of each gate (m)
LINE_UP_DISTANCE = 0.6           # how close to the line-up point counts as lined up (m)
LINE_UP_HEIGHT = 2.1             # how close to the gate's altitude counts as lined up (m)
LINE_UP_SPEED = 1.0              # must be slower than this to count as lined up (m/s)
PASS_DISTANCE = 1.7              # aim this far past the gate when flying through (m)
PASSED_DISTANCE = 0.5            # past the gate by this much counts as passed (m)

PAD_CRUISE_ALTITUDE = 1.0        # height to fly at on the way to the pad (m)
PAD_ARRIVE_DISTANCE = 0.4        # how close to the pad before landing (m)
PAD_ARRIVE_SPEED = 1.0           # must be slower than this before landing (m/s)
LANDING_RATE = 1.0               # descent speed while landing (m/s)
LANDED_HEIGHT = 1.0              # landed when this close to the pad height (m)

# =====================================================================
# Safety checks
# =====================================================================

# Safety Limits
GEOFENCE_MIN_X = -5.0
GEOFENCE_MAX_X = 70.0
GEOFENCE_MIN_Y = -10.0
GEOFENCE_MAX_Y = 15.0
GEOFENCE_MAX_ALTITUDE = 12.0

RETURN_ALTITUDE = 10.0           

LOW_BATTERY_PERCENT = 20
MAX_FLIGHT_TIME = 600

# Safety Test
FORCE_LOW_BATTERY = False
FORCE_GEOFENCE = False
FORCE_FLIGHT_TIME = False
FORCE_AFTER = 40.0

# =====================================================================
# Timing
# =====================================================================

SETTLE_TIME = 1.0
COURSE_INFO_WAIT = 1.0
LED_BLINK_PERIOD = 0.5

class FlightState(Enum):
    TAKEOFF = auto()
    LINE_UP = auto()
    PASS_GATE = auto()
    TO_PAD = auto()
    LAND = auto()
    RETURN_HOME = auto()
    EMERGENCY_LAND = auto()

class LedMode(Enum):
    OFF = auto()
    SOLID = auto()
    BLINK = auto()
    ALTERNATE = auto()


class SafetyStatus(Enum):
    CRUISE = auto()
    RETURN_HOME = auto()
    EMERGENCY_LAND = auto()

# =====================================================================
# Helper functions
# =====================================================================

def clamp(value, low=-1.0, high=1.0):
    return max(low, min(high, value))

def position_command(error, speed, gain=POSITION_GAIN, damping=POSITION_DAMPING):
    return clamp(gain * error - damping * speed, low=-MAX_TILT, high=MAX_TILT)

def line_up_point(gate_index):
    gate_x, gate_y, gate_alt = WAYPOINTS[gate_index]
    x = gate_x - APPROACH_DISTANCE
    if gate_index > 0:
        x = max(x, WAYPOINTS[gate_index - 1][0] + PASSED_DISTANCE)
    return [x, gate_y, gate_alt]

def safety_check(percent, flight_time, position):
    x, y, altitude = position
    forcing = flight_time > FORCE_AFTER     
    
    if (FORCE_LOW_BATTERY and forcing) or percent < LOW_BATTERY_PERCENT:
        return SafetyStatus.EMERGENCY_LAND
    if ((FORCE_GEOFENCE and forcing) 
    or x > GEOFENCE_MAX_X or x < GEOFENCE_MIN_X
    or y> GEOFENCE_MAX_Y or y < GEOFENCE_MIN_Y
    or GEOFENCE_MAX_ALTITUDE < altitude):
        return SafetyStatus.RETURN_HOME    
    if (FORCE_FLIGHT_TIME and forcing) or flight_time > MAX_FLIGHT_TIME:
        return SafetyStatus.RETURN_HOME
    return SafetyStatus.CRUISE

# =====================================================================
# Console messages
# =====================================================================

def print_flight_header(robot, timestep):
    controller_name = os.path.splitext(os.path.basename(sys.argv[0]))[0]

    _, level = "(unknown)", "(unknown)"
    for _ in range(int(COURSE_INFO_WAIT * 1000 / timestep)):
        info = robot.getCustomData().strip()
        if info:
            _, level = info.split(",")
            break
        robot.step(timestep)

    robot.step(timestep)
    energy = robot.batterySensorGetValue()
    battery = f"{energy:.0f} J" if energy >= 0 else "NOT SET"

    print("===============================================================")
    print(f"Name         : {NAME}")
    print(f"Controller   : {controller_name}")
    print(f"Level        : {level}")
    print(f"Battery      : {battery}")
    print("===============================================================")

def print_landing_message(course_time):
    print("===============================================================")
    print(f"COURSE COMPLETE: landed on pad in {course_time:.1f} s")
    print("===============================================================")


def print_return_home_message(flight_time):
    print("===============================================================")
    print(f"RETURNED HOME: landed at the start pad at {flight_time:.1f} s")
    print("Course NOT complete")
    print("===============================================================")

def print_emergency_message(flight_time, percent):
    print("===============================================================")
    print(f"EMERGENCY LANDING at {flight_time:.1f} s (battery {percent:.0f}%)")
    print("Course NOT complete")
    print("===============================================================")


# =====================================================================
# Drone
# =====================================================================

class DroneController:
    def __init__(self):
        self.robot = Robot()
        self.timestep = int(self.robot.getBasicTimeStep())

        # --- Sensors ---
        self.gps = self.robot.getDevice("gps")
        self.gps.enable(self.timestep)
        self.imu = self.robot.getDevice("inertial unit")
        self.imu.enable(self.timestep)
        self.gyro = self.robot.getDevice("gyro")
        self.gyro.enable(self.timestep)
        self.robot.batterySensorEnable(self.timestep)
        self.battery_full = None         

        # --- LEDs (extra credit B) ---
        self.leds = [
            self.robot.getDevice("front left led"),
            self.robot.getDevice("front right led"),
        ]

        # --- Motors (propellers) ---
        self.motors = [
            self.robot.getDevice("front left propeller"),
            self.robot.getDevice("front right propeller"),
            self.robot.getDevice("rear left propeller"),
            self.robot.getDevice("rear right propeller"),
        ]
        for motor in self.motors:
            motor.setPosition(float("inf"))  # velocity control mode
            motor.setVelocity(0.0)

        # Motor spin/thrust sign convention: FL +, FR -, RL -, RR +
        self.motor_sign = [1, -1, -1, 1]

        self.target_alt_cmd = 0.0        # altitude target, ramped at CLIMB_RATE

        self.led_mode = None             # last LED mode printed (extra credit B)

        self.climb_x = self.climb_y = 0.0
        self.cruising_home = False
        self.descending_home = False

    # ---------- battery ----------
    def battery_percent(self):
        energy = self.robot.batterySensorGetValue()
        if energy < 0:                   # Webots returns -1 when the drone has no battery
            return 100.0
        if self.battery_full is None:
            self.battery_full = energy
        return 100.0 * energy / self.battery_full

    # ---------- LEDs ----------
    def set_leds(self, state, time):
        blink = int(time / LED_BLINK_PERIOD) % 2
        
        left_led = self.leds[0]
        right_led = self.leds[1]
             
        if state in (
            FlightState.TAKEOFF,
            FlightState.LINE_UP,
            FlightState.PASS_GATE,
            FlightState.TO_PAD,
            FlightState.LAND):
            mode = LedMode.SOLID
            left_led.set(1)
            right_led.set(1)
        elif state == FlightState.RETURN_HOME:
            mode = LedMode.BLINK
            left_led.set(blink)
            right_led.set(blink)
        elif state == FlightState.EMERGENCY_LAND:
            mode = LedMode.ALTERNATE
            left_led.set(1 - blink)
            right_led.set(blink)
        else:
            mode = LedMode.OFF
            left_led.set(0)
            right_led.set(0)
        self.report_led_mode(mode, time)    

    def report_led_mode(self, mode, time):
        if mode != self.led_mode:
            self.led_mode = mode
            print(f"[{time:5.1f}s] LEDs: {mode.name}")

    def leds_off(self, time):
        for led in self.leds:
            led.set(0)
        self.report_led_mode(LedMode.OFF, time)

    # ---------- motors ----------
    def stop_motors(self):
        for motor in self.motors:
            motor.setVelocity(0.0)

    def fly_toward(self, goal, home_yaw, lead=LEAD, climb_rate=CLIMB_RATE):
        roll, pitch, yaw = self.imu.getRollPitchYaw()
        roll_rate, pitch_rate, yaw_rate = self.gyro.getValues()
        x, y, altitude = self.gps.getValues()
        vx, vy, _ = self.gps.getSpeedVector()
        goal_x, goal_y, goal_alt = goal

        max_step = climb_rate * self.timestep / 1000.0
        self.target_alt_cmd += clamp(goal_alt - self.target_alt_cmd, -max_step, max_step)

        # Position control
        error_x, error_y = goal_x - x, goal_y - y
        error_distance = math.hypot(error_x, error_y)
        if error_distance > lead:                  # never aim more than `lead` ahead
            error_x = error_x * lead / error_distance
            error_y = error_y * lead / error_distance

        forward_error = error_x * math.cos(yaw) + error_y * math.sin(yaw)
        right_error = -error_x * math.sin(yaw) + error_y * math.cos(yaw)
        forward_speed = vx * math.cos(yaw) + vy * math.sin(yaw)
        right_speed = vx * math.sin(yaw) - vy * math.cos(yaw)

        target_pitch = position_command(forward_error, forward_speed)
        target_roll = position_command(-right_error, right_speed)

        # Stabilization
        roll_input = 50.0 * clamp(roll - target_roll) + 6.0 * roll_rate
        pitch_input = 30.0 * clamp(pitch - target_pitch) + 6.0 * pitch_rate

        yaw_error = (yaw - home_yaw + math.pi) % (2 * math.pi) - math.pi
        yaw_input = -1.0 * yaw_error - 0.5 * yaw_rate

        # Altitude control
        altitude_error = clamp(self.target_alt_cmd - altitude + 0.6)
        base_thrust = 68.5 + 3.0 * altitude_error ** 3

        front_left = base_thrust - roll_input + pitch_input - yaw_input
        front_right = base_thrust + roll_input + pitch_input + yaw_input
        rear_left = base_thrust - roll_input - pitch_input + yaw_input
        rear_right = base_thrust + roll_input - pitch_input - yaw_input

        speeds = [front_left, front_right, rear_left, rear_right]
        for motor, sign, speed in zip(self.motors, self.motor_sign, speeds):
            motor.setVelocity(sign * speed)

    def lined_up(self, point):
        x, y, altitude = self.gps.getValues()
        vx, vy, _ = self.gps.getSpeedVector()
        return (math.hypot(point[0] - x, point[1] - y) < LINE_UP_DISTANCE
                and abs(point[2] - altitude) < LINE_UP_HEIGHT
                and math.hypot(vx, vy) < LINE_UP_SPEED)

    def passed(self, gate):
        x, _, _ = self.gps.getValues()
        return x > gate[0] + PASSED_DISTANCE

    def over_pad(self):
        x, y, _ = self.gps.getValues()
        vx, vy, _ = self.gps.getSpeedVector()
        return (math.hypot(LANDING_PAD[0] - x, LANDING_PAD[1] - y) < PAD_ARRIVE_DISTANCE
                and math.hypot(vx, vy) < PAD_ARRIVE_SPEED)

    def landed(self):
        _, _, altitude = self.gps.getValues()
        return altitude < PAD_HEIGHT + LANDED_HEIGHT

    def start_return_home(self):
        self.climb_x, self.climb_y, _ = self.gps.getValues()
        self.cruising_home = False
        self.descending_home = False

    def return_home_goal(self, home_x, home_y):
        x, y, altitude = self.gps.getValues()
        vx, vy, _ = self.gps.getSpeedVector()
        over_home = (math.hypot(home_x - x, home_y - y) < PAD_ARRIVE_DISTANCE
                     and math.hypot(vx, vy) < PAD_ARRIVE_SPEED)
        if over_home or self.descending_home:
            self.descending_home = True
            return [home_x, home_y, PAD_HEIGHT]
        if altitude < RETURN_ALTITUDE - LINE_UP_HEIGHT and not self.cruising_home:
            return [self.climb_x, self.climb_y, RETURN_ALTITUDE]
        self.cruising_home = True
        return [home_x, home_y, RETURN_ALTITUDE]

    # main loop
    def run(self):
        print_flight_header(self.robot, self.timestep)

        if len(WAYPOINTS) == 0:
            print("WAYPOINTS is empty.")
            return

        while self.robot.getTime() < SETTLE_TIME:
            if self.robot.step(self.timestep) == -1:
                return

        if self.robot.batterySensorGetValue() < 0:
            print("WARNING: the drone has no battery.")
        self.battery_percent()          
        _, _, home_yaw = self.imu.getRollPitchYaw()
        home_x, home_y, self.target_alt_cmd = self.gps.getValues()
        start_time = self.robot.getTime()
        print(f"Course timer started at {start_time:.1f} s")

        state = FlightState.TAKEOFF
        gate_index = 0                  
        emergency_x = emergency_y = None    
        print(f"[{0.0:5.1f}s] Takeoff!")

        while self.robot.step(self.timestep) != -1:
            time = self.robot.getTime() - start_time
            percent = self.battery_percent()
            self.set_leds(state, time)

            position = self.gps.getValues()
            status = safety_check(percent, time, position)

            if status == SafetyStatus.EMERGENCY_LAND:
                if state not in (FlightState.LAND, FlightState.EMERGENCY_LAND):
                    state = FlightState.EMERGENCY_LAND
                    emergency_x, emergency_y, _ = self.gps.getValues()
                    print(f"[{time:5.1f}s] Emergency landing")
            elif status == SafetyStatus.RETURN_HOME:
                if state not in (FlightState.LAND, FlightState.RETURN_HOME, FlightState.EMERGENCY_LAND):
                    state = FlightState.RETURN_HOME
                    self.start_return_home()
                    print(f"[{time:5.1f}s] Returning home")

            # State machine 
            if state == FlightState.TAKEOFF:
                self.fly_toward([home_x, home_y, TAKEOFF_ALTITUDE], home_yaw)
                _, _, altitude = self.gps.getValues()
                if altitude > TAKEOFF_ALTITUDE - 0.05:
                    state = FlightState.LINE_UP
                    print(f"[{time:5.1f}s] Takeoff done. Lining up with waypoint 1...")

            elif state == FlightState.LINE_UP:
                point = line_up_point(gate_index)
                self.fly_toward(point, home_yaw)
                if self.lined_up(point):
                    state = FlightState.PASS_GATE
                    print(f"[{time:5.1f}s] Lined up. Flying through waypoint {gate_index + 1}...")

            elif state == FlightState.PASS_GATE:
                gate_x, gate_y, gate_alt = WAYPOINTS[gate_index]
                self.fly_toward([gate_x + PASS_DISTANCE, gate_y, gate_alt], home_yaw)
                if self.passed(WAYPOINTS[gate_index]):
                    print(f"[{time:5.1f}s] Passed waypoint {gate_index + 1}.")
                    gate_index += 1
                    if gate_index >= len(WAYPOINTS):
                        state = FlightState.TO_PAD   
                        print(f"[{time:5.1f}s] Flying to the landing pad...")
                    else: 
                        state = FlightState.LINE_UP

            elif state == FlightState.TO_PAD:
                self.fly_toward([LANDING_PAD[0], LANDING_PAD[1], PAD_CRUISE_ALTITUDE],
                                home_yaw, lead=TRANSIT_LEAD)
                if self.over_pad():
                    state = FlightState.LAND
                    print(f"[{time:5.1f}s] Over the pad. Landing...")

            elif state == FlightState.LAND:
                self.fly_toward([LANDING_PAD[0], LANDING_PAD[1], PAD_HEIGHT],
                                home_yaw, climb_rate=LANDING_RATE)
                if self.landed():
                    self.stop_motors()
                    self.leds_off(time)
                    print_landing_message(time)
                    break

            elif state == FlightState.RETURN_HOME:
                goal = self.return_home_goal(home_x, home_y)
                climb_rate = LANDING_RATE if self.descending_home else CLIMB_RATE
                self.fly_toward(goal, home_yaw, lead=TRANSIT_LEAD, climb_rate=climb_rate)
                if self.descending_home and self.landed():
                    self.stop_motors()
                    self.leds_off(time)
                    print_return_home_message(time)
                    break

            elif state == FlightState.EMERGENCY_LAND:
                self.fly_toward([emergency_x, emergency_y, 0.0],
                                home_yaw, climb_rate=LANDING_RATE)
                if self.landed():
                    self.stop_motors()
                    self.leds_off(time)
                    print_emergency_message(time, percent)
                    break


if __name__ == "__main__":
    DroneController().run()
