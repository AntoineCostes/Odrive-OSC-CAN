import struct
from dataclasses import dataclass
import queue
import time
import threading
import can

VELOCITY_LIMIT = 10.0 # turns/sec
CURRENT_LIMIT = 5.0 # amperes

# Command ids
# https://odrive-cdn.nyc3.digitaloceanspaces.com/releases/docs/NBlf3rgI8zzL4eTvLjFqdETy04VScp3e8YNoAb3BcPY/manual/can-protocol.html#overview
ID_GET_VERSION = 0x00
ID_HEARTBEAT = 1
ID_GET_ERROR = 3
ID_SET_AXIS_STATE = 7	
ID_GET_ENCODER_ESTIMATES = 9
ID_SET_CONTROLLER_MODE = 11 #0x0b
ID_SET_INPUT_POS = 12 #0x0c
ID_SET_INPUT_VEL = 13 #0x0d
ID_SET_INPUT_TORQUE = 14 #0x0e
ID_SET_LIMITS = 15 #0x0f
ID_CLEAR_ERRORS = 24 # 0x18
ID_SET_ABSOLUTE_POSITION = 25 #0x19 
ID_GET_TORQUES = 28 #0x1c

# Axis states
# https://odrive-cdn.nyc3.digitaloceanspaces.com/releases/docs/NBlf3rgI8zzL4eTvLjFqdETy04VScp3e8YNoAb3BcPY/fibre_types/com_odriverobotics_ODrive.html#ODrive.Axis.AxisState
AXISSTATE_UNDEFINED = 0
AXISSTATE_IDLE = 1
AXISSTATE_CLOSED_LOOP_CONTROL = 8

# Controller mode
# https://odrive-cdn.nyc3.digitaloceanspaces.com/releases/docs/NBlf3rgI8zzL4eTvLjFqdETy04VScp3e8YNoAb3BcPY/fibre_types/com_odriverobotics_ODrive.html#ODrive.Controller.ControlMode
CTRLMODE_UNDEFINED = 0
CTRLMODE_TORQUE_CTRL = 1
CTRLMODE_VEL_CTRL = 2
CTRLMODE_POS_CTRL = 3
CTRLMODE_NAMES = ["Undefined", "Torque", "Velocity", "Position"]

# Input mode
# https://odrive-cdn.nyc3.digitaloceanspaces.com/releases/docs/NBlf3rgI8zzL4eTvLjFqdETy04VScp3e8YNoAb3BcPY/fibre_types/com_odriverobotics_ODrive.html#ODrive.Controller.InputMode
INPUT_MODE_INACTIVE = 0
INPUT_MODE_PASSTHROUGH = 1

ERROR_NAMES = {
    0x1:"INITIALIZING",
    0x2:"SYSTEM_LEVEL",
    0x4:"TIMING_ERROR",
    0x8:"MISSING_ESTIMATE",
    0x10:"BAD_CONFIG", 
    0x20:"DRV_FAULT",
    0x40:"MISSING_INPUT", #64
    0x100:"DC_BUS_OVER_VOLTAGE",
    0x200:"DC_BUS_UNDER_VOLTAGE",
    0x400:"DC_BUS_OVER_CURRENT", #1024
    0x800:"DC_BUS_OVER_REGEN_CURRENT",
    0x1000:"CURRENT_LIMIT_VIOLATION",
    0x2000:"MOTOR_OVER_TEMP", 
    0x4000:"INVERTER_OVER_TEMP",
    0x8000:"VELOCITY_LIMIT_VIOLATION",
    0x10000:"POSITION_LIMIT_VIOLATION",
    0x1000000:"WATCHDOG_TIMER_EXPIRED",
    0x2000000:"ESTOP_REQUESTED",  
    0x4000000:"SPINOUT_DETECTED",
    0x8000000:"BRAKE_RESISTOR_DISARMED",
    0x10000000:"THERMISTOR_DISCONNECTED",
    0x40000000:"CALIBRATION_ERROR" #1073741824 
}

@dataclass
class EncoderEstimate:
    position: float
    velocity: float
    timestamp: float



class ODriveCANManager:
    def __init__(self,
        node_ids = [1, 2, 3],
        channel: str = "can0",
        bustype: str = "socketcan",
        bitrate: int = 500000,
        position_timeout: float = 0.1,
    ):
        self.node_ids = list(node_ids)

        self.position_timeout = position_timeout

        self.axis_state = { node_id: AXISSTATE_UNDEFINED for node_id in self.node_ids }
        self.controller_mode = { node_id: CTRLMODE_UNDEFINED for node_id in self.node_ids }

        self.latest_encoder = { node_id: None for node_id in self.node_ids }
        self.latest_encoder_flags = { node_id: False for node_id in self.node_ids }
        self.last_heartbeat = { node_id: None for node_id in self.node_ids }

        self.lock = threading.Lock()
        self.rx_thread = None

        self.stats = CANAnalytics()
        self.bus = can.interface.Bus(channel=channel, bustype=bustype, bitrate=bitrate)
        while (self.bus.recv(timeout=0) is not None): pass
        
        print("[ODrive] CAN bus opened");
        self.start()
        self.initialized = False
        
        for node_id in self.node_ids:
            self.clear_errors(node_id)
        
        #t0 = time.time()
        for node_id in self.node_ids:
            self._set_axis_closed_loop(node_id)
            self.set_velocity(node_id, 0.0)
            
         

    def start(self):
        self.running = True
        self.rx_thread = threading.Thread(
            target=self._readCAN,
            name="ODriveCAN-RX",
            daemon=True,
        )
        self.rx_thread.start()

    def stop(self):
        if not self.running:
            return
        
        self.stop_motors()
        self.running = False
        if ( self.rx_thread is not None and self.rx_thread.is_alive() and threading.current_thread() is not self.rx_thread ):
            self.rx_thread.join(timeout=1.0)
        self.bus.shutdown()
        self.rx_thread = None
        print("ODriveCANManager stopped")

    def getNewEstimates(self):
        result = {node_id:self.latest_encoder[node_id]
                    if self.latest_encoder_flags[node_id]
                    else None 
                    for node_id in self.node_ids}
        self.latest_encoder_flags = { node_id: False for node_id in self.node_ids }
        return result
            

    def _readCAN(self):
        while self.running:
            try:
                msg = self.bus.recv(timeout=0.1) # don't hang if no CAN message arrives
                if msg is None:
                    continue
                
                node_id = msg.arbitration_id >> 5
                if node_id == 0:
                    print("--")
                    print("unknown message from node 0")
                    print(msg.data)
                    print("--")
                elif node_id not in self.node_ids:
                    print("unkown node_id:", node_id)
                    continue
                
                command_id = (msg.arbitration_id & 0x1F)
                #print(command_id, "from", node_id)
                
                self.stats.register_message(
                    node_id,
                    command_id,
                    time.monotonic(),
                )

                if command_id == ID_GET_ENCODER_ESTIMATES:
                    if len(msg.data) < 8:
                        return
                    position, velocity = struct.unpack("<ff", msg.data[:8])

                    estimate = EncoderEstimate(position=position, velocity=velocity, timestamp=time.monotonic())

                    with self.lock:
                        self.latest_encoder[node_id] = estimate
                        self.latest_encoder_flags[node_id] = True

                elif command_id == ID_GET_VERSION:
                    print("VERSION RECEIVED")
                elif command_id == ID_HEARTBEAT:
                    if len(msg.data) < 5:
                        return
                    now = time.monotonic()
                    #print("heartbeat from", node_id)
                    
                    with self.lock:
                        self.last_heartbeat[node_id] = now

                    axis_error, axis_state = struct.unpack('<IB', bytes(msg.data[:5]))

                    # after entering closed loop, set limits
                    if self.axis_state[node_id] != AXISSTATE_CLOSED_LOOP_CONTROL:
                        if axis_state == AXISSTATE_CLOSED_LOOP_CONTROL:
                            print("Axis", node_id, "in closed loop, set limits")
                            self.send_CAN(node_id, ID_SET_LIMITS, struct.pack('<ff', VELOCITY_LIMIT, CURRENT_LIMIT))

                    # update state
                    self.axis_state[node_id] = axis_state

                    # handle error
                    if axis_error != 0:
                        if axis_error != 0:
                            print("ERROR on node", node_id, ":", ERROR_NAMES[axis_error])
                            if self.initialized:
                                self.stop()
                else:
                    print(command_id, "from", node_id)

            except can.CanError as e:
                print(f"[CAN RX ERROR] {e}")

            except Exception as e:
                # TODO clarifier dans quels cas cela arrive
                print(f"[RX THREAD ERROR] {e}")
                #self.stop()


    def send_CAN(self, node_id, command, payload):
        if not self.bus:
            print("[Odrive] ERROR CAN bus not defined !")
            return
        
        try:
            #print("send CAN", node_id, command)
            self.bus.send(can.Message(
                arbitration_id=(node_id << 5 | command), 
                data=payload,
                is_extended_id=False
            ))

        except can.exceptions.CanOperationError:
            print("CanOperationError: could not send CAN message")
        
    def _set_axis_closed_loop(self, node_id):
        if node_id not in self.node_ids:
            return
        if self.axis_state[node_id] == AXISSTATE_CLOSED_LOOP_CONTROL:
            return True
        print("set closed loop", node_id)
        self.send_CAN(node_id, ID_SET_AXIS_STATE, struct.pack('<I', AXISSTATE_CLOSED_LOOP_CONTROL))
        return False

    def _set_controller_mode(self, node_id, mode):
        if node_id not in self.node_ids:
            return
        if not self._set_axis_closed_loop(node_id):
            print("not ready")
            return
        if self.controller_mode[node_id] != mode:
            print("set mode: "+CTRLMODE_NAMES[mode])
            self.send_CAN(node_id, ID_SET_CONTROLLER_MODE, struct.pack('<II', mode, INPUT_MODE_PASSTHROUGH))
            self.controller_mode[node_id] = mode
        return False
    
    def reset_positionistion(self, node_id):
        if node_id not in self.node_ids:
            return
        if not self._set_axis_closed_loop(node_id):
            print("reset pos not ready")
            return
        self._set_controller_mode(node_id, CTRLMODE_POS_CTRL)
        self.send_CAN(node_id, ID_SET_ABSOLUTE_POSITION, struct.pack('<f', 0)) # position, velocity feedforward, torque feedforward

    def set_position(self, node_id, turns):
        if node_id not in self.node_ids:
            return
        if not self._set_axis_closed_loop(node_id):
            print("set pos not ready")
            return
        self._set_controller_mode(node_id, CTRLMODE_POS_CTRL)
        self.send_CAN(node_id, ID_SET_INPUT_POS, struct.pack('<fhh', turns, 0, 0)) # position, velocity feedforward, torque feedforward

    def set_velocity(self, node_id, turn_per_sec):
        if node_id not in self.node_ids:
            return
        if not self._set_axis_closed_loop(node_id):
            print("set vel not ready")
            return
        self._set_controller_mode(node_id, CTRLMODE_VEL_CTRL)
        self.send_CAN(node_id, ID_SET_INPUT_VEL, struct.pack('<ff', turn_per_sec, 0.0)) # velocity, torque feedforward

    def set_torque(self, node_id, newton_meters):
        if node_id not in self.node_ids:
            return
        if not self._set_axis_closed_loop(node_id):
            print("set torque not ready")
            return
        self._set_controller_mode(node_id, CTRLMODE_TORQUE_CTRL)
        self.send_CAN(node_id, ID_SET_INPUT_TORQUE, struct.pack('<f', newton_meters)) # torque
        
    def clear_errors(self, node_id):
        self.send_CAN(node_id, ID_CLEAR_ERRORS, b'') # no payload
        
    def stop_motors(self):
        print("STOP MOTORS")
        for node_id in self.node_ids:
            self.set_velocity(node_id, 0.0)


class CANAnalytics:

    def __init__(self):
        self.lock = threading.Lock()
        self.last_timestamp = {} # { (node_id, command_id) : timestamp }
        self.intervals = {} # { node_id:{ command_id:[dt, dt...] } }

    # computes and stores interval since last (node_id, command_id) message
    def register_message(self, node_id, command_id, timestamp):

        key = (node_id, command_id)
        with self.lock:
            if node_id not in self.intervals:
                self.intervals[node_id] = {}
                
            if command_id not in self.intervals[node_id]:
                self.intervals[node_id][command_id] = []

            if key in self.last_timestamp:
                dt = (timestamp- self.last_timestamp[key])
                if dt >= 0:
                    self.intervals[node_id][command_id].append(dt)
                else:
                    print("ERROR dt < 0")

            self.last_timestamp[key] = timestamp


    # prints out numbers (count, frequency, mean/min/max period) of incoming messages since last call, sorted by node_id and command_id
    def print(self):
        with self.lock:
            for node_id in sorted(self.intervals):
                command_msg = []
                for command_id in sorted(self.intervals[node_id]):
                    intervals = self.intervals[node_id][command_id]
                    count = len(intervals)

                    if len(intervals) == 0:
                        command_msg.append(f"0x{command_id:02X}: N/A")
                    else:
                        mean_period = (sum(intervals) / len(intervals))
                        frequency = ( 1.0 / mean_period if mean_period > 0 else None)
                        min_period = min(intervals)
                        max_period = max(intervals)
                        
                        command_msg.append(f"0x{command_id:02X}:" f"{count}msg " f"{frequency:.1f}Hz " f"{mean_period*1000:0.1f}ms " f"({min_period*1000:0.0f}" f"-{max_period*1000:0.0f}ms)")

                print(f"[{node_id}] " + " | ".join(command_msg))

            self.intervals = {}


from collections import defaultdict
class CANStatistics:

    def __init__(self):

        self.lock = threading.Lock()

        # Nombre de messages depuis la derniere mesure
        self.message_count = defaultdict(int)

        # Dernier timestamp de reception
        self.last_timestamp = {}

        # Periodes entre messages
        self.intervals = defaultdict(list)

    def register_message(
        self,
        node_id,
        command_id,
        timestamp,
    ):

        key = (
            node_id,
            command_id,
        )

        with self.lock:

            # Compteur
            self.message_count[key] += 1

            # Calcul periode
            if key in self.last_timestamp:

                dt = (
                    timestamp
                    - self.last_timestamp[key]
                )

                # Verification de securite
                if dt >= 0:

                    self.intervals[
                        key
                    ].append(dt)

            # Sauvegarder dernier timestamp
            self.last_timestamp[
                key
            ] = timestamp

    def get_stats(self):

        with self.lock:

            stats = {}

            for key, count in (
                self.message_count.items()
            ):

                intervals = (
                    self.intervals.get(
                        key,
                        []
                    )
                )

                # ------------------------------------------------
                # Aucun intervalle disponible
                # ------------------------------------------------

                if len(intervals) == 0:

                    stats[key] = {
                        "count": count,
                        "frequency": None,
                        "mean_period": None,
                        "min_period": None,
                        "max_period": None,
                    }

                    continue

                # ------------------------------------------------
                # Statistiques
                # ------------------------------------------------

                mean_period = (
                    sum(intervals)
                    / len(intervals)
                )

                min_period = min(
                    intervals
                )

                max_period = max(
                    intervals
                )

                frequency = (
                    1.0
                    / mean_period
                    if mean_period > 0
                    else None
                )

                stats[key] = {

                    "count": count,

                    "frequency":
                        frequency,

                    "mean_period":
                        mean_period,

                    "min_period":
                        min_period,

                    "max_period":
                        max_period,
                }

            self.message_count.clear()

            self.intervals.clear()

            return stats
