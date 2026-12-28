"""OpenTherm boiler emulator with a small thermal simulation.

Set OTThing to "Repeater" mode and connect the thermostat to the "Roomunit"
terminals. OTThing publishes each thermostat request over TCP, and this script
sends the boiler's reply back to the thermostat.
"""

import argparse
import socket
import time

from opentherm import *

REPLY_DELAY_S = 0.15
STATUS_INTERVAL_S = 10.0

# Master status flags (ID 0, high byte)
MASTER_CH_ENABLE = 1 << 8
MASTER_DHW_ENABLE = 1 << 9

# Slave status flags (ID 0, low byte)
SLAVE_CH_MODE = 1 << 1
SLAVE_DHW_MODE = 1 << 2
SLAVE_FLAME = 1 << 3

# Slave configuration flags (ID 3, high byte; the low byte is the member ID)
CONFIG_DHW_PRESENT = 1 << 8
CONFIG_DHW_STORAGE_TANK = 1 << 11


def clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


class Boiler:
    """Modulating boiler with radiators and a DHW tank (DHW has priority)."""

    MAX_POWER_KW = 17
    MIN_MODULATION = 20  # % of MAX_POWER_KW
    WATER_KJ_K = 63.0  # heat capacity of the CH water (about 15 l)
    TANK_KJ_K = 419.0  # heat capacity of the DHW tank (about 100 l)
    RADIATOR_KW_K = 0.25
    TANK_COIL_KW_K = 0.8
    TANK_LOSS_KW_K = 0.005
    PUMP_KW_K = 1.05  # flow rate * specific heat
    CONTROL_KW_K = 1.0  # gain of the modulation controller
    FLAME_HYSTERESIS = 3.0
    DHW_HYSTERESIS = 5.0
    DHW_FLOW_OFFSET = 15.0  # flow setpoint above DHW setpoint
    MIN_CH_SETPOINT = 10.0  # lower setpoints mean "no heat demand"
    DHW_BOUNDS = (40, 60)
    CH_BOUNDS = (30, 80)

    def __init__(self) -> None:
        self.ch_enable = False
        self.dhw_enable = False
        self.ch_setpoint = 0.0
        self.max_ch_setpoint = float(self.CH_BOUNDS[1])
        self.dhw_setpoint = 50.0
        self.max_modulation = 100.0
        self.room = 20.0

        self.flow = 25.0
        self.ret = 25.0
        self.tank = 42.0
        self.modulation = 0.0
        self.flame = False
        self.dhw_active = False

    @property
    def ch_active(self) -> bool:
        return self.ch_enable and not self.dhw_active and self.ch_setpoint >= self.MIN_CH_SETPOINT

    @property
    def target(self) -> float:
        if self.dhw_active:
            return self.dhw_setpoint + self.DHW_FLOW_OFFSET
        if self.ch_active:
            return min(self.ch_setpoint, self.max_ch_setpoint)
        return 0.0

    @property
    def status_flags(self) -> int:
        return (
            (SLAVE_CH_MODE if self.ch_active else 0)
            | (SLAVE_DHW_MODE if self.dhw_active else 0)
            | (SLAVE_FLAME if self.flame else 0)
        )

    def update_demand(self) -> None:
        if not self.dhw_enable or self.tank >= self.dhw_setpoint:
            self.dhw_active = False
        elif self.tank <= self.dhw_setpoint - self.DHW_HYSTERESIS:
            self.dhw_active = True

        if not (self.dhw_active or self.ch_active):
            self.flame = False
        elif self.flow <= self.target - self.FLAME_HYSTERESIS:
            self.flame = True
        elif self.flow >= self.target + self.FLAME_HYSTERESIS:
            self.flame = False
        if not self.flame:
            self.modulation = 0.0

    def advance(self, seconds: float) -> None:
        while seconds > 0:
            dt = min(seconds, 1.0)
            self._step(dt)
            seconds -= dt

    def _step(self, dt: float) -> None:
        self.update_demand()

        if self.dhw_active:
            load = self.TANK_COIL_KW_K * (self.flow - self.tank)
            self.tank += load * dt / self.TANK_KJ_K
        else:
            load = self.RADIATOR_KW_K * (self.flow - self.room)
        self.tank -= self.TANK_LOSS_KW_K * (self.tank - self.room) * dt / self.TANK_KJ_K

        power = 0.0
        if self.flame:
            min_power = self.MAX_POWER_KW * self.MIN_MODULATION / 100
            span = self.MAX_POWER_KW - min_power
            wanted = load + self.CONTROL_KW_K * (self.target - self.flow)
            self.modulation = clamp((wanted - min_power) / span * 100, 0, self.max_modulation)
            power = min_power + span * self.modulation / 100

        self.flow += (power - load) * dt / self.WATER_KJ_K
        self.ret = self.flow - load / self.PUMP_KW_K

    def read(self, msg_id: Ids | int, data: int) -> int | None:
        """Return the reply data, or None if the ID is not supported."""
        match msg_id:
            case Ids.MASTER_SLAVE_STATUS:
                self.ch_enable = bool(data & MASTER_CH_ENABLE)
                self.dhw_enable = bool(data & MASTER_DHW_ENABLE)
                self.update_demand()
                return (data & 0xFF00) | self.status_flags
            case Ids.SLAVE_CONFIGURATION:
                return CONFIG_DHW_PRESENT | CONFIG_DHW_STORAGE_TANK
            case Ids.REMOTE_PARAMETER_TRANSFER_ENABLE_FLAGS:
                return 0x0303  # DHW setpoint and max CH setpoint: readable and writable
            case Ids.MAX_BOILER_CAPACITY_MIN_MOD_LEVEL:
                return self.MAX_POWER_KW << 8 | self.MIN_MODULATION
            case Ids.DHW_SETPOINT_BOUNDS:
                return self.DHW_BOUNDS[1] << 8 | self.DHW_BOUNDS[0]
            case Ids.MAX_CH_SETPOINT_BOUNDS:
                return self.CH_BOUNDS[1] << 8 | self.CH_BOUNDS[0]
            case Ids.REL_MOD_LEVEL:
                return encode_f8_8(self.modulation)
            case Ids.BOILER_WATER_TEMPERATURE:
                return encode_f8_8(self.flow)
            case Ids.RETURN_WATER_TEMPERATURE:
                return encode_f8_8(self.ret)
            case Ids.DHW_TEMPERATURE:
                return encode_f8_8(self.tank)
            case Ids.DHW_SETPOINT:
                return encode_f8_8(self.dhw_setpoint)
            case Ids.MAX_CH_WATER_SETPOINT:
                return encode_f8_8(self.max_ch_setpoint)
            case Ids.OUTSIDE_TEMPERATURE:
                return encode_f8_8(3.0)
            case Ids.SLAVE_PROD_VERSION:
                return 0x0100
            case (
                Ids.ASF_FLAGS_OEM_FAULT_CODE
                | Ids.REMOTE_OVERRIDE_ROOM_SETPOINT
                | Ids.NUMBER_OF_TRANSPARENT_SLAVE_PARAMETERS
                | Ids.SIZE_OF_FAULT_BUFFER
            ):
                return 0x0000
        return None

    def write(self, msg_id: Ids | int, data: int) -> int | None:
        """Apply a write and return the reply data, or None if the ID is not supported."""
        value = decode_f8_8(data)
        match msg_id:
            case Ids.CONTROL_SETPOINT:
                self.ch_setpoint = value
            case Ids.MAX_REL_MOD_LEVEL:
                self.max_modulation = clamp(value, 0, 100)
            case Ids.ROOM_TEMPERATURE:
                self.room = clamp(value, 0, 40)
            case Ids.DHW_SETPOINT:
                self.dhw_setpoint = clamp(value, *self.DHW_BOUNDS)
                return encode_f8_8(self.dhw_setpoint)
            case Ids.MAX_CH_WATER_SETPOINT:
                self.max_ch_setpoint = clamp(value, *self.CH_BOUNDS)
                return encode_f8_8(self.max_ch_setpoint)
            case (
                Ids.ROOM_SETPOINT
                | Ids.MASTER_CONFIGURATION
                | Ids.MASTER_PROD_VERSION
                | Ids.MASTER_OT_VERSION
            ):
                pass
            case _:
                return None
        return data

    def __str__(self) -> str:
        mode = "DHW" if self.dhw_active else "CH" if self.ch_active else "idle"
        return (
            f"[{mode}] flame {'on' if self.flame else 'off'}, mod {self.modulation:.0f} %, "
            f"flow {self.flow:.1f}/{self.target:.1f} °C, return {self.ret:.1f} °C, "
            f"DHW {self.tank:.1f}/{self.dhw_setpoint:.1f} °C"
        )


def handle_request(
    sock: socket.socket, boiler: Boiler, mt: MessageTypes, msg_id: Ids | int, data: int
) -> None:
    if mt == MessageTypes.READ_DATA:
        reply, ack = boiler.read(msg_id, data), MessageTypes.READ_ACK
    elif mt == MessageTypes.WRITE_DATA:
        reply, ack = boiler.write(msg_id, data), MessageTypes.WRITE_ACK
    else:
        return

    time.sleep(REPLY_DELAY_S)
    if reply is None:
        send(sock, "B", MessageTypes.UNKNOWN_DATA_ID, msg_id, 0)
    else:
        send(sock, "B", ack, msg_id, reply)


def run(sock: socket.socket, speed: float) -> None:
    boiler = Boiler()
    buffer = bytearray()
    last_update = last_status = time.monotonic()
    last_flags = boiler.status_flags
    mode_warning_shown = False
    sock.settimeout(1.0)

    while True:
        try:
            chunk = sock.recv(128)
            if not chunk:
                print("Connection closed by OTThing")
                return
            buffer.extend(chunk)
        except TimeoutError:
            pass  # no traffic, keep simulating

        now = time.monotonic()
        boiler.advance((now - last_update) * speed)
        last_update = now

        while (newline_idx := buffer.find(b"\n")) != -1:
            raw_line = bytes(buffer[:newline_idx])
            del buffer[: newline_idx + 1]
            parsed = parse_line(raw_line)
            if parsed is None:
                continue

            source, _, mt, _, msg_id, data = parsed
            print_message(source, mt, msg_id, data)

            # T: request from the thermostat, R: same but modified by OTThing
            if source in ("T", "R"):
                handle_request(sock, boiler, mt, msg_id, data)
            elif source == "S" and not mode_warning_shown:
                print("WARNING: OTThing answers the thermostat itself, set it to Repeater mode")
                mode_warning_shown = True

        if boiler.status_flags != last_flags or now - last_status >= STATUS_INTERVAL_S:
            print(f"--- {boiler}")
            last_flags = boiler.status_flags
            last_status = now


def positive_float(text: str) -> float:
    value = float(text)
    if not 0 < value <= 1000:
        raise argparse.ArgumentTypeError("must be greater than 0 and at most 1000")
    return value


def main() -> None:
    ap = argparse.ArgumentParser(description="OpenTherm boiler emulator")
    ap.add_argument(
        "--device",
        default="ot2.fritz.box",
        help=f"OTThing host or host:port (default: ot2.fritz.box, port {DEFAULT_PORT})",
    )
    ap.add_argument(
        "--speed",
        type=positive_float,
        default=1.0,
        help="simulation speed factor, e.g. 10 to heat up 10 times faster (default: 1)",
    )
    args = ap.parse_args()

    try:
        sock = create_connection(args.device, timeout=5.0)
    except ValueError as exc:
        ap.error(str(exc))

    with sock:
        try:
            run(sock, args.speed)
        except KeyboardInterrupt:
            pass


if __name__ == "__main__":
    main()
