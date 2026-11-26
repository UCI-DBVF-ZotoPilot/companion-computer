import json
import math
import time

import foxglove
from foxglove import Channel, Schema
from foxglove.websocket import WebSocketServer

def feet_to_meters(feet: float) -> float:
    return feet * 0.3048

def meters_to_feet(meters: float) -> float:
    return meters * 3.28084

def inches_to_meters(inches: float) -> float:
    return inches * 0.0254

def meters_to_inches(meters: float) -> float:
    return meters * 39.3701

def looping_lidar_distance(elapsed: float) -> float:
    """Drop from 30 ft to the ground, hold 5 s, climb back, hold 5 s, and repeat."""
    ceiling_m: float = feet_to_meters(30.0)
    vertical_speed_m_s: float = 0.5
    hold_s: float = 5.0
    travel_s: float = ceiling_m / vertical_speed_m_s
    cycle_s: float = (2.0 * travel_s) + (2.0 * hold_s)
    phase: float = elapsed % cycle_s
    if phase < travel_s:
        return ceiling_m - (vertical_speed_m_s * phase)
    phase -= travel_s
    if phase < hold_s:
        return 0.0
    phase -= hold_s
    if phase < travel_s:
        return vertical_speed_m_s * phase
    return ceiling_m

def json_channel(topic: str, schema_name: str, properties: dict[str, dict[str, str]]) -> Channel:
    return Channel(
        topic=topic,
        message_encoding="json",
        schema=Schema(
            name=schema_name,
            encoding="jsonschema",
            data=json.dumps({"type": "object", "properties": properties}).encode("utf-8"),
        ),
    )

def generate_mock_data() -> None: # lidar and camera data mocked for now
    try:
        lidar_channel: Channel = json_channel(
            "/sensors/lidar",
            "LidarData",
            {
                "distance_ft": {"type": "number"},
                "status": {"type": "string"},
            },
        )
        vision_channel: Channel = json_channel(
            "/vision/apriltag",
            "VisionData",
            {
                "x_offset_px": {"type": "number"},
                "y_offset_px": {"type": "number"},
                "z_distance_ft": {"type": "number"},
            },
        )
        flight_channel: Channel = json_channel(
            "/telemetry/flight",
            "FlightTelemetry",
            {
                "speed": {"type": "number"},
                "pitch": {"type": "number"},
                "roll": {"type": "number"},
                "yaw": {"type": "number"},
                "altitude": {"type": "number"},
                "position_z": {"type": "number"},
            },
        )
        start_time: float = time.time()

        while True:
            elapsed: float = time.time() - start_time
            lidar_dist_ft: float = meters_to_feet(looping_lidar_distance(elapsed))
            x_offset: float = feet_to_meters(50.0) * math.sin(elapsed) * 0
            y_offset: float = feet_to_meters(20.0) * math.cos(elapsed) * 0
            log_time: int = time.time_ns()

            lidar_channel.log(
                {"distance_ft": lidar_dist_ft, "status": "OK"},
                log_time=log_time,
            )
            vision_channel.log(
                {
                    "x_offset_px": x_offset,
                    "y_offset_px": y_offset,
                    "z_distance_ft": lidar_dist_ft,
                },
                log_time=log_time,
            )
            flight_channel.log(
                {
                    "speed": 0.0,
                    "pitch": 0.0,
                    "roll": 0.0,
                    "yaw": 0.0,
                    "altitude": 0.0,
                    "position_z": 0.0,
                },
                log_time=log_time,
            )
            time.sleep(0.1)

    except Exception as e:
        print(f"Error generating mock data: {e}")

def start_servers() -> list[WebSocketServer]:
    """Listen on IPv4 and IPv6 localhost. localhost often resolves to ::1 first."""
    servers: list[WebSocketServer] = []
    for host in ("127.0.0.1", "::1"):
        try:
            servers.append(foxglove.start_server(name="DBVF Mock Server", host=host, port=8765))
        except Exception as error:
            print(f"Could not listen on {host}:8765: {error}")
    if not servers:
        raise RuntimeError("No Foxglove server could be started")
    return servers

def main() -> None: # initialize server
    servers: list[WebSocketServer] = []
    try:
        servers = start_servers()
        generate_mock_data()
    except Exception as e:
        print(f"Server initialization failed: {e}")
    finally:
        for server in servers:
            server.stop()

if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
