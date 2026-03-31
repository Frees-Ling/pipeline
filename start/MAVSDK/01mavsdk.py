#!/usr/bin/env python3
"""PX4 takeoff control using MAVSDK"""

import asyncio
import math
import time
from mavsdk import System
from mavsdk.offboard import VelocityNedYaw, OffboardError
from mavsdk.telemetry import LandedState


class VirtualJoystick:
    def __init__(self):
        self.deadzone = 0.05
        self.slowdown_zone = 0.1
        self.max_vx = 0.4

    def get_stick_output(self, error):
        if abs(error) < self.deadzone:
            return 0.0
        if abs(error) < self.slowdown_zone:
            ratio = abs(error) / self.slowdown_zone
            return math.copysign(ratio * 0.3, error)
        return math.copysign(1.0, error)


async def telemetry_updater(drone, current_state, running_flag):
    async for pos in drone.telemetry.position_velocity_ned():
        if not running_flag[0]:
            break
        current_state['x'] = pos.position.north_m
        current_state['y'] = pos.position.east_m
        current_state['z'] = pos.position.down_m


async def wait_for_altitude(current_state, target_alt, direction='up', timeout=15):
    print(f"waiting altitude {target_alt}m {direction}")
    start = time.time()

    while time.time() - start < timeout:
        current_alt = -current_state['z']
        if direction == 'up' and current_alt >= target_alt - 0.05:
            return True
        if direction == 'down' and current_alt <= target_alt + 0.05:
            return True
        await asyncio.sleep(0.1)
    return False


async def move_by_velocity(drone, vx, vy, vz, duration):
    start = time.time()
    while time.time() - start < duration:
        await drone.offboard.set_velocity_ned(VelocityNedYaw(vx, vy, vz, 0))
        await asyncio.sleep(0.05)


async def run():
    connection_string = 'serial:///dev/cu.usbserial-110:115200'
    drone = System()
    joystick = VirtualJoystick()

    print('connect flight controller')
    await drone.connect(system_address=connection_string)

    async for state in drone.core.connection_state():
        if state.is_connected:
            print('connected')
            break

    current_state = {'x': 0.0, 'y': 0.0, 'z': 0.0}
    running_flag = [True]
    telemetry_task = asyncio.create_task(telemetry_updater(drone, current_state, running_flag))
    await asyncio.sleep(0.5)

    print('arming')
    await drone.action.arm()

    print('start offboard')
    for _ in range(50):
        await drone.offboard.set_velocity_ned(VelocityNedYaw(0, 0, 0, 0))
        await asyncio.sleep(0.02)
    await drone.offboard.start()

    print('takeoff to 1m')
    await move_by_velocity(drone, 0, 0, -0.8, 6)
    await wait_for_altitude(current_state, 1.0, 'up', 20)

    print('hover')
    for _ in range(20):
        await drone.offboard.set_velocity_ned(VelocityNedYaw(0, 0, 0, 0))
        await asyncio.sleep(0.05)

    print('forward 2m')
    target_x = current_state['x'] + 2.0
    last_print = time.time()
    while True:
        current_x = current_state['x']
        error = target_x - current_x
        if abs(error) < 0.1:
            print('forward target reached')
            break
        vx = joystick.get_stick_output(error) * joystick.max_vx
        if time.time() - last_print > 1.0:
            print(f'x={current_x:.2f} error={error:.2f} vx={vx:.2f}')
            last_print = time.time()
        await drone.offboard.set_velocity_ned(VelocityNedYaw(vx, 0, 0, 0))
        await asyncio.sleep(0.05)

    print('hover after forward')
    for _ in range(20):
        await drone.offboard.set_velocity_ned(VelocityNedYaw(0, 0, 0, 0))
        await asyncio.sleep(0.05)

    print('landing')
    await move_by_velocity(drone, 0, 0, 0.5, 6)
    await wait_for_altitude(current_state, 0.3, 'down', 20)

    try:
        await drone.offboard.stop()
    except OffboardError:
        pass

    await drone.action.land()

    async for state in drone.telemetry.landed_state():
        if state == LandedState.ON_GROUND:
            break
        await asyncio.sleep(0.1)

    await drone.action.disarm()
    running_flag[0] = False
    await telemetry_task


if __name__ == '__main__':
    asyncio.run(run())
