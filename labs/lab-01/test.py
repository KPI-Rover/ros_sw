#!/usr/bin/env python3
"""Test of lab 01: the simulation keeps up with real time and the robot works in it.

Starts with the full settings; if the computer is too slow for them, starts again with the light ones (light:=true).
Run from the repository root, in the dev container or outside of it:
./rover.sh lab 01 [--weak] [launch arguments of sim.launch.py]
"""
import argparse
import math
import os
import re
import signal
import statistics
import subprocess
import sys
import time

# Goals in the world `room`, metres from the start point of the robot, and the heading in radians
GOALS = [(2.2, 0.0, 1.57), (-2.0, 2.0, -1.57), (0.0, 0.0, 0.0)]

MIN_SPEED = 0.9          # simulated seconds per real second
MIN_SENSOR_HZ = 9.0      # 10 Hz with a margin for measuring, the real lidar gives 10 Hz
MIN_IMAGE = (320, 240)
MIN_SCAN_POINTS = 450    # the real lidar gives about 500 points per turn
MAX_GOAL_ERROR = 0.5     # metres, the true position in Gazebo
START_TIMEOUT = 180      # real seconds
NAVIGATION_TIMEOUT = 60  # real seconds after the sensors
START_ATTEMPTS = 3
GOAL_TIMEOUT = 60        # simulated seconds
GOAL_TIMEOUT_REAL = 90  # real seconds


def parse_args():
    parser = argparse.ArgumentParser(prog='./rover.sh lab 01', description='Тест лабораторної 1')
    parser.add_argument('--weak', action='store_true',
                        help="для розробників: імітувати слабкий комп'ютер: 4 потоки процесора, без відеокарти")
    parser.add_argument('launch_args', nargs='*', metavar='name:=value',
                        help='аргументи sim.launch.py, наприклад gui:=false; з light:=true або light:=false режим не вибирається')
    return parser.parse_args()


def set_environment(weak):
    os.environ['ROS_DOMAIN_ID'] = '77'
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    os.environ['GZ_PARTITION'] = 'kpi-lab-01'
    if weak:
        os.environ['LIBGL_ALWAYS_SOFTWARE'] = '1'
        os.environ['GALLIUM_DRIVER'] = 'llvmpipe'
        os.sched_setaffinity(0, sorted(os.sched_getaffinity(0))[:4])


def renderer():
    try:
        out = subprocess.run(['glxinfo', '-B'], capture_output=True, text=True, timeout=30).stdout
    except (OSError, subprocess.TimeoutExpired):
        out = ''
    found = re.search(r'OpenGL renderer string: (.*)', out)
    if not found:
        return "не знайдено: контейнер не бачить екрана"
    name = found.group(1)
    return f'{name} (малює процесор)' if 'llvmpipe' in name else name


def cgroup(path, key):
    """A value of the container's statistics, 0 if the system does not provide it."""
    try:
        with open(f'/sys/fs/cgroup/{path}') as f:
            return next((int(v) for k, v in (line.split() for line in f) if k == key), 0)
    except OSError:
        return 0


class Results:
    def __init__(self):
        self.failed = 0

    def check(self, name, ok, value, required):
        self.failed += not ok
        print(f"  {'✔' if ok else '✘'} {name}: {value}" + ('' if ok else f' (потрібно {required})'), flush=True)


class Simulation:
    def __init__(self, launch_args):
        self.log_path = '/tmp/lab-01.log'
        self.log = open(self.log_path, 'w')
        self.process = subprocess.Popen(
            ['ros2', 'launch', 'kpi_rover_bringup', 'sim.launch.py', 'teleop:=false', *launch_args],
            stdout=self.log, stderr=subprocess.STDOUT, start_new_session=True)

    def navigation_ready(self):
        with open(self.log_path, errors='replace') as f:
            return 'Managed nodes are active' in f.read()

    def log_tail(self):
        with open(self.log_path, errors='replace') as f:
            return ''.join(f.readlines()[-15:])

    def stop(self):
        processes = descendants(self.process.pid)
        for sig, wait in ((signal.SIGINT, 15), (signal.SIGKILL, 5)):
            if sig == signal.SIGINT:
                if self.process.poll() is None:
                    os.killpg(self.process.pid, sig)
            else:
                for pid in running(processes):
                    try:
                        os.kill(pid, sig)
                    except ProcessLookupError:
                        pass
            deadline = time.monotonic() + wait
            while time.monotonic() < deadline:
                self.process.poll()
                if not running(processes):
                    return
                time.sleep(0.2)


def process_table():
    """{pid: (parent, state, start time)} of the running processes."""
    table = {}
    for pid in filter(str.isdigit, os.listdir('/proc')):
        try:
            with open(f'/proc/{pid}/stat') as f:
                fields = f.read().rsplit(')', 1)[1].split()
        except OSError:
            continue
        table[int(pid)] = (int(fields[1]), fields[0], fields[19])
    return table


def descendants(root):
    """{pid: start time} of the process and everything it has started."""
    table = process_table()
    found, queue = {}, [root]
    while queue:
        pid = queue.pop()
        if pid in table and pid not in found:
            found[pid] = table[pid][2]
            queue += [child for child, (parent, _, _) in table.items() if parent == pid]
    return found


def running(processes):
    table = process_table()
    return [pid for pid, start in processes.items()
            if pid in table and table[pid][2] == start and table[pid][1] not in 'ZX']


def true_position():
    """Position of the robot in Gazebo. On a loaded computer Gazebo may miss a request, so ask several times."""
    for _ in range(5):
        try:
            out = subprocess.run(['gz', 'model', '-m', 'kpi_rover', '-p'],
                                 capture_output=True, text=True, timeout=15).stdout
        except subprocess.TimeoutExpired:
            continue
        found = re.search(r'\[(-?[\d.e+-]+) (-?[\d.e+-]+) (-?[\d.e+-]+)\]', out)
        if found:
            return float(found.group(1)), float(found.group(2))
        time.sleep(1)
    raise RuntimeError('Gazebo не повідомляє положення робота')


def main():
    args = parse_args()
    set_environment(args.weak)

    import rclpy

    print('Система')
    print(f"  процесор: потоків {len(os.sched_getaffinity(0))}")
    print(f'  графіка:  {renderer()}', flush=True)

    rclpy.init(args=[])
    if any(a.startswith('light:=') for a in args.launch_args):
        light = 'light:=true' in args.launch_args
        failed, _ = run(args.launch_args, stop_if_slow=False)
    else:
        light = False
        print('\nПовні налаштування', flush=True)
        failed, slow = run(args.launch_args, stop_if_slow=True)
        if slow:
            light = True
            print("\nКомп'ютер не встигає з повними налаштуваннями, запускаю з полегшеними.\n\nПолегшені налаштування",
                  flush=True)
            failed, _ = run([*args.launch_args, 'light:=true'], stop_if_slow=False)

    print('\nЗДАНО' if not failed else f'\nНЕ ЗДАНО: не пройдено {failed}')
    print(f"Ваш режим: {'полегшений' if light else 'повний'}. Запуск симуляції:\n"
          f"  ./rover.sh pc ros2 launch kpi_rover_bringup sim.launch.py{' light:=true' if light else ''}")
    return 1 if failed else 0


def run(launch_args, stop_if_slow):
    """(number of failed checks, whether the computer is too slow for these settings)"""
    import rclpy
    from nav2_msgs.action import NavigateToPose
    from rclpy.action import ActionClient
    from rclpy.qos import QoSProfile
    from sensor_msgs.msg import Image, LaserScan

    node = rclpy.create_node('lab_01_test', enable_rosout=False)
    scans, images, last = [], [], {}

    def on_message(key, times):
        def callback(msg):
            times.append((msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9, time.monotonic()))
            last[key] = msg
        return callback

    node.create_subscription(LaserScan, '/scan', on_message('scan', scans), QoSProfile(depth=5))
    node.create_subscription(Image, '/camera/image_raw', on_message('image', images), QoSProfile(depth=5))
    navigator = ActionClient(node, NavigateToPose, 'navigate_to_pose')

    print("Запускаю симуляцію, це може тривати кілька хвилин...", flush=True)
    results = Results()
    with_camera = 'camera:=false' not in launch_args
    for attempt in range(START_ATTEMPTS):
        simulation = Simulation(launch_args)
        started, sensors_ready = time.monotonic(), None
        while True:
            rclpy.spin_once(node, timeout_sec=0.5)
            now = time.monotonic()
            navigation = simulation.navigation_ready()
            if scans and (images or not with_camera):
                sensors_ready = sensors_ready or now
            if sensors_ready and navigation:
                break
            hung = sensors_ready and now - sensors_ready > NAVIGATION_TIMEOUT
            if hung or simulation.process.poll() is not None or now - started > START_TIMEOUT:
                break
        if sensors_ready and navigation:
            break
        timed_out = simulation.process.poll() is None
        simulation.stop()
        if hung and attempt + 1 < START_ATTEMPTS:
            print('  навігація не запустилася, пробую ще раз', flush=True)
            scans.clear()
            images.clear()
            continue
        state = ', '.join(f"{name}: {'є' if ok else 'немає'}" for name, ok in (
            ('навігація', navigation), ('лідар', scans), ('камера', images)))
        print(f'\nСимуляція не запустилася ({state}). Кінець журналу:\n{simulation.log_tail()}')
        node.destroy_node()
        return 1, timed_out

    try:
        print(f'  готова за {time.monotonic() - started:.0f} с')
        settle = time.monotonic() + 5
        while time.monotonic() < settle:
            rclpy.spin_once(node, timeout_sec=0.1)

        print('\nРобот їде за цілями', flush=True)
        scans.clear()
        images.clear()
        cpu, drive_started = cgroup('cpu.stat', 'usage_usec'), time.monotonic()
        for x, y, yaw in GOALS:
            reached = drive(rclpy, node, navigator, NavigateToPose, scans, x, y, yaw)
            error = math.dist(true_position(), (x, y))
            results.check(f'ціль ({x:g}; {y:g})', reached and error <= MAX_GOAL_ERROR,
                          f"{'доїхав' if reached else 'не доїхав'}, похибка {error:.2f} м",
                          f'доїхати, похибка до {MAX_GOAL_ERROR} м')
            if stop_if_slow and speed(scans) < MIN_SPEED:
                results.check('швидкість симуляції', False, f'{speed(scans):.2f} реального часу', f'не менше {MIN_SPEED}')
                return results.failed, True
        real = time.monotonic() - drive_started
        threads = (cgroup('cpu.stat', 'usage_usec') - cpu) / 1e6 / real
        memory = cgroup('memory.stat', 'anon') / 1e9
        report(results, scans, images, last)
        print(f'\nНавантаження\n  процесор: зайнято потоків {threads:.1f}\n  пам\'ять:  {memory:.1f} ГБ')
        return results.failed, stop_if_slow and speed(scans) < MIN_SPEED
    finally:
        simulation.stop()
        node.destroy_node()


def speed(scans):
    """Simulated seconds per real second."""
    return (scans[-1][0] - scans[0][0]) / (scans[-1][1] - scans[0][1]) if len(scans) > 2 else 0.0


def drive(rclpy, node, navigator, action, scans, x, y, yaw):
    goal = action.Goal()
    goal.pose.header.frame_id = 'map'
    goal.pose.pose.position.x, goal.pose.pose.position.y = x, y
    goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    sent = navigator.send_goal_async(goal)
    rclpy.spin_until_future_complete(node, sent, timeout_sec=30)
    if not sent.done() or not sent.result().accepted:
        return False
    result = sent.result().get_result_async()
    real_start, sim_start = time.monotonic(), scans[-1][0] if scans else None
    while not result.done():
        rclpy.spin_once(node, timeout_sec=0.1)
        if sim_start is None and scans:
            sim_start = scans[-1][0]
        if (scans and scans[-1][0] - sim_start > GOAL_TIMEOUT) or time.monotonic() - real_start > GOAL_TIMEOUT_REAL:
            sent.result().cancel_goal_async()
            return False
    return result.result().status == 4  # STATUS_SUCCEEDED


def report(results, scans, images, last):
    def rate(times):
        """Messages per simulated second."""
        return (len(times) - 1) / (times[-1][0] - times[0][0]) if len(times) > 2 else 0.0

    print('\nШвидкість і датчики')
    results.check('швидкість симуляції', speed(scans) >= MIN_SPEED, f'{speed(scans):.2f} реального часу', f'не менше {MIN_SPEED}')

    image, scan = last.get('image'), last['scan']
    if image:
        contrast = statistics.pstdev(bytes(image.data)[::97])
        results.check('камера', rate(images) >= MIN_SENSOR_HZ and image.width >= MIN_IMAGE[0]
                      and image.height >= MIN_IMAGE[1] and contrast > 3,
                      f'{image.width}×{image.height}, {rate(images):.1f} кадру/с'
                      + ('' if contrast > 3 else ', порожній кадр'),
                      f'не менше {MIN_IMAGE[0]}×{MIN_IMAGE[1]} і {MIN_SENSOR_HZ:g} кадрів/с, видно сцену')
    else:
        results.check('камера', False, 'вимкнена', 'увімкнути')
    visible = sum(math.isfinite(r) and r > scan.range_min + 0.01 for r in scan.ranges) / max(len(scan.ranges), 1)
    results.check('лідар', rate(scans) >= MIN_SENSOR_HZ and len(scan.ranges) >= MIN_SCAN_POINTS and visible > 0.9,
                  f'{len(scan.ranges)} точок, {rate(scans):.1f} оберту/с, стіни видно у {visible:.0%} точок',
                  f'не менше {MIN_SCAN_POINTS} точок, {MIN_SENSOR_HZ:g} обертів/с і 90%')


if __name__ == '__main__':
    sys.exit(main())
