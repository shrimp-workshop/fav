#!/usr/bin/env python3
"""Exercise the real FAV/Gazebo joint feedback and retain run evidence."""
import argparse
from collections import deque
from queue import Empty, SimpleQueue
import csv
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_path
import xacro
from fav_newton_trim import configure_ballast
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from nav_msgs.msg import Odometry
from std_msgs.msg import Float64, Int32
from std_srvs.srv import Trigger


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    out = args.output.resolve()
    out.mkdir(parents=True, exist_ok=True)
    os.environ['ROS_DOMAIN_ID'] = str(150 + os.getpid() % 70)
    os.environ['GZ_PARTITION'] = 'shrimp-gripper-validation-' + str(os.getpid())
    os.environ['ROS_LOG_DIR'] = str(out / 'ros-log')
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    world = ET.parse('/opt/ros/jazzy/share/hippo_sim/models/world/empty.sdf')
    w = world.getroot().find('world')
    # Slow wall-clock execution so the camera can supply smooth simulation-time video.
    w.find('physics/real_time_factor').text = '0.23'
    gui = w.find('gui')
    if gui is not None:
        w.remove(gui)
    # Diffuse fill makes the dark jaws readable against the stand.
    w.append(ET.fromstring("""<light name="validation_fill" type="directional">
      <cast_shadows>false</cast_shadows><pose>2 2 0 0 0 0</pose>
      <diffuse>0.85 0.85 0.85 1</diffuse><specular>0.12 0.12 0.12 1</specular>
      <direction>-0.48 -0.85 -0.19</direction></light>"""))
    # The upstream pool is visual-only. Match its floor surface at z=-1.485 m
    # in this validation world so the free vehicle has physical support.
    w.append(ET.fromstring("""<model name="validation_pool_floor"><static>true</static>
      <pose>1 2 -1.5 0 0 0</pose><link name="floor"><collision name="floor">
      <geometry><box><size>2.2 4.2 0.03</size></box></geometry>
      </collision></link></model>"""))
    # Hold the two skid rails at the spawn position. With an offset payload the
    # free vehicle can pitch into the floor before it reaches low supports.
    for x in [1.12, 1.48]:
        stand = ET.SubElement(w, 'model', name=f'validation_stand_{x}')
        ET.SubElement(stand, 'static').text = 'true'
        link = ET.SubElement(stand, 'link', name='stand')
        def block(name, x, y, z, width, length, height):
            for kind in ['collision', 'visual']:
                piece = ET.SubElement(link, kind, name=name)
                ET.SubElement(piece, 'pose').text = f'{x} {y} {z} 0 0 0'
                geometry = ET.SubElement(piece, 'geometry')
                ET.SubElement(ET.SubElement(geometry, 'box'), 'size').text = f'{width} {length} {height}'
                if kind == 'visual':
                    material = ET.SubElement(piece, 'material')
                    for key in ['ambient', 'diffuse']:
                        ET.SubElement(material, key).text = '0.27 0.33 0.39 1'
        # Skid undersides start at -0.614 m. A 1 mm gap above and below
        # allows a short settling transient without changing the model mass.
        block('beam', x, 1, -0.635, 0.060, 0.42, 0.04)
        for y in [0.85, 1.15]:
            block(f'leg_{y}', x, y, -1.07, 0.035, 0.035, 0.83)
            side = 1 if x > 1.3 else -1
            block(f'clip_post_{y}', x + side * 0.027, y, -0.599, 0.010, 0.032, 0.032)
            block(f'clip_top_{y}', x, y, -0.588, 0.054, 0.032, 0.010)
    # Both validation-only cameras follow the vehicle.
    description = xacro.process_file(str(get_package_share_path('fav') /
        'models/newton/bluerov_with_newton.xacro'),
        mappings={'vehicle_name': 'shrimp_verify'}).toxml()
    robot = ET.fromstring(configure_ballast(description, 'shrimp_verify', 'auto'))
    # Upstream BlueROV has visual hull geometry only. Approximate its lower
    # side rails for this supported recording; do not alter production physics.
    base = robot.find("link[@name='shrimp_verify/base_link']")
    for y in [-0.18, 0.18]:
        base.append(ET.fromstring(f"""<collision name="validation_skid_{y}">
          <origin xyz="0 {y} -0.104"/><geometry><box size="0.40 0.04 0.02"/></geometry>
          </collision>"""))
    robot.append(ET.fromstring("""<gazebo reference="shrimp_verify/base_link">
      <sensor name="gripper_validation_camera" type="camera">
      <pose>0.49 -0.29 0.081 0 0.416 2.46</pose>
      <always_on>true</always_on><update_rate>20</update_rate>
      <topic>/shrimp_validation/image</topic><camera><horizontal_fov>1.02</horizontal_fov>
      <image><width>1280</width><height>720</height><format>R8G8B8</format></image>
      <clip><near>0.01</near><far>100</far></clip></camera></sensor></gazebo>"""))
    # Front three-quarter view shows the mounting point relative to both tubes.
    robot.append(ET.fromstring("""<gazebo reference="shrimp_verify/base_link">
      <sensor name="mount_overview_camera" type="camera">
      <pose>0.83 -0.225 -0.08 0 -0.075 2.86</pose>
      <always_on>true</always_on><update_rate>2</update_rate>
      <topic>/shrimp_validation/overview</topic><camera><horizontal_fov>0.95</horizontal_fov>
      <image><width>1280</width><height>720</height><format>R8G8B8</format></image>
      <clip><near>0.01</near><far>100</far></clip></camera></sensor></gazebo>"""))
    description = ET.tostring(robot, encoding='unicode')
    (out / 'validation-robot.urdf').write_text(description)
    world_path = out / 'validation-world.sdf'
    world.write(world_path, encoding='unicode')
    launch_cmd = ['ros2', 'launch', 'fav', 'simulation.launch.py',
                  'vehicle_name:=shrimp_verify', 'start_gui:=false', 'world_file:=' + str(world_path),
                  'robot_description:=' + description]
    (out / 'command.json').write_text(json.dumps({'argv': launch_cmd, 'ROS_DOMAIN_ID': os.environ['ROS_DOMAIN_ID'], 'GZ_PARTITION': os.environ['GZ_PARTITION']}, indent=2))
    processes = []
    streams = []
    rows = []
    phases = []
    state = {}
    targets = {}
    last_frame = [None]
    overview = [None, None]
    video = [None]
    frame_count = [0]
    recording = [False]
    frame_times = []
    motion_rows = []
    stable_window = deque()
    motion = {}
    settle_linear = 0.002
    settle_angular = 0.01
    settle_duration = 3.0
    record_start = [None]
    next_video_time = [None]
    previous_frame = [None]
    report = {'status': 'failed', 'scope': 'Angled Newton on the starboard crossbar. Settled actuation with validation-only stands and retaining clips. Free-swimming trim and grasp forces are unverified.'}
    node = None
    # Initialise transport only after selecting the isolated Gazebo partition.
    from gz.transport13 import Node as CameraTransport
    from gz.msgs10.image_pb2 import Image as CameraImage
    camera = CameraTransport()
    pixels = CameraImage.DESCRIPTOR.fields_by_name['pixel_format_type'].enum_type
    incoming = SimpleQueue()
    try:
        stream = (out / 'simulation.log').open('w')
        streams.append(stream)
        processes.append(subprocess.Popen(launch_cmd, stdout=stream, stderr=subprocess.STDOUT,
                                          start_new_session=True))
        rclpy.init()
        node = Node('newton_motion_check', parameter_overrides=[Parameter('use_sim_time', value=True)])
        def joints(msg):
            values = dict(zip(msg.name, msg.position))
            for key in ['left_joint', 'right_joint', 'pusher_joint']:
                full = 'shrimp_verify/gripper/' + key
                if full in values:
                    state[key] = values[full]
            if len(state) == 3 and recording[0]:
                stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
                rows.append([stamp, state['left_joint'], state['right_joint'], state['pusher_joint']])
        def odometry(msg):
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            p, q, twist = msg.pose.pose.position, msg.pose.pose.orientation, msg.twist.twist
            linear = math.sqrt(sum(v*v for v in (twist.linear.x, twist.linear.y, twist.linear.z)))
            angular = math.sqrt(sum(v*v for v in (twist.angular.x, twist.angular.y, twist.angular.z)))
            row = [stamp, p.x, p.y, p.z, q.x, q.y, q.z, q.w, linear, angular]
            motion_rows.append(row)
            motion.update(time=stamp, linear=linear, angular=angular, position=[p.x,p.y,p.z])
            if not all(math.isfinite(v) for v in row) or linear > settle_linear or angular > settle_angular:
                stable_window.clear()
                return
            if stable_window and (stamp <= stable_window[-1][0] or stamp - stable_window[-1][0] > 0.2):
                stable_window.clear()
            stable_window.append(row)
            while len(stable_window) > 1 and stamp - stable_window[1][0] >= settle_duration:
                stable_window.popleft()
        def settled():
            if len(stable_window) < 2 or stable_window[-1][0] - stable_window[0][0] < settle_duration:
                return False
            points = np.array([r[1:4] for r in stable_window])
            # Also check actual displacement to avoid trusting zero/stale twist alone.
            return np.linalg.norm(np.ptp(points, axis=0)) < 0.003 and abs(
                node.get_clock().now().nanoseconds * 1e-9 - motion['time']) < 0.2
        def image(msg, wide):
            stamp = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
            if not recording[0] or stamp < record_start[0]:
                return
            encoding = pixels.values_by_number[msg.pixel_format_type].name
            if encoding not in ('RGB_INT8', 'BGR_INT8'):
                raise ValueError(f'Unsupported camera format {encoding}')
            raw = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width * 3].reshape(msg.height, msg.width, 3)
            frame = cv2.cvtColor(raw, cv2.COLOR_RGB2BGR) if encoding == 'RGB_INT8' else raw.copy()
            if wide:
                overview[:] = [stamp, frame]
                return
            last_frame[0] = frame
            if video[0] is None:
                video[0] = cv2.VideoWriter(str(out / 'motion.avi'), cv2.VideoWriter_fourcc(*'MJPG'), 20, (msg.width, msg.height))
            if next_video_time[0] is None:
                next_video_time[0] = stamp
            while next_video_time[0] < stamp - 0.025:
                video[0].write(previous_frame[0] if previous_frame[0] is not None else frame)
                next_video_time[0] += 0.05
            video[0].write(frame)
            next_video_time[0] += 0.05
            previous_frame[0] = frame
            frame_times.append([stamp, stamp - record_start[0]])
            frame_count[0] += 1
        node.create_subscription(Odometry, '/shrimp_verify/ground_truth/odometry', odometry, qos_profile_sensor_data)
        node.create_subscription(Float64, '/shrimp_verify/gripper/pusher_target', lambda m: targets.update(pusher=m.data), 10)
        node.create_subscription(Float64, '/shrimp_verify/gripper/jaw_target', lambda m: targets.update(jaw=m.data), 10)
        node.create_subscription(JointState, '/shrimp_verify/gripper/joint_states', joints, 10)
        # Decode and write frames on the main thread. The transport callbacks
        # only queue images to keep the full-resolution recording off ROS DDS.
        camera.subscribe(CameraImage, '/shrimp_validation/image', lambda msg: incoming.put((msg, False)))
        camera.subscribe(CameraImage, '/shrimp_validation/overview', lambda msg: incoming.put((msg, True)))
        clients = {action: node.create_client(Trigger, '/shrimp_verify/gripper/' + action) for action in ['open', 'close', 'stop']}
        pwm = node.create_publisher(Int32, '/shrimp_verify/gripper/pwm', 10)
        command = node.create_publisher(Float64, '/shrimp_verify/gripper/command', 10)
        def wait(predicate, label, timeout=25):
            deadline = time.monotonic() + timeout
            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.03)
                while True:
                    try:
                        item = incoming.get_nowait()
                    except Empty:
                        break
                    image(*item)
                if processes[0].poll() is not None:
                    raise RuntimeError('FAV launch exited; inspect simulation.log')
                if predicate():
                    return
            raise TimeoutError(label)
        def pause(seconds):
            start = node.get_clock().now().nanoseconds * 1e-9
            wait(lambda: node.get_clock().now().nanoseconds * 1e-9 - start >= seconds, 'simulation time did not advance')
        def call(action):
            if not clients[action].wait_for_service(timeout_sec=15):
                raise TimeoutError('Missing gripper service: ' + action)
            future = clients[action].call_async(Trigger.Request())
            wait(future.done, action + ' service timeout')
            if not future.result().success:
                raise AssertionError(future.result().message)
            phases.append({'action': action, 'time': node.get_clock().now().nanoseconds * 1e-9})
        wait(lambda: len(state) == 3, 'No measured gripper joint states', timeout=60)
        wait(lambda: bool(motion), 'No vehicle ground-truth odometry', timeout=20)
        phases.append({'action': 'waiting_for_settle', 'time': motion['time']})
        print('Waiting for vehicle speed below 2 mm/s and rotation below 0.01 rad/s for 3 simulation seconds.', flush=True)
        try:
            wait(settled, 'Vehicle did not settle before recording', timeout=240)
        except TimeoutError:
            report['settling_failure'] = dict(motion)
            raise
        record_start[0] = node.get_clock().now().nanoseconds * 1e-9
        report['settling'] = {'linear_limit_m_s': settle_linear, 'angular_limit_rad_s': settle_angular,
                              'required_stable_seconds': settle_duration, 'stable_since_s': stable_window[0][0],
                              'recording_started_s': record_start[0], 'start_motion': dict(motion)}
        phases.append({'action': 'recording_started_after_settle', 'time': record_start[0]})
        last_frame[0] = None
        recording[0] = True
        wait(lambda: last_frame[0] is not None, 'No fresh camera frame after settling')
        pause(1.0)
        assert abs(state['pusher_joint']) < 0.0002, {'measured': state, 'targets': targets}
        if last_frame[0] is not None:
            cv2.imwrite(str(out / 'closed.png'), last_frame[0])
        call('open')
        wait(lambda: state['pusher_joint'] > 0.0133 and min(state['left_joint'], state['right_joint']) > 0.585,
             'Gripper did not reach fully open')
        open_time = node.get_clock().now().nanoseconds * 1e-9
        pause(1.5)
        wait(lambda: overview[0] is not None and overview[0] >= open_time,
             'No overview after opening the gripper')
        cv2.imwrite(str(out / 'mount-overview.png'), overview[1])
        report['open_measured'] = dict(state)
        if last_frame[0] is not None:
            cv2.imwrite(str(out / 'open.png'), last_frame[0])
        call('close')
        wait(lambda: abs(state['pusher_joint']) < 0.0002 and max(abs(state['left_joint']), abs(state['right_joint'])) < 0.01,
             'Gripper did not close')
        report['closed_measured'] = dict(state)
        pause(1.0)
        call('open')
        wait(lambda: state['pusher_joint'] > 0.0045, 'Gripper did not start reopening')
        pwm.publish(Int32(data=1500))
        pause(0.15)
        held = dict(state)
        pause(0.7)
        assert abs(state['pusher_joint'] - held['pusher_joint']) < 0.00015, (held, state)
        report['neutral_hold_measured'] = dict(state)
        command.publish(Float64(data=float('nan')))
        command.publish(Float64(data=2.0))
        pwm.publish(Int32(data=2000))
        pause(0.25)
        assert abs(state['pusher_joint'] - held['pusher_joint']) < 0.00015
        pwm.publish(Int32(data=1100))
        wait(lambda: abs(state['pusher_joint']) < 0.0002, 'PWM close did not close')
        pwm.publish(Int32(data=1900))
        wait(lambda: state['pusher_joint'] > 0.0045, 'PWM open did not move')
        call('stop')
        pause(0.15)
        stopped = state['pusher_joint']
        pause(0.5)
        assert abs(state['pusher_joint'] - stopped) < 0.00015
        command.publish(Float64(data=0.5))
        wait(lambda: abs(state['pusher_joint'] - 0.00675) < 0.00015, 'Half-opening command failed')
        pause(1.0)
        recording[0] = False
        captured_motion = [r for r in motion_rows if r[0] >= record_start[0]]
        report['recorded_vehicle_motion'] = {'max_linear_m_s': max(r[8] for r in captured_motion),
            'max_angular_rad_s': max(r[9] for r in captured_motion),
            'position_span_m': float(np.linalg.norm(np.ptp(np.array([r[1:4] for r in captured_motion]),axis=0)))}
        assert report['recorded_vehicle_motion']['max_linear_m_s'] < 0.01, report['recorded_vehicle_motion']
        assert report['recorded_vehicle_motion']['max_angular_rad_s'] < 0.02, report['recorded_vehicle_motion']
        assert all(math.isfinite(x) for row in rows for x in row)
        symmetry = max(abs(row[1] - row[2]) for row in rows)
        assert symmetry < 0.01, symmetry
        assert min(row[3] for row in rows) >= -0.0002
        assert max(row[3] for row in rows) <= 0.0137
        assert len(frame_times) >= 2, 'No usable camera sequence'
        report['frame_timing'] = {
            'first_sim_time_s': frame_times[0][0],
            'last_sim_time_s': frame_times[-1][0],
            'largest_gap_s': float(np.diff(np.array(frame_times)[:, 0]).max()),
        }
        report.update(status='passed', max_jaw_asymmetry_rad=symmetry, sample_count=len(rows), image_frames=frame_count[0],
                      checks=['vehicle settled before capture', 'vehicle remains stable throughout recording', 'actual Gazebo open and close', '1500 PWM holds intermediate opening', 'invalid commands ignored',
                              '1100 and 1900 PWM close and open', 'stop service holds', 'normalized half opening', 'joint limits and jaw symmetry'])
    except (Exception, KeyboardInterrupt) as error:
        report['error'] = repr(error)
        raise
    finally:
        recording[0] = False
        for topic in ['/shrimp_validation/image', '/shrimp_validation/overview']:
            camera.unsubscribe(topic)
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        for process in reversed(processes):
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
                try:
                    process.wait(timeout=12)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGTERM)
                    process.wait(timeout=5)
        # A launch-time exception can leave children after the parent has exited.
        for process in processes:
            try:
                os.killpg(process.pid, signal.SIGTERM)
            except ProcessLookupError:
                pass
        for stream in streams:
            stream.close()
        if video[0] is not None:
            video[0].release()
        with (out / 'joint-measurements.csv').open('w', newline='') as stream:
            writer = csv.writer(stream)
            writer.writerow(['simulation_time_s', 'left_jaw_rad', 'right_jaw_rad', 'pusher_m'])
            writer.writerows(rows)
        for name, headers, values in [
            ('vehicle-motion.csv', ['simulation_time_s','x_m','y_m','z_m','qx','qy','qz','qw','linear_speed_m_s','angular_speed_rad_s'], motion_rows),
            ('video-frame-times.csv', ['simulation_time_s','time_since_recording_s'], frame_times),
        ]:
            with (out / name).open('w', newline='') as stream:
                writer = csv.writer(stream); writer.writerow(headers); writer.writerows(values)
        (out / 'phases.json').write_text(json.dumps(phases, indent=2))
        (out / 'results.json').write_text(json.dumps(report, indent=2))
        if (out / 'motion.avi').exists():
            subprocess.run(['ffmpeg', '-y', '-i', str(out / 'motion.avi'), '-c:v', 'libx264', '-pix_fmt', 'yuv420p',
                            '-movflags', '+faststart', str(out / 'motion.mp4')], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, check=True)
        print(json.dumps(report))

if __name__ == '__main__':
    main()
