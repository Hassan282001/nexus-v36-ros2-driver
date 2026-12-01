"""Chain test: simulated PS4 -> ps4_teleop -> vehicle_control -> wheel_driver -> simulated wheel bus.

Runs the three REAL node classes against a minimal rclpy stand-in (ros_stub/), so it also works
on a computer without ROS: it checks the parameters, topic names/types and service wiring between
the nodes, and drives through every control. Run:  python3 chain_test.py   (prints CHAIN_OK)
"""
import os, sys, time
HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.environ.get("NEXUS_PKG_DIR", os.path.join(HERE, ".."))                # repository root
sys.path[:0] = [os.path.join(HERE, "ros_stub"), os.path.join(PKG, "linak_steering"),
                os.path.join(PKG, "ps4_teleop"), HERE]
import can, rclpy
from rclpy import node as rn
from sensor_msgs.msg import Joy
from wheel_bus_sim import WheelBusSimulator
CH = "chain"
LOG = os.environ.get("LOG", os.path.join(HERE, "logs", "full_chain_ps4.log"))
rn.OVERRIDES["wheel_driver"] = {"can_interface": "virtual", "can_channel": CH, "sevcon_password": 777}
sim = WheelBusSimulator("virtual", CH, 777); sim.start()
sniff = can.Bus(interface="virtual", channel=CH); frames = []
rclpy.init()
from linak_steering.driver_node import WheelDriverNode
from linak_steering.vehicle_control_node import VehicleControlNode
from ps4_teleop.teleop_node import Ps4TeleopNode
d, v, t = WheelDriverNode(), VehicleControlNode(), Ps4TeleopNode()
nodes = (t, v, d)
axes = [0.0] * 8; axes[2] = axes[5] = 1.0; buttons = [0] * 13
def tick(n=1):
    for _ in range(n):
        for _t, cb in t.subs["/joy"]: cb(Joy(axes=list(axes), buttons=list(buttons)))
        for node in nodes:
            for _p, cb in node.timers: cb()
        for _ in range(3):
            for node in nodes:
                for topic, pub in node.pubs.items():
                    while pub.msgs:
                        m = pub.msgs.pop(0)
                        for nn in nodes:
                            for _ty, cb in nn.subs.get(topic, []): cb(m)
        while True:
            m = sniff.recv(0)
            if m is None: break
            frames.append(m)
        time.sleep(0.05)
def press(btn): buttons[btn] = 1; tick(2); buttons[btn] = 0; tick(2)
def trig(axis, travel): axes[axis] = 1.0 - 2.0 * travel
def show(tag):
    print(f"{tag:28s}| driver {d.driver.state:8s}| mode {v.ctrl.active_mode:11s} {v.ctrl.transition:8s}| "
          f"limit {t.logic.speed_limit:.2f} | rpm {[round(s.velocity) for s in sim.sevcons.values()]} "
          f"| fl {d.driver.snapshot()['wheels']['fl']['angle_rad'] or 0:+.2f} rad | lift {d.driver.snapshot()['lift_mm']}")
while d.driver.state != "READY" or not d.driver.idle(): tick()
show("1 started")
tick(20); assert all(sim.linaks[n].target is None for n in (5, 6, 7, 8)), "steering moved before enable"
press(9)                                         # Options = enable
while d.driver.state != "ENABLED": tick()
show("2 Options: enabled")
trig(5, 0.5); tick(60); show("3 R2 half: forward")
v1 = sim.sevcons[2].velocity
trig(5, 0.0); tick(10); press(5); press(5); trig(5, 0.5); tick(60); show("4 R1 x2: faster")
assert sim.sevcons[2].velocity > v1 * 1.5
axes[0] = 1.0; tick(80); show("5 + stick left: car turn")
trig(2, 1.0); tick(30); show("6 + L2: brake")
trig(5, 0.0); axes[0] = 0.0; tick(10); assert sim.sevcons[2].velocity >= 0, "braking turned into reversing"
trig(2, 0.0); tick(5); trig(2, 1.0); tick(60); show("7 L2 again: reverse")
assert sim.sevcons[2].velocity < 0
trig(2, 0.0); tick(40); show("8 released")
press(3); tick(10); trig(5, 1.0); axes[0] = 1.0; tick(240); show("9 Square: four-wheel, turn")
trig(5, 0.0); axes[0] = 0.0; tick(20)
press(0); tick(10); trig(5, 1.0); axes[0] = -1.0; tick(300); show("10 Cross: spin right")
trig(5, 0.0); axes[0] = 0.0; tick(20)
press(2); tick(200); show("11 Triangle: back to car")
axes[7] = 1.0; tick(60); axes[7] = 0.0; tick(20); show("12 d-pad up: lift")
trig(5, 1.0); tick(30); press(1); tick(30); show("13 Circle: STOP")
assert d.driver.state == "READY" and all(s.brake_output == 0 for s in sim.sevcons.values())
trig(5, 0.0); tick(5); press(9)
while d.driver.state != "ENABLED": tick()
show("14 Options again: enabled")
pose = list(v.ctrl.pose)
d.driver.shutdown(); sim.stop(); sniff.shutdown()
os.makedirs(os.path.dirname(LOG), exist_ok=True)
with open(LOG, "w") as f:
    for m in frames: f.write(f"({m.timestamp:.6f}) vcan0 {m.arbitration_id:03X}#{bytes(m.data).hex().upper()}\n")
print("odometry pose:", [round(x, 3) for x in pose], "| frames logged:", len(frames))
errs = [m for l, m in d.log + v.log + t.log if l == "error"]
print("errors:", errs)
print("CHAIN_OK" if not errs else "CHAIN_ERRORS")
