"""my_controller_py controller."""

# You may need to import some classes of the controller module. Ex:
#  from controller import Robot, Motor, DistanceSensor
# controllers/wb_bridge/wb_bridge.py
from controller import Robot, Motor, InertialUnit
import socket, struct

# ---------- 参数 ----------
SEND_TO_SIMULINK = ('127.0.0.1', 54000)   # 传感 -> Simulink
RECV_FROM_SIMULINK_PORT = 54001           # 控制 <- Simulink
# 报文格式（小端）：传感包 <I d d d d> : seq(uint32), sim_time(double), roll(double), pitch(double), yaw(double)
SENSOR_FMT = '<Idddd'
# 控制包 <I d d> : seq(uint32), v_front(double), v_rear(double)
CMD_FMT = '<Idd'

# ---------- 设备 ----------
robot = Robot()
timestep = int(robot.getBasicTimeStep())

imu = robot.getDevice('imu'); imu.enable(timestep)
mF = robot.getDevice('front_wheel_rotation')
mR = robot.getDevice('rear_wheel_rotation')
# 速度控制模式
mF.setPosition(float('inf')); mF.setVelocity(0.0)
mR.setPosition(float('inf')); mR.setVelocity(0.0)

# ---------- UDP ----------
send_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
recv_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
recv_sock.bind(('0.0.0.0', RECV_FROM_SIMULINK_PORT))
recv_sock.setblocking(False)

seq = 0
while robot.step(timestep) != -1:
    seq += 1
    rpy = imu.getRollPitchYaw()  # radians
    sim_time = robot.getTime()   # seconds (simulated)

    # 发传感包到 Simulink
    payload = struct.pack(SENSOR_FMT, seq, sim_time, rpy[0], rpy[1], rpy[2])
    send_sock.sendto(payload, SEND_TO_SIMULINK)

    # 收控制包（非阻塞；若收不到则保持上一拍速度）
    try:
        data, _ = recv_sock.recvfrom(1024)
        if len(data) == struct.calcsize(CMD_FMT):
            rseq, v_front, v_rear = struct.unpack(CMD_FMT, data)
            mF.setVelocity(float(v_front))
            mR.setVelocity(float(v_rear))
    except BlockingIOError:
        pass


# Enter here exit cleanup code.
