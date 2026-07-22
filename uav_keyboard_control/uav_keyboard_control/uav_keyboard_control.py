import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from uav_control_msgs.msg import UavControlMessage
import sys
import termios
import tty
import threading
import time

# 全局变量
roll, pitch, yaw, speed, flap, brakesTorque = 0.0, 0.0, 0.0, 0.0, 0, 0
data_lock = threading.Lock()

def get_key_blocking():
    """阻塞读取单个按键"""
    fd = sys.stdin.fileno()
    old_settings = termios.tcgetattr(fd)
    try:
        tty.setcbreak(fd)
        ch = sys.stdin.read(1)
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)
    return ch

def keyboard_input_thread():
    """单独的键盘输入线程"""
    global roll, pitch, yaw, speed, flap, brakesTorque
    
    roll_, pitch_, yaw_, speed_ = 0.0, 0.0, 0.0, 0.0
    yaw_increment = 0.18
    roll_increment = 0.18
    pitch_increment = 0.18
    speed_increment = 5
    
    print("Keyboard thread started. Press keys (ESC to exit)...")
    
    while True:
        key = get_key_blocking()
        print(f"[KEY PRESSED] {repr(key)}")
        
        flag = 0
        
        if key == 'w':
            pitch_ += pitch_increment
            flag = 1
        elif key == 'a':
            roll_ -= roll_increment
            flag = 1
        elif key == 's':
            pitch_ -= pitch_increment
            flag = 1
        elif key == 'd':
            roll_ += roll_increment
            flag = 1
        elif key == 'q':
            yaw_ += yaw_increment
            flag = 1
        elif key == 'e':
            yaw_ -= yaw_increment
            flag = 1
        elif key == 'f':
            with data_lock:
                flap = 1 if flap == 0 else 0
            print(f"[FLAP] {flap}")
        elif key == 'b':
            with data_lock:
                brakesTorque = 1 if brakesTorque == 0 else 0
            print(f"[BRAKES] {brakesTorque}")
        elif key == 't':
            speed_ += speed_increment
            flag = 1
        elif key == 'g':
            speed_ -= speed_increment
            flag = 1
        elif key == '\x1b':  # ESC
            print("[EXIT]")
            break
        
        # 没有按键时归零（这里用简单逻辑：每次按键后短暂保持）
        if flag == 0 and key not in ['f', 'b']:
            yaw_ = 0.0
            roll_ = 0.0
            pitch_ = 0.0
        
        with data_lock:
            roll = clamp(roll_, -1.0, 1.0)
            pitch = clamp(pitch_, -1.0, 1.0)
            yaw = clamp(yaw_, -1.0, 1.0)
            speed = clamp(speed_, 0.0, 100.0)
        
        print(f"[CONTROL] roll={roll:.2f} pitch={pitch:.2f} yaw={yaw:.2f} speed={speed:.2f}")

def clamp(n, minn, maxn):
    return max(min(maxn, n), minn)

message = """
    FIXED WING UAV CONTROL NODE

PITCH        : W / S
ROLL         : A / D
YAW          : Q / E
TARGET SPEED : T / G
FLAP         : F
BRAKES TORQUE: B 

"""


class UAVControlNode(Node):
    def __init__(self):
        super().__init__('uav_control_node')
        self.publisher = self.create_publisher(UavControlMessage, '/uav_control', 10)
        self.timer = self.create_timer(0.05, self.timer_callback)
        print("UAV Controller Node started")
        print(message)

    def timer_callback(self):
        global roll, pitch, yaw, speed, flap, brakesTorque
        
        with data_lock:
            msg = UavControlMessage()
            msg.roll = roll
            msg.pitch = pitch
            msg.yaw = yaw
            msg.target_speed = speed
            msg.flap = flap
            msg.brakes_torque = brakesTorque
        
        self.publisher.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    
    # 启动键盘线程
    keyboard_thread = threading.Thread(target=keyboard_input_thread, daemon=True)
    keyboard_thread.start()
    
    # 启动 ROS2 节点
    uav_control_node = UAVControlNode()
    executor = MultiThreadedExecutor()
    executor.add_node(uav_control_node)
    
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        uav_control_node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()