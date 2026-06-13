import os
import sys
import math
import time
import keyboard
import logging

# Add parent directory to path so we can import without pip installation
sys.path.append(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from iik_engine import Robotic_Arm

class FirmataController:
    def __init__(self, port="COM4"):
        logging.basicConfig(level=logging.INFO, format='[%(levelname)s] %(message)s')
        self.logger = logging.getLogger("FirmataController")
        
        self.port = port
        self.board = None
        self.servos = []
        
        # Arm Configuration
        self.link_lens = [0.12, 0.09]
        self.arm = Robotic_Arm(self.link_lens)
        self.max_reach = sum(self.link_lens)
        
        # State
        self.target_pos = [0.2, 0.2]
        self.end_effector_rotate = [90, 90] # Center starting position
        self.gripper_closed = False
        
        # Step sizes
        self.dx = 0.005
        self.dy = 0.005
        self.d_rot = 2.0

        self.running = False

    def connect(self):
        self.logger.info(f"Connecting to PyFirmata board on {self.port}...")
        try:
            # self.board = pyfirmata.Arduino(self.port)
            # self.servos = [
            #     self.board.get_pin("d:8:s"),
            #     self.board.get_pin("d:9:s"),
            #     self.board.get_pin("d:10:s"),
            #     self.board.get_pin("d:11:s"),
            #     self.board.get_pin("d:12:s")
            # ]
            self.logger.info("Connected successfully! (Hardware commented out for safety in demo)")
            return True
        except Exception as e:
            self.logger.error(f"Failed to connect: {e}")
            return False

    def handle_input(self):
        # Position Control (IK)
        if keyboard.is_pressed("up"):
            self.target_pos[0] += self.dx
        elif keyboard.is_pressed("down"):
            self.target_pos[0] -= self.dx
            
        if keyboard.is_pressed("right"):
            self.target_pos[1] += self.dy
        elif keyboard.is_pressed("left"):
            self.target_pos[1] -= self.dy

        # Safety Limits: Prevent exceeding maximum reach
        distance = math.sqrt(self.target_pos[0]**2 + self.target_pos[1]**2)
        if distance > self.max_reach * 0.99: # 0.99 to avoid singular configurations
            scale = (self.max_reach * 0.99) / distance
            self.target_pos[0] *= scale
            self.target_pos[1] *= scale

        # Orientation Control
        if keyboard.is_pressed("w"):
            self.end_effector_rotate[0] = min(180, self.end_effector_rotate[0] + self.d_rot)
        elif keyboard.is_pressed("s"):
            self.end_effector_rotate[0] = max(0, self.end_effector_rotate[0] - self.d_rot)

        if keyboard.is_pressed("d"):
            self.end_effector_rotate[1] = min(180, self.end_effector_rotate[1] + self.d_rot)
        elif keyboard.is_pressed("a"):
            self.end_effector_rotate[1] = max(0, self.end_effector_rotate[1] - self.d_rot)

        # Gripper Control
        if keyboard.is_pressed("space"):
            self.gripper_closed = True
        else:
            self.gripper_closed = False
            
        if keyboard.is_pressed("q"):
            self.running = False

    def update_servos(self, ik_angles):
        # Convert IK relative angles to absolute servo commands
        servo_angles = ik_angles.copy()
        for i in range(1, len(servo_angles)):
            servo_angles[i] = servo_angles[i - 1] + servo_angles[i] + math.pi
            
        # Write to physical servos (commented out by default)
        # if self.board:
        #     self.servos[0].write(math.pi / 2 - round(servo_angles[0], 2))
        #     self.servos[1].write(math.pi / 2 - round(servo_angles[1], 2))
        #     self.servos[2].write(self.end_effector_rotate[0])
        #     self.servos[3].write(self.end_effector_rotate[1])
        #     self.servos[4].write(0 if self.gripper_closed else 150)
        return servo_angles

    def display_status(self, servo_angles):
        # Clear line and print formatted output
        sys.stdout.write('\r' + ' ' * 100 + '\r')
        status = (
            f"Target: ({self.target_pos[0]:.3f}, {self.target_pos[1]:.3f}) | "
            f"Rot: {self.end_effector_rotate} | "
            f"Grip: {'CLOSED' if self.gripper_closed else 'OPEN  '} | "
            f"S_Angs: [{servo_angles[0]:.2f}, {servo_angles[1]:.2f}]"
        )
        sys.stdout.write(status)
        sys.stdout.flush()

    def run(self):
        print("="*60)
        print(" PyFirmata Controller - Press 'Q' to quit")
        print("="*60)
        
        if not self.connect():
            # For demonstration, we continue even without the board 
            self.logger.warning("Running in simulation mode without hardware.")

        self.running = True
        
        try:
            while self.running:
                self.handle_input()
                
                # Calculate Inverse Kinematics
                ik_angles = self.arm.find_angles(self.target_pos)
                
                # Command hardware
                servo_angles = self.update_servos(ik_angles)
                
                # Telemetry
                self.display_status(servo_angles)
                
                time.sleep(0.05) # Loop at 20 Hz
                
        except KeyboardInterrupt:
            pass
        finally:
            print("\nShutting down controller...")
            if self.board:
                self.board.exit()

if __name__ == "__main__":
    controller = FirmataController()
    controller.run()
