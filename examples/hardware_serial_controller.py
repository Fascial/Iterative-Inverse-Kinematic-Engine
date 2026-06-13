import time
import serial
import keyboard
import logging

class SerialController:
    def __init__(self):
        logging.basicConfig(level=logging.INFO, format='[%(levelname)s] %(message)s')
        self.logger = logging.getLogger("SerialController")
        
        self.ser = None
        self.running = False
        
        # Mapping keyboard keys to serial commands
        self.key_mapping = {
            "up": b"a",    # Arm moves up
            "down": b"b",  # Arm moves down
            "w": b"C",     # Arm moves forward
            "s": b"D",     # Arm moves backward
            "left": b"E",  # Gripper rotates counter-clockwise
            "right": b"F", # Gripper rotates clockwise
            "a": b"G",     # Gripper pitches up
            "d": b"H",     # Gripper pitches down
            "o": b"I",     # Gripper opens
            "c": b"J"      # Gripper closes
        }
        
    def connect(self, port: str = None, baudrate: int = 115200) -> bool:
        if not port:
            port = input("Enter the COM port of arduino (e.g., COM4): ").strip()
            if not port:
                port = "COM4"
                
        self.logger.info(f"Attempting to connect to {port} at {baudrate} baud...")
        try:
            self.ser = serial.Serial(port, baudrate=baudrate, timeout=1)
            self.logger.info("Connected successfully.")
            return True
        except serial.SerialException as e:
            self.logger.error(f"Failed to connect to {port}. Error: {e}")
            self.logger.info("Troubleshooting:")
            self.logger.info(" 1) Verify the board is connected to the right COM Port.")
            self.logger.info(" 2) Close the Serial Monitor from the Arduino IDE if open.")
            self.logger.info(" 3) Check the USB cable for a bad connection.")
            return False

    def send_command(self, cmd: bytes):
        if self.ser and self.ser.is_open:
            self.ser.write(cmd)

    def send_stop(self):
        self.send_command(b"Z")

    def display_controls(self):
        print("\n" + "="*40)
        print("          CONTROL PANEL")
        print("="*40)
        print(" UP/DOWN   : Move arm Up/Down")
        print(" W/S       : Move arm Forward/Backward")
        print(" LEFT/RIGHT: Rotate Gripper")
        print(" A/D       : Pitch Gripper Up/Down")
        print(" O/C       : Open/Close Gripper")
        print(" SPACE     : Exit Control")
        print("="*40 + "\n")

    def run(self):
        if not self.connect():
            return
            
        self.display_controls()
        
        for key, cmd in self.key_mapping.items():
            keyboard.on_press_key(key, lambda e, c=cmd: self.send_command(c))
            
        keyboard.on_release(lambda e: self.send_stop())
        
        self.logger.info("Controller active. Press SPACE to exit.")
        self.running = True
        
        try:
            while self.running and not keyboard.is_pressed("space"):
                time.sleep(0.01)
        except KeyboardInterrupt:
            self.logger.info("Interrupted by user.")
        finally:
            self.logger.info("Shutting down controller...")
            self.send_stop()
            if self.ser and self.ser.is_open:
                self.ser.close()
            keyboard.unhook_all()
            self.logger.info("Disconnected.")

if __name__ == "__main__":
    controller = SerialController()
    controller.run()
