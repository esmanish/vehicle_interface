#!/usr/bin/env python3
"""
Autoware Vehicle Interface - Production Version
"""

import rclpy
from rclpy.node import Node
from autoware_control_msgs.msg import Control
from autoware_vehicle_msgs.msg import VelocityReport, ControlModeReport
import serial
import threading
import time
from datetime import datetime
import os

class VehicleLogger:
    """Thread-safe logger"""
    
    def __init__(self, log_dir="~/autoware_logs"):
        self.log_dir = os.path.expanduser(log_dir)
        os.makedirs(self.log_dir, exist_ok=True)
        
        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        self.log_file = os.path.join(self.log_dir, f"vehicle_interface_{timestamp}.log")
        self.lock = threading.Lock()
        
        with open(self.log_file, 'w') as f:
            f.write(f"=== Autoware Vehicle Interface Log - {datetime.now()} ===\n\n")
        
        print(f"[LOG] File: {self.log_file}")
    
    def log(self, level, category, message):
        timestamp = datetime.now().strftime("%H:%M:%S.%f")[:-3]
        log_line = f"[{timestamp}] [{level:5s}] [{category:12s}] {message}"
        
        with self.lock:
            with open(self.log_file, 'a') as f:
                f.write(log_line + "\n")
            
            if level in ['ERROR', 'WARN'] or category in ['CMD_TX', 'STM32_RX', 'STATS']:
                print(log_line)
    
    def info(self, category, message):
        self.log('INFO', category, message)
    
    def warn(self, category, message):
        self.log('WARN', category, message)
    
    def error(self, category, message):
        self.log('ERROR', category, message)


class SerialManager:
    """Manages serial communication with STM32"""
    
    def __init__(self, port, baudrate, logger):
        self.port = port
        self.baudrate = baudrate
        self.logger = logger
        self.serial = None
        self.running = False
        self.read_thread = None
        self.rx_callback = None
        
        self.tx_count = 0
        self.rx_count = 0
        self.error_count = 0
    
    def connect(self):
        try:
            self.serial = serial.Serial(
                port=self.port,
                baudrate=self.baudrate,
                timeout=0.1,
                write_timeout=1.0
            )
            
            self.serial.setDTR(False)
            self.serial.setRTS(False)
            time.sleep(0.1)
            
            self.serial.reset_input_buffer()
            self.serial.reset_output_buffer()
            
            self.logger.info('SERIAL', f'Connected to {self.port} @ {self.baudrate}')
            
            # Single reset on startup only
            self.serial.write(b"reset\n")
            time.sleep(1.0)
            self.serial.reset_input_buffer()
            
            self.logger.info('RESET', 'Initial reset on startup')
            
            return True
        except Exception as e:
            self.logger.error('SERIAL', f'Connection failed: {e}')
            return False
    
    def start_reading(self):
        self.running = True
        self.read_thread = threading.Thread(target=self._read_loop, daemon=True)
        self.read_thread.start()
        self.logger.info('SERIAL', 'Read thread started')
    
    def _read_loop(self):
        while self.running:
            try:
                if self.serial and self.serial.in_waiting:
                    line = self.serial.readline().decode('utf-8', errors='ignore').strip()
                    if line:
                        self.rx_count += 1
                        self.logger.info('STM32_RX', line)
                        if self.rx_callback:
                            self.rx_callback(line)
            except Exception as e:
                self.error_count += 1
                self.logger.error('SERIAL', f'Read error: {e}')
                time.sleep(0.1)
            
            time.sleep(0.001)
    
    def send(self, command):
        try:
            if self.serial and self.serial.is_open:
                time.sleep(0.050)  # Increase to 50ms between commands
                self.serial.write(f"{command}\n".encode('utf-8'))
                self.serial.flush()
                self.tx_count += 1
                self.logger.info('CMD_TX', command)
                return True
            else:
                self.logger.error('CMD_TX', 'Serial not open')
                return False
        except Exception as e:
            self.error_count += 1
            self.logger.error('CMD_TX', f'Send failed: {e}')
            return False
    
    def get_stats(self):
        return {'tx': self.tx_count, 'rx': self.rx_count, 'errors': self.error_count}
    
    def close(self):
        self.running = False
        if self.read_thread:
            self.read_thread.join(timeout=1.0)
        if self.serial:
            self.serial.close()
        self.logger.info('SERIAL', 'Closed')


class CommandFilter:
    """Filter commands to reduce message rate"""
    
    def __init__(self, logger, min_delta=0.05, min_interval=0.3):
        self.logger = logger
        self.min_delta = min_delta
        self.min_interval = min_interval
        
        self.last_sent_value = None
        self.last_sent_time = 0
        
        self.rx_count = 0
        self.tx_count = 0
        self.filtered_count = 0
    
    def should_send(self, value):
        now = time.time()
        self.rx_count += 1
        
        if self.last_sent_value is None:
            self.last_sent_value = value
            self.last_sent_time = now
            self.tx_count += 1
            return True
        
        delta = abs(value - self.last_sent_value)
        time_diff = now - self.last_sent_time
        
        if delta >= self.min_delta or time_diff >= self.min_interval:
            self.last_sent_value = value
            self.last_sent_time = now
            self.tx_count += 1
            return True
        else:
            self.filtered_count += 1
            return False
    
    def get_stats(self):
        return {
            'rx': self.rx_count,
            'tx': self.tx_count,
            'filtered': self.filtered_count,
            'rate': (self.tx_count / self.rx_count * 100) if self.rx_count > 0 else 0
        }


class VehicleState:
    """Track vehicle state from STM32"""
    
    def __init__(self, logger):
        self.logger = logger
        self.lock = threading.Lock()
        
        self.velocity = 0.0
        self.system_state = "UNKNOWN"
        self.last_update = 0
        self.update_count = 0
    
    def parse_status(self, line):
        try:
            with self.lock:
                if ' S:' in line:
                    parts = line.split(' S:')[1].split('/')
                    if len(parts) >= 1:
                        velocity = float(parts[0])
                        self.velocity = velocity
                        self.last_update = time.time()
                        self.update_count += 1
        except Exception as e:
            self.logger.warn('STATE', f'Parse failed: {e}')
    
    def get_velocity(self):
        with self.lock:
            return self.velocity


class AutowareVehicleInterface(Node):
    """Main ROS2 node"""
    
    def __init__(self):
        super().__init__('autoware_vehicle_interface')
        
        print("\n" + "="*70)
        print("  Autoware Vehicle Interface - Production")
        print("="*70)
        
        self.declare_parameter('serial_port', '/dev/ttyACM0')
        self.declare_parameter('baud_rate', 115200)
        self.declare_parameter('filter_delta', 0.05)
        self.declare_parameter('filter_interval', 0.3)
        
        self.serial_port = self.get_parameter('serial_port').value
        self.baud_rate = self.get_parameter('baud_rate').value
        
        print(f"\n[CONFIG]")
        print(f"  Port: {self.serial_port}")
        print(f"  Baud: {self.baud_rate}")
        
        self.logger = VehicleLogger()
        self.logger.info('INIT', f'Node started')
        
        self.command_filter = CommandFilter(
            self.logger,
            min_delta=self.get_parameter('filter_delta').value,
            min_interval=self.get_parameter('filter_interval').value
        )
        
        self.vehicle_state = VehicleState(self.logger)
        
        self.serial_mgr = SerialManager(self.serial_port, self.baud_rate, self.logger)
        self.serial_mgr.rx_callback = self._on_serial_rx
        
        if not self.serial_mgr.connect():
            self.logger.error('INIT', 'Failed to connect to STM32')
            raise RuntimeError(f"Cannot connect to {self.serial_port}")
        
        self.serial_mgr.start_reading()
        print("[INIT] STM32 connected\n")
        
        self.control_sub = self.create_subscription(
            Control,
            '/control/command/control_cmd',
            self._control_callback,
            10
        )
        
        self.velocity_pub = self.create_publisher(
            VelocityReport,
            '/vehicle/status/velocity_status',
            10
        )
        
        self.control_mode_pub = self.create_publisher(
            ControlModeReport,
            '/vehicle/status/control_mode',
            10
        )
        
        self.velocity_timer = self.create_timer(0.02, self._publish_velocity)
        self.control_mode_timer = self.create_timer(0.1, self._publish_control_mode)
        self.stats_timer = self.create_timer(10.0, self._log_stats)
        
        print("[INIT] ROS2 topics ready")
        print("  Sub: /control/command/control_cmd")
        print("  Pub: /vehicle/status/velocity_status")
        print("  Pub: /vehicle/status/control_mode")
        print("\n" + "="*70)
        print("  READY - Waiting for Autoware commands")
        print("="*70 + "\n")
        
        self.start_time = time.time()
        self.logger.info('INIT', 'Initialization complete')
    
    def _control_callback(self, msg):
        target_velocity = msg.longitudinal.velocity
        
        self.logger.info('CMD_RX', f'Autoware: {target_velocity:.3f} m/s')
        
        if self.command_filter.should_send(target_velocity):
            command = f"t {target_velocity:.2f}"
            self.serial_mgr.send(command)
    
    def _on_serial_rx(self, line):
        self.vehicle_state.parse_status(line)
    
    def _publish_velocity(self):
        msg = VelocityReport()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.longitudinal_velocity = self.vehicle_state.get_velocity()
        msg.lateral_velocity = 0.0
        msg.heading_rate = 0.0
        
        self.velocity_pub.publish(msg)
    
    def _publish_control_mode(self):
        msg = ControlModeReport()
        msg.stamp = self.get_clock().now().to_msg()
        msg.mode = 1  # AUTONOMOUS
        
        self.control_mode_pub.publish(msg)
    
    def _log_stats(self):
        uptime = time.time() - self.start_time
        
        filter_stats = self.command_filter.get_stats()
        serial_stats = self.serial_mgr.get_stats()
        
        stats_msg = (
            f"Uptime: {uptime:.1f}s | "
            f"Filter: RX={filter_stats['rx']} TX={filter_stats['tx']} "
            f"({filter_stats['rate']:.1f}%) | "
            f"Serial: TX={serial_stats['tx']} RX={serial_stats['rx']} "
            f"ERR={serial_stats['errors']}"
        )
        
        self.logger.info('STATS', stats_msg)
        
        vel = self.vehicle_state.get_velocity()
        self.logger.info('STATS', f'Current velocity: {vel:.3f} m/s')
    
    def shutdown(self):
        self.logger.info('SHUTDOWN', 'Starting shutdown')
        self._log_stats()
        self.serial_mgr.close()
        self.logger.info('SHUTDOWN', 'Complete')


def main(args=None):
    rclpy.init(args=args)
    
    node = None
    try:
        node = AutowareVehicleInterface()
        rclpy.spin(node)
    except KeyboardInterrupt:
        print("\n[SHUTDOWN] Ctrl+C received")
    except Exception as e:
        print(f"\n[ERROR] {e}")
        import traceback
        traceback.print_exc()
    finally:
        if node:
            node.shutdown()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        print("[SHUTDOWN] Done\n")


if __name__ == '__main__':
    main()
