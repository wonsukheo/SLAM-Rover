#!/usr/bin/env python3

# OBJECTIVE: Because it runs as its own ROS 2 node and OS process, 
# Linux can schedule it on a separate CPU core 
# so it will never block 20 Hz motor and odometry loop

# --- ROS 2 Core & Message Imports ---
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
# --- System & Telemetry Utilities ---
import subprocess
import json
import psutil
import os
import time

class SystemMonitorNode(Node):
    def __init__(self):
        super().__init__('system_monitor_node')

        # [ADDED] Optional toggle to skip heavy per-process CPU/IO scanning
        self.declare_parameter('enable_process_scan', False)
        self.enable_process_scan = self.get_parameter('enable_process_scan').value

        # Publish to the exact same topic the Web GUI already subscribes to
        self.stats_pub = self.create_publisher(String, '/rover/system_stats', 10)
        self.create_timer(5.0, self.publish_system_stats)

        self.get_logger().info(
            f"SystemMonitorNode started (process scan: {self.enable_process_scan})"
        )

    def _get_wifi_status(self) -> str:
        """Reads Wi-Fi signal strength (dBm and %) from /proc/net/wireless."""
        try:
            with open('/proc/net/wireless', 'r') as f:
                lines = f.readlines()
            for line in lines[2:]:
                parts = line.strip().split()
                if len(parts) >= 4:
                    link = float(parts[2].rstrip('.'))
                    level = int(float(parts[3].rstrip('.')))
                    pct = max(0, min(100, int(round((link / 70.0) * 100))))
                    return f"{level}dBm ({pct}%)"
        except Exception:
            pass
        return "N/A"

    def _get_power_status(self):
        """Checks Raspberry Pi firmware throttle flags for undervoltage or thermal throttling."""
        raw_val = None
        sysfs_path = '/sys/devices/platform/soc/soc:firmware/get_throttled'
        try:
            if os.path.exists(sysfs_path):
                with open(sysfs_path, 'r') as f:
                    raw_val = int(f.read().strip(), 16)
            else:
                out = subprocess.check_output(['vcgencmd', 'get_throttled'], timeout=0.2).decode('utf-8')
                if '=' in out:
                    raw_val = int(out.strip().split('=')[1], 16)
        except Exception:
            return "N/A", "ok"

        if raw_val is None:
            return "N/A", "ok"
        if raw_val & 0x1:
            return "LOW VOLT", "crit"
        if raw_val & 0x4:
            return "THROTTLED", "crit"
        if raw_val & 0x2:
            return "FREQ CAP", "warn"
        if raw_val & 0x8:
            return "TEMP LIM", "warn"
        if raw_val & 0xF0000:
            return "OK (Past Dip)", "warn"
        return "OK", "ok"

    def publish_system_stats(self):
        """Collects Pi health metrics every 5s and publishes them as JSON for the Web GUI."""
        # 1. Per-Core CPU & System Memory
        cpu_cores = psutil.cpu_percent(interval=None, percpu=True)
        cpu_avg = round(sum(cpu_cores) / len(cpu_cores), 1) if cpu_cores else 0.0
        vm = psutil.virtual_memory()

        # 2. SoC Temperature
        try:
            with open('/sys/class/thermal/thermal_zone0/temp', 'r') as f:
                temp_c = round(float(f.read().strip()) / 1000.0, 1)
        except Exception:
            temp_c = 0.0

        # 3. Wi-Fi, Power Throttle Status & Uptime
        wifi_str = self._get_wifi_status()
        power_str, power_state = self._get_power_status()
        uptime_sec = int(time.time() - psutil.boot_time())
        hrs, rem = divmod(uptime_sec, 3600)
        mins, secs = divmod(rem, 60)
        uptime_str = f"{hrs:02d}:{mins:02d}:{secs:02d}"

        # 4. Optional Process & Disk I/O Listing (Top 8)
        proc_list = []
        clean_procs = []
        clean_io = []

        if self.enable_process_scan:
            try:
                for p in psutil.process_iter(['pid', 'username', 'cpu_percent', 'memory_percent', 'name', 'io_counters']):
                    proc_list.append(p.info)
            except Exception:
                pass

            num_cores = len(cpu_cores) if cpu_cores else 1
            top_procs = sorted(proc_list, key=lambda x: x.get('cpu_percent') or 0.0, reverse=True)[:8]
            clean_procs = [
                {
                    'pid': p.get('pid', 0),
                    'user': (p.get('username') or 'root')[:8],
                    'cpu': round((p.get('cpu_percent') or 0.0) / num_cores, 1),
                    'mem': round(p.get('memory_percent') or 0.0, 1),
                    'cmd': (p.get('name') or 'unknown')[:20],
                }
                for p in top_procs
            ]

            top_io = []
            for p in proc_list:
                io = p.get('io_counters')
                if io:
                    top_io.append({
                        'pid': p.get('pid', 0),
                        'user': (p.get('username') or 'root')[:8],
                        'read_mb': round(io.read_bytes / (1024 * 1024), 1),
                        'write_mb': round(io.write_bytes / (1024 * 1024), 1),
                        'cmd': (p.get('name') or 'unknown')[:20],
                    })
            clean_io = sorted(top_io, key=lambda x: (x['read_mb'] + x['write_mb']), reverse=True)[:8]

        payload = {
            'cpu_avg': cpu_avg,
            'cores': cpu_cores,
            'mem_used': round(vm.used / (1024 * 1024)),
            'mem_total': round(vm.total / (1024 * 1024)),
            'mem_percent': vm.percent,
            'temp': temp_c,
            'wifi': wifi_str,
            'power': power_str,
            'power_state': power_state,
            'uptime': uptime_str,
            'tasks': len(proc_list) if self.enable_process_scan else len(psutil.pids()),
            'procs': clean_procs,
            'io_procs': clean_io,
        }

        msg = String()
        msg.data = json.dumps(payload)
        self.stats_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = SystemMonitorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()