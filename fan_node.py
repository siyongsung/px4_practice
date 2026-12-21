import rclpy
from rclpy.node import Node
from std_msgs.msg import Empty

import time
import threading
import windcontrol

FAN_POWER      = 40.0
DELAY_BEFORE   = 3.0
WIND_DURATION  = 20.0


class FanNode(Node):
    def __init__(self):
        super().__init__('fan_node')

        self.get_logger().info('WindShaper Connecting...')
        self.windshaper = windcontrol.WindShaper(verbose=False)
        self.windshaper.startServerLink()
        self.windshaper.requestToken()
        time.sleep(1)
        self.windshaper.startPSUs()
        time.sleep(2)
        self.get_logger().info(f'Fan Ready ({FAN_POWER}%). /wind_start Waiting for signal...')

        self.wind_running = False

        self.sub = self.create_subscription(
            Empty, '/wind_start', self.wind_start_callback, 10)

    def wind_start_callback(self, msg):
        if self.wind_running:
            self.get_logger().warn('Wind sequence already in progress - ignoring signal')
            return
        self.get_logger().info('/wind_start received! Starting wind sequence')
        self.wind_running = True
        t = threading.Thread(target=self.run_wind_sequence, daemon=True)
        t.start()

    def run_wind_sequence(self):
        try:
            self.get_logger().info(f'Fan ON in {DELAY_BEFORE} s...')
            time.sleep(DELAY_BEFORE)
            self.get_logger().info(f'Fan ON ({FAN_POWER}%)')
            self.windshaper.setFanPower(FAN_POWER)
            time.sleep(WIND_DURATION)
            self.windshaper.setFanPower(0)
            self.get_logger().info('Fan OFF (wind ended). Drone can return/land.')
        except Exception as e:
            self.get_logger().error(f'Error: {e} -> forcing fan OFF')
            try:
                self.windshaper.setFanPower(0)
            except:
                pass
        finally:
            self.wind_running = False

    def shutdown_fans(self):
        self.get_logger().info('Node shutting down - cleaning up fans...')
        try:
            self.windshaper.setFanPower(0)
            self.windshaper.turnOffModules()
            self.windshaper.releaseToken()
            self.windshaper.stopServerLink()
            self.get_logger().info('Fan cleanup complete.')
        except Exception as e:
            self.get_logger().error(f'Error during fan cleanup: {e}')


def main():
    rclpy.init()
    node = FanNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        print("\n[fan_node] Interrupted")
    finally:
        node.shutdown_fans()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
