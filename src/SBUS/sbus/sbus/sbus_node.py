import os
os.environ['RCUTILS_CONSOLE_OUTPUT_FORMAT'] = '[{severity}]: {message}'

import rclpy
from rclpy.node import Node
from sbus_interfaces.msg import SbusSignal

import asyncio
import threading

from .sbus_receiver import SBUSReceiver

class SbusNode(Node):
  def __init__(self):
    super().__init__('sbus_node')

    self.channel_publisher_ = self.create_publisher(SbusSignal, '/sbus_signal', 1)

    self.loop = asyncio.new_event_loop()
    self.thread = threading.Thread(target=self.loop.run_forever, daemon=True)
    self.thread.start()

    asyncio.run_coroutine_threadsafe(self.sbus_loop(), self.loop)

  async def sbus_loop(self):

    port_name = "/dev/ttyUSB0"
    
    try:
      sbus = await SBUSReceiver.create(port_name)
      self.get_logger().info(f"SBUS connected: {port_name}")
    except Exception:
      self.get_logger().error(f"Failed to open SBUS port: {port_name}")
      return

    while rclpy.ok():
      frame = await sbus.get_frame()
      channels = frame.get_rx_channels()
      failsafe_status = frame.get_failsafe_status()

      msg = SbusSignal()
      msg.ch = channels
      msg.sbus_signal = failsafe_status

      self.channel_publisher_.publish(msg)

def main(args=None):
  rclpy.init(args=args)
  node = SbusNode()
  try:
    rclpy.spin(node)
  except KeyboardInterrupt:
    pass
  finally:
    node.destroy_node()
    if rclpy.ok():
      rclpy.shutdown()
    node.loop.call_soon_threadsafe(node.loop.stop)
    node.thread.join()
