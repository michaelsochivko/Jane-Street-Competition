"""Bus-functional models of the devices and hosts the chip talks to.

Each model works on pins of the testbench in tb.v through `Board`, so the
same models serve the RTL and the gate-level simulations.
"""
from .board import Board, Wire, delay, now_ns
from .uart import UartSink, UartSource
from .spi import SpiController, SpiTarget
from .i2c import I2cController, I2cTarget
from .usb import UsbLine
from .can import CanBus, CanNode
from .eth import ManchesterSink, ManchesterSource
from .debug import JtagTap, SwdTarget
from .misc import OneWireDevice, Ps2Device, Ws2812Sink
