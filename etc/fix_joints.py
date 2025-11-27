#!/usr/bin/env python3
# -*- coding: utf-8 -*-

from dynamixel_sdk import *
import time
import sys
import signal

# -------------------------------------------------------------
# Settings
# -------------------------------------------------------------
MOTOR_IDS    = [2, 1, 0]
MOTOR_ANGLES = [0, 150, 0]   # degrees

BAUDRATE     = 57600
DEVICENAME   = "/dev/ttyUSB0"
PROTOCOL_VERSION = 2.0

ADDR_TORQUE_ENABLE          = 64
ADDR_GOAL_POSITION          = 116
ADDR_PRESENT_POSITION       = 132
ADDR_HARDWARE_ERROR_STATUS  = 70

TORQUE_ENABLE               = 1
TORQUE_DISABLE              = 0

# -------------------------------------------------------------
# Helpers
# -------------------------------------------------------------
def deg_to_ticks(angle_deg):
    """Convert degrees to ticks (0 deg = 2048)."""
    return max(0, min(4095, int(round(2048 + angle_deg * 4096.0 / 360.0))))

def ticks_to_deg(pos):
    return (pos - 2048) * 360.0 / 4096.0

def decode_hw_error(bits: int) -> str:
    msgs = []
    if bits & 0x01:
        msgs.append("Input Voltage Error")
    if bits & 0x04:
        msgs.append("Overheating Error")
    if bits & 0x08:
        msgs.append("Motor Encoder Error")
    if bits & 0x10:
        msgs.append("Electrical Shock / Power Error")
    if bits & 0x20:
        msgs.append("Overload Error")
    return ", ".join(msgs) if msgs else "None"

# Convert all goal angles → ticks
GOAL_POSITIONS = {
    dxl_id: deg_to_ticks(angle)
    for dxl_id, angle in zip(MOTOR_IDS, MOTOR_ANGLES)
}

# -------------------------------------------------------------
# Open Port
# -------------------------------------------------------------
port = PortHandler(DEVICENAME)
packet = PacketHandler(PROTOCOL_VERSION)

print(f"Opening {DEVICENAME}...")
if not port.openPort():
    print("❌ Could not open port")
    sys.exit(1)
print("✅ Port opened")

if not port.setBaudRate(BAUDRATE):
    print("❌ Could not set baudrate")
    port.closePort()
    sys.exit(1)
print(f"✅ Baudrate = {BAUDRATE}")

# -------------------------------------------------------------
# Enable torque on all motors
# -------------------------------------------------------------
for dxl_id in MOTOR_IDS:
    dxl_comm_result, dxl_error = packet.write1ByteTxRx(
        port, dxl_id, ADDR_TORQUE_ENABLE, TORQUE_ENABLE
    )
    if dxl_comm_result != COMM_SUCCESS:
        print(f"❌ Torque enable failed for ID {dxl_id}:",
              packet.getTxRxResult(dxl_comm_result))
    elif dxl_error != 0:
        print(f"❌ Torque enable error for ID {dxl_id}:",
              packet.getRxPacketError(dxl_error))
    else:
        print(f"✅ Torque ON → ID {dxl_id}")

# -------------------------------------------------------------
# Send goal position ONCE
# -------------------------------------------------------------
print("\nSending goal positions:")
for dxl_id in MOTOR_IDS:
    goal = GOAL_POSITIONS[dxl_id]
    angle = MOTOR_ANGLES[MOTOR_IDS.index(dxl_id)]
    print(f"  ID {dxl_id}: {angle} deg → {goal} ticks")

    dxl_comm_result, dxl_error = packet.write4ByteTxRx(
        port, dxl_id, ADDR_GOAL_POSITION, goal
    )
    if dxl_comm_result != COMM_SUCCESS:
        print(f"❌ Goal write failed for ID {dxl_id}:",
              packet.getTxRxResult(dxl_comm_result))
    elif dxl_error != 0:
        print(f"❌ Goal write error for ID {dxl_id}:",
              packet.getRxPacketError(dxl_error))

print("\nNow holding positions (internally). Reading feedback...")

# -------------------------------------------------------------
# Clean exit handler
# -------------------------------------------------------------
def handle_exit(sig, frame):
    print("\nStopping… disabling torque…")
    for dxl_id in MOTOR_IDS:
        dxl_comm_result, dxl_error = packet.write1ByteTxRx(
            port, dxl_id, ADDR_TORQUE_ENABLE, TORQUE_DISABLE
        )
        if dxl_comm_result != COMM_SUCCESS:
            print(f"❌ Torque disable failed for ID {dxl_id}:",
                  packet.getTxRxResult(dxl_comm_result))
        elif dxl_error != 0:
            print(f"❌ Torque disable error for ID {dxl_id}:",
                  packet.getRxPacketError(dxl_error))
        else:
            print(f"✅ Torque OFF → ID {dxl_id}")

    port.closePort()
    print("Port closed. Bye.")
    sys.exit(0)

signal.signal(signal.SIGINT, handle_exit)

# -------------------------------------------------------------
# Monitor loop (read-only + hardware error check)
# -------------------------------------------------------------
print("Press CTRL+C to exit.\n")

while True:
    status = []
    for dxl_id in MOTOR_IDS:
        pos, dxl_comm_result, dxl_error = packet.read4ByteTxRx(
            port, dxl_id, ADDR_PRESENT_POSITION
        )

        if dxl_comm_result != COMM_SUCCESS:
            status.append(f"ID {dxl_id}: READ_ERR={packet.getTxRxResult(dxl_comm_result)}")
            continue

        if dxl_error != 0:
            # A status packet error flag is set → check hardware error status
            hw_bits, comm2, err2 = packet.read1ByteTxRx(
                port, dxl_id, ADDR_HARDWARE_ERROR_STATUS
            )
            if comm2 == COMM_SUCCESS and err2 == 0:
                status.append(
                    f"ID {dxl_id}: PKT_ERR={packet.getRxPacketError(dxl_error)} "
                    f"[HW={hw_bits} → {decode_hw_error(hw_bits)}]"
                )
            else:
                status.append(
                    f"ID {dxl_id}: PKT_ERR={packet.getRxPacketError(dxl_error)} "
                    f"[HW read fail]"
                )
            continue

        deg = ticks_to_deg(pos)
        status.append(f"ID {dxl_id}: {pos:4d} ticks ({deg:7.2f}°)")

    print(" | ".join(status))
    time.sleep(0.05)

#MEMO
#  sudo chmod 666 /dev/ttyUSB0
