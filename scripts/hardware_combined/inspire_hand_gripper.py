import serial
import time
from typing import List, Tuple

class InspireHandController:
    """
    Driver for the Inspire RH56 series dexterous hand over RS485/USB.
    """

    def __init__(self, port: str = '/dev/ttyUSB0', baudrate: int = 115200, hand_id: int = 0x01):
        """
        Initialize serial connection and hand ID.
        """
        self.hand_id = hand_id
        self.ser = serial.Serial(
            port=port,
            baudrate=baudrate,
            bytesize=serial.EIGHTBITS,
            parity=serial.PARITY_NONE,
            stopbits=serial.STOPBITS_ONE,
            timeout=2,
        )
        print(f"Serial connection opened on {port} at {baudrate} baud (HAND_ID={hand_id})")

    def _split_to_bytes(self, value: int) -> List[int]:
        """
        Convert a signed integer (-1 or 0–1000) to two bytes.
        -1 -> [0xFF, 0xFF], otherwise little-endian [low, high].
        """
        if value == -1:
            return [0xFF, 0xFF]
        low = value & 0xFF
        high = (value >> 8) & 0xFF
        return [low, high]

    def _int_to_byte(self, val: int) -> bytes:
        """Convert a single 0–255 integer to a one-byte bytes object."""
        return bytes([val & 0xFF])

    def _calculate_checksum(self, packet: List[int], length: int) -> int:
        """Checksum is the low byte of the sum of packet[2:length]."""
        return sum(packet[2:length]) & 0xFF

    def clear_error(self) -> None:
        """Write 1 to the CLEAR_ERROR register (0x03EC) to clear faults."""
        packet = [0xEB, 0x90, self.hand_id, 0x01, 0x15]
        packet.append(self._calculate_checksum(packet, len(packet)))
        self.ser.write(b''.join(self._int_to_byte(b) for b in packet))
        print("Sent CLEAR_ERROR:", ' '.join(f"{b:02X}" for b in packet))
        time.sleep(0.2)
        resp = self.ser.read(9)
        if resp:
            print("Response:", ' '.join(f"{b:02X}" for b in resp))
        else:
            print("No response to CLEAR_ERROR")

    def set_angles(self, angles: Tuple[int, int, int, int, int, int]) -> None:
        """
        Send six angle setpoints (in range -1 or 0–1000).
        -1 means “do not move” (encoded as 0xFF,0xFF).
        """
        if len(angles) != 6:
            raise ValueError("Must provide exactly 6 angles")
        if any(a < -1 or a > 1000 for a in angles):
            raise ValueError("Angles must be -1 or in range 0–1000")

        data_length = 0x0F
        packet = [0] * (data_length + 5)
        packet[0:4] = [0xEB, 0x90, self.hand_id, data_length]
        packet[4:7] = [0x12, 0xCE, 0x05]  # Write to ANGLE_SET (0x05CE)

        idx = 7
        for angle in angles:
            low, high = self._split_to_bytes(angle)
            packet[idx] = low
            packet[idx + 1] = high
            idx += 2

        packet[19] = self._calculate_checksum(packet, data_length + 4)
        self.ser.write(b''.join(self._int_to_byte(b) for b in packet))

        print("Sent SET_ANGLE:", ' '.join(f"{b:02X}" for b in packet))
        time.sleep(0.2)
        resp = self.ser.read(9)
        if resp:
            print("Response:", ' '.join(f"{b:02X}" for b in resp))
        else:
            print("No response to SET_ANGLE")

    def open_fully(self) -> None:
        """Convenience: send the “fully open” command (all joints to 1000)."""
        fully_open_angles = (1000, 1000, 1000, 1000, 1000, 1000)
        self.set_angles(fully_open_angles)

    def open_fully2(self) -> None:
        """Convenience: send the “fully open” command (all joints to 1000)."""
        fully_open_angles = (1000, 1000, 1000, 1000, 1000, 0)
        self.set_angles(fully_open_angles)    

    def run_sequence(self, actions: List[Tuple[int, int, int, int, int, int]]) -> None:
        """
        Run a list of angle commands in sequence, with no built-in delay.
        """
        for seq in actions:
            self.set_angles(seq)

    def grab_box(self, delay: float = 0.1) -> None:
        """
        A two-step closing motion:
          1) (-1, -1, -1, -1, -1, 0)
          2) (-1, -1, -1, -1, 300, -1)
        with a short delay between steps.
        """
        step1 = (-1, -1, -1, -1, -1, 0)
        step2 = (985, 995, 995, 985, 300, -1)
        #step2 = (-1, -1, -1, -1, 300, -1)
        self.set_angles(step1)
        time.sleep(delay)
        self.set_angles(step2)

    def grab_slab(self, delay: float = 0.1) -> None:
        """
        A two-step closing motion:
          1) (-1, -1, -1, -1, -1, 0)
          2) (-1, -1, -1, -1, 300, -1)
        with a short delay between steps.
        """
        step1 = (-1, -1, -1, -1, -1, 0)
        step2 = (985, 985, 985, 985, 0, -1)
        #step2 = (-1, -1, -1, -1, 300, -1)
        self.set_angles(step1)
        time.sleep(delay)
        self.set_angles(step2)

    def grab_magazine(self, delay: float = 0.1) -> None:
        """
        A two-step closing motion:
          1) (-1, -1, -1, -1, -1, 0)
          2) (-1, -1, -1, -1, 300, -1)
        with a short delay between steps.
        """
        step1 = (-1, -1, -1, -1, -1, 0)
        step2 = (985, 985, 985, 985, 0, -1)
        #step2 = (-1, -1, -1, -1, 300, -1)
        self.set_angles(step1)
        time.sleep(delay)
        self.set_angles(step2)
    

    def peace(self, delay: float = 0.1) -> None:
        """
        A two-step closing motion:
          1) (-1, -1, -1, -1, -1, 0)
          2) (-1, -1, -1, -1, 300, -1)
        with a short delay between steps.
        """
        step1 = (1000, 1000, 1000, 1000, 1000, 1000)
        step2 = (0, 0, -1, -1, 0, 0)
        #step2 = (-1, -1, -1, -1, 300, -1)
        self.set_angles(step1)
        time.sleep(delay)
        self.set_angles(step2)
    
    def grab_bottle(self, delay: float = 0.1) -> None:
        """
        A two-step closing motion:
          1) (-1, -1, -1, -1, -1, 0)
          2) (-1, -1, -1, -1, 300, -1)
        with a short delay between steps.
        """
        step1 = (1000, 1000, 1000, 1000, 1000, 0)
        step2 = (560, 560, 560, 560, 900, -1)
        #step2 = (-1, -1, -1, -1, 300, -1)
        self.set_angles(step1)
        time.sleep(delay)
        self.set_angles(step2)
    
    def pinch(self, delay: float = 0.1) -> None:
        """
        A two-step closing motion:
          1) (-1, -1, -1, -1, -1, 0)
          2) (-1, -1, -1, -1, 300, -1)
        with a short delay between steps.
        """
        step1 = (0, 0, 0, 700, 400, 0)
        step2 = (570, 570, 570, 570, 900, -1)
        #step2 = (-1, -1, -1, -1, 300, -1)
        self.set_angles(step1)
        # time.sleep(delay)
        # self.set_angles(step2)


if __name__ == "__main__":
    hand = InspireHandController('/dev/ttyUSB0', baudrate=115200, hand_id=0x01)
    hand.clear_error()
    time.sleep(0.5)

    # Fully open
    #hand.open_fully()
    #time.sleep(3)

    # # Grab a box sequence
    #hand.peace(delay=0.5)
    #hand.pinch(delay=0.1)
    #hand.grab_bottle(delay=0.3)
    #time.sleep(5)

    hand.open_fully()
    # #time.sleep(3)
