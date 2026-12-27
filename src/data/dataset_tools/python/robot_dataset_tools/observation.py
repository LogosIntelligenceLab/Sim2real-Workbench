"""Lightweight live diagnostics, independent of the full rosbag writer/readback."""
import struct
from types import SimpleNamespace


_LOWSTATE_FIELDS = {
    'version': 'uint32[2]', 'mode_pr': 'uint8', 'mode_machine': 'uint8',
    'tick': 'uint32', 'imu_state': 'unitree_hg/IMUState',
    'motor_state': 'unitree_hg/MotorState[35]', 'wireless_remote': 'uint8[40]',
    'reserve': 'uint32[4]', 'crc': 'uint32',
}


_LOWCMD_FIELDS = {
    'mode_pr': 'uint8', 'mode_machine': 'uint8',
    'motor_cmd': 'unitree_hg/MotorCmd[35]', 'reserve': 'uint32[4]', 'crc': 'uint32',
}

def observation_decoder(topic, message_type):
    """Decode diagnostic fields without allocating unused motor structures.

    StreamStats currently uses only tick from this LowState schema and reports
    its tracking validity as unknown. This view must never be used for control,
    bag writing, or full-message validation. Other schemas/encodings fall back
    to the normal ROS decoder, including unexpectedly sized packets.
    """
    from rclpy.serialization import deserialize_message, serialize_message

    def full(raw):
        return deserialize_message(raw, message_type)

    if (topic == '/lowcmd'
            and message_type.__module__ == 'unitree_hg.msg._low_cmd'
            and list(message_type.get_fields_and_field_types().items()) == list(_LOWCMD_FIELDS.items())):
        expected_size = len(serialize_message(message_type()))
        def lowcmd(raw):
            # LowCmd has no header, sequence, tracking flag or other fields used
            # by observe_message. Preserve unknown validity without constructing
            # 35 motor objects. This never changes the independent bag payload.
            if len(raw) == expected_size and raw[:4] in (b'\x00\x01\x00\x00', b'\x00\x00\x00\x00'):
                return SimpleNamespace()
            return full(raw)
        return lowcmd

    if (topic != '/lowstate'
            or message_type.__module__ != 'unitree_hg.msg._low_state'
            or list(message_type.get_fields_and_field_types().items()) != list(_LOWSTATE_FIELDS.items())):
        return full
    # Derive the fixed size from this installation, including nested schemas.
    expected_size = len(serialize_message(message_type()))
    little, big = struct.Struct('<I'), struct.Struct('>I')

    def lowstate(raw):
        # CDR1 encapsulation (4), version (8), modes (2), alignment (2), tick.
        if len(raw) == expected_size:
            if raw[:4] == b'\x00\x01\x00\x00':
                return SimpleNamespace(tick=little.unpack_from(raw, 16)[0])
            if raw[:4] == b'\x00\x00\x00\x00':
                return SimpleNamespace(tick=big.unpack_from(raw, 16)[0])
        return full(raw)

    return lowstate
