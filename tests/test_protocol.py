import struct

from ftrobotx import protocol as P


def test_connect_frame_matches_ftmsclib_layout():
    # Petición de conexión tal como la arma ftMscLib: origen 2, destino 1, ticket 1, sesión 0
    raw = P.encode_frame(P.CMD_CONNECT, tid=1, sid=0)
    assert raw[:2] == b"\x02\x55"
    assert raw[2:4] == b"\x00\x14"                      # longitud 20, big-endian
    assert raw[4:8] == b"\x02\x00\x00\x00"              # origen
    assert raw[8:12] == b"\x01\x00\x00\x00"             # destino
    assert raw[12:14] == b"\x01\x00"                    # ticket
    assert raw[14:16] == b"\x00\x00"                    # sesión
    assert raw[16:20] == b"\x01\x00\x00\x00"            # comando
    assert raw[20:24] == b"\x00\x00\x00\x00"            # bloques
    # suma: 0x14 + 0x02 + 0x01 + 0x01 + 0x01 = 0x19 -> complemento a dos 0xFFE7
    assert raw[24:26] == b"\xff\xe7"
    assert raw[26] == P.ETX
    assert len(raw) == 27


def test_struct_sizes():
    assert P.OUTPUT_LEN == 44
    assert P.INPUT_LEN == 48
    assert P.CONFIG_LEN == 48
    assert len(P.Info().pack()) == 64
    assert len(P.State().pack()) == P.STATE_LEN == 24


def test_roundtrip_and_split_feed():
    frames = [P.encode_frame(P.CMD_IO, 5, 7, 1, P.ta_block(0, P.Output().pack())),
              P.encode_frame(P.CMD_STATE, 6, 7, 1, struct.pack("<I", 0))]
    stream = b"ROBO TX-123/USB>" + frames[0] + b"\x02\x02garbage" + frames[1]
    parser = P.FrameParser()
    got = []
    for i in range(0, len(stream), 3):             # entregar de a 3 bytes
        got.extend(parser.feed(stream[i:i + 3]))
    assert [(f.cmd, f.tid, f.sid, f.items) for f in got] == [(2, 5, 7, 1), (7, 6, 7, 1)]
    assert len(got[0].payload) == 48


def test_corrupted_frame_is_dropped_and_parser_resyncs():
    good = P.encode_frame(P.CMD_INFO, 9, 1, 1, struct.pack("<I", 0))
    bad = bytearray(good)
    bad[-2] ^= 0x55                                    # suma de control rota
    parser = P.FrameParser()
    got = list(parser.feed(bytes(bad) + good))
    assert len(got) == 1 and got[0].tid == 9
    assert parser.bad_frames >= 1


def test_output_pack_clamps_and_roundtrips():
    o = P.Output()
    o.duty = [600, -700, 1, 2, 3, 4, 5, 6]
    o.distance[2] = 70000
    o.master[1] = 1
    back = P.Output.unpack(o.pack())
    assert back.duty[:2] == [512, -512]
    assert back.distance[2] == 70000 & 0xFFFF
    assert back.master == [0, 1, 0, 0]


def test_config_compact_encoding():
    c = P.Config()
    c.motor = [True, False, True, False]
    c.uni = [P.UNI_SWITCH, P.UNI_VOLTAGE, P.UNI_RESISTANCE, P.UNI_ULTRASONIC,
             P.UNI_VOLTAGE_DIGITAL, 0x81, 0x81, 0x81]
    c.cnt = [1, 0, 0, 1]
    raw = c.pack()
    assert raw[:4] == b"\x01\x00\x01\x00"
    assert raw[4:12] == bytes([0x81, 0x00, 0x01, 0x03, 0x80, 0x81, 0x81, 0x81])
    assert raw[12:16] == b"\x01\x00\x00\x01"
    assert raw[16:] == bytes(32)
    assert P.Config.unpack(raw) == c


def test_input_roundtrip():
    i = P.Input(uni=[1, 2, 3, 4, 5, 6, 7, -8], cnt_in=[1, 0, 1, 0], counter=[10, 20, 30, 32767],
                button_left=5, button_right=6, cnt_reset_done=[1, 2, 3, 4],
                motor_ex_done=[9, 8, 7, 65535])
    assert P.Input.unpack(i.pack()) == i


def test_info_roundtrip():
    info = P.Info("ROBO TX-123", "00:13:7B:00:00:01", 1, 2, 3, P.Version(67, 0, 0, 0),
                  P.Version(0, 6, 1, 30), P.Version(1, 1, 1, 8))
    back = P.Info.unpack(info.pack())
    assert back.device_name == "ROBO TX-123"
    assert back.firmware_str == "V 1.30"
    assert back.hardware_str == "C"
    assert back.ta_version_str == "V 1.08"


def test_i2c_payload_layout():
    raw = P.i2c_payload(0x20, 0x25, 0xBEEF, 0x12345678)
    assert raw == bytes([0x20, 0x25, 0xEF, 0xBE, 0x78, 0x56, 0x34, 0x12])
