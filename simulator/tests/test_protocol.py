"""El lado Python del protocolo debe coincidir byte a byte con el firmware."""
import struct

from sim import fc_config
from sim import hil_proto as hp
from sim.sensors import Esc, ImuModel, decode_burst


def test_crc_matches_firmware_reference():
    assert hp.crc16(b'123456789') == 0x29B1  # mismo vector que tests/host


def test_struct_sizes_match_c_structs():
    assert hp.IMU_FMT.size == 22
    assert hp.RC_FMT.size == 9
    assert hp.MOTOR_FMT.size == 10
    assert hp.DEBUG_FMT.size == 88
    assert hp.BARO_FMT.size == 24


def test_frame_roundtrip_with_text_between():
    stream = b'hola\n' + hp.imu_frame(123456, 7, bytes(range(14)), 1500) + b'mundo\n'
    p = hp.Parser()
    frames, lines = p.feed(stream)
    assert lines == ['hola', 'mundo']
    assert len(frames) == 1
    ftype, payload = frames[0]
    assert ftype == hp.HIL_IMU
    t_us, seq, regs, mv = hp.IMU_FMT.unpack(payload)
    assert (t_us, seq, regs, mv) == (123456, 7, bytes(range(14)), 1500)


def test_parser_handles_split_and_corrupt_frames():
    good = hp.frame(hp.HIL_MOTOR, hp.MOTOR_FMT.pack(1, 2, 3, 4, 5))
    bad = bytearray(good)
    bad[6] ^= 0xFF
    p = hp.Parser()
    frames = []
    data = bytes(bad) + good
    for i in range(0, len(data), 3):  # llega en pedazos
        f, _ = p.feed(data[i:i + 3])
        frames += f
    assert len(frames) == 1
    assert p.crc_errors == 1
    assert hp.decode_motor(frames[0][1]) == (1, [2, 3, 4, 5])


def test_parser_rejects_impossible_length():
    p = hp.Parser()
    frames, _ = p.feed(b'\xA5\x5A\x01\xC8' + hp.frame(hp.HIL_LINE, b'ok'))
    assert frames == [(hp.HIL_LINE, b'ok')]


def test_rc_frame_units_and_clamping():
    ftype, payload = hp.Parser().feed(hp.rc_frame(0.5, -1.2, 0.25, 1.0, True, False))[0][0]
    assert ftype == hp.HIL_RC
    assert hp.RC_FMT.unpack(payload) == (500, -500, 125, 500, hp.RC_FLAG_ARM)
    _, payload = hp.Parser().feed(hp.rc_frame(0.5, 0, 0, 0, False, True, True))[0][0]
    assert hp.RC_FMT.unpack(payload)[4] == hp.RC_FLAG_ANGLE | hp.RC_FLAG_ALT


def test_dshot_matches_firmware_vectors():
    # dshot_frame() del firmware: valor 1046 sin telemetria (vector de la especificacion).
    assert hp.dshot_frame(1046) == 0x82C6
    for v in (0, 48, 1000, 2047):
        assert hp.dshot_decode(hp.dshot_frame(v)) == v
    assert hp.dshot_decode(hp.dshot_frame(1000) ^ 0x1) is None


def test_debug_decode():
    vals = [1, 1, 0] + [float(i) for i in range(16)] + [3, 250] + [1.5, -0.25, 2.0, 0.375] + [7]
    d = hp.decode_debug(hp.DEBUG_FMT.pack(*vals))
    assert d['state'] == 1 and d['rc'] == (12.0, 13.0, 14.0, 15.0) and d['loop_us'] == 250
    assert d['alt'] == (1.5, -0.25, 2.0, 0.375) and d['alt_flags'] == 7


def test_imu_encoding_roundtrip_with_firmware_axis_mapping():
    cfg = fc_config.load()
    imu = ImuModel(cfg['IMU_AXIS_MAP'], cfg['IMU_AXIS_SIGN'], seed=0)
    regs = imu.encode([10.0, -20.0, 5.0], [0.1, -0.2, -1.0], 35.0)
    gyro, acc, temp = decode_burst(regs, cfg['IMU_AXIS_MAP'], cfg['IMU_AXIS_SIGN'])
    assert [round(g, 1) for g in gyro] == [10.0, -20.0, 5.0]
    assert [round(a, 3) for a in acc] == [0.1, -0.2, -1.0]
    assert abs(temp - 35.0) < 0.01
    # En reposo el chip (cara arriba) ve +1 g en su z: igual que el driver real.
    chip_az = struct.unpack('>7h', regs)[3]
    assert chip_az == 4096


def test_imu_saturates_like_the_chip():
    imu = ImuModel([0, 1, 2], [1, 1, 1], seed=0)
    regs = imu.encode([5000.0, 0, 0], [20.0, 0, 0], 25.0)
    _, ax, _, _, gx, _, _ = struct.unpack('>7h', regs)
    assert gx == 32767 and ax == 32767


def test_esc_arms_only_after_zero_then_follows_throttle():
    esc = Esc()
    t = 0.0
    esc.on_frame(hp.dshot_frame(1000), t)       # throttle sin armar: ignorado
    assert not esc.armed and esc.fraction == 0
    for _ in range(301):
        t += 0.001
        esc.on_frame(hp.dshot_frame(0), t)
    assert esc.armed
    esc.on_frame(hp.dshot_frame(48 + 1999), t)
    assert esc.fraction == 1.0
    esc.on_frame(hp.dshot_frame(20), t)          # comando especial: no mueve
    assert esc.fraction == 0.0
    esc.on_frame(hp.dshot_frame(1000) ^ 1, t)    # CRC malo: se descarta
    assert esc.crc_errors == 1


def test_esc_stops_on_signal_loss():
    esc = Esc()
    for i in range(400):
        esc.on_frame(hp.dshot_frame(0), i * 0.001)
    esc.on_frame(hp.dshot_frame(1500), 0.4)
    assert esc.fraction > 0.7
    esc.update(0.6)
    assert not esc.armed and esc.fraction == 0.0


def test_config_parser_reads_firmware_values():
    cfg = fc_config.load()
    assert cfg['LOOP_HZ'] == 1000
    assert len(cfg['PID_ROLL']) == 6
    assert cfg['BATT_CELLS'] == 4
    assert cfg['HIL_BAUD'] == 921600


def test_parser_drops_boot_garbage_lines():
    _, lines = hp.Parser().feed(b'\x80\x00\xff\xfe\x80\x80\x00\x80\n=== Dron ===\n')
    assert lines == ['=== Dron ===']


def test_ms5611_matches_datasheet_example():
    from sim.sensors import ms5611_compute
    prom = [0, 40127, 36924, 23317, 23282, 33464, 28312, 0]
    assert ms5611_compute(prom, 9085466, 8569150) == (100009, 2007)


def test_baro_model_encodes_what_the_firmware_decodes():
    from sim.sensors import Ms5611Model, ms5611_compute, ms5611_crc4, pressure_at
    b = Ms5611Model(seed=0)
    assert b.prom[7] & 0x0F == ms5611_crc4(b.prom)
    for p in (84000.0, 84555.4, 101325.0):
        d1, d2 = b.encode(p, 28.0)
        got_p, got_t = ms5611_compute(b.prom, d1, d2)
        assert abs(got_p - p) <= 1.0 and got_t == 2800
    assert abs(pressure_at(0) - 101325) < 1e-6
    # 1 m mas arriba = ~11 Pa menos a 1500 m: se nota a pesar del ruido de 1.2 Pa.
    assert 9 < pressure_at(1500) - pressure_at(1501) < 13


def test_baro_frame_roundtrip():
    frame = hp.baro_frame(list(range(8)), 0x123456, 0xABCDEF)
    (ftype, payload), = hp.Parser().feed(frame)[0]
    assert ftype == hp.HIL_BARO
    assert hp.BARO_FMT.unpack(payload) == (*range(8), 0x123456, 0xABCDEF)
