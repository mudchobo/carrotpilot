"""CAN/CAN FD blended HDA II (Palisade / Telluride 2023-24): configuration, message builders and radar tracks."""
import sys
from collections import Counter
from types import SimpleNamespace

import pytest

from opendbc.can import CANPacker, CANParser
from opendbc.can.dbc import DBC as DBCFile
from opendbc.car import gen_empty_fingerprint, structs
from opendbc.car import interfaces as interfaces_module  # noqa: F401  (patched below)
from opendbc.car.hyundai import carcontroller, carstate, hyundaicanfd, interface, radar_interface  # noqa: F401
from opendbc.car.hyundai.hyundaican import hyundai_checksum
from opendbc.car.hyundai.hyundaican_blended import ADRV_0x51_PAYLOAD, CanCanfdBlendedMessages, COUNTER_MOD
from opendbc.car.hyundai.hyundaicanfd import CanBus, hkg_can_fd_checksum
from opendbc.car.hyundai.radar_interface import (RADAR_210_DBC, RADAR_210_MSG_COUNT, RADAR_210_START_ADDR, RadarInterface,
                                                 has_radar_210_21f)
from opendbc.car.hyundai.values import Buttons, CAR, CarControllerParams, HyundaiExtFlags, HyundaiFlags, HyundaiSafetyFlags

PLATFORM = CAR.HYUNDAI_PALISADE_2023
BLENDED_DBC = "hyundai_palisade_2023_generated"
RADAR_ADDRS = range(RADAR_210_START_ADDR, RADAR_210_START_ADDR + RADAR_210_MSG_COUNT)
TRIGGER = RADAR_ADDRS[-1]
A_CAN, E_CAN, CAM = 4, 5, 6  # the Hyundai safety runs on the second panda


@pytest.fixture
def params(monkeypatch):
  values: dict = {}

  class FakeParams:
    def __init__(self, *args, **kwargs):
      pass

    def get(self, key, *args, **kwargs):
      return values.get(key)

    def get_int(self, key, *args, **kwargs):
      return int(values.get(key, 0) or 0)

    def get_float(self, key, *args, **kwargs):
      return float(values.get(key, 0) or 0)

    def get_bool(self, key, *args, **kwargs):
      return bool(values.get(key, False))

    def put(self, key, value, *args, **kwargs):
      values[key] = value

    put_nonblocking = put_int = put_int_nonblocking = put_bool = put_bool_nonblocking = put_float = put_float_nonblocking = put

    def remove(self, key, *args, **kwargs):
      values.pop(key, None)

  for name, module in list(sys.modules.items()):
    if name.startswith("opendbc.car") and isinstance(getattr(module, "Params", None), type):
      monkeypatch.setattr(module, "Params", FakeParams)
  return values


def blended_fingerprint(radar_size: int | None = 32):
  fingerprint = gen_empty_fingerprint()
  fingerprint[0][0x100] = 8  # first panda: unrelated traffic
  fingerprint[A_CAN].update({0x50: 16, 0x2A4: 24, 0x51: 32})
  if radar_size is not None:
    fingerprint[A_CAN].update(dict.fromkeys(RADAR_ADDRS, radar_size))
  fingerprint[E_CAN].update({0x260: 8, 0x251: 8, 0x4F1: 4, 0x386: 8, 0x394: 8, 0x420: 8, 0x421: 8, 0x544: 8, 0x58b: 8})  # 0x58b: LCA11 (BSM)
  fingerprint[CAM].update({0x50: 16, 0x2A4: 24})
  return fingerprint


def get_params(values, radar_tracks=0, long=False, fingerprint=None):
  fingerprint = blended_fingerprint() if fingerprint is None else fingerprint
  values.update({"EnableRadarTracks": radar_tracks, "FingerPrints": repr(fingerprint),
                 # these select other Hyundai variants and must not apply to the blended car
                 "HyundaiCameraSCC": 2, "CanfdHDA2": 1})
  return interface.CarInterface.get_params(PLATFORM, fingerprint, [], long, False, False)


@pytest.mark.parametrize("long", [False, True])
def test_configuration(params, long):
  CP = get_params(params, radar_tracks=1, long=long)
  assert CP.flags & HyundaiFlags.CAN_CANFD_BLENDED
  assert not CP.flags & (HyundaiFlags.CANFD | HyundaiFlags.CANFD_HDA2 | HyundaiFlags.CAMERA_SCC)
  assert CP.openpilotLongitudinalControl
  assert [c.safetyModel for c in CP.safetyConfigs] == [structs.CarParams.SafetyModel.noOutput, structs.CarParams.SafetyModel.hyundai]
  expected_param = HyundaiSafetyFlags.CAN_CANFD_BLENDED | HyundaiSafetyFlags.LONG
  assert CP.safetyConfigs[1].safetyParam & ~HyundaiSafetyFlags.EV_GAS & ~HyundaiSafetyFlags.HYBRID_GAS == expected_param
  assert CP.extFlags & HyundaiExtFlags.RADAR_210_21F_BLENDED
  assert not CP.extFlags & HyundaiExtFlags.NAVI_CLUSTER
  assert not CP.radarUnavailable
  assert CP.enableBsm

  CAN = CanBus(CP)
  assert (CAN.ACAN, CAN.ECAN, CAN.CAM) == (A_CAN, E_CAN, CAM)
  limits = CarControllerParams(CP)
  assert (limits.STEER_MAX, limits.STEER_DELTA_UP, limits.STEER_DELTA_DOWN) == (384, 2, 3)


def test_stock_longitudinal_without_radar_tracks(params):
  CP = get_params(params, radar_tracks=0)
  assert not CP.openpilotLongitudinalControl
  assert CP.radarUnavailable
  assert CP.safetyConfigs[1].safetyParam & HyundaiSafetyFlags.CAN_CANFD_BLENDED
  assert not CP.safetyConfigs[1].safetyParam & HyundaiSafetyFlags.LONG


@pytest.mark.parametrize("radar_size", [None, 8])
def test_radar_tracks_need_every_32_byte_message(params, radar_size):
  fingerprint = blended_fingerprint(radar_size)
  assert not has_radar_210_21f(fingerprint[A_CAN])
  CP = get_params(params, radar_tracks=1, fingerprint=fingerprint)
  assert not CP.extFlags & HyundaiExtFlags.RADAR_210_21F_BLENDED


# *** message builders ***

@pytest.fixture
def builder():
  return CanCanfdBlendedMessages(SimpleNamespace(ACAN=A_CAN, ECAN=E_CAN, CAM=CAM), CANPacker(BLENDED_DBC))


def canfd_crc_ok(msg):
  addr, dat, _ = msg
  return int.from_bytes(dat[:2], "little") == hkg_can_fd_checksum(addr, None, bytearray(dat))


def classic_crc_ok(msg):
  _, dat, _ = msg
  return dat[0] == hyundai_checksum(dat[1:8])


def acc_commands(builder, idx, accel, stopping=False, lead=False):
  CS = SimpleNamespace(out=SimpleNamespace(cruiseState=SimpleNamespace(available=True), brakeHoldActive=False, brakePressed=False),
                       softHoldActive=0)
  hud = SimpleNamespace(leadVisible=lead, leadDistance=35.2, leadRelSpeed=-1.5, leadDistanceBars=3)
  jerk = SimpleNamespace(jerk_u=2.5, jerk_l=3.0, cb_upper=0.2, cb_lower=0.1)
  return builder.create_acc_commands(idx, True, accel, jerk, hud, 80., stopping, False, CS, 0)


def test_canfd_frames(builder):
  parser = CANParser("hyundai_canfd_generated", [("LKAS", 0), ("ADRV_0x51", 0)], A_CAN)
  lkas = builder.create_lkas(True, True, -123, 20.)
  adrv = builder.create_adrv_messages(True)[0]
  assert lkas[2] == adrv[2] == A_CAN
  assert len(lkas[1]) == 16 and len(adrv[1]) == 32
  assert canfd_crc_ok(lkas) and canfd_crc_ok(adrv)
  parser.update([(0, [lkas, adrv])])
  assert parser.can_valid
  assert parser.vl["LKAS"]["TORQUE_REQUEST"] == -123
  assert parser.vl["LKAS"]["STEER_REQ"] == 1
  assert parser.vl["LKAS"]["VALUE64"] == 50  # damping gain below 65 mph


# A stock ADAS Driving ECU frame from a live Palisade (route 00000180, segment 0, +5.226 s): in drive, parking brake just
# released, brake held. The front radar started filling 0x210-0x21F 0.2 s later.
STOCK_ADRV_0x51 = bytes.fromhex("5f25320905006100000000000020ffff000080ff03e0ff0000401f0050000000")


def test_adrv_0x51_mirrors_stock_frame(builder):
  # the CAN FD CRC16 used for the replacement reproduces the stock ECU's own checksum
  assert int.from_bytes(STOCK_ADRV_0x51[:2], "little") == hkg_can_fd_checksum(0x51, None, bytearray(STOCK_ADRV_0x51))
  assert ADRV_0x51_PAYLOAD == STOCK_ADRV_0x51[3:]

  counters = []
  for drive_ready, state in ((False, 0x08), (True, 0x09), (False, 0x08)):
    msg = builder.create_adrv_messages(drive_ready)[0]
    addr, dat, bus = msg
    assert (addr, bus, len(dat)) == (0x51, A_CAN, 32)
    assert canfd_crc_ok(msg)
    assert dat[3] == state
    assert dat[4:] == STOCK_ADRV_0x51[4:]
    counters.append(dat[2])
  assert counters == [counters[0], (counters[0] + 1) % 256, (counters[0] + 2) % 256]

  # with the stock counter the whole frame, checksum included, is identical to the recorded one
  msg = bytearray(builder.create_adrv_messages(True)[0][1])
  msg[2] = STOCK_ADRV_0x51[2]
  msg[0:2] = hkg_can_fd_checksum(0x51, None, msg).to_bytes(2, "little")
  assert bytes(msg) == STOCK_ADRV_0x51


def test_radar_0x398_matches_stock(builder):
  msgs = {m[0]: m for m in builder.create_radar_aux_messages(0)}
  dat = msgs[0x398][1]
  assert classic_crc_ok(msgs[0x398])
  # stock: byte 1 low nibble 0, bytes 2-3 zero, bytes 4-6 = 40 61 01, byte 7 zero
  assert dat[1] & 0xF == 0
  assert dat[2:] == bytes.fromhex("000040610100")


def test_suppress_lfa_copies_camera_frame(builder):
  cam_values = {"COUNTER": 9, "BYTE3": 0x12, "BYTE4": 0x34, "LEFT_LANE_LINE": 3, "RIGHT_LANE_LINE": 2, "SET_ME_0": 1, "BYTE23": 0x56}
  original = CANPacker(BLENDED_DBC).make_can_msg("CAM_0x2a4", CAM, cam_values)[1]
  msg = builder.create_suppress_lfa(cam_values)
  assert msg[0] == 0x2A4 and msg[2] == A_CAN and len(msg[1]) == 24
  assert canfd_crc_ok(msg)
  # only the lane-line bits (byte 7) change; the camera's counter and every other byte are kept
  assert msg[1][2:7] == original[2:7] and msg[1][8:] == original[8:]
  assert msg[1][7] == 0


def test_classic_frames_checksum_and_counter(builder):
  msgs = []
  for idx in range(30):
    msgs += acc_commands(builder, idx, 0.5)
    msgs.append(builder.create_lfahda_mfc(True, True))
    msgs.append(builder.create_lkas11(idx, True, True, 100, False, True, True, 0, 0, 20.))
    msgs += builder.create_radar_aux_messages(idx)
  assert all(m[2] == E_CAN and len(m[1]) == 8 for m in msgs)
  assert all(classic_crc_ok(m) for m in msgs)

  parser = CANParser(BLENDED_DBC, [("SCC12", 0), ("LFAHDA_MFC", 0), ("RADAR_0x363", 0)], E_CAN)
  counters: dict[int, list[int]] = {}
  for m in msgs:
    if m[0] in (0x421, 0x485, 0x363):
      parser.update([(0, [m])])
      name = {0x421: "SCC12", 0x485: "LFAHDA_MFC", 0x363: "RADAR_0x363"}[m[0]]
      counters.setdefault(m[0], []).append(int(parser.vl[name]["COUNTER"]))
  for addr, values in counters.items():
    assert all(b == (a + 1) % COUNTER_MOD for a, b in zip(values, values[1:], strict=False)), hex(addr)


def test_acc_commands_layout(builder):
  parser = CANParser(BLENDED_DBC, [("SCC11", 0), ("SCC12", 0), ("SCC14", 0)], E_CAN)
  parser.update([(0, acc_commands(builder, 3, -1.25, lead=True))])
  scc11, scc12, scc14 = parser.vl["SCC11"], parser.vl["SCC12"], parser.vl["SCC14"]
  assert scc11["aReqValue"] == pytest.approx(-1.25) and scc11["aReqRaw"] == pytest.approx(-1.25)
  assert scc12["ACCMode"] == 1 and scc12["MainMode_ACC"] == 1 and scc12["StopReq"] == 0
  assert scc12["VSetDis"] == 80 and scc12["TauGapSet"] == 3
  assert scc12["ACC_ObjDist"] == pytest.approx(35.2)
  assert scc14["ObjValid"] == 0 and scc14["ObjStatus"] == 2

  parser.update([(1, acc_commands(builder, 4, -0.3, stopping=True))])
  assert parser.vl["SCC12"]["StopReq"] == 1
  assert parser.vl["SCC11"]["aReqRaw"] == 0


# *** sending through the car interface ***

@pytest.mark.parametrize("long", [False, True])
def test_controller_buses(params, long):
  CP = get_params(params, radar_tracks=1 if long else 0, long=long)
  CI = interface.CarInterface(CP)
  CC = structs.CarControl()
  CC.enabled = CC.latActive = CC.longActive = True
  CC.actuators.torque = 0.3
  CC.actuators.accel = -0.5
  sends = []
  for i in range(40):
    CI.update([(i * 10_000_000, [])])
    CI.CS.cam_0x2a4 = {"COUNTER": 5} if i > 5 else None
    sends += CI.apply(CC.as_reader(), i * 10_000_000)[1]
  seen = Counter((addr, bus, len(dat)) for addr, dat, bus in sends)

  assert seen[(0x50, A_CAN, 16)] == 40
  assert seen[(0x2A4, A_CAN, 24)] > 0
  # nothing reaches the first panda or the camera
  assert all(bus in (A_CAN, E_CAN) for _, bus, _ in seen)
  long_msgs = {(0x340, E_CAN, 8), (0x485, E_CAN, 8), (0x420, E_CAN, 8), (0x421, E_CAN, 8), (0x389, E_CAN, 8), (0x51, A_CAN, 32),
               (0x730, E_CAN, 8)}
  if long:
    assert long_msgs <= set(seen)
  else:
    assert not long_msgs & set(seen)


@pytest.mark.parametrize("gear, parking_brake, state", [
  (structs.CarState.GearShifter.park, True, 0x08),
  (structs.CarState.GearShifter.drive, True, 0x08),
  (structs.CarState.GearShifter.reverse, False, 0x08),
  (structs.CarState.GearShifter.drive, False, 0x09),
  (structs.CarState.GearShifter.sport, False, 0x09),
])
def test_controller_adrv_0x51_drive_state(params, gear, parking_brake, state):
  CP = get_params(params, radar_tracks=1, long=True)
  CI = interface.CarInterface(CP)
  CC = structs.CarControl()
  CI.update([(0, [])])
  CI.CS.out.gearShifter = gear
  CI.CS.out.parkingBrake = parking_brake
  adrv = [dat for addr, dat, bus in CI.apply(CC.as_reader(), 0)[1] if addr == 0x51 and bus == A_CAN]
  assert len(adrv) == 1
  assert adrv[0][3] == state


# *** radar tracks ***

def empty_tracks():
  return {f"{p}{sig}": 0 for p in ("1_", "2_") for sig in ("STATE", "STATE_ALT", "MOTION_STATE", "LONG_DIST", "LAT_DIST", "REL_SPEED")}


def radar_frame(tracks, t=0):
  packer = CANPacker(RADAR_210_DBC)
  msgs = [packer.make_can_msg(f"RADAR_TRACK_{addr:x}", A_CAN, empty_tracks() | tracks.get(addr, {})) for addr in RADAR_ADDRS]
  return [(t, msgs)]


def test_radar_decode_round_trip():
  values = {"1_STATE": 3, "1_MOTION_STATE": 2, "1_LONG_DIST": 42.5, "1_LAT_DIST": -1.25, "1_REL_SPEED": -3.21, "1_REL_ACCEL": -0.5,
            "2_STATE": 4, "2_MOTION_STATE": 1, "2_LONG_DIST": 120.0, "2_LAT_DIST": 3.5, "2_REL_SPEED": 1.5, "2_REL_ACCEL": 0.25}
  name = f"RADAR_TRACK_{RADAR_210_START_ADDR:x}"
  dat = CANPacker(RADAR_210_DBC).make_can_msg(name, 0, values)[1]
  assert len(dat) == 32
  parser = CANParser(RADAR_210_DBC, [(name, 0)], 0)
  parser.update([(0, [(RADAR_210_START_ADDR, dat, 0)])])
  assert parser.can_valid
  for sig, val in values.items():
    assert parser.vl[name][sig] == pytest.approx(val, abs=1e-5), sig

  # the HKG CAN FD CRC protects these frames
  bad = bytearray(dat)
  bad[0] ^= 0xFF
  assert RADAR_210_START_ADDR not in CANParser(RADAR_210_DBC, [(name, 0)], 0).update([(0, [(RADAR_210_START_ADDR, bytes(bad), 0)])])


@pytest.fixture
def radar(params):
  CP = get_params(params, radar_tracks=1, long=True)
  return RadarInterface(CP)


def test_radar_interface_selects_tracks(radar):
  assert radar.radar_210
  assert radar.rcp_tracks is not None and radar.rcp_scc is None
  assert radar.trigger_msg_tracks == TRIGGER


def test_radar_points(radar):
  tracks = {
    0x210: {"1_STATE": 3, "1_MOTION_STATE": 2, "1_LONG_DIST": 30.0, "1_LAT_DIST": 0.5, "1_REL_SPEED": -2.0,
            "2_STATE": 4, "2_MOTION_STATE": 1, "2_LONG_DIST": 60.0, "2_LAT_DIST": -3.0, "2_REL_SPEED": -20.0},
    # dropped: tentative, unknown motion, stopped, oncoming
    0x211: {"1_STATE": 1, "1_MOTION_STATE": 2, "1_LONG_DIST": 10.0, "2_STATE": 3, "2_MOTION_STATE": 0, "2_LONG_DIST": 11.0},
    0x212: {"1_STATE": 3, "1_MOTION_STATE": 3, "1_LONG_DIST": 12.0, "2_STATE": 3, "2_MOTION_STATE": 4, "2_LONG_DIST": 13.0},
    # compact dialect: STATE stays zero and STATE_ALT 2 means measured
    0x21F: {"2_STATE_ALT": 2, "2_MOTION_STATE": 2, "2_LONG_DIST": 80.0, "2_LAT_DIST": 1.0, "2_REL_SPEED": 0.5},
  }
  rr = radar.update(radar_frame(tracks))
  assert rr is not None
  assert not rr.errors.canError
  assert sorted((round(p.dRel, 2), round(p.yRel, 2), round(p.vRel, 2)) for p in rr.points) == \
    [(30.0, 0.5, -2.0), (60.0, -3.0, -20.0), (80.0, 1.0, 0.5)]
  assert all(p.radarSource == "frontRadar" for p in rr.points)

  # a slot keeps its trackId while it stays valid, and a new target in a freed slot gets a new one
  ids = {round(p.dRel): p.trackId for p in rr.points}
  tracks[0x210]["1_LONG_DIST"] = 29.0
  tracks[0x210]["2_STATE"] = 0
  rr = radar.update(radar_frame(tracks, 50_000_000))
  assert sorted(round(p.dRel) for p in rr.points) == [29, 80]
  assert {p.trackId for p in rr.points} == {ids[30], ids[80]}

  tracks[0x210]["2_STATE"] = 3
  rr = radar.update(radar_frame(tracks, 100_000_000))
  new_ids = {round(p.dRel): p.trackId for p in rr.points}
  assert new_ids[60] not in ids.values()


def test_radar_waits_for_trigger(radar):
  frame = radar_frame({})
  assert radar.update([(frame[0][0], [m for m in frame[0][1] if m[0] != TRIGGER])]) is None


# *** single panda (comma 3X): A-CAN on bus 0, E-CAN on bus 1, camera on bus 2 ***

def single_panda_fingerprint():
  fingerprint = gen_empty_fingerprint()
  fingerprint[0].update({0x50: 16, 0x2A4: 24, 0x51: 32, **dict.fromkeys(RADAR_ADDRS, 32)})
  # The real E-CAN also carries 0x391 (BCM_PO_11), 0x3EF and 0x416; the blended DBC only defines 0x391.
  fingerprint[1].update({0x260: 8, 0x251: 8, 0x4F1: 4, 0x386: 8, 0x394: 8, 0x420: 8, 0x421: 8, 0x544: 8, 0x58b: 8,
                         0x391: 8, 0x3EF: 8, 0x416: 8})
  fingerprint[2].update({0x50: 16, 0x2A4: 24})
  return fingerprint


def test_single_panda_buses(params):
  CP = get_params(params, radar_tracks=1, long=True, fingerprint=single_panda_fingerprint())
  CAN = CanBus(CP)
  assert (CAN.ACAN, CAN.ECAN, CAN.CAM) == (0, 1, 2)
  assert [c.safetyModel for c in CP.safetyConfigs] == [structs.CarParams.SafetyModel.hyundai]
  assert CP.extFlags & HyundaiExtFlags.RADAR_210_21F_BLENDED
  assert RadarInterface(CP).rcp_tracks.bus == 0


def test_single_panda_carstate_ignores_undefined_button_messages(params):
  """The real E-CAN carries 0x3EF/0x416, which the blended DBC does not define. Reading them made the
  CAN parser assert on card's first update, so card restarted forever without publishing carState."""
  CP = get_params(params, long=True, fingerprint=single_panda_fingerprint())
  CI = interface.CarInterface(CP)
  assert (CI.CS.HAS_LFA_BUTTON, CI.CS.CRUISE_BUTTON_ALT, CI.CS.CRUISE_BUTTON_LFA) == (True, False, False)

  packer = CANPacker(BLENDED_DBC)
  names = [msg.name for msg in DBCFile(BLENDED_DBC).msgs.values()]
  undefined = [(0x3EF, b"\xff" * 8, 1), (0x416, b"\xff" * 8, 1)]
  seen_res = False
  CS = None
  for i in range(300):
    clu11 = {"CF_Clu_CruiseSwState": Buttons.RES_ACCEL if 100 <= i < 110 else Buttons.NONE}
    frames = [packer.make_can_msg(name, 1, clu11 if name == "CLU11" else {}) for name in names]
    CS = CI.update([(i * 10_000_000, frames + undefined)])
    seen_res |= Buttons.RES_ACCEL in CI.CS.cruise_buttons
  assert CS.canValid
  assert seen_res  # buttons still come from CLU11
