"""CAN/CAN FD blended HDA II (2023-24 Palisade / Telluride) message builders.

These cars keep a CAN FD ADAS bus (A-CAN) next to a classic CAN powertrain bus (E-CAN), seen through a
second panda. The steering request (LKAS 0x50), the LFA suppression copy (CAM_0x2a4) and the ADAS Driving
ECU keep-alive (ADRV_0x51) are CAN FD frames on A-CAN protected by the HKG CAN FD CRC16, so they are packed
with the CAN FD DBC. Everything else is a classic 8-byte frame on E-CAN whose byte 0 holds an 8-bit CRC of
bytes 1-7 (the classic HKG CRC8 used by FCA11).

Ported from mudchobo/openpilot pal23-hda2 (sunnypilot). Differences from that branch, all on the wire format
only: CAN FD frames carry a valid CRC16 instead of zero, LFAHDA_MFC's counter is set explicitly so its checksum
matches the transmitted counter, and the radar keep-alive counters advance by one per transmitted frame.

Radar keep-alive experiment: the front radar fills its 0x210-0x21F tracks only while the ADAS Driving ECU is alive and
the car is in drive with the parking brake released. ADRV_0x51 and RADAR_0x398 therefore copy the stock ECU's payload
from a live Palisade log instead of zeros / unobserved constants. Whether that is enough to keep tracks coming after the
ECU is disabled is not yet known.
"""
import struct

from opendbc.can import CANPacker
from opendbc.car.hyundai.hyundaican import hyundai_checksum
from opendbc.car.hyundai.hyundaicanfd import hkg_can_fd_checksum

CANFD_DBC = "hyundai_canfd_generated"

# Counters that the source branch kept below 15 (frame % 0xF). Values stay in 0-14.
COUNTER_MOD = 0xF

# Damping gain of the CAN FD LKAS request. Blended cars want a softer gain below 65 mph.
LKAS_DAMPING_SPEED = 29.0576  # m/s
LKAS_DAMPING_LOW = 50
LKAS_DAMPING_HIGH = 85

# (message, transmit every N 100 Hz frames, constant values) sent while the ADAS Driving ECU is disabled.
# RADAR_0x398 bytes 4-6 are 40 61 01 in every stock frame recorded (parked, in drive, moving); the earlier 80 5D 00 was
# never seen from the stock ECU.
RADAR_AUX_MESSAGES = (
  ("RADAR_0x363", 2, {"FCA_ESA": 1}),
  ("RADAR_0x398", 5, {"BYTE4": 0x40, "BYTE5": 0x61, "BYTE6": 0x01}),
  ("RADAR_0x399", 5, {"BYTE2": 0x02}),
  ("RADAR_0x39a", 5, {"BYTE7": 0xFF}),
  ("RADAR_0x39b", 5, {}),
  ("RADAR_0x39c", 5, {"BYTE5": 0xE0, "BYTE6": 0x79}),
  ("RADAR_0x43a", 20, {"BYTE2": 0x07}),
)


# Stock ADAS Driving ECU ADRV_0x51 bytes 3-31, copied from a live frame (route 00000180, in drive, parking brake just
# released, brake held) recorded 0.2 s before the radar started reporting tracks. Byte 3 is 0x08 while parked and 0x09
# once the car is in drive with the parking brake released; the radar began filling 0x210-0x21F right after that change.
# The other bytes are that frame's values; in stock frames bytes 4-6 wander slightly and bytes 14-20 change once the
# brake is released, which this experiment does not mirror.
ADRV_0x51_PAYLOAD = bytes.fromhex("0905006100000000000020ffff000080ff03e0ff0000401f0050000000")
ADRV_0x51_STATE_PARKED = 0x08
ADRV_0x51_STATE_DRIVE_READY = 0x09


def blended_checksum(packer, bus: int, name: str, values: dict, checksum_sig: str = "CHECKSUM") -> int:
  """8-bit CRC over bytes 1-7 of the packed frame. Every counter in `values` must already be set, otherwise the
  packer's automatic counter would advance between this pack and the transmitted one."""
  values = {**values, checksum_sig: 0}
  dat = packer.make_can_msg(name, bus, values)[1]
  return hyundai_checksum(dat[1:8])


def make_blended_msg(packer, bus: int, name: str, values: dict, checksum_sig: str = "CHECKSUM"):
  values = {**values, checksum_sig: blended_checksum(packer, bus, name, values, checksum_sig)}
  return packer.make_can_msg(name, bus, values)


def clip(x: float, lo: float, hi: float) -> float:
  return max(lo, min(hi, x))


class CanCanfdBlendedMessages:
  def __init__(self, CAN, packer):
    self.CAN = CAN
    self.packer = packer
    self.canfd_packer = CANPacker(CANFD_DBC)
    self.counters: dict[str, int] = {}

  def _next_counter(self, name: str) -> int:
    counter = (self.counters.get(name, -1) + 1) % COUNTER_MOD
    self.counters[name] = counter
    return counter

  # *** steering ***
  def create_lkas(self, enabled: bool, lat_active: bool, apply_torque: int, v_ego: float):
    values = {
      "LKA_MODE": 2,
      "LKA_ACTIVE": 0,
      "LKA_ICON": 2 if enabled else 1,
      "TORQUE_REQUEST": apply_torque,
      "STEER_REQ": 1 if lat_active else 0,
      "HAS_LANE_SAFETY": 0,  # hide LKAS settings
      "VALUE64": LKAS_DAMPING_LOW if v_ego < LKAS_DAMPING_SPEED else LKAS_DAMPING_HIGH,  # damping gain
    }
    return self.canfd_packer.make_can_msg("LKAS", self.CAN.ACAN, values)

  def create_lkas11(self, frame: int, enabled: bool, lat_active: bool, apply_torque: int, torque_fault: bool,
                    left_lane: bool, right_lane: bool, left_lane_depart: int, right_lane_depart: int, v_ego: float):
    # With openpilot longitudinal the ADAS Driving ECU is disabled, so LKAS11 is sent to the MDPS directly.
    values = {
      "CF_Lkas_LdwsLHWarning": left_lane_depart,
      "CF_Lkas_LdwsRHWarning": right_lane_depart,
      "CR_Lkas_StrToqReq": apply_torque,
      "CF_Lkas_ActToi": 1 if lat_active else 0,
      "CF_Lkas_ToiFlt": 1 if torque_fault else 0,
      "CF_Lkas_MsgCount": frame % COUNTER_MOD,
      "CF_Lkas_FcwOpt_USM": 2 if enabled else 1,
      "CF_Lkas_LdwsActivemode": int(left_lane) + (int(right_lane) << 1),
      "NEW_SIGNAL_1": 0,
      # Kept as in the source branch, which compares m/s against 65 (effectively always 100).
      "NEW_SIGNAL_5": 100 if v_ego < 65. else 133,
    }
    return make_blended_msg(self.packer, self.CAN.ECAN, "LKAS11", values, checksum_sig="CF_Lkas_Chksum")

  def create_suppress_lfa(self, cam_0x2a4):
    # Report "no lane lines" to the ADAS Driving ECU so its own LFA never activates against openpilot.
    # The camera frame is copied byte for byte with the blended DBC's BYTEn layout (the CAN FD DBC names these
    # bytes differently), keeping the camera's counter, then the CAN FD CRC16 is recomputed over the edited bytes.
    values = {k: v for k, v in cam_0x2a4.items() if k != "CHECKSUM"}
    values["SET_ME_0"] = 0
    values["SET_ME_0_2"] = 0
    values["LEFT_LANE_LINE"] = 0
    values["RIGHT_LANE_LINE"] = 0
    addr, dat, bus = self.packer.make_can_msg("CAM_0x2a4", self.CAN.ACAN, values)
    dat = bytearray(dat)
    struct.pack_into("<H", dat, 0, hkg_can_fd_checksum(addr, None, dat))
    return addr, bytes(dat), bus

  def create_lfahda_mfc(self, enabled: bool, lat_active: bool):
    # The HDA icon belongs to the stock ADAS Driving ECU, so it is left off.
    values = {
      "COUNTER": self._next_counter("LFAHDA_MFC"),
      "HDA_Icon_State": 0,
      "LFA_Icon_State": 2 if lat_active else 1 if enabled else 0,
    }
    return make_blended_msg(self.packer, self.CAN.ECAN, "LFAHDA_MFC", values)

  # *** longitudinal ***
  def create_adrv_messages(self, drive_ready: bool):
    # Keep the cluster, ESC and front radar fed after disabling the ADAS Driving ECU. The payload mirrors the stock ECU
    # (see ADRV_0x51_PAYLOAD); the packer only supplies the 8-bit counter, then the CAN FD CRC16 is recomputed.
    # FCA11 (0x38d) is not generated: it comes from the disabled ECU and is absent from logs once it is disabled.
    addr, dat, bus = self.canfd_packer.make_can_msg("ADRV_0x51", self.CAN.ACAN, {})
    dat = bytearray(dat)
    dat[3:] = ADRV_0x51_PAYLOAD
    dat[3] = ADRV_0x51_STATE_DRIVE_READY if drive_ready else ADRV_0x51_STATE_PARKED
    struct.pack_into("<H", dat, 0, hkg_can_fd_checksum(addr, None, dat))
    return [(addr, bytes(dat), bus)]

  def create_radar_aux_messages(self, frame: int):
    ret = []
    for name, step, constants in RADAR_AUX_MESSAGES:
      if frame % step == 0:
        values = {**constants, "COUNTER": self._next_counter(name)}
        ret.append(make_blended_msg(self.packer, self.CAN.ECAN, name, values))
    return ret

  def create_acc_commands(self, idx: int, enabled: bool, accel: float, jerk, hud_control, set_speed: float,
                          stopping: bool, long_override: bool, CS, soft_hold_mode: int):
    cruise_available = CS.out.cruiseState.available
    soft_hold_active = CS.softHoldActive
    soft_hold_info = soft_hold_active > 1 and enabled
    long_enabled = enabled or (soft_hold_active > 0 and soft_hold_mode == 2)
    stop_req = 1 if stopping or (soft_hold_active > 0 and soft_hold_mode == 2) else 0

    if long_enabled:
      acc_mode = 2 if long_override else 1
      if CS.out.brakeHoldActive:
        acc_mode = 0
      elif CS.out.brakePressed:
        acc_mode = 1
    else:
      acc_mode = 0

    counter = idx % COUNTER_MOD
    lead_visible = bool(hud_control.leadVisible)

    scc11_values = {
      "COUNTER": counter,
      "aReqRaw": 0 if stop_req else accel,
      "aReqValue": accel,  # stock ramps up and down respecting jerk limit until it reaches aReqRaw
      "JerkUpperLimit": jerk.jerk_u,
      "JerkLowerLimit": jerk.jerk_l,
      "ComfortBandUpper": jerk.cb_upper,
      "ComfortBandLower": jerk.cb_lower,
    }

    scc12_values = {
      "COUNTER": counter,
      "MainMode_ACC": 1 if cruise_available else 0,
      "ACCMode": acc_mode,
      "ACCMode_Inactive": 0 if long_enabled else 1,
      "TauGapSet": hud_control.leadDistanceBars,
      "VSetDis": set_speed if enabled else 0,
      "SCCInfoDisplay": 4 if soft_hold_info else 0,
      "ACC_ObjDist": clip(float(hud_control.leadDistance), 0., 204.7) if lead_visible else 0,
      "StopReq": stop_req,
    }

    scc14_values = {
      "COUNTER": counter,
      "ACC_ObjRelSpd": clip(float(hud_control.leadRelSpeed), -20., 31.1),
      "ObjValid": 0 if lead_visible else 1,
      "ObjStatus": 2 if long_enabled and lead_visible else 1 if long_enabled else 0,
    }

    return [
      make_blended_msg(self.packer, self.CAN.ECAN, "SCC11", scc11_values),
      make_blended_msg(self.packer, self.CAN.ECAN, "SCC12", scc12_values),
      make_blended_msg(self.packer, self.CAN.ECAN, "SCC14", scc14_values),
    ]
