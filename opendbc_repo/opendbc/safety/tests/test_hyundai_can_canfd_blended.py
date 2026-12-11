"""Hyundai safety, CAN/CAN FD blended HDA II mode (Palisade / Telluride 2023-24, safety param CAN_CANFD_BLENDED).

The second panda sees bus 0 = A-CAN (CAN FD ADAS bus), bus 1 = E-CAN (classic powertrain) and bus 2 = camera.
Transmitted frames come from the real openpilot builders so their layout is checked against the safety decoders.
"""
from types import SimpleNamespace

import pytest

from opendbc.can import CANPacker
from opendbc.car.hyundai.hyundaican_blended import CanCanfdBlendedMessages
from opendbc.car.hyundai.values import HyundaiSafetyFlags
from opendbc.car.structs import CarParams
from opendbc.safety.tests.common import CANPackerPanda
from opendbc.safety.tests.libsafety import libsafety_py
from opendbc.safety.tests.test_hyundai import checksum

BLENDED = int(HyundaiSafetyFlags.CAN_CANFD_BLENDED)
LONG = int(HyundaiSafetyFlags.LONG)

A_CAN, E_CAN, CAM = 0, 1, 2
NOW = 10_000_000  # us, far from the zero-initialised forwarding timestamps


@pytest.fixture
def safety():
  def setup(param):
    lib = libsafety_py.libsafety
    assert lib.set_safety_hooks(CarParams.SafetyModel.hyundai, param) == 0
    lib.init_tests()
    lib.set_timer(NOW)
    return lib
  return setup


@pytest.fixture
def builder():
  return CanCanfdBlendedMessages(SimpleNamespace(ACAN=A_CAN, ECAN=E_CAN, CAM=CAM), CANPacker("hyundai_palisade_2023_generated"))


def packet(message):
  address, data, bus = message
  return libsafety_py.make_CANPacket(address, bus, data)


# the classic powertrain frames have the same layout as on the classic Hyundai cars
PT = CANPackerPanda("hyundai_kia_generic")


def gas_msg(gas, counter=0, bus=E_CAN):
  return PT.make_can_msg_panda("EMS16", bus, {"CF_Ems_AclAct": gas, "AliveCounter": counter % 4}, fix_checksum=checksum)


def brake_msg(brake, counter=0, bus=E_CAN):
  values = {"DriverOverride": 2 if brake else 0, "AliveCounterTCS": counter % 8}
  return PT.make_can_msg_panda("TCS13", bus, values, fix_checksum=checksum)


def speed_msg(speed, counter=0, bus=E_CAN):
  values = {f"WHL_SPD_{s}": speed * 0.03125 for s in ("FL", "FR", "RL", "RR")}
  values["WHL_SPD_AliveCounter_LSB"] = (counter % 16) & 0x3
  values["WHL_SPD_AliveCounter_MSB"] = (counter % 16) >> 2
  return PT.make_can_msg_panda("WHL_SPD11", bus, values, fix_checksum=checksum)


def torque_driver_msg(torque, bus=E_CAN):
  return PT.make_can_msg_panda("MDPS12", bus, {"CR_Mdps_StrColTq": torque})


def scc12_frame(acc_mode, counter=0, classic_engaged=False):
  # blended SCC12: counter in byte 1 bits 4-7, ACCMode in bits 28-29; byte 0 holds a CRC8 that isn't checked
  dat = bytearray(8)
  dat[1] = (counter % 16) << 4
  dat[3] = (acc_mode & 0x3) << 4
  if classic_engaged:
    dat[1] |= 0x60  # the classic SCC12 ACCMode position, bits 13-14
  return libsafety_py.make_CANPacket(0x421, E_CAN, bytes(dat))


def acc_commands(builder, accel, enabled=True):
  CS = SimpleNamespace(out=SimpleNamespace(cruiseState=SimpleNamespace(available=True), brakeHoldActive=False, brakePressed=False),
                       softHoldActive=0)
  hud = SimpleNamespace(leadVisible=False, leadDistance=0., leadRelSpeed=0., leadDistanceBars=2)
  jerk = SimpleNamespace(jerk_u=1., jerk_l=1., cb_upper=0., cb_lower=0.)
  return builder.create_acc_commands(0, enabled, accel, jerk, hud, 25., False, False, CS, 0)


def test_init(safety):
  for param in (BLENDED, BLENDED | LONG):
    lib = safety(param)
    assert lib.get_current_safety_param() == param


def test_tx_allowlist(safety, builder):
  lib = safety(BLENDED)
  lib.set_controls_allowed(True)
  cam_0x2a4 = {"COUNTER": 7, "BYTE3": 0x12, "LEFT_LANE_LINE": 3, "RIGHT_LANE_LINE": 3}
  for msg in (builder.create_lkas(True, True, 100, 20.), builder.create_suppress_lfa(cam_0x2a4)):
    assert lib.safety_tx_hook(packet(msg))
  # ADAS Driving ECU replacement frames need openpilot longitudinal
  for msg in [*acc_commands(builder, 0.5), *builder.create_adrv_messages(True), builder.create_lfahda_mfc(True, True)]:
    assert not lib.safety_tx_hook(packet(msg))
  # the classic LKAS11 on bus 0 belongs to the classic cars only
  assert not lib.safety_tx_hook(libsafety_py.make_CANPacket(0x340, A_CAN, bytes(8)))


def test_long_tx_allowlist(safety, builder):
  lib = safety(BLENDED | LONG)
  lib.set_controls_allowed(True)
  msgs = [builder.create_lkas(True, True, 100, 20.),
          builder.create_lkas11(0, True, True, 100, False, True, True, 0, 0, 20.),
          builder.create_lfahda_mfc(True, True),
          *builder.create_adrv_messages(True),
          *acc_commands(builder, 0.5)]
  for frame in range(20):
    msgs += builder.create_radar_aux_messages(frame)
  assert {m[0] for m in msgs} >= {0x50, 0x340, 0x485, 0x51, 0x420, 0x421, 0x389, 0x363, 0x398, 0x399, 0x39a, 0x39b, 0x39c, 0x43a}
  for msg in msgs:
    assert lib.safety_tx_hook(packet(msg)), hex(msg[0])
  # FCA11 stays with the stock radar
  assert not lib.safety_tx_hook(libsafety_py.make_CANPacket(0x38D, E_CAN, bytes(8)))


@pytest.mark.parametrize("accel,allowed", [(2.5, True), (2.6, False), (-4.0, True), (-4.1, False), (0., True)])
def test_scc11_accel_limits(safety, builder, accel, allowed):
  lib = safety(BLENDED | LONG)
  lib.set_controls_allowed(True)
  scc11, scc12, scc14 = acc_commands(builder, accel)
  assert lib.safety_tx_hook(packet(scc11)) == allowed
  # the SCC12/SCC14 frames carry no acceleration request on blended cars
  assert lib.safety_tx_hook(packet(scc12))
  assert lib.safety_tx_hook(packet(scc14))


def test_tester_present_only(safety):
  lib = safety(BLENDED | LONG)
  assert lib.safety_tx_hook(libsafety_py.make_CANPacket(0x730, E_CAN, b"\x02\x3E\x80\x00\x00\x00\x00\x00"))
  assert not lib.safety_tx_hook(libsafety_py.make_CANPacket(0x730, E_CAN, b"\x02\x28\x03\x01\x00\x00\x00\x00"))


def test_classic_pt_read_on_e_can_only(safety):
  lib = safety(BLENDED)
  # the same frames on the CAN FD side change nothing
  lib.safety_rx_hook(gas_msg(1, bus=A_CAN))
  lib.safety_rx_hook(speed_msg(100, bus=A_CAN))
  lib.safety_rx_hook(torque_driver_msg(300, bus=A_CAN))
  assert not lib.get_gas_pressed_prev()
  assert not lib.get_vehicle_moving()
  assert lib.get_torque_driver_max() == 0

  assert lib.safety_rx_hook(gas_msg(1))
  assert lib.get_gas_pressed_prev()
  assert lib.safety_rx_hook(speed_msg(100))
  assert lib.get_vehicle_moving()
  assert lib.safety_rx_hook(brake_msg(True))
  assert lib.get_brake_pressed_prev()
  assert lib.safety_rx_hook(torque_driver_msg(300))
  assert lib.get_torque_driver_max() == 300


def test_stock_cruise_from_blended_scc12(safety):
  lib = safety(BLENDED)
  # the classic ACCMode bits don't engage
  for i in range(5):
    assert lib.safety_rx_hook(scc12_frame(0, counter=i, classic_engaged=True))
  assert not lib.get_controls_allowed()
  assert lib.safety_rx_hook(scc12_frame(1, counter=5))
  assert lib.get_controls_allowed()
  assert lib.safety_rx_hook(scc12_frame(0, counter=6))
  assert not lib.get_controls_allowed()


def test_scc12_counter_in_byte_1(safety):
  lib = safety(BLENDED)
  for i in range(10):
    assert lib.safety_rx_hook(scc12_frame(0, counter=i))
  # a stuck counter becomes invalid
  results = [lib.safety_rx_hook(scc12_frame(0, counter=9)) for _ in range(10)]
  assert not results[-1]


@pytest.mark.parametrize("param", [BLENDED, BLENDED | LONG])
def test_relay_malfunction_on_camera_lkas(safety, param):
  lib = safety(param)
  lib.safety_rx_hook(libsafety_py.make_CANPacket(0x50, CAM, bytes(16)))
  lib.safety_rx_hook(libsafety_py.make_CANPacket(0x2A4, A_CAN, bytes(24)))
  assert not lib.get_relay_malfunction()
  lib.safety_rx_hook(libsafety_py.make_CANPacket(0x50, A_CAN, bytes(16)))
  assert lib.get_relay_malfunction()


def test_adas_driving_ecu_must_stay_disabled(safety):
  # stock SCC12 on E-CAN with openpilot longitudinal means the ADAS Driving ECU is still running
  lib = safety(BLENDED | LONG)
  lib.safety_rx_hook(scc12_frame(0))
  assert lib.get_relay_malfunction()

  lib = safety(BLENDED)
  lib.safety_rx_hook(scc12_frame(0))
  assert not lib.get_relay_malfunction()


def test_forwarding(safety, builder):
  lib = safety(BLENDED)
  for addr in (0x50, 0x2A4, 0x123):
    assert lib.safety_fwd_hook(A_CAN, addr) == CAM
    assert lib.safety_fwd_hook(CAM, addr) == A_CAN
    assert lib.safety_fwd_hook(E_CAN, addr) == -1

  # openpilot's LKAS and lane frames replace the camera's while they keep coming
  lib.set_controls_allowed(True)
  assert lib.safety_tx_hook(packet(builder.create_lkas(True, True, 0, 20.)))
  assert lib.safety_tx_hook(packet(builder.create_suppress_lfa({"COUNTER": 1})))
  assert lib.safety_fwd_hook(CAM, 0x50) == -1
  assert lib.safety_fwd_hook(CAM, 0x2A4) == -1
  assert lib.safety_fwd_hook(CAM, 0x123) == A_CAN

  lib.set_timer(NOW + 250_000)
  assert lib.safety_fwd_hook(CAM, 0x50) == A_CAN
  assert lib.safety_fwd_hook(CAM, 0x2A4) == A_CAN


def test_classic_mode_unaffected(safety):
  lib = safety(BLENDED)
  lib = safety(0)
  lib.set_controls_allowed(True)
  assert lib.safety_tx_hook(libsafety_py.make_CANPacket(0x340, 0, bytes(8)))
  assert not lib.safety_tx_hook(libsafety_py.make_CANPacket(0x50, 0, bytes(16)))
  assert lib.safety_fwd_hook(1, 0x123) == -1
  assert lib.safety_fwd_hook(0, 0x50) == 2
