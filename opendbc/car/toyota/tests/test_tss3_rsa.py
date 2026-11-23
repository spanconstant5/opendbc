import pytest

from opendbc.can import CANParser
from opendbc.car.common.conversions import Conversions as CV
from opendbc.sunnypilot.car.toyota.carstate_ext import CarStateExt


def test_corolla_mph_speed_sign():
  parser = CANParser("toyota_tss3_pt_generated", [("RSA1", float('nan'))], 2)
  parser.update([(1, [(0x489, bytes.fromhex("2400230000200001"), 2)])])

  state_ext = CarStateExt(None, None)
  state_ext.update_traffic_signals(parser)

  assert state_ext.calculate_speed_limit() == pytest.approx(35 * CV.MPH_TO_MS)
