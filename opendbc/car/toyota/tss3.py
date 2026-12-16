"""Signs CONTROL_REQUEST (0x08A) through the EPS-resident SecOC signer."""

from collections import OrderedDict
from dataclasses import dataclass

from opendbc.car import DT_CTRL
from opendbc.car.can_definitions import CanData
from opendbc.car.carlog import carlog
from opendbc.car.toyota import toyotacan
from opendbc.car.toyota.values import CarControllerParams

# The default signed CONTROL_REQUEST path toward the VMC is bus 0. Corolla's
# repinned harness has both its EPS signer and applied control path on bus 2;
# the other TSS3 ports use bus 0.
TSS3_CHASSIS_BUS = 0
TSS3_AUX_BUS = 1
TSS3_SOURCE_BUS = 2

SIGNER_SID = 0xC9
SIGNER_SEQUENCE_MAX = 0xFF
# The signer answers in 17 ms (p50) to 32 ms (p99). Four requests in flight hide that at 100 Hz,
# more only add latency between computing a request and publishing it.
SIGNER_MAX_PENDING = 4
SIGNER_TIMEOUT_NS = 150_000_000
REQUEST_INTERVAL_NS = int(DT_CTRL * 1e9)

# The VMC in the brake ECU sets CONTROL_RESULT.REQUEST_LOSS ~90 ms after the last valid CONTROL_REQUEST and latches
# a cruise fault until restart if it persists for ~1 s. Panda forwards the FRC's CONTROL_REQUEST again if openpilot's
# stops for 100 ms, and it restarts the angle rate limit from the measured angle after a 100 ms gap in requests.
CONTROL_REQUEST_TIMEOUT_NS = 100_000_000

# While disengaged nothing is being signed, so the signing path is re-checked with a periodic
# probe instead. Probe several times a second (not the old 1 Hz) so availability tracks reality
# and a re-engagement is not gated for ~1 s by a slow or dropped probe response.
PROBE_INTERVAL_NS = 200_000_000
# A single unanswered probe (a dropped CAN frame, a late response) is not proof the signer
# stopped answering; require consecutive misses before reporting it unavailable.
PROBE_MISS_LIMIT = 2
# A recently working active signer remains trusted briefly across a user disengagement.
# Disengaged probes can be rejected while the relay and stock 0x08A path are settling;
# they must not create a false no-entry cooldown before an immediate RES re-engagement.
DISENGAGED_HEALTH_LEASE_NS = 1_000_000_000


def target_angle_deg_to_raw(angle_deg: float) -> int:
  return round(angle_deg / CarControllerParams.TSS3_TARGET_ANGLE_SCALE_DEG)


@dataclass
class SignRequest:
  values: dict
  queued_ns: int
  trailer: dict | None = None


class SignerTransport:
  """Signs one CONTROL_REQUEST per controller frame and publishes the signed result.

  A few requests are kept in flight to hide the signer latency. Panda checks each request when it is
  sent to the signer, and only lets approved requests be published.
  """

  def __init__(self, packer, stock_longitudinal: bool, signer_bus: int = TSS3_CHASSIS_BUS,
               publication_bus: int = TSS3_CHASSIS_BUS):
    self.packer = packer
    self.stock_longitudinal = stock_longitudinal
    self.signer_bus = signer_bus
    self.publication_bus = publication_bus
    self.pending: OrderedDict[int, SignRequest] = OrderedDict()  # by signer sequence, in request order
    self.next_signer_sequence = 1
    self.next_request_sequence = 0
    self.last_request_ns = 0
    self.request_rejected = False
    self.active = False  # panda publishes openpilot's CONTROL_REQUEST instead of the FRC's
    self.started_ns = 0
    self.last_publish_ns = 0
    self.last_publish_sequence: int | None = None
    self.available = False
    self.probe_sequence: int | None = None
    self.last_probe_ns = 0
    self.probe_misses = 0
    self.last_active_response_ns = 0
    self._force_next_probe = False
    # Probe-evidence counters. _responses_total ticks on every validly-framed SIGNER_RESPONSE
    # received (any sequence, probe or active), regardless of whether we matched it to a
    # pending request. On probe TX we snapshot it into _probe_tx_resp_baseline, and on probe
    # timeout we log the delta so a post-hoc replay can distinguish "EPS stayed silent"
    # (delta=0) from "EPS replied but we didn't match it" (delta>0).
    self._responses_total = 0
    self._probe_tx_resp_baseline = 0
    self._probes_sent_total = 0
    self._last_unavail_ns = 0

  def _active_health_lease_valid(self, now_ns: int) -> bool:
    return self.last_active_response_ns != 0 and now_ns - self.last_active_response_ns <= DISENGAGED_HEALTH_LEASE_NS

  def _record_probe_miss(self, now_ns: int) -> None:
    was_available = self.available
    self.probe_misses += 1
    lease_valid = self._active_health_lease_valid(now_ns)
    if self.probe_misses >= PROBE_MISS_LIMIT and not lease_valid:
      self.available = False
    if was_available and not self.available:
      self._last_unavail_ns = now_ns
      carlog.info(f"Toyota TSS3 signer unavailable: {self.probe_misses} probe miss(es), lease_valid={lease_valid}, probes_sent_total={self._probes_sent_total}")

  def _release(self, sends: list[CanData], reason: str | None = None, level: str = "error") -> None:
    if reason is not None:
      # Normal intentional handoffs (brake/cancel/steering takeover) make panda reject the
      # queued publication; that path releases with level="info" so a routine disengagement
      # does not write an ERROR line. Real faults (signer_timeout) stay at error level.
      getattr(carlog, level)(f"Toyota TSS3 signer transport restart: {reason}")
    if self.active:
      sends.append(toyotacan.create_tss3_signer_arm(self.packer, TSS3_AUX_BUS, False))
    self.active = False
    self.pending.clear()
    self.started_ns = 0
    self.last_publish_ns = 0
    self.last_publish_sequence = None
    # On an intentional driver handoff (control_request_rejected), reset the probe-miss
    # counter so the next probe cycle starts from a clean slate. A real signer_timeout or
    # canValid=False fault keeps its accumulated miss count so re-engagement isn't masked.
    if reason == "control_request_rejected":
      self.probe_misses = 0

  def receive(self, CS, enabled: bool, now_ns: int) -> list[CanData]:
    """Process the signer responses and panda rejections from this frame's CAN."""
    sends: list[CanData] = []
    self.request_rejected |= CS.tss3_signer_request_rejected
    if enabled:
      self.probe_sequence = None
    if CS.tss3_control_request_rejected and self.active:
      # Panda forwards the FRC's CONTROL_REQUEST again, re-arm with the next
      # signed request. A queued publication is normally rejected when the
      # driver disengages with brake/gas/cancel; that is a safety transition,
      # not evidence that the EPS signer stopped answering, so log it at info.
      self._release(sends, "control_request_rejected", level="info")

    for response in CS.tss3_signer_responses:
      seq = int(response["SIGNER_SEQUENCE"])
      if response["SERVICE_ID"] != SIGNER_SID or int(response["SIGNER_SEQUENCE_INVERTED"]) != seq ^ 0xFF:
        continue
      # Count every validly-framed signer response for probe-evidence purposes, not just
      # ones we matched. Lets us tell post-hoc whether the EPS was silent during a probe
      # timeout (delta=0) or spoke but with an unexpected sequence (delta>0).
      self._responses_total += 1
      if seq == self.probe_sequence:
        latency_ns = now_ns - self.last_probe_ns
        probe_ok = response["STATUS"] == 0 and latency_ns <= SIGNER_TIMEOUT_NS
        self.probe_sequence = None
        if probe_ok:
          was_available = self.available
          self.available = True
          self.probe_misses = 0
          if not was_available:
            unavail_ms = (now_ns - self._last_unavail_ns) // 1_000_000 if self._last_unavail_ns else 0
            carlog.info(f"Toyota TSS3 signer available: probe seq={seq} status=0 latency_ms={latency_ns // 1_000_000} unavail_dwell_ms={unavail_ms}")
        else:
          responses_in_window = self._responses_total - self._probe_tx_resp_baseline
          carlog.info(f"Toyota TSS3 signer probe miss: seq={seq} status={int(response['STATUS'])} " +
                      f"latency_ms={latency_ns // 1_000_000} responses_in_window={responses_in_window}")
          self._record_probe_miss(now_ns)
        continue
      if seq not in self.pending:
        continue

      # the signer answers in order, so earlier unanswered requests were lost
      for older_seq in list(self.pending):
        if older_seq == seq:
          break
        if self.pending[older_seq].trailer is None:
          del self.pending[older_seq]

      request = self.pending[seq]
      if response["STATUS"] != 0:
        carlog.warning(f"Toyota TSS3 signer status {int(response['STATUS'])} seq={seq}")
        del self.pending[seq]
      elif now_ns - request.queued_ns > SIGNER_TIMEOUT_NS:
        carlog.info(f"Toyota TSS3 signer response late: seq={seq} latency_ms={(now_ns - request.queued_ns) // 1_000_000}")
        del self.pending[seq]
      else:
        request.trailer = {s: response[s] for s in ("MSG_CNT_LOWER", "RESET_FLAG", "AUTHENTICATOR")}
        was_available = self.available
        self.available = True
        self.probe_misses = 0
        self.last_active_response_ns = now_ns
        if not was_available:
          unavail_ms = (now_ns - self._last_unavail_ns) // 1_000_000 if self._last_unavail_ns else 0
          carlog.info(f"Toyota TSS3 signer available: active response seq={seq} unavail_dwell_ms={unavail_ms}")

    if not enabled or not CS.out.canValid:
      self._release(sends)
      self.next_request_sequence = 0
    elif self.started_ns and now_ns - (self.last_publish_ns or self.started_ns) > SIGNER_TIMEOUT_NS:
      # _release already logs "signer_timeout" at error level; this also flips availability to
      # False so the next CarState frame fires signerLost (IMMEDIATE_DISABLE) if actively controlling.
      self._release(sends, "signer_timeout")
      self.available = False

    if not CS.out.canValid:
      if self.available:
        carlog.info("Toyota TSS3 signer unavailable: CAN not valid")
      self.available = False
      self.probe_sequence = None
      self.probe_misses = 0
      self.last_active_response_ns = 0
    elif self.probe_sequence is not None and now_ns - self.last_probe_ns > SIGNER_TIMEOUT_NS:
      # the probe went unanswered within the timeout; tolerate a single miss so one dropped
      # frame does not gate re-engagement for a whole probe cycle. The old 1 Hz probe flipped
      # the signer to unavailable on the first miss and only recovered ~1 s later, which showed
      # as a "Signer Unavailable" red alert and a ~1 s re-engage lockout at every disengage.
      # Probe-evidence: log the timeout with the number of validly-framed signer responses
      # we observed while this probe was in flight. delta=0 proves the EPS was silent across
      # the whole SIGNER_TIMEOUT_NS window; delta>0 proves the EPS was talking but to someone
      # else or with a sequence we did not expect, which rules out a wire/bus-level drop.
      responses_in_window = self._responses_total - self._probe_tx_resp_baseline
      elapsed_ms = (now_ns - self.last_probe_ns) // 1_000_000
      carlog.info(f"Toyota TSS3 signer probe timeout: seq={self.probe_sequence} elapsed_ms={elapsed_ms} " +
                  f"responses_in_window={responses_in_window} canValid={CS.out.canValid}")
      self.probe_sequence = None
      self._record_probe_miss(now_ns)
    return sends

  def probe(self, CS, angle_deg: float, now_ns: int) -> list[CanData]:
    """Check signing path at 1 Hz while disengaged."""
    if not CS.out.canValid:
      return []
    stock_request = CS.tss3_stock_control_request if self.stock_longitudinal else None
    values = toyotacan.create_tss3_control_request_values(stock_request, False, target_angle_deg_to_raw(angle_deg), False, 0.0, CS.out.vCruise, 0)
    application = self.packer.make_can_msg("CONTROL_REQUEST", self.publication_bus, values)[1][:28]
    self.probe_sequence = self.next_signer_sequence
    self.next_signer_sequence = self.probe_sequence % SIGNER_SEQUENCE_MAX + 1
    self.last_probe_ns = now_ns
    # Snapshot the running response counter here so a later probe timeout can log
    # exactly how many signer responses we saw while this probe was in flight.
    self._probe_tx_resp_baseline = self._responses_total
    self._probes_sent_total += 1
    return toyotacan.create_tss3_signer_requests(self.packer, self.signer_bus, self.probe_sequence, application)

  def request_immediate_probe(self) -> None:
    """Let the next probe_if_due() bypass the interval throttle.

    Carcontroller calls this on a RES/SET button press so the signer's availability
    tracks this moment instead of a stale value from the last 200 ms probe cycle.
    The gate is still fail-closed: if the forced probe does not come back healthy,
    signerUnavailable remains True and NO_ENTRY correctly blocks engagement.
    """
    self._force_next_probe = True

  def probe_if_due(self, CS, angle_deg: float, now_ns: int) -> list[CanData]:
    """Probe on the first disengaged frame and every PROBE_INTERVAL_NS after, at most one in flight."""
    if self.probe_sequence is not None:
      return []
    if self._force_next_probe:
      self._force_next_probe = False
      return self.probe(CS, angle_deg, now_ns)
    if self.last_probe_ns and now_ns - self.last_probe_ns < PROBE_INTERVAL_NS:
      return []
    return self.probe(CS, angle_deg, now_ns)

  def _publish_ready(self, now_ns: int) -> bool:
    request = next(iter(self.pending.values()), None)
    if request is None or request.trailer is None:
      return False
    if self.last_publish_sequence is not None:
      # keep 10 ms per request after a lost response, don't compress steps
      steps = (request.values["REQUEST_SEQUENCE"] - self.last_publish_sequence) & 0x3F
      if steps > 1 and now_ns - self.last_publish_ns < steps * REQUEST_INTERVAL_NS:
        return False
    return True

  def angle_reference_reset(self, now_ns: int) -> bool:
    """Whether panda restarted its angle rate limit from the measured angle, the controller should do the same."""
    reset = self.request_rejected or now_ns - self.last_request_ns > CONTROL_REQUEST_TIMEOUT_NS
    self.request_rejected = False
    return reset

  def request_due(self, CS, enabled: bool, now_ns: int) -> bool:
    """Whether send() will sign a new request this frame."""
    if not enabled or not CS.out.canValid:
      return False
    return len(self.pending) - int(self._publish_ready(now_ns)) < SIGNER_MAX_PENDING

  def send(self, CS, enabled: bool, lat_active: bool, angle_deg: float, long_active: bool, accel: float, now_ns: int) -> list[CanData]:
    """Publish the next signed request and sign the latest one, call after receive()."""
    sends: list[CanData] = []
    if not enabled or not CS.out.canValid:
      return sends
    if self.started_ns == 0:
      self.started_ns = now_ns

    # publish at most one signed request per frame
    if self._publish_ready(now_ns):
      _, request = self.pending.popitem(last=False)
      if not self.active:
        sends.append(toyotacan.create_tss3_signer_arm(self.packer, TSS3_AUX_BUS, True))
        self.active = True
      sends.append(self.packer.make_can_msg("CONTROL_REQUEST", self.publication_bus, request.values | request.trailer))
      self.last_publish_ns = now_ns
      self.last_publish_sequence = request.values["REQUEST_SEQUENCE"]

    # then sign the latest request
    if len(self.pending) < SIGNER_MAX_PENDING:
      stock_request = CS.tss3_stock_control_request if self.stock_longitudinal else None
      values = toyotacan.create_tss3_control_request_values(
        stock_request, lat_active, target_angle_deg_to_raw(angle_deg), long_active, accel, CS.out.vCruise, self.next_request_sequence
      )
      application = self.packer.make_can_msg("CONTROL_REQUEST", self.publication_bus, values)[1][:28]
      seq = self.next_signer_sequence
      self.next_signer_sequence = seq % SIGNER_SEQUENCE_MAX + 1
      self.pending.pop(seq, None)
      self.pending[seq] = SignRequest(values, now_ns)
      self.next_request_sequence = (self.next_request_sequence + 1) & 0x3F
      self.last_request_ns = now_ns
      sends.extend(toyotacan.create_tss3_signer_requests(self.packer, self.signer_bus, seq, application))

    return sends
