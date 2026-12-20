from openpilot.common.test import OpenpilotTestCase
from openpilot.cereal import log, custom
from openpilot.cereal.services import SERVICE_LIST
from openpilot.selfdrive.selfdrived.events import Events, EVENTS, ET

EventName = log.OnroadEvent.EventName

MADS_EVENTS = ("lkasEnable", "lkasDisable", "manualLongitudinalRequired", "silentLkasEnable", "silentLkasDisable",
               "silentBrakeHold", "silentWrongGear", "silentReverseGear", "silentDoorOpen", "silentSeatbeltNotLatched",
               "silentParkBrake", "controlsMismatchLateral", "wrongCarModeAlertOnly", "pedalPressedAlertOnly")
FORK_EVENTS = MADS_EVENTS + ("greenLight", "leadDeparted", "rightTurnBlindSpot", "leftTurnBlindSpot", "bigModelReady",
                             "laneChangeRoadEdge")


class TestMadsSchema(OpenpilotTestCase):
  def test_selfdrive_state_sp(self):
    states = list(custom.SelfdriveStateSP.Mads.State.schema.enumerants.keys())
    assert states == ["disabled", "paused", "enabled", "softDisabling", "overriding"]
    msg = log.Event.new_message(selfdriveStateSP={"mads": {"enabled": True, "active": True, "available": True}})
    assert msg.selfdriveStateSP.mads.enabled
    assert SERVICE_LIST["selfdriveStateSP"].frequency == 100.

  def test_panda_state_lateral(self):
    assert log.PandaState.new_message(controlsAllowedLateral=True).controlsAllowedLateral

  def test_mads_events_defined(self):
    enumerants = EventName.schema.enumerants
    for name in MADS_EVENTS:
      assert name in enumerants, name
      assert enumerants[name] in EVENTS, name
    assert ET.ENABLE in EVENTS[EventName.lkasEnable]
    assert ET.USER_DISABLE in EVENTS[EventName.lkasDisable]
    assert ET.IMMEDIATE_DISABLE in EVENTS[EventName.controlsMismatchLateral]
    assert ET.NO_ENTRY in EVENTS[EventName.controlsMismatchLateral]

  def test_fork_event_ordinals(self):
    # the fork events start at @150 so upstream can add events at @106-@149 without moving them
    enumerants = EventName.schema.enumerants
    assert [enumerants[name] for name in FORK_EVENTS] == list(range(150, 150 + len(FORK_EVENTS)))
    gap = sorted((raw, name) for name, raw in enumerants.items() if 106 <= raw < 150)
    assert [raw for raw, _ in gap] == list(range(106, 150))
    # upstream events take the placeholders in order from @106; the rest stay placeholders
    upstream = [name for _, name in gap if not name.startswith("forkReserved")]
    assert [name for _, name in gap[:len(upstream)]] == upstream
    for raw, name in gap[len(upstream):]:
      assert name == f"forkReserved{raw}"
      assert raw not in EVENTS, name
    for name, raw in enumerants.items():
      if not 106 <= raw < 150:
        assert not name.startswith("forkReserved"), name

  def test_upstream_events_in_placeholder_gap(self):
    # merged from upstream 1b90e80677 (always-on sleep detection)
    assert EventName.schema.enumerants["sleepWarning"] == 106
    assert EventName.sleepWarning in EVENTS

  def test_events_helpers(self):
    events = Events()
    events.add(EventName.pcmEnable)
    events.add(EventName.pcmEnable)
    events.add(EventName.doorOpen)
    assert events.has(EventName.pcmEnable)
    assert events.contains_in_list([EventName.parkBrake, EventName.doorOpen])
    assert not events.contains_in_list([EventName.parkBrake])
    events.remove(EventName.pcmEnable)
    assert not events.has(EventName.pcmEnable)
    events.remove(EventName.parkBrake)  # removing an absent event is a no-op
    assert events.names == [EventName.doorOpen]
