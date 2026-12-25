"""Which component manages the gimbal, and whether this plugin controls it.

A gimbal manager is the flight controller on ArduPilot and PX4, or a component
of its own beside a flight controller without one. It announces itself with
``GIMBAL_MANAGER_INFORMATION`` and ``GIMBAL_MANAGER_STATUS``; the status names
who holds primary control. Until one is heard the flight controller is assumed.
"""

from __future__ import annotations

from typing import Any

from altnautica_gimbal_v2.mavlink_messages import MAV_CMD_DO_GIMBAL_MANAGER_PITCHYAW

MAV_COMP_ID_AUTOPILOT1 = 1
_MAV_AUTOPILOT_PX4 = 12
_MAV_RESULT_ACCEPTED = 0
_MAV_RESULT_IN_PROGRESS = 5

# Every message :meth:`ManagerLink.observe` reads.
MANAGER_MESSAGES = (
    "HEARTBEAT",
    "GIMBAL_MANAGER_INFORMATION",
    "GIMBAL_MANAGER_STATUS",
    "COMMAND_ACK",
)


class ManagerLink:
    """Tracks one vehicle's gimbal manager from its messages. Pure, no I/O."""

    def __init__(self, system: int, sender_component: int) -> None:
        self._system = system
        self._sender = (system, sender_component)
        # What the flight controller runs; unknown until its first heartbeat.
        self._px4: bool | None = None
        self.component = MAV_COMP_ID_AUTOPILOT1
        # A manager has announced itself.
        self.discovered = False
        # The manager lists this plugin as holding primary control, or has been
        # asked to and has not said otherwise.
        self.in_control = False
        # The manager refused the last pointing command it answered.
        self.refused = False

    @property
    def rate_ready(self) -> bool:
        """Whether the form of a rate this manager reads is known."""
        return self.component != MAV_COMP_ID_AUTOPILOT1 or self._px4 is not None

    @property
    def rate_needs_message(self) -> bool:
        """PX4 reads the unset (NaN) angles of the pitch/yaw command as 0 and
        drives to centre; it takes a pure rate only from
        ``GIMBAL_MANAGER_SET_ATTITUDE``."""
        return self.component == MAV_COMP_ID_AUTOPILOT1 and self._px4 is True

    def observe(self, msg: Any) -> None:
        """Take one decoded message in."""
        if msg.get_srcSystem() != self._system:
            return
        source = msg.get_srcComponent()
        kind = msg.get_type()
        if kind == "HEARTBEAT":
            if source == MAV_COMP_ID_AUTOPILOT1:
                self._px4 = msg.autopilot == _MAV_AUTOPILOT_PX4
        elif kind == "COMMAND_ACK":
            self._observe_ack(source, msg)
        else:
            self._observe_manager(source, msg)

    def _observe_ack(self, source: int, msg: Any) -> None:
        if source != self.component or msg.command != MAV_CMD_DO_GIMBAL_MANAGER_PITCHYAW:
            return
        # Another sender's answer; an old manager leaves the addressee at 0.
        if (msg.target_system, msg.target_component) not in ((0, 0), self._sender):
            return
        self.refused = msg.result not in (_MAV_RESULT_ACCEPTED, _MAV_RESULT_IN_PROGRESS)
        if self.refused:
            self.in_control = False

    def _observe_manager(self, source: int, msg: Any) -> None:
        # The flight controller's own manager wins over any other component's:
        # a gimbal behind it takes its orders from there.
        if source != self.component and (
            source == MAV_COMP_ID_AUTOPILOT1 or not self.discovered
        ):
            self.component = source
            self.in_control = False
            self.refused = False
        self.discovered = True
        if msg.get_type() == "GIMBAL_MANAGER_STATUS" and source == self.component:
            holder = (msg.primary_control_sysid, msg.primary_control_compid)
            self.in_control = holder == self._sender


__all__ = ["MANAGER_MESSAGES", "MAV_COMP_ID_AUTOPILOT1", "ManagerLink"]
