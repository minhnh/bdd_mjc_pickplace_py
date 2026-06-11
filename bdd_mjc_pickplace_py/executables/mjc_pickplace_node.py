#!/usr/bin/env python3

from __future__ import annotations

import time
from dataclasses import dataclass
from typing import Any

from coord_dsl.event_loop import reconfig_event_buffers
from coord_dsl.fsm import consume_event, fsm_step, produce_event

import rclpy
from rclpy.action.server import ActionServer, CancelResponse
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from bdd_mjc_pickplace_py.fsm_pickplace import (
    EVENT_URIS,
    EventID,
    StateID,
    create_fsm,
)
from bdd_ros2_interfaces.action import Behaviour
from bdd_ros2_interfaces.msg import Event, Trinary, TrinaryStamped

from bdd_mjc_pickplace_py.pickplace_sim import PickPlaceSimulation


__DEFAULT_NODE_NAME = "mjc_pickplace"
TOPIC_LOCATED_PICK = "/obs_policy/located_at_pick_ws"
TOPIC_IS_HELD = "/obs_policy/is_held"
TOPIC_LOCATED_PLACE = "/obs_policy/located_at_place_ws"
EXPORTED_EVENTS = {
    EventID.EVT_PICK_START,
    EventID.EVT_PICK_END,
    EventID.EVT_PLACE_START,
    EventID.EVT_PLACE_END,
}


@dataclass
class UserData:
    picking: bool = False
    placing: bool = False


def require_param(node: Node, name: str) -> Any:
    value = node.get_parameter(name).value
    if value is None:
        raise ValueError(f"Parameter '{name}' is not set")
    return value


class MjcPickPlaceNode(Node):
    def __init__(self, node_name: str) -> None:
        super().__init__(node_name)

        self.declare_parameter("event_topic", "")
        self.declare_parameter("loop_duration", 0.01)
        self.declare_parameter("heartbeat_duration", 0.5)
        self.declare_parameter("bhv_server_name", "bhv_server")
        self.declare_parameter("gui", False)

        use_sim_time = require_param(self, "use_sim_time")
        self.get_logger().info(f"use_sim_time: {use_sim_time}")

        self.loop_duration = float(require_param(self, "loop_duration"))
        self.heartbeat_duration = float(require_param(self, "heartbeat_duration"))
        assert self.loop_duration > 0 and self.heartbeat_duration > 0, (
            f"Negative duration: hearbeat={self.heartbeat_duration}, loop={self.loop_duration}"
        )
        assert self.loop_duration * 3 < self.heartbeat_duration, (
            f"Hearbeat duration (hb={self.heartbeat_duration}) must be at least"
            f" 3 times loop duration (loop={self.loop_duration})"
        )

        self.server_name = str(require_param(self, "bhv_server_name"))
        self.gui = bool(require_param(self, "gui"))
        self.event_topic = str(require_param(self, "event_topic"))
        assert self.event_topic, f"{self.get_name()}: no 'event_topic' param specified"

        self.get_logger().info(f"Behaviour server name: {self.server_name}")
        self.get_logger().info(f"Event topic: {self.event_topic}")
        self.get_logger().info(f"GUI enabled: {self.gui}")

        self._action_server = ActionServer(
            self,
            Behaviour,
            self.server_name,
            self.execute_callback,
            cancel_callback=self.cancel_callback,
        )

        self.evt_pub = self.create_publisher(Event, self.event_topic, qos_profile=10)
        self.located_pick_pub = self.create_publisher(
            TrinaryStamped, TOPIC_LOCATED_PICK, qos_profile=10
        )
        self.is_held_pub = self.create_publisher(
            TrinaryStamped, TOPIC_IS_HELD, qos_profile=10
        )
        self.located_place_pub = self.create_publisher(
            TrinaryStamped, TOPIC_LOCATED_PLACE, qos_profile=10
        )

    def cancel_callback(self, _goal_handle):
        self.get_logger().info("Canceling goal...")
        return CancelResponse.ACCEPT

    def _publish_exported_events(self, pp_fsm: Any, ctx_id: Any) -> None:
        for evt in EXPORTED_EVENTS:
            if not consume_event(pp_fsm.event_data, evt):
                continue
            evt_msg = Event()
            evt_msg.scenario_context_id = ctx_id
            evt_msg.stamp = self.get_clock().now().to_msg()
            evt_msg.uri = EVENT_URIS[evt]
            self.evt_pub.publish(evt_msg)

    def _publish_trinary(self, publisher: Any, ctx_id: Any, value: int) -> None:
        msg = TrinaryStamped()
        msg.scenario_context_id = ctx_id
        msg.stamp = self.get_clock().now().to_msg()
        msg.trinary.value = value
        publisher.publish(msg)

    def _advance_state_machine(self, pp_fsm: Any) -> None:
        reconfig_event_buffers(pp_fsm.event_data)
        fsm_step(pp_fsm)

    def _execute_current_state(
        self,
        pp_fsm: Any,
        sim: PickPlaceSimulation,
        ud: UserData,
        goal_handle: Any,
    ) -> bool:
        current_state = StateID(pp_fsm.current_state_index)
        if current_state == StateID.S_PERCEIVE:
            sim.reset()
            ud.picking = True
            ud.placing = False
            produce_event(pp_fsm.event_data, EventID.EVT_PERCEIVE_DONE)
            return True
        if current_state == StateID.S_APPROACH:
            if ud.picking:
                ok = sim.run_segment(
                    "approach_pick",
                    cancel_requested=lambda: goal_handle.is_cancel_requested,
                )
                if ok:
                    produce_event(pp_fsm.event_data, EventID.EVT_PICK_APPROACH_DONE)
                return ok
            if ud.placing:
                ok = sim.run_segment(
                    "approach_place",
                    cancel_requested=lambda: goal_handle.is_cancel_requested,
                )
                if ok:
                    produce_event(pp_fsm.event_data, EventID.EVT_PLACE_APPROACH_DONE)
                return ok
            raise AssertionError("Neither picking nor placing branch is active")
        if current_state == StateID.S_PICK:
            ok = sim.run_segment(
                "pick",
                cancel_requested=lambda: goal_handle.is_cancel_requested,
            )
            if ok:
                ud.picking = False
                ud.placing = True
                produce_event(pp_fsm.event_data, EventID.EVT_PICK_END)
            return ok
        if current_state == StateID.S_PLACE:
            ok = sim.run_segment(
                "place",
                cancel_requested=lambda: goal_handle.is_cancel_requested,
            )
            if ok:
                ud.placing = False
                produce_event(pp_fsm.event_data, EventID.EVT_PLACE_END)
            return ok
        return True

    def execute_callback(self, goal_handle: Any):
        self.get_logger().info("Received goal")
        ctx_id = goal_handle.request.scenario_context_id

        response = Behaviour.Result()
        response.result.scenario_context_id = ctx_id
        response.result.trinary.value = Trinary.UNKNOWN
        feedback = Behaviour.Feedback()
        feedback.scenario_context_id = ctx_id

        ud = UserData()

        sim = PickPlaceSimulation(gui=self.gui)
        pp_fsm = create_fsm()

        now = time.time()
        loop_timeout = now + self.loop_duration
        heartbeat_timeout = now + self.heartbeat_duration

        try:
            while True:
                now = time.time()
                if now < loop_timeout:
                    continue
                while loop_timeout < now:
                    loop_timeout += self.loop_duration

                produce_event(pp_fsm.event_data, EventID.EVT_STEP)
                self._publish_exported_events(pp_fsm, ctx_id)

                response.result.stamp = self.get_clock().now().to_msg()
                if pp_fsm.current_state_index == StateID.S_EXIT:
                    place_err = sim.place_error()
                    response.result.trinary.value = Trinary.TRUE
                    self.get_logger().info(
                        f"Pick-place complete, place error={place_err:.3f}"
                    )
                    goal_handle.succeed()
                    self._publish_trinary(self.located_place_pub, ctx_id, Trinary.TRUE)
                    return response

                if goal_handle.is_cancel_requested:
                    self.get_logger().info("Goal canceled")
                    goal_handle.canceled()
                    return response

                if heartbeat_timeout < now:
                    while heartbeat_timeout < now:
                        heartbeat_timeout += self.heartbeat_duration
                    current_state = StateID(pp_fsm.current_state_index)
                    feedback.status = f"current state: {current_state.name}"
                    goal_handle.publish_feedback(feedback)
                    if current_state == StateID.S_PERCEIVE:
                        self._publish_trinary(
                            self.located_pick_pub, ctx_id, Trinary.TRUE
                        )
                    elif current_state == StateID.S_APPROACH and ud.placing:
                        self._publish_trinary(self.is_held_pub, ctx_id, Trinary.TRUE)

                if not self._execute_current_state(pp_fsm, sim, ud, goal_handle):
                    if goal_handle.is_cancel_requested:
                        goal_handle.canceled()
                        return response
                    goal_handle.abort()
                    return response

                self._advance_state_machine(pp_fsm)
        finally:
            sim.close()


def main(args=None):
    if args is None:
        node_name = __DEFAULT_NODE_NAME
    else:
        node_name = getattr(args, "node_name", __DEFAULT_NODE_NAME)

    try:
        rclpy.init(args=args)
        node = MjcPickPlaceNode(node_name=node_name)
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == "__main__":
    main()
