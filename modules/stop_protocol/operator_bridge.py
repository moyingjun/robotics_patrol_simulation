"""Compose W2.67-07 backends with motion guards without changing either stack."""

from motion import Denied, Run
from route_gate import RouteGate
from task_handoff import normalize_instruction, resolve_live_task
from teleop import TeleopGateway


class OperatorBridge:
    def __init__(self, console, motion, clock):
        self.console = console
        self.motion = motion
        self.routes = RouteGate(motion, clock)
        self.teleop = TeleopGateway(motion)

    def preview_map(self, client, body):
        run = Run(8848, body.get("run_id"))
        map_id = body.get("map_id")
        start = self.console.navigation_state(self.console.online_state(), run.run_id, map_id)
        result = self.console.preview(body)
        plan = self.routes.remember_nav2_preview(run, client, start.xy(), result)
        return {**result, "plan_id": plan.plan_id, "confirmation_window_s": self.routes.PREVIEW_TTL_S}

    def reserve_map_action(self, client, body):
        run = Run(8848, body.get("run_id"))
        map_id = body.get("map_id")
        pose = self.console.navigation_state(self.console.online_state(), run.run_id, map_id)
        return self.routes.authorize(body.get("plan_id"), run=run, map_id=map_id, client=client,
                                     current_xy=pose.xy(), confirmed=body.get("confirmed"))

    def resolve_task(self, body):
        run = Run(8808, body.get("run_id"))
        snapshot = self.console.state("auto")
        warehouse = self.console.warehouse
        if "task" in body:
            task, parser = body["task"], "STRUCTURED"
        else:
            text = body.get("instruction")
            if not isinstance(text, str) or not 1 <= len(text.strip()) <= 400:
                raise Denied("instruction must contain 1 to 400 characters")
            model = self.console.model
            if model.configured:
                task, parser = model.interpret(text, warehouse), "MODEL"
            else:
                task, parser = warehouse.interpret(normalize_instruction(text)), "RULES"
        result = resolve_live_task(warehouse, task, snapshot, run)
        current = self.console.auto_state()["run"]
        if current.get("active") is not True or current.get("id") != run.run_id:
            raise Denied("inspection run changed during task interpretation")
        return {**result, "parser": parser}

    def stop(self, run):
        """Revoke local motion before forwarding to the existing run-scoped STOP."""
        if run.port not in {8808, 8848}:
            raise Denied("unknown STOP backend")
        brake = self.motion.stop(run)
        self.routes.discard(run)
        payload = {"run_id": run.run_id}
        if run.port == 8808:
            return brake, self.console.auto_action("stop", payload)
        return brake, self.console.online_stop(payload)
