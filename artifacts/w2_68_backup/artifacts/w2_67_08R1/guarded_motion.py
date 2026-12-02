"""Dispatch and publish hooks for the existing W2.67-08 Motion Arbiter."""

from motion import Denied, MotionArbiter, Owner


class GuardedMotion(MotionArbiter):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self._last_dispatch = None

    def submit_reserved(self, dispatch, send):
        """Submit exactly once using a bounded, nonblocking ROS send callback."""
        with self._lock:
            self._expire(self._clock())
            lease = dispatch.lease
            if (self._lease is None or self._lease != lease or lease.owner is not Owner.NAV2
                    or lease.goals != {dispatch.goal_uuid} or self._last_dispatch == lease.token):
                raise Denied("motion lease revoked or Action already submitted")
            expected = "/navigate_to_pose" if len(dispatch.poses) == 1 else "/navigate_through_poses"
            if not dispatch.poses or dispatch.action != expected:
                raise Denied("Action endpoint does not match the reserved poses")
            self._last_dispatch = lease.token
            try:
                return send(dispatch)
            except Exception:
                self._begin_brake(lease.run, True)
                raise

    def publish_tick(self, publish, nav_twist=MotionArbiter.ZERO):
        """Serialize a local velocity publication with STOP's owner revocation."""
        with self._lock:
            return publish(self.output(nav_twist))
