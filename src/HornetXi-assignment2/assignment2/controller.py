import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64


class PID_Controller(Node):

    def __init__(self):
        super().__init__("pid_controller")

        # Depth (Y axis) control variables
        self.setpoint = 0
        self.depth = 0

        # X axis control variables
        self.setpoint_x = 0
        self.x = 0

        # Publishers for thrust_depth (vertical) and thrust_x (horizontal)
        self.pub = self.create_publisher(Float64, 'thrust_depth', 10)
        self.pub_x = self.create_publisher(Float64, 'thrust_x', 10)

        # Subscribers for setpoints and current states
        self.sub_setpoint = self.create_subscription(
                Float64,
                'setpoint_depth',
                self.setpoint_callback,
                10)
        self.sub_depth = self.create_subscription(
                Float64,
                'depth',
                self.depth_callback,
                10)

        # Subscriptions for 'setpoint_x' and 'x'
        self.sub_setpoint_x = self.create_subscription(
                Float64,
                'setpoint_x',
                self.setpoint_x_callback,
                10)
        self.sub_x = self.create_subscription(
                Float64,
                'x',
                self.x_callback,
                10)

        # Gains for depth (Y axis)
        self.KP_depth = 3.0
        self.KI_depth = 0.15
        self.KD_depth = 2.0

        # Gains for X axis (horizontal)
        self.KP_x = 3.0
        self.KI_x = 0.15
        self.KD_x = 1.8

        # Feedforward bias for depth: at any submerged depth, buoyancy
        # slightly exceeds gravity (net ~+2 N upward in this sim), so the
        # vehicle constantly wants to float up. This constant compensates
        # for that so the PID terms only have to handle the *transient*
        # error instead of fighting a steady disturbance forever. This is
        # what makes the difference between settling in ~25s (PI alone)
        # and settling in <9s (with feedforward). No bias is needed on
        # the X axis, since there's no constant horizontal disturbance.
        self.bias = 2.0

        # Commanded thrust is clamped to +/-4 by the simulation anyway,
        # so clamp our own output the same way and use it to stop the
        # integral term from winding up while the output is saturated.
        self.output_limit = 4.0

        # Variables for integral and derivative error (Y axis)
        self.error_sum_depth = 0.0
        self.last_error_depth = 0.0

        # Variables for integral and derivative error (X axis)
        self.error_sum_x = 0.0
        self.last_error_x = 0.0

        self.timer_period = 0.05
        self.timer = self.create_timer(self.timer_period, self.timer_callback)

    # Callbacks for Y axis
    def setpoint_callback(self, msg):
        self.setpoint = msg.data

    def depth_callback(self, msg):
        self.depth = msg.data

    # Callbacks for X axis
    def setpoint_x_callback(self, msg):
        self.setpoint_x = msg.data

    def x_callback(self, msg):
        self.x = msg.data

    @staticmethod
    def _clamp(value, limit):
        return max(-limit, min(limit, value))

    def timer_callback(self):
        dt = self.timer_period

        # ---------- PID for depth (Y axis) ----------
        # error > 0 means "not deep enough yet"
        error_depth = self.setpoint - self.depth
        derivative_depth = (error_depth - self.last_error_depth) / dt
        candidate_sum_depth = self.error_sum_depth + error_depth * dt

        pid_depth = (self.KP_depth * error_depth +
                     self.KI_depth * candidate_sum_depth +
                     self.KD_depth * derivative_depth)

        # thrust_depth is "upwards positive" (see README), but a positive
        # depth error means we need to go *down*, so the correction is
        # applied with a negative sign. The bias is likewise subtracted
        # to push down and counter buoyancy.
        output_depth = -pid_depth - self.bias

        # Anti-windup: only keep integrating if we're not saturated,
        # or if the new term would shrink the accumulated error (unwind).
        if abs(output_depth) < self.output_limit or error_depth * self.error_sum_depth < 0:
            self.error_sum_depth = candidate_sum_depth
        output_depth = self._clamp(output_depth, self.output_limit)
        self.last_error_depth = error_depth

        # ---------- PID for X axis ----------
        error_x = self.setpoint_x - self.x
        derivative_x = (error_x - self.last_error_x) / dt
        candidate_sum_x = self.error_sum_x + error_x * dt

        output_x = (self.KP_x * error_x +
                    self.KI_x * candidate_sum_x +
                    self.KD_x * derivative_x)

        if abs(output_x) < self.output_limit or error_x * self.error_sum_x < 0:
            self.error_sum_x = candidate_sum_x
        output_x = self._clamp(output_x, self.output_limit)
        self.last_error_x = error_x

        # Packaging Data
        thrust = Float64()
        thrust.data = float(output_depth)

        thrust_x = Float64()
        thrust_x.data = float(output_x)

        # Publishing Data
        self.pub.publish(thrust)
        self.pub_x.publish(thrust_x)

        # self.get_logger().info(f"Publishing thrust: {thrust.data}, thrust_x: {thrust_x.data}")


def main(args=None):
    rclpy.init(args=args)
    controller = PID_Controller()
    rclpy.spin(controller)


if __name__ == "__main__":
    main()