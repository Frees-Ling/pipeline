class PID:
    """改进版 PID 控制器：含积分限幅、防风up、微分滤波、动态 dt 支持。"""

    def __init__(self, kp=0.0, ki=0.0, kd=0.0, output_limit=1.0, integral_limit=None, derivative_filter=0.1):
        self.kp = float(kp)
        self.ki = float(ki)
        self.kd = float(kd)

        self.output_limit = float(output_limit)
        self.integral_limit = float(integral_limit) if integral_limit is not None else self.output_limit
        self.derivative_filter = max(1e-6, float(derivative_filter))

        self.integral = 0.0
        self.last_error = None
        self.last_output = 0.0

    def reset(self):
        self.integral = 0.0
        self.last_error = None
        self.last_output = 0.0

    def set_kp(self, kp):
        self.kp = float(kp)

    def set_ki(self, ki):
        self.ki = float(ki)

    def set_kd(self, kd):
        self.kd = float(kd)

    def set_output_limit(self, limit):
        self.output_limit = float(limit)

    def set_integral_limit(self, limit):
        self.integral_limit = float(limit)

    def set_derivative_filter(self, alpha):
        self.derivative_filter = max(1e-6, float(alpha))

    def compute(self, target, current, dt=0.02):
        if dt <= 0:
            raise ValueError('dt 必须大于0')

        error = float(target) - float(current)
        if self.last_error is None:
            self.last_error = error

        self.integral += error * dt
        # 防积分饱和
        self.integral = max(min(self.integral, self.integral_limit), -self.integral_limit)

        derivative = (error - self.last_error) / dt
        # 一阶低通滤波
        derivative = (self.derivative_filter * derivative + (1.0 - self.derivative_filter) * (self.last_error if self.last_error is not None else derivative))

        output = self.kp * error + self.ki * self.integral + self.kd * derivative
        output = max(min(output, self.output_limit), -self.output_limit)

        self.last_error = error
        self.last_output = output

        return output
